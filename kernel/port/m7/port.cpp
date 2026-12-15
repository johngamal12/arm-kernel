// Cortex-M7 port of the kernel (P2.6 to P2.11).
//   time      DWT->CYCCNT / KPORT_CPU_MHZ, extended to 64 bits by the heartbeat (rtk::TimeExtender)
//   heartbeat SysTick at 10 kHz (SysTick_Handler calls kport_systick): kernel.advance(now), so a release or a deadline is
//             noticed at most 100 us late. That is the honest timing limit of this port (the roadmap's limits list says so).
//   switch    PendSV at the lowest priority: saves r4-r11, EXC_RETURN and (if the task used the FPU) s16-s31 on the task's
//             own stack, asks the kernel who runs next, restores that task. s0-s15 and FPSCR are stacked by the hardware (lazy).
//   calls     SVC 0 job_done, SVC 1 srp_lock, SVC 2 srp_unlock. The kernel is not re-entrant: every entry runs with PRIMASK set.
//   idle      a task of the port's own that executes WFI; the kernel never sees it.
// Everything here is C++17 without exceptions, RTTI or heap.
#include "kport.h"
#include "kport_internal.hpp"
#include "kernel/time64.hpp"
#include <new>
#include "stm32h7xx.h"

using rtk::Tcb;

namespace {

struct IrqLock {                       // critical section: the kernel is not re-entrant
  uint32_t pm;
  IrqLock() : pm(__get_PRIMASK()) { __disable_irq(); }
  ~IrqLock() { __set_PRIMASK(pm); }
};

rtk::TimeExtender g_ext;
volatile uint32_t g_started = 0;
Tcb g_boot;                            // main()'s context: state Dead, never saved
Tcb g_idle;                            // the idle task
alignas(8) uint32_t g_idle_stack[96];

uint64_t cycles_now() { return g_ext.now([] { return static_cast<uint32_t>(DWT->CYCCNT); }); }

uint64_t now_us_impl() {
  const uint64_t c = cycles_now();
  return KPORT_CPU_MHZ == 64u ? (c >> 6) : (c / KPORT_CPU_MHZ);
}

void pend_switch() { SCB->ICSR = SCB_ICSR_PENDSVSET_Msk; }

// A job that returns from its entry function (the demos never do): ask for the next release forever.
void task_return_trap() {
  for (;;) kport_job_done();
}

void idle_entry() {
  for (;;) __WFI();
}

// Initial stack: hardware frame (what exception return pops), then the software frame PendSV restores.
//   high  xPSR PC LR r12 r3 r2 r1 r0 | EXC_RETURN r11 ... r4  low (sp points at r4)
void build_frame(Tcb* t) {
  uint32_t* top = t->spec.stack_base + t->spec.stack_words;
  top = reinterpret_cast<uint32_t*>(reinterpret_cast<uintptr_t>(top) & ~uintptr_t(7));
  *--top = 0x01000000u;                                                          // xPSR: Thumb
  *--top = reinterpret_cast<uint32_t>(t->spec.entry) & ~1u;                      // PC
  *--top = reinterpret_cast<uint32_t>(&task_return_trap) | 1u;                   // LR
  for (int i = 0; i < 5; ++i) *--top = 0;                                        // r12 r3 r2 r1 r0
  *--top = 0xFFFFFFFDu;                                                          // EXC_RETURN: thread, PSP, no FP frame
  for (int i = 0; i < 8; ++i) *--top = 0;                                        // r11 ... r4
  t->sp = reinterpret_cast<uint32_t>(top);
}

}  // namespace

namespace kport {
static_assert(sizeof(rtk::Kernel) <= KPORT_TASKDATA_ADDR - KPORT_KERNEL_ADDR, "the kernel object must fit below the task data block");
rtk::Kernel& kernel = *reinterpret_cast<rtk::Kernel*>(KPORT_KERNEL_ADDR);
}

extern "C" {

void MemManage_Handler_phase0(void);                  // the CubeMX handler (CM7/Core/Src/stm32h7xx_it.c), kept for Phase 0

Tcb* volatile g_port_cur = &g_boot;     // the context PendSV saves
volatile uint32_t g_port_nofp = 0;      // 1: negative control, s16-s31 are not saved
volatile uint32_t g_port_switches = 0;
volatile int32_t g_port_status = 1;     // 1 not booted, 0 running, negative: kernel error code (-3 = not schedulable)
volatile uint32_t g_port_demo = 0;
volatile uint32_t g_port_flags = 0;     // the whole selector word of this run
volatile uint32_t g_port_mpu = 0;       // 1: the MPU is on
volatile uint32_t g_port_mm_count = 0, g_port_mm_task = 0, g_port_mm_addr = 0, g_port_mm_pc = 0, g_port_mm_cfsr = 0;   // the last memory fault the port handled
volatile uint32_t g_port_mm_log[8][4];  // the last eight: task, address, pc, MMFSR
volatile uint32_t g_port_fault_code = 0, g_port_fault_task = 0, g_port_fault_count = 0, g_port_fault_t_us = 0;


// ---------------------------------------------------------------------------------------------- memory protection (MPU, PMSAv7)
// Privileged code (kernel, interrupts, the control task) sees the whole default memory map (PRIVDEFENA). An unprivileged task sees only:
//   region 0  flash 1 MB             read-only, executable   (the code; all tasks)
//   region 1  task data 1 KB         read/write, no execute  (the counters of the demo tasks; all unprivileged tasks)
//   region 2  its own stack 2 KB     read/write, no execute  (changed at every context switch, in kport_pick)
// Everything else (kernel and port variables, other tasks' stacks, peripherals) is a MemManage fault. The MPU stays off for the fault
// handlers themselves (HFNMIENA = 0).
static constexpr uint32_t kAp_RW = 3u, kAp_RO = 6u;
constexpr uint32_t rasr(uint32_t size_log2, uint32_t ap, bool xn, bool shareable) {
  return (xn ? (1u << 28) : 0u) | (ap << 24) | (1u << 17) /* C: write-through cacheable */ | (shareable ? (1u << 18) : 0u) |
         ((size_log2 - 1u) << 1) | 1u;
}

bool stack_region_ok(const Tcb* t) {
  const uint32_t bytes = t->spec.stack_words * 4u, base = reinterpret_cast<uint32_t>(t->spec.stack_base);
  return bytes >= 32u && (bytes & (bytes - 1u)) == 0u && (base & (bytes - 1u)) == 0u;
}

void mpu_init() {
  MPU->CTRL = 0;
  __DMB();
  const uint32_t n = (MPU->TYPE >> 8) & 0xFFu;
  for (uint32_t i = 0; i < n; ++i) { MPU->RNR = i; MPU->RASR = 0; }
  MPU->RBAR = 0x08000000u | (1u << 4) | 0u;  MPU->RASR = rasr(20, kAp_RO, false, false);              // flash, 1 MB
  MPU->RBAR = KPORT_TASKDATA_ADDR | (1u << 4) | 1u;  MPU->RASR = rasr(10, kAp_RW, true, true);        // task data, 1 KB
  MPU->CTRL = MPU_CTRL_PRIVDEFENA_Msk | MPU_CTRL_ENABLE_Msk;
  __DSB();
  __ISB();
  SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk;
  NVIC_SetPriority(MemoryManagement_IRQn, 0);
}

void mpu_set_stack(const Tcb* t) {                                // called with the incoming task (nullptr: the idle task)
  MPU->RNR = 2;
  MPU->RASR = 0;                                                  // off while the base changes
  if (t) {
    const uint32_t bytes = t->spec.stack_words * 4u;
    MPU->RBAR = reinterpret_cast<uint32_t>(t->spec.stack_base) | (1u << 4) | 2u;
    MPU->RASR = rasr(static_cast<uint32_t>(__builtin_ctz(bytes)), kAp_RW, true, true);
  }
}

int kport_selected(void) {
  return (*reinterpret_cast<volatile uint32_t*>(KPORT_SELECT_ADDR) & 0xFFFF0000u) == KPORT_SELECT_MAGIC;
}

uint64_t kport_now_us(void) { return now_us_impl(); }

static void on_fault(void*, uint8_t code, uint8_t task, uint16_t count, uint64_t t_us) {
  g_port_fault_code = code; g_port_fault_task = task; g_port_fault_count = count; g_port_fault_t_us = static_cast<uint32_t>(t_us);
}

void kport_boot(void) {
  const uint32_t sel = *reinterpret_cast<volatile uint32_t*>(KPORT_SELECT_ADDR);
  g_port_demo = sel & 0xFFu;
  g_port_nofp = (sel & KPORT_SELECT_NOFP) ? 1u : 0u;
  g_port_flags = sel;

  g_boot.state = rtk::State::Dead;                       // PendSV does not save main()'s context
  g_idle.state = rtk::State::Ready;
  g_idle.spec.entry = &idle_entry;
  g_idle.spec.stack_base = g_idle_stack;
  g_idle.spec.stack_words = sizeof(g_idle_stack) / 4;
  build_frame(&g_idle);

  new (&kport::kernel) rtk::Kernel();                    // construct in place: this RAM is not zeroed by the start-up code
  rtk::Hooks h;
  h.on_fault = &on_fault;
  kport::kernel.set_hooks(h);

  if (!kport::demo_setup(g_port_demo, kport::kernel)) { g_port_status = -3; for (;;) __WFI(); }
  const rtk::Err e = kport::kernel.start(now_us_impl());
  if (e != rtk::Err::Ok) { g_port_status = static_cast<int32_t>(e); for (;;) __WFI(); }
  for (size_t i = 0; i < kport::kernel.task_count(); ++i) build_frame(kport::kernel.task(static_cast<uint8_t>(i)));

  if (sel & KPORT_SELECT_MPU) {
    for (size_t i = 0; i < kport::kernel.task_count(); ++i)
      if (!stack_region_ok(kport::kernel.task(static_cast<uint8_t>(i)))) { g_port_status = -9; for (;;) __WFI(); }   // a stack must be 2^n bytes, aligned to its size
    mpu_init();
    g_port_mpu = 1;
  }
  NVIC_SetPriority(SVCall_IRQn, 0);
  NVIC_SetPriority(PendSV_IRQn, 15);                     // lowest: the switch happens when nothing else is active
  g_port_status = 0;
  g_started = 1;
  pend_switch();
  __enable_irq();
  for (;;) __WFI();                                      // main()'s context ends here; PendSV switches away from it
}

void kport_systick(void) {
  if (!g_started) return;
  IrqLock lock;
  g_ext.on_tick(DWT->CYCCNT);
  kport::kernel.advance(now_us_impl());
  if (kport::kernel.take_resched()) pend_switch();
}

void kport_release_from_isr(uint8_t task) {
  IrqLock lock;
  kport::kernel.release_from_isr(task, now_us_impl());
  if (kport::kernel.take_resched()) pend_switch();
}

// Called by PendSV with the outgoing context already saved: who runs now?
Tcb* kport_pick(void) {
  IrqLock lock;
  const Tcb* n = kport::kernel.schedule(now_us_impl());
  Tcb* t = n ? kport::kernel.task(n->id) : &g_idle;
  if (n && t->restart_pending) {                         // the job was aborted: start again from the entry function
    build_frame(t);
    t->restart_pending = false;
  }
  if (g_port_mpu) mpu_set_stack(n ? t : nullptr);
  ++g_port_switches;
  return t;
}

// SVC dispatcher; frame = the exception frame of the caller (r0 at [0], PC at [6]).
void kport_svc_c(uint32_t* frame) {
  const uint8_t number = reinterpret_cast<const uint8_t*>(frame[6])[-2];
  IrqLock lock;
  const uint64_t now = now_us_impl();
  switch (number) {
    case 0: kport::kernel.task_done(now); break;
    case 1: frame[0] = static_cast<uint32_t>(static_cast<int>(kport::kernel.srp_lock(static_cast<uint8_t>(frame[0]), now))); break;
    case 2: frame[0] = static_cast<uint32_t>(static_cast<int>(kport::kernel.srp_unlock(static_cast<uint8_t>(frame[0]), now))); break;
    default: break;
  }
  if (kport::kernel.take_resched()) pend_switch();
}

void kport_job_done(void) { __asm volatile("svc 0" ::: "memory"); }
int kport_srp_lock(uint8_t res) {
  register uint32_t r0 __asm("r0") = res;
  __asm volatile("svc 1" : "+r"(r0) :: "memory");
  return static_cast<int>(r0);
}
int kport_srp_unlock(uint8_t res) {
  register uint32_t r0 __asm("r0") = res;
  __asm volatile("svc 2" : "+r"(r0) :: "memory");
  return static_cast<int>(r0);
}

// ---------------------------------------------------------------------------------------------- exception entry points
__attribute__((naked)) void SVC_Handler(void) {
  __asm volatile(
      "tst   lr, #4            \n"
      "ite   eq                \n"
      "mrseq r0, msp           \n"
      "mrsne r0, psp           \n"
      "b     kport_svc_c       \n");
}


// MemManage: the MPU refused an access. A fault in a task (thread mode, process stack) is the task's alone: log it, let the kernel kill the job
// and restart the task at its next release (Kernel::fault_current), switch away. Anything else (a fault in an interrupt handler or in the
// kernel itself) is not recoverable here and falls through to the CubeMX handler.
int kport_memmanage_c(uint32_t* frame, uint32_t exc_return) {
  if (!g_port_mpu || !g_started || (exc_return & 0xCu) != 0xCu) return 0;
  const uint32_t cfsr = SCB->CFSR;
  const uint32_t mmfsr = cfsr & 0xFFu;
  const uint32_t addr = (mmfsr & 0x80u) ? SCB->MMFAR : 0xFFFFFFFFu;     // MMARVALID
  SCB->CFSR = 0xFFu;                                                     // write 1 to clear the MemManage status bits
  IrqLock lock;
  const int cur = kport::kernel.current();
  const uint32_t slot = g_port_mm_count & 7u;
  g_port_mm_task = static_cast<uint32_t>(cur); g_port_mm_addr = addr; g_port_mm_pc = frame[6]; g_port_mm_cfsr = mmfsr;
  g_port_mm_log[slot][0] = static_cast<uint32_t>(cur); g_port_mm_log[slot][1] = addr; g_port_mm_log[slot][2] = frame[6]; g_port_mm_log[slot][3] = mmfsr;
  ++g_port_mm_count;
  if (kport::kernel.fault_current(rtk::kFaultMemory, now_us_impl()) != rtk::Err::Ok) return 0;
  if (kport::kernel.take_resched()) pend_switch();                       // PendSV runs as soon as this handler returns (tail-chain)
  return 1;
}

__attribute__((naked)) void MemManage_Handler(void) {
  __asm volatile(
      "tst   lr, #4            \n"
      "ite   eq                \n"
      "mrseq r0, msp           \n"
      "mrsne r0, psp           \n"
      "mov   r1, lr            \n"
      "push  {r4, lr}          \n"
      "bl    kport_memmanage_c \n"
      "pop   {r4, lr}          \n"
      "cbz   r0, 1f            \n"
      "bx    lr                \n"
      "1: b  MemManage_Handler_phase0 \n");
}

// Offsets in rtk::Tcb (static_asserts in kernel/types.hpp): sp 0, state 4, control 8. STATE_DEAD = 1.
__attribute__((naked)) void PendSV_Handler(void) {
  __asm volatile(
      "mrs   r0, psp                    \n"
      "ldr   r3, =g_port_cur            \n"
      "ldr   r2, [r3]                   \n"      // outgoing context
      "ldr   r1, [r2, #4]               \n"
      "cmp   r1, #1                     \n"      // Dead: main()'s bootstrap context, nothing to save
      "beq   2f                         \n"
      "ldr   r1, =g_port_nofp           \n"
      "ldr   r1, [r1]                   \n"
      "cbnz  r1, 1f                     \n"      // negative control: skip the callee-saved FPU registers
      "tst   lr, #0x10                  \n"      // bit 4 clear: the task has a floating-point context
      "it    eq                         \n"
      "vstmdbeq r0!, {s16-s31}          \n"
      "1:                               \n"
      "stmdb r0!, {r4-r11, lr}          \n"
      "str   r0, [r2]                   \n"
      "2:                               \n"
      "push  {r3, lr}                   \n"
      "bl    kport_pick                 \n"      // r0 = the Tcb to run (a task or the idle task)
      "pop   {r3, lr}                   \n"
      "str   r0, [r3]                   \n"      // g_port_cur = next
      "ldr   r1, [r0, #8]               \n"      // CONTROL (nPRIV) of the next task
      "ldr   r2, [r0]                   \n"      // its saved stack pointer
      "ldmia r2!, {r4-r11, lr}          \n"
      "ldr   r0, =g_port_nofp           \n"
      "ldr   r0, [r0]                   \n"
      "cbnz  r0, 3f                     \n"
      "tst   lr, #0x10                  \n"
      "it    eq                         \n"
      "vldmiaeq r2!, {s16-s31}          \n"
      "3:                               \n"
      "msr   psp, r2                    \n"
      "msr   control, r1                \n"
      "isb                              \n"
      "bx    lr                         \n"
      ".ltorg                           \n");
}

}  // extern "C"
