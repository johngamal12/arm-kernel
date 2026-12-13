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
static_assert(sizeof(rtk::Kernel) <= KPORT_STACKS_ADDR - KPORT_KERNEL_ADDR, "the kernel object must fit below the task stacks");
rtk::Kernel& kernel = *reinterpret_cast<rtk::Kernel*>(KPORT_KERNEL_ADDR);
}

extern "C" {

Tcb* volatile g_port_cur = &g_boot;     // the context PendSV saves
volatile uint32_t g_port_nofp = 0;      // 1: negative control, s16-s31 are not saved
volatile uint32_t g_port_switches = 0;
volatile int32_t g_port_status = 1;     // 1 not booted, 0 running, negative: kernel error code (-3 = not schedulable)
volatile uint32_t g_port_demo = 0;
volatile uint32_t g_port_fault_code = 0, g_port_fault_task = 0, g_port_fault_count = 0, g_port_fault_t_us = 0;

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
