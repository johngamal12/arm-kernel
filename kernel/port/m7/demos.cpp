// Task sets for the on-target checks (P2.9, P2.12) and the Phase 4 control task. Chosen at run time by the selector word (kport.h).
//   demo 1  FPU test: two tasks keep all 32 FPU registers live across preemptions and count every register that changed.
//           With the callee-saved half (s16-s31) not saved (selector bit NOFP) the count must be above zero: the negative control.
//   demo 3  control loop under the kernel (Phase 4): the CAN receive interrupt releases the control task, which runs the Phase 1
//           reference controller; three load tasks and a shared resource (SRP) run beside it; the Python bridge closes the loop.
//   demo 2  EDF order: three periodic tasks with different deadlines; every job start and end is logged with the kernel's clock.
#include "kport.h"
#include "kport_internal.hpp"
#include "stm32h7xx_hal.h"
#include "fdcan.h"          // hfdcan1
#include "ecu_ref.h"        // ecu_ref_init(), ecu_ref_poll(): the Phase 1 reference controller, now the body of a kernel task

namespace {

uint32_t (&g_stack)[8][KPORT_STACK_WORDS] = *reinterpret_cast<uint32_t (*)[8][KPORT_STACK_WORDS]>(KPORT_STACKS_ADDR);   // AXI SRAM, see kport.h

// Busy work by instruction count: the loop is two instructions per round, Renode runs one instruction per CPU cycle (64 MIPS).
inline void spin_us(uint32_t us) {
  uint32_t n = us * (KPORT_CPU_MHZ / 2u);
  __asm volatile(
      "1: subs %0, %0, #1 \n"
      "   bne  1b         \n"
      : "+r"(n) :: "cc");
}

// ------------------------------------------------------------------------------------------------ demo 1: FPU
extern "C" {
volatile uint32_t g_fpu_errors = 0;        // FPU registers that changed while their task was preempted
volatile uint32_t g_fpu_jobs_a = 0, g_fpu_jobs_b = 0;
}

// Load all 32 single-precision registers with base+0 .. base+31, spin, and count the registers that no longer hold their value.
inline uint32_t fpu_work(uint32_t base, uint32_t spin) {
  uint32_t err;
  __asm volatile(
      "mov   r6, #0\n"
      "add r2, %[base], #0\n add r3, %[base], #1\n vmov d0, r2, r3\n"
      "add r2, %[base], #2\n add r3, %[base], #3\n vmov d1, r2, r3\n"
      "add r2, %[base], #4\n add r3, %[base], #5\n vmov d2, r2, r3\n"
      "add r2, %[base], #6\n add r3, %[base], #7\n vmov d3, r2, r3\n"
      "add r2, %[base], #8\n add r3, %[base], #9\n vmov d4, r2, r3\n"
      "add r2, %[base], #10\n add r3, %[base], #11\n vmov d5, r2, r3\n"
      "add r2, %[base], #12\n add r3, %[base], #13\n vmov d6, r2, r3\n"
      "add r2, %[base], #14\n add r3, %[base], #15\n vmov d7, r2, r3\n"
      "add r2, %[base], #16\n add r3, %[base], #17\n vmov d8, r2, r3\n"
      "add r2, %[base], #18\n add r3, %[base], #19\n vmov d9, r2, r3\n"
      "add r2, %[base], #20\n add r3, %[base], #21\n vmov d10, r2, r3\n"
      "add r2, %[base], #22\n add r3, %[base], #23\n vmov d11, r2, r3\n"
      "add r2, %[base], #24\n add r3, %[base], #25\n vmov d12, r2, r3\n"
      "add r2, %[base], #26\n add r3, %[base], #27\n vmov d13, r2, r3\n"
      "add r2, %[base], #28\n add r3, %[base], #29\n vmov d14, r2, r3\n"
      "add r2, %[base], #30\n add r3, %[base], #31\n vmov d15, r2, r3\n"
      "mov   r5, %[spin]\n"
      "1: subs r5, r5, #1\n"
      "   bne  1b\n"
      "vmov r2, r3, d0\n add r4, %[base], #0\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #1\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d1\n add r4, %[base], #2\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #3\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d2\n add r4, %[base], #4\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #5\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d3\n add r4, %[base], #6\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #7\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d4\n add r4, %[base], #8\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #9\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d5\n add r4, %[base], #10\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #11\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d6\n add r4, %[base], #12\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #13\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d7\n add r4, %[base], #14\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #15\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d8\n add r4, %[base], #16\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #17\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d9\n add r4, %[base], #18\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #19\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d10\n add r4, %[base], #20\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #21\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d11\n add r4, %[base], #22\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #23\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d12\n add r4, %[base], #24\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #25\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d13\n add r4, %[base], #26\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #27\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d14\n add r4, %[base], #28\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #29\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "vmov r2, r3, d15\n add r4, %[base], #30\n cmp r2, r4\n it ne\n addne r6, r6, #1\n add r4, %[base], #31\n cmp r3, r4\n it ne\n addne r6, r6, #1\n"
      "mov   %[err], r6\n"
      : [err] "=r"(err)
      : [base] "r"(base), [spin] "r"(spin)
      : "r2", "r3", "r4", "r5", "r6", "cc", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "d8", "d9", "d10", "d11", "d12", "d13", "d14", "d15");
  return err;
}

void fpu_task_a() {          // long job, preempted again and again by B
  for (;;) {
    g_fpu_errors += fpu_work(0xA0000000u | ((g_fpu_jobs_a & 0xFFu) << 8), (2500u * KPORT_CPU_MHZ) / 2u);
    ++g_fpu_jobs_a;
    kport_job_done();
  }
}

void fpu_task_b() {          // short job every millisecond, with different register contents
  for (;;) {
    g_fpu_errors += fpu_work(0xB0000000u | ((g_fpu_jobs_b & 0xFFu) << 8), (60u * KPORT_CPU_MHZ) / 2u);
    ++g_fpu_jobs_b;
    kport_job_done();
  }
}

bool setup_fpu(rtk::Kernel& k) {
  rtk::TaskSpec a;   // A: 8 ms period, up to 4.5 ms of CPU
  a.period_us = 8000; a.deadline_us = 8000; a.budget_us = 4500; a.entry = &fpu_task_a;
  a.stack_base = g_stack[0]; a.stack_words = KPORT_STACK_WORDS;
  rtk::TaskSpec b;   // B: 1 ms period, shorter deadline than A at every instant it competes: it preempts A
  b.period_us = 1000; b.deadline_us = 1000; b.budget_us = 300; b.entry = &fpu_task_b;
  b.stack_base = g_stack[1]; b.stack_words = KPORT_STACK_WORDS;
  return k.create_task(a) >= 0 && k.create_task(b) >= 0;
}

// ------------------------------------------------------------------------------------------------ demo 2: EDF order
constexpr uint32_t kLogCap = 96;
extern "C" {
volatile uint32_t g_ed_n = 0;
volatile uint32_t g_ed_log[kLogCap][3];    // task, start us, end us (kernel clock, 0 = kernel start)
volatile uint32_t g_ed_misses[3];
volatile uint32_t g_ed_t0 = 0;
}

void ed_body(uint8_t id, uint32_t work_us) {
  for (;;) {
    const uint32_t t0 = static_cast<uint32_t>(kport_now_us()) - g_ed_t0;
    spin_us(work_us);
    const uint32_t t1 = static_cast<uint32_t>(kport_now_us()) - g_ed_t0;
    const uint32_t i = g_ed_n;
    if (i < kLogCap) { g_ed_log[i][0] = id; g_ed_log[i][1] = t0; g_ed_log[i][2] = t1; g_ed_n = i + 1; }
    g_ed_misses[id] = kport::kernel.task(id)->deadline_misses;
    kport_job_done();
  }
}
void ed_t0() { ed_body(0, 1000); }
void ed_t1() { ed_body(1, 1000); }
void ed_t2() { ed_body(2, 1500); }

bool setup_edf(rtk::Kernel& k) {
  // period, deadline, budget (= work + 500 us of margin). Task 1 has the shortest deadline but not the shortest period, so EDF starts
  // task 1 first and rate-monotonic task 0. The set is chosen so that the start order does not change when the kernel overhead
  // stretches every job by 10 to 15 per cent (the reference in tools/sched_tools.py knows no overhead).
  const struct { uint32_t p, d, c; void (*f)(); } set[3] = {
      {6000, 6000, 1500, &ed_t0}, {8000, 3000, 1500, &ed_t1}, {12000, 12000, 2000, &ed_t2}};
  for (int i = 0; i < 3; ++i) {
    rtk::TaskSpec s;
    s.period_us = set[i].p; s.deadline_us = set[i].d; s.budget_us = set[i].c; s.entry = set[i].f;
    s.stack_base = g_stack[2 + i]; s.stack_words = KPORT_STACK_WORDS;
    if (k.create_task(s) < 0) return false;
  }
  g_ed_t0 = static_cast<uint32_t>(kport_now_us());
  return true;
}


__asm__(".global g_k_loadA_jobs\n .set g_k_loadA_jobs, 0x24007800\n"
        ".global g_k_loadB_jobs\n .set g_k_loadB_jobs, 0x24007804\n"
        ".global g_k_tlm_jobs\n   .set g_k_tlm_jobs,   0x24007808\n"
        ".global g_k_shared\n     .set g_k_shared,     0x2400780c\n"
        ".global g_k_srp_errors\n .set g_k_srp_errors, 0x24007810\n"
        ".global g_k_loadB_seq\n  .set g_k_loadB_seq,  0x24007814\n"
        ".global g_k_inject\n     .set g_k_inject,     0x24007818\n"
        ".global g_k_canary_free\n  .set g_k_canary_free,  0x24007F00\n"
        ".global g_k_canary_stack\n .set g_k_canary_stack, 0x24008000\n");
static_assert(KPORT_TASKDATA_ADDR == 0x24007800u && KPORT_CANARY_ADDR == 0x24007F00u && KPORT_STACKS_ADDR == 0x24008000u,
              "the absolute symbols above must follow kport.h");
constexpr uint32_t kCanaryFree = 0xC0FFEE01u, kCanaryStack = 0xC0FFEE02u;

// ------------------------------------------------------------------------------------------------ demo 3: control loop
// The roadmap's nominal task set (section 5.4): ctrl 1 ms (HI, released by the CAN receive interrupt), loadA 2.5 ms, loadB 4 ms,
// tlm 10 ms. ctrl and tlm share resource 0 (critical sections of 20 and 150 us), protected by the Stack Resource Policy.
enum { kCtrl = 0, kLoadA = 1, kLoadB = 2, kTlm = 3 };
extern "C" {
volatile uint32_t g_k_ctrl_jobs = 0;
volatile uint32_t g_k_isr_filtered = 0;            // frames the receive ISR threw away (not 0x100)
volatile uint32_t g_k_misses[4];                   // deadline misses per task, as counted by the kernel
volatile uint32_t g_k_miss_total = 0;              // their sum (the bridge reads single words)
volatile uint32_t g_k_aborted_total = 0;           // jobs the kernel aborted (budget overrun, miss policy)
volatile uint32_t g_k_dropped_total = 0;           // releases that were skipped

// Data the unprivileged tasks write lives in one 1 KB block of AXI SRAM (MPU region 1), not in .bss: a task can then change its own counters
// but not the kernel's, the port's or the controller's variables. The symbols are absolute so that the check scripts can still find them.
extern volatile uint32_t g_k_loadA_jobs, g_k_loadB_jobs, g_k_tlm_jobs;
extern volatile uint32_t g_k_shared;               // the data of resource 0
extern volatile uint32_t g_k_srp_errors;           // lock or unlock refused by the kernel (KRN-7)
extern volatile uint32_t g_k_loadB_seq;            // jobs of load B started (aborted ones included)
extern volatile uint32_t g_k_inject;               // 1: load B misbehaves (selector flag INJECT)
extern volatile uint32_t g_k_canary_free;          // 0x24007F00: owned by nobody
extern volatile uint32_t g_k_canary_stack;         // the lowest word of the control task's stack
}

inline void note_misses() {
  uint32_t m = 0, a = 0, d = 0;
  for (int i = 0; i < 4; ++i) {
    const rtk::Tcb* t = kport::kernel.task(static_cast<uint8_t>(i));
    g_k_misses[i] = t->deadline_misses;
    m += t->deadline_misses; a += t->jobs_aborted; d += t->jobs_dropped;
  }
  g_k_miss_total = m; g_k_aborted_total = a; g_k_dropped_total = d;
}

void ctrl_entry() {
  for (;;) {
    ecu_ref_poll();                                 // every 0x100 frame in the FIFO gets its 0x200 answer
    if (kport_srp_lock(0) != 0) ++g_k_srp_errors;   // a short critical section on the shared data
    ++g_k_shared;
    if (kport_srp_unlock(0) != 0) ++g_k_srp_errors;
    ++g_k_ctrl_jobs;
    note_misses();
    kport_job_done();
  }
}
void load_a() { for (;;) { spin_us(300);  ++g_k_loadA_jobs; kport_job_done(); } }
// Load B is the task that goes wrong when the INJECT flag is set: from its 50th job on, every 250th job (once a second) it touches memory
// that is not its own, in turn: another task's stack, a word nobody owns, a peripheral register. With the MPU on (unprivileged task) the
// access faults: the kernel kills this job and restarts the task at its next release; with the MPU off the write simply happens.
void load_b() {
  for (;;) {
    const uint32_t n = ++g_k_loadB_seq;
    if (g_k_inject && n >= 50 && (n - 50) % 250 == 0) {
      switch (((n - 50) / 250) % 3) {
        case 0: g_k_canary_stack = 0xBAD0BAD0u; break;
        case 1: g_k_canary_free = 0xBAD1BAD1u; break;
        default: *reinterpret_cast<volatile uint32_t*>(0x40011028u) = 'X'; break;       // USART1 TDR
      }
    }
    spin_us(800);
    ++g_k_loadB_jobs;
    kport_job_done();
  }
}
void tlm_entry() {
  for (;;) {
    spin_us(50);
    if (kport_srp_lock(0) != 0) ++g_k_srp_errors;
    spin_us(150);                                   // the 150 us critical section that can block ctrl (SRP: only before tlm starts)
    ++g_k_shared;
    if (kport_srp_unlock(0) != 0) ++g_k_srp_errors;
    spin_us(1300);
    ++g_k_tlm_jobs;
    kport_job_done();
  }
}

// Budgets: the real work is ctrl ~0.1 ms, loadA 0.3 ms, loadB 0.8 ms, tlm 1.5 ms. Inside Renode the DWT cycle counter only moves at the
// CPU's synchronisation points (about every 100 us, the heartbeat), so the kernel's clock is that coarse and the real time of the short
// control jobs and of the receive interrupts is charged to whichever task runs when the clock next moves. The load tasks therefore get
// about 50 per cent margin on their budget (tlm: 2300 us for 1500 us of work). The Baker admission test still passes (U = 0.96).
bool setup_control(rtk::Kernel& k) {
  // The sensor frame comes every 1000 us. The minimum inter-arrival time is 900 us, not 1000: with MIT == period a release that is late
  // once (the first one, or after bus jitter) defers every following release by the same amount for ever, because a release is never
  // allowed earlier than the last one + MIT. With 900 us the lag shrinks by 100 us per frame and disappears (found on Windows, where
  // the lag was one full sub-step: 845 us instead of 595 us). 270/900 keeps the utilisation of ctrl at 0.3.
  rtk::TaskSpec c;                                  // sporadic: released by the receive interrupt
  c.period_us = 900; c.deadline_us = 900; c.budget_us = 270; c.sporadic = true; c.crit = rtk::Criticality::Hi;
  c.entry = &ctrl_entry; c.stack_base = g_stack[0]; c.stack_words = KPORT_STACK_WORDS;
  rtk::TaskSpec a;  a.period_us = 2500;  a.deadline_us = 2500;  a.budget_us = 450;  a.entry = &load_a;    a.stack_base = g_stack[1]; a.stack_words = KPORT_STACK_WORDS;
  rtk::TaskSpec b;  b.period_us = 4000;  b.deadline_us = 4000;  b.budget_us = 1000; b.entry = &load_b;    b.stack_base = g_stack[2]; b.stack_words = KPORT_STACK_WORDS;
  rtk::TaskSpec t;  t.period_us = 10000; t.deadline_us = 10000; t.budget_us = 2300; t.entry = &tlm_entry; t.stack_base = g_stack[3]; t.stack_words = KPORT_STACK_WORDS;
  const bool mpu = (g_port_flags & KPORT_SELECT_MPU) != 0;     // the load tasks drop to unprivileged mode; ctrl stays privileged (it owns the CAN peripheral)
  if (mpu) { a.control = 1; b.control = 1; t.control = 1; }
  for (uint32_t off = 0; off < 0x400; off += 4) *reinterpret_cast<volatile uint32_t*>(KPORT_TASKDATA_ADDR + off) = 0;   // AXI SRAM is not zeroed at start-up
  g_k_inject = (g_port_flags & KPORT_SELECT_INJECT) ? 1u : 0u;
  g_k_canary_free = kCanaryFree;
  g_k_canary_stack = kCanaryStack;
  if (k.create_task(c) != kCtrl || k.create_task(a) != kLoadA || k.create_task(b) != kLoadB || k.create_task(t) != kTlm) return false;
  const rtk::ResourceUser users[2] = {{kCtrl, 20}, {kTlm, 150}};
  if (k.create_resource(users, 2) < 0) return false;

  // the FDCAN receive interrupt (line 0, RX FIFO 0) releases the control task
  HAL_FDCAN_ConfigInterruptLines(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, FDCAN_INTERRUPT_LINE0);
  HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
  HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 4, 0);
  HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
  return true;
}

extern "C" void FDCAN1_IT0_IRQHandler(void) { HAL_FDCAN_IRQHandler(&hfdcan1); }

// The ISR is the filter: only the sensor frame (0x100) may release the control task. Anything else at the head of the FIFO (the
// background traffic of the other ECUs) is thrown away here, in a few microseconds, so that it neither wakes the task (the
// minimum inter-arrival time would then delay the next real sensor frame) nor fills the 4-element FIFO.
static uint32_t rx0_head_id(FDCAN_HandleTypeDef* h) {
  const uint32_t gi = (h->Instance->RXF0S & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
  const volatile uint32_t* e = reinterpret_cast<const volatile uint32_t*>(h->msgRam.RxFIFO0SA + gi * h->Init.RxFifo0ElmtSize * 4u);
  const uint32_t r0 = e[0];
  return (r0 & (1u << 30)) ? 0xFFFFFFFFu : (r0 >> 18) & 0x7FFu;       // XTD set: an extended identifier, never ours
}

extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* h, uint32_t flags) {
  if (!(flags & FDCAN_IT_RX_FIFO0_NEW_MESSAGE)) return;
  while (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0) > 0u) {
    if (rx0_head_id(h) == 0x100u) { kport_release_from_isr(kCtrl); return; }
    FDCAN_RxHeaderTypeDef hd;
    uint8_t buf[8];
    if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &hd, buf) != HAL_OK) return;
    ++g_k_isr_filtered;
  }
}

}  // namespace

namespace kport {
bool demo_setup(unsigned demo, rtk::Kernel& k) {
  switch (demo) {
    case 1: return setup_fpu(k);
    case 2: return setup_edf(k);
    case 3: return setup_control(k);
    default: return false;
  }
}
}  // namespace kport
