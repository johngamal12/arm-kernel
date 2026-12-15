/* M7 port of the kernel: the C interface the board code and the tasks use. The kernel itself (kernel/src) knows nothing about it. */
#ifndef KPORT_H
#define KPORT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Where the run selector lives. Anything but the magic value means "no kernel": main() keeps its Phase 1 behaviour.
 * The Renode check scripts write it after loading the ELF (RAM at reset is zero in Renode, random on real silicon).
 *   0xD3A0 0000 | demo | flags        demo: 1 FPU test, 2 EDF order, 3 control task (Phase 4)
 *   flags: 0x100 NOFP (negative control), 0x200 MPU (unprivileged load tasks, one MPU region set per task),
 *          0x400 INJECT (demo 3: the load task B makes an illegal access every second, from its 50th job on) */
#define KPORT_SELECT_ADDR   0x24000000u
#define KPORT_SELECT_MAGIC  0xD3A00000u
#define KPORT_SELECT_NOFP   0x00000100u
#define KPORT_SELECT_MPU    0x00000200u
#define KPORT_SELECT_INJECT 0x00000400u

/* RAM that the kernel variants use lives in AXI SRAM, NOT in .bss: the start-up code zeroes .bss word by word, and the 32 KB of
 * kernel state and task stacks would delay the boot by about 400 us of emulated time in every Phase 1 run (the bridge's first
 * sensor frame, injected 250 us after reset, would then reach a CAN controller that is not started yet and be lost). */
#define KPORT_KERNEL_ADDR   0x24000100u      /* the rtk::Kernel object (about 20 KB), constructed by kport_boot() */
#define KPORT_TASKDATA_ADDR 0x24007800u      /* 1 KB the unprivileged demo tasks may write (MPU region 1): their counters */
#define KPORT_CANARY_ADDR   0x24007F00u      /* a word no task owns: the rogue task's second target */
#define KPORT_STACKS_ADDR   0x24008000u      /* task stacks of the demos: 8 x 512 words, each 2 KB aligned to 2 KB (one MPU region each) */
#define KPORT_STACK_WORDS   512u

/* CPU clock the DWT cycle counter runs at; the kernel's microseconds are cycles / KPORT_CPU_MHZ (Phase 0: 64 MHz). */
#ifndef KPORT_CPU_MHZ
#define KPORT_CPU_MHZ 64u
#endif

int      kport_selected(void);       /* 1 if the selector holds the magic: main() then calls kport_boot() */
void     kport_boot(void);           /* build the task set of the selected demo, start the kernel; does not return */
uint64_t kport_now_us(void);         /* 64-bit microseconds, any context */

/* system calls for tasks (thread mode) */
void     kport_job_done(void);               /* the job is finished: wait for the next release, then return */
int      kport_srp_lock(uint8_t resource);   /* never blocks (KRN-7); returns 0 or a negative kernel error */
int      kport_srp_unlock(uint8_t resource);

/* from interrupt handlers */
void     kport_release_from_isr(uint8_t task);   /* sporadic release; may pend a context switch */
void     kport_systick(void);                    /* call from SysTick_Handler: the 10 kHz heartbeat */

#ifdef __cplusplus
}
#endif

#endif /* KPORT_H */
