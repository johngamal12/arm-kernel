# Phase 5 evidence: memory protection and fault recovery (MPU)

Generated on 2026-12-14 in the Linux sandbox with Renode 1.17.0. Command (any OS):
`py tools\run_all.py p5 --renode C:\renode\renode_1.17.0-portable\renode.exe` (host tests, build, on-target checks, closed loop twice with the MPU on, once without).
Variants are chosen at run time by flags in the selector word at 0x24000000 (`kernel/port/m7/kport.h`): `0x200` MPU on, `0x400` load B misbehaves.

## What is protected

The MPU (ARMv7-M PMSAv7, 16 regions, background map for privileged code) is configured by the port when the `MPU` flag is set.

| Region | Range | Rights | Set |
|---|---|---|---|
| 0 | flash, 1 MB | read-only, executable | once |
| 1 | task data block 0x24007800, 1 KB | read/write, no execute | once |
| 2 | the running task's own stack, 2 KB | read/write, no execute | at every context switch (`kport_pick`); idle task: off |

The kernel, the interrupt handlers and the control task stay privileged (they see the whole map: the control task owns the CAN peripheral).
The load tasks (loadA, loadB, tlm) run unprivileged (`CONTROL.nPRIV = 1`). Everything outside the three regions is a MemManage fault for them:
the kernel object and the port variables, every other task's stack, the selector, all peripherals. A stack overflow runs into the neighbour's stack, so it faults too.
The stacks are 2 KB each, aligned to 2 KB (the region size must be a power of two and aligned); `kport_boot` refuses to start otherwise (status -9).

## What happens on a fault

`MemManage_Handler` (naked, `kernel/port/m7/port.cpp`) finds the stack frame, and `kport_memmanage_c` logs task, address (MMFAR when valid), PC and MMFSR
(`g_port_mm_*`, the last eight in `g_port_mm_log`), clears the status bits and calls `Kernel::fault_current(kFaultMemory)`:
the job is aborted, its SRP locks are given back, a fault record (code 0x1) is written, a HI task that faults also puts the system in degraded mode.
The handler pends PendSV, which switches away; the task is restarted from its entry function at its next release (`restart_pending`).
A fault outside a task (in an interrupt handler or the kernel) cannot be recovered: it falls through to the CubeMX handler (Phase 0 behaviour).

## Results

Host tests: 71 tests, 0 failed, kernel.cpp 99.7 % lines (5 new: LO job killed and restarted while ctrl is unaffected, HI fault degrades, locks given back,
no running job / not started, restart request survives the next release).

On-target (`tools/kernel_check.py mpu` and `nompu`, demo 3 without CAN traffic, 3.2 s emulated; load B writes once a second to
another task's stack word, a word nobody owns, and the USART1 transmit register, in turn):

| Variant | Result |
|---|---|
| MPU on | 4 illegal writes, 4 MemManage faults (task 2, MMFSR 0x82 = data access violation + address valid; addresses 0x24008000, 0x24007F00, 0x40011028), canaries intact, loadA 1280 jobs, tlm 320 (exactly the expected counts), loadB 796 of 800 started (the 4 killed), misses 0, SRP errors 0 |
| MPU off (negative control) | the same 4 writes succeed: 0 faults, canaries overwritten, loadB 800 of 800 |

Closed loop (`py -m sim.bridge --kernel 3 --background --inject-faults --mpu --seconds 20 --repeat 2`):

- BRIDGE: ALL CHECKS PASSED, DETERMINISM PASS (five output files byte-identical between the two runs).
- CTL-2 PASS: max |theta| 0.0500 rad, max |x| 0.074 m, max force 3.95 N; delay min 595 us, max 635 us, mean 597.0 us.
- Kernel: ctrl jobs 20000, deadline misses 0, dropped releases 0, SRP errors 0, illegal accesses 20, MemManage faults 20, jobs aborted 20, canaries intact, context switches 89001.
- Wall clock 30.3 s and 30.9 s for 20 s emulated (ratio 1.5).
- **The control loop did not notice the faults:** `bridge.csv`, `delay.csv`, `plant.csv` and `can_trace.csv` of this run are byte-identical to the Phase 4 run
  without any misbehaving task (and to the run with the misbehaviour and no MPU). Only `summary.json` differs, in the kernel counters.
- Negative control (same run, no `--mpu`): 0 faults, 20 illegal writes went through (canaries overwritten); the check expects exactly that, so it cannot pass by accident.

## Kernel bug found on the way

`Kernel::do_release` cleared `restart_pending`. A job aborted by a fault (or by its budget) is restarted by the port at the next dispatch; if the next release came before the dispatch,
the request was lost and the task resumed the killed job from where it was (here: it faulted again on every release, 51 faults for one illegal write). Fixed (the flag is only
cleared by the port when it has rebuilt the frame) with a host test that fails on the old code. Phase 4 results are unchanged (no aborts there).

## Limits

- The task-data block is shared by all unprivileged tasks (the regions are coarse), so they can disturb each other's counters; they cannot reach anything else.
- One 2 KB stack per task; deeper protection (guard regions inside a stack) is not done.
- Renode enforces the MPU and raises MemManage with a valid MMFAR (checked above). Only precise data-access faults were exercised; faults on instruction fetch (execute-never) and imprecise bus faults were not.
