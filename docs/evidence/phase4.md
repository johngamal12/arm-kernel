# Phase 4 evidence: the control loop under the kernel (minimal)

Generated on 2026-12-13 in the Linux sandbox with Renode 1.17.0. Command (any OS):
`py tools\run_all.py p4 --renode C:\renode\renode_1.17.0-portable\renode.exe` (builds, then runs the bridge twice with the same seed).

Set-up: `kernel/port/m7/demos.cpp`, demo 3, selected at run time by the word 0xD3A00003 at 0x24000000 (the bridge writes it with `--kernel 3`).

| Task | Type | Period / MIT | Deadline | Budget | Work |
|---|---|---|---|---|---|
| ctrl | sporadic, HI, released by the FDCAN receive interrupt | 900 us (sensor period 1000 us) | 900 us | 270 us | the Phase 1 reference controller (`ecu_ref_poll`) + 20 us critical section on resource 0 |
| loadA | periodic | 2500 us | 2500 us | 450 us | 300 us of work |
| loadB | periodic | 4000 us | 4000 us | 1000 us | 800 us of work |
| tlm | periodic | 10000 us | 10000 us | 2300 us | 1500 us of work, 150 us critical section on resource 0 (SRP) |

The receive interrupt filters: only an identifier 0x100 releases ctrl; any other frame at the head of RX FIFO 0 is read and dropped inside the interrupt.
Without this the background traffic released ctrl too, the minimum inter-arrival time then delayed the next real sensor frame, and 2.5 per cent of them were lost.

## Result: 20 s, background traffic on, run twice (`--seconds 20 --repeat 2 --background --kernel 3`)

- BRIDGE: ALL CHECKS PASSED, DETERMINISM PASS (bridge.csv, delay.csv, plant.csv, can_trace.csv, summary.json byte-identical).
- CTL-2 PASS: max |theta| 0.0500 rad, max |x| 0.074 m, max force 3.95 N. Actuator frames 19999, checksum errors 0, alive errors 0.
- Sense-to-actuation delay min 595 us, max 635 us, mean 597.0 us (bus delay + one sub-step quantisation per direction). The bridge check is strict: after 3 warm-up samples the ECU must answer within one sub-step (`--warmup-samples 3`).
- Kernel counters: status 0 (running), deadline misses 0, aborted jobs 0, dropped releases 0, SRP errors 0, context switches 89001.
  Jobs: ctrl 20000, loadA 8000, loadB 5000, tlm 2000 (exactly the expected 1 / 2.5 / 4 / 10 ms rates). Frames dropped by the receive interrupt: 7500 (background).
- Wall clock 30.3 s and 30.9 s for 20 s emulated (ratio 1.5).

## Known limit (Renode, not the kernel)

Inside Renode the DWT cycle counter only advances at the CPU's synchronisation points (about every 100 us, the SysTick heartbeat).
The kernel's clock is therefore quantised to 100 us in the emulation, and the real run time of short jobs and interrupts is charged to
whichever task runs when the clock next moves. With a 1700 us budget the telemetry task (1500 us of work) was aborted every second job;
the load tasks now carry about 50 per cent budget margin (Baker utilisation 0.96, still admitted). On real hardware the counter is exact.

## Finding from the Windows run (2026-12-13): minimum inter-arrival time equal to the period

First version: ctrl had MIT = 1000 us = the sensor period. On Windows the delay was 845 us (500 us ECU time) for every sample, 250 us more than on Linux (595).
A release is never allowed earlier than the last release + MIT, so with MIT equal to the arrival period a release that is late once is
followed by every later release being late by the same amount: the lag never goes away. It depends on the phase of the first frame, which differs between
machines. At sub-steps 125, 200, 250, 500 us the old firmware showed a constant extra sub-step at 200 us (400 us), the new one does not.
Fix: MIT 900 us (a 10 per cent allowance for bus jitter), budget 270 us so ctrl keeps utilisation 0.3. The lag now shrinks by 100 us per frame and the
first sample at most is slow. Negative control: the strict check fails the old firmware at sub-step 200 ("sample 3: the ECU took 400 us to answer (limit 200)").
