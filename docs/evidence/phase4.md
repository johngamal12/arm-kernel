# Phase 4 evidence: the control loop under the kernel (minimal)

Generated on 2026-12-13 in the Linux sandbox with Renode 1.17.0. Command (any OS):
`py tools\run_all.py p4 --renode C:\renode\renode_1.17.0-portable\renode.exe` (builds, then runs the bridge twice with the same seed).

Set-up: `kernel/port/m7/demos.cpp`, demo 3, selected at run time by the word 0xD3A00003 at 0x24000000 (the bridge writes it with `--kernel 3`).

| Task | Type | Period / MIT | Deadline | Budget | Work |
|---|---|---|---|---|---|
| ctrl | sporadic, HI, released by the FDCAN receive interrupt | 1000 us | 1000 us | 300 us | the Phase 1 reference controller (`ecu_ref_poll`) + 20 us critical section on resource 0 |
| loadA | periodic | 2500 us | 2500 us | 450 us | 300 us of work |
| loadB | periodic | 4000 us | 4000 us | 1000 us | 800 us of work |
| tlm | periodic | 10000 us | 10000 us | 2300 us | 1500 us of work, 150 us critical section on resource 0 (SRP) |

The receive interrupt filters: only an identifier 0x100 releases ctrl; any other frame at the head of RX FIFO 0 is read and dropped inside the interrupt.
Without this the background traffic released ctrl too, the minimum inter-arrival time then delayed the next real sensor frame, and 2.5 per cent of them were lost.

## Result: 20 s, background traffic on, run twice (`--seconds 20 --repeat 2 --background --kernel 3`)

- BRIDGE: ALL CHECKS PASSED, DETERMINISM PASS (bridge.csv, delay.csv, plant.csv, can_trace.csv, summary.json byte-identical).
- CTL-2 PASS: max |theta| 0.0500 rad, max |x| 0.074 m, max force 3.95 N. Actuator frames 19999, checksum errors 0, alive errors 0.
- Sense-to-actuation delay min 595 us, max 635 us, mean 597.0 us (bus delay + one sub-step quantisation per direction).
- Kernel counters: status 0 (running), deadline misses 0, aborted jobs 0, dropped releases 0, SRP errors 0, context switches 89001.
  Jobs: ctrl 20000, loadA 8000, loadB 5000, tlm 2000 (exactly the expected 1 / 2.5 / 4 / 10 ms rates). Frames dropped by the receive interrupt: 7500 (background).
- Wall clock 30.3 s and 30.9 s for 20 s emulated (ratio 1.5).

## Known limit (Renode, not the kernel)

Inside Renode the DWT cycle counter only advances at the CPU's synchronisation points (about every 100 us, the SysTick heartbeat).
The kernel's clock is therefore quantised to 100 us in the emulation, and the real run time of short jobs and interrupts is charged to
whichever task runs when the clock next moves. With a 1700 us budget the telemetry task (1500 us of work) was aborted every second job;
the load tasks now carry about 50 per cent budget margin (Baker utilisation 0.96, still admitted). On real hardware the counter is exact.
