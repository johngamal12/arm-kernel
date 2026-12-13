# Phase 1 Evidence (5 s & 1 s Closed-Loop HIL Runs)

- 5 s Run: py -m sim.bridge --ecu renode --renode C:\renode\renode_1.17.0-portable\renode.exe --seconds 5 --out build\bridge1
- 1 s Post-WFI Run: py -m sim.bridge --ecu renode --renode C:\renode\renode_1.17.0-portable\renode.exe --seconds 1 --counter-every 4 --out build\b1
- Result: BRIDGE: ALL CHECKS PASSED
- Control (CTL-2): PASS - max |theta| = 0.0500 rad, max |x| = 0.074 m, max force = 3.95 N
- Latency: min 595 us, max 595 us, mean 595.0 us
- Clock audit: PASS (g_ticks = 50001 / 50000 on 5 s; 9998 / 10000 on 1 s)
- ECU counters: ref_rx_frames = 5000 (5 s) / 1000 (1 s), ref_rx_ignored = 0, ref_tx_errors = 0, checksum_errors = 0, alive_errors = 0
- Wall clock: 686.8 s for 5 s pre-WFI (ratio 137.4); 91.9 s for 1 s post-WFI with --counter-every 4 (ratio 91.9)
## Speed fix: lock-step through the CAN gateway (Linux sandbox, 2026-12-13)

The cost was the monitor round trip of `emulation RunFor` (19 to 46 ms per call, 4 calls per plant step). In lock-step mode
(`platform/CanGateway.cs`, `SYNC`) the gateway pauses Renode every sub-step of virtual time and talks to Python over its own
socket; `RunFor` is never called. Frames are still exchanged only while the emulation is paused (SYN-3).

| Run | Result | Wall clock |
|---|---|---|
| 1 s, `py -m sim.bridge --ecu renode --seconds 1` | ALL CHECKS PASSED, delay 595 us | 3.5 s (ratio 3.5) |
| 60 s x2, `--seconds 60 --repeat 2` | ALL CHECKS PASSED, DETERMINISM PASS (all five files byte-identical) | 78.1 s and 88.7 s (ratio 1.3 and 1.5) |

60 s run: CTL-2 PASS (max |theta| 0.0500 rad, max |x| 0.074 m, max force 3.95 N), 59999 actuator frames, checksum/alive errors 0,
delay min/max/mean 595/595/595.0 us, clock audit g_ticks 599999 of 600000, ecu counters rx 60000 / ignored 0 / tx errors 0.
`--no-lockstep` keeps the old RunFor path (identical plant.csv, can_trace.csv and delay.csv). NFR-3 (ratio <= 30) is met with a wide margin.

Finding: the kernel object and the task stacks live in AXI SRAM (0x24000100, 0x24008000), not in .bss. The startup code zeroes .bss
before main, and 34 KB of it delayed boot by about 400 us, so the first sensor frame (injected at 250 us) reached an FDCAN that was not started yet.
