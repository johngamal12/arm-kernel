# Phase 1 Evidence (5 s & 1 s Closed-Loop HIL Runs)

- 5 s Run: py -m sim.bridge --ecu renode --renode C:\renode\renode_1.17.0-portable\renode.exe --seconds 5 --out build\bridge1
- 1 s Post-WFI Run: py -m sim.bridge --ecu renode --renode C:\renode\renode_1.17.0-portable\renode.exe --seconds 1 --counter-every 4 --out build\b1
- Result: BRIDGE: ALL CHECKS PASSED
- Control (CTL-2): PASS - max |theta| = 0.0500 rad, max |x| = 0.074 m, max force = 3.95 N
- Latency: min 595 us, max 595 us, mean 595.0 us
- Clock audit: PASS (g_ticks = 50001 / 50000 on 5 s; 9998 / 10000 on 1 s)
- ECU counters: ref_rx_frames = 5000 (5 s) / 1000 (1 s), ref_rx_ignored = 0, ref_tx_errors = 0, checksum_errors = 0, alive_errors = 0
- Wall clock: 686.8 s for 5 s pre-WFI (ratio 137.4); 91.9 s for 1 s post-WFI with --counter-every 4 (ratio 91.9)