# Phase 1 Evidence

## P1.6 Round-Trip Sub-Step Timing
- Result: `run 4.27 ms, read 1.31 ms, drain 0.08 ms, sub-step 5.66 ms (budget 3 ms)`
- Decision (`SYN-2`): Sub-step round-trip exceeds 3.00 ms; bridge loop will use **250 µs sub-steps** (4 sub-steps per 1 ms plant step, yielding 22.64 ms wall-clock per 1 ms simulated, within `NFR-3 <= 30`).
