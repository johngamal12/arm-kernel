# Show profile evidence: shoves, a travelling cart target and the MPU faults, in one run

Generated in the Linux sandbox with Renode 1.17.0 (60 s of emulated time, Python plant). Not yet run on the Windows machine.
Command (any OS): `py tools\run_all.py show --seconds 60 --renode C:\renode\renode_1.17.0-portable\renode.exe`
(the three runs below, then the comparison of their files). The same profile with CoppeliaSim as the plant is the live demo in [../demo_runbook.md](../demo_runbook.md).

## Why it exists

The plain runs hold the cart at the middle with a 3 N tap every 3 s. They are the right test (CTL-2, deadlines, determinism) and a dull picture: the pole never leaves 3 degrees.
The show profile (`--show`, `sim/show.py`) makes the plant do something while the same firmware runs the same control law:

- **Shoves**: 12 N for 0.2 s at 3 s, 14 s, 36 s; 10 N for 0.3 s at 25 s; 8 N for 0.3 s at 48 s (signs alternate); never during a move or its settling.
- **A target position** that moves with a raised-cosine ramp: +0.5 m at 8 s (1.5 s), -0.5 m at 19 s (2.5 s), 0 at 30 s (1.5 s), +0.6 m at 40 s (3 s), 0 at 53 s (3 s).
  The controller regulates the position it receives, so the bridge sends `x - x_ref` and `x_dot - x_ref_dot` in the sensor frame; the firmware does not change.
- The profile is a function of the emulated time only (whole microseconds, no clock), repeats every 60 s, and the CTL-2 limits (0.2 rad, 1 m) are checked on the true plant state.

## Result (60 s, kernel on the M7, `--mpu --inject-faults`)

| Check | Value |
|---|---|
| CTL-2 | PASS: max pole angle 0.1336 rad (limit 0.2), max cart travel 0.800 m (limit 1.0), max force 16.05 N (saturation 20 N) |
| ctrl jobs / deadline misses / dropped | 60000 / 0 / 0 |
| sensor-to-actuator delay | 595 to 635 us, mean 597.0 us |
| illegal writes / MemManage faults / jobs killed | 60 / 60 / 60, canaries intact |
| two runs | byte-identical (DETERMINISM PASS) |
| the same profile without the faults, and with the faults but no MPU | `CTL-2 PASS`, 0 misses; with no MPU: 0 faults, canaries overwritten |

The control loop's files are identical in all three variants (sha256, first 12 digits):

| File | no faults | MPU on, faults | MPU off, faults |
|---|---|---|---|
| bridge.csv | 2542b69da6e4 | 2542b69da6e4 | 2542b69da6e4 |
| delay.csv | 224ba81771c2 | 224ba81771c2 | 224ba81771c2 |
| plant.csv | d9e873f1ef24 | d9e873f1ef24 | d9e873f1ef24 |
| can_trace.csv | e653151f306f | e653151f306f | e653151f306f |
| show.csv | 76f06d35ba21 | 76f06d35ba21 | 76f06d35ba21 |

The Python stand-in controller (`--ecu python`) gives the same peaks (0.1336 rad, 0.800 m, 16.05 N), as it should: it is the reference of the control law.

## What this does not show

- It is a script, not an interactive input, and the move of the target is not a position command of the firmware: it is an offset in the sensor frame.
- With CoppeliaSim as the plant the numbers will be close to these, not identical (its physics differ a little); that run is the dry run of the runbook and has not been done yet.
- The same limits as Phase 5: emulation, Cortex-M7 only, precise data faults on a fixed schedule.
