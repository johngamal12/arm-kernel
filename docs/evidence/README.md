# Evidence index

One command per phase (any OS, from the repository root; on Windows use the full path of the Python that has numpy, and `--renode <path to renode.exe>` if Renode is not found):

| Phase | Command | What it proves | Details |
|---|---|---|---|
| 0 | `py tools\run_all.py phase0` | both cores boot in Renode at the clock the firmware really sets (64 MHz), SysTick 999 ticks per 0.1 s | [phase0.md](phase0.md) |
| 1 | `py -m sim.bridge --ecu renode --seconds 5` | the closed loop (Python plant, CAN gateway, reference controller on the M7) with lock-step time | [phase1.md](phase1.md) |
| 2 | `py tools\run_all.py p2` | the EDF+SRP kernel runs on the M7: FPU registers survive preemption (and the negative control shows the check can fail), job start order equals the reference scheduler | [phase2.md](phase2.md) |
| 4 | `py tools\run_all.py p4` | the control loop as a sporadic HI task under the kernel with background CAN traffic and two load tasks: CTL-2 pass, no deadline misses, identical output files on two runs | [phase4.md](phase4.md) |
| 5 | `py tools\run_all.py p5` | MPU: a load task that writes into another task's stack, unowned memory and a peripheral is stopped (MemManage), only that job is killed and restarted; the control loop's output files are byte-identical to a run without the misbehaving task; without the MPU the same writes go through | [phase5.md](phase5.md) |
| show | `py tools\run_all.py show --seconds 60` | a scripted run worth watching: shoves in both directions and a cart target that travels along the rail, with the MPU faults happening all the time; CTL-2 pass with margin, and the control files are byte-identical with and without the misbehaving task | [show.md](show.md) |
| CoppeliaSim | `py tools\coppelia_check.py`, `py -m sim.bridge ... --plant coppelia` | the cart-pole plant in CoppeliaSim 4.10 (ZeroMQ remote API, stepping mode) closes the loop with the kernel on the M7 | [../coppelia.md](../coppelia.md) |
| all of the above that needs no CoppeliaSim | `py tools\run_all.py all --seconds 10` | Python tests, then phases 2, 4, 5 and the show profile; stops at the first failure | |

Demo and packaging: [../demo_runbook.md](../demo_runbook.md) (live recording and talk), `py tools\make_demo_video.py` (rendered backup video from real run files), `py tools\speed_up_recording.py` (the CoppeliaSim recording at the speed of the simulation), `py tools\make_evidence_pack.py` (zip of the run files with hashes).

The Phase 2 and Phase 5 commands include a negative control (a variant that must show the problem: registers not saved, MPU off), so a pass cannot come from a check that sees nothing.

Not covered by this repository's evidence: the Cortex-M4 side and the inter-core queue (Track 2), long CoppeliaSim runs (recorded video instead), the experiments of the report.
