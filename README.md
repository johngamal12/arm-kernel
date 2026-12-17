# EDF + SRP kernel on an STM32H747, with a CAN control loop and memory protection

A small real-time kernel (earliest deadline first, stack resource policy) for the Cortex-M7 core of an STM32H747. It runs in the Renode emulator and balances a simulated cart-pole through CAN frames. A task that writes to memory it does not own is stopped by the MPU; only that job is aborted and the controller does not notice.

Course project, Real-Time Operating Systems. Track 1 (kernel, AMP and hardware-in-the-loop architecture) is in this repository. The Cortex-M4 side and the inter-core queue are a separate track and are not covered by the evidence here.

## What is shown, and where to check it

| Claim | Command | Details |
|---|---|---|
| Both cores boot in Renode at the clock the firmware sets (64 MHz) | `tools\run_all.py phase0` | [phase0](docs/evidence/phase0.md) |
| The EDF+SRP kernel runs on the M7; FPU registers survive preemption; job order equals the reference scheduler | `tools\run_all.py p2` | [phase2](docs/evidence/phase2.md) |
| The control loop is a sporadic high-priority task under the kernel, with CAN traffic and two load tasks: the pole stays up, no deadline missed, identical output on repeat runs | `tools\run_all.py p4` | [phase4](docs/evidence/phase4.md) |
| A task that writes into another task's stack, unowned RAM or a peripheral is stopped by the MPU; the control loop's files are byte-identical to a run without it; with the MPU off the same writes land | `tools\run_all.py p5` | [phase5](docs/evidence/phase5.md) |
| A run worth watching: shoves both ways and a cart target that travels along the rail, MPU faults all the time, control files byte-identical with and without the misbehaving task | `tools\run_all.py show --seconds 60` | [show](docs/evidence/show.md) |
| The same loop with the plant in CoppeliaSim 4.10 | `tools\coppelia_check.py`, then `sim.bridge ... --plant coppelia` | [coppelia](docs/coppelia.md) |

Run the commands in the table with the interpreter, as `& $py <command>` (see below). All of the above that needs no CoppeliaSim, in one command: `tools\run_all.py all --seconds 10` (Python tests, then phases 2, 4, 5 and the show profile; stops at the first failure). The evidence index is [docs/evidence/README.md](docs/evidence/README.md).

## Run it

You need: Arm GNU toolchain (`arm-none-eabi-gcc`), CMake, Ninja, Renode 1.17.0 (portable), Python 3.11 or newer with the packages in `requirements-sim.txt`, and for the host unit tests `g++` and `gcov`.

PowerShell, from the repository root. Use the Python that has numpy; `py` may point at another one (check with `& $py -c "import numpy"`):

```
$py = "C:\path\to\python.exe"
& $py tools\run_all.py all --seconds 10 --renode C:\renode\renode_1.17.0-portable\renode.exe
```

Linux or macOS: `python3 tools/run_all.py all --seconds 10 --renode /path/to/renode` (Renode must be on `PATH` or given with `--renode`).

A pass prints `ALL PHASES PASSED`. The default `--seconds` is 20, the length used for the numbers in the written results. Phase files are written under `build/phase4`, `build/phase5` and `build/phase5_nompu`.

Kernel unit tests alone (no ARM toolchain, no Renode): `& $py tools\run_host_tests.py` (71 tests, line coverage of `kernel/src` is checked against a 90 % gate).

## Demo, video and evidence pack

- Live demo with CoppeliaSim and Renode on screen: [docs/demo_runbook.md](docs/demo_runbook.md). The show run (`--show`: shoves and a travelling cart target) takes about 14 minutes of wall clock for 60 s of emulated time; `tools\speed_up_recording.py` turns the screen recording into a one-minute clip at the speed of the simulation. The runbook has the commands, the narration table, a 4-minute outline and likely questions.
- Rendered backup video from real run files (no CoppeliaSim): `tools\make_demo_video.py`, input from `tools\run_all.py show --seconds 60` (the commands are at the top of that file). Needs matplotlib and ffmpeg.
- Evidence pack (copy of the run files, docs, hashes, and a table that compares the control files of every run): `& $py tools\make_evidence_pack.py --video build\demo.mp4`, which writes `build\evidence_pack.zip`.

## Layout

| Path | What is there |
|---|---|
| `kernel/` | The scheduler (`src/edf.cpp`, `src/kernel.cpp`), its headers, and the Cortex-M7 port (`port/m7`: context switch, SysTick, SVC, MPU, MemManage handler, demo tasks) |
| `CM7/`, `CM4/`, `Common/`, `Drivers/` | The CubeMX project of the two cores; the kernel is compiled in under `KERNEL_PORT` |
| `platform/` | The Renode platform (STM32H747 with both cores, the CAN gateway `CanGateway.cs`) |
| `sim/` | The closed loop: plant models, CAN codec, the lock-step bridge (`bridge.py`), the show profile (`show.py`), the Python reference ECU, CoppeliaSim adapter, and their tests (`sim/tests`) |
| `tools/` | `run_all.py` (one command per phase), checks that read the firmware's counters, scheduling analysis, video and evidence tools |
| `tests/host/` | The kernel's unit tests, built for the host |
| `docs/` | Evidence per phase, the CoppeliaSim notes, the demo runbook |

Windows set-up notes: [WINDOWS_SETUP.md](WINDOWS_SETUP.md). The first boot fix of the platform is described in [README_phase0.md](README_phase0.md).

## How the checks work

Renode and the plant advance in lock-step through a bridge, so time is the same on both sides and a run does not depend on how fast the computer is. The checks read the kernel's own counters out of the emulated RAM (jobs run, deadline misses, aborted jobs, MemManage faults, canary words) and compare them with what the run was told to do, so a run in which nothing happened cannot pass. The variants with the MPU off, or with the FPU registers not saved, are expected to show the problem; a check that passes on them would be a check that sees nothing.

## Limits

- Everything runs in the Renode emulator. Timings such as the 597 µs mean loop delay are emulated time, not measurements of a board.
- Only the Cortex-M7 core is covered. The M4 and the inter-core queue are not part of these runs.
- Fault injection is a fixed schedule of precise data-access violations by one load task (another task's stack, unowned RAM, a peripheral register). Imprecise bus faults and execute-never faults are not tested.
- CoppeliaSim runs about 14 s of wall clock per emulated second, so long runs use the Python plant.
- CoppeliaSim combined with fault injection has been tested only in its two halves until the dry run in the demo runbook is done.
