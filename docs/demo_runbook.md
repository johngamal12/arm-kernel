# Demo runbook: recording the live run and presenting it

The plan: let CoppeliaSim and the kernel run **60 s of emulated time** (about 14 minutes of wall clock), record it, then speed the recording up by the run's own ratio so that it plays in **one minute at the speed of the simulation**. Talk over it. A short negative-control run and a rendered backup video complete the set. All commands are PowerShell, from the repository root.

```
$py  = "C:\Users\johnt\AppData\Local\Programs\Python\Python314\python.exe"
$rn  = "C:\renode\renode_1.17.0-portable\renode.exe"
cd C:\CSTM32_Project\.stm32cubemx\DualCor_Test
```

## What happens in a show run

A normal run holds the cart at the middle and taps it with 3 N every 3 s: correct, and dull. The **show profile** (`--show`, defined in `sim/show.py`) replaces that with a fixed script, so every take looks the same:

- **Shoves** on the cart, 8 to 12 N for 0.2 to 0.3 s, in both directions.
- **A target position that travels along the rail**: to +0.5 m, to -0.5 m, back to 0, to +0.6 m, back to 0. In CoppeliaSim an **orange post** beside the cart marks the target; the cart goes there and the pole leans into every move.

How it is done, in one sentence you can say out loud: the controller regulates the cart position it is told about, so the bridge reports the position *relative to the target* in the sensor frame, and the controller drives that to zero. The firmware and the control law are untouched. The script does not read a clock, so two runs give identical files (checked by `py tools\run_all.py show`). It is scripted, not interactive.

Limits of the show run, so nobody is surprised: pole up to 8 degrees from vertical, cart up to 0.8 m from the middle (CTL-2 allows 11.5 degrees and 1.0 m). The move of the target is not a real position command of the firmware.

## Before you record (once)

1. Close other heavy programs, plug the laptop in, and switch off sleep and the screen saver for the next 30 minutes. The run is CPU bound and nothing may interrupt it.
2. Start CoppeliaSim 4.10 with an empty scene (File > New scene). The program builds the cart-pole itself every time the loop starts. Keep the window visible during the whole run: do not minimise it, do not resize it.
3. Dry run, 12 s emulated (about 3 minutes of wall clock). It covers the first shove and the first move. **This combination (CoppeliaSim with `--show --mpu --inject-faults`) has not been run live yet; each part was tested separately.** If it fails, paste the last 20 lines.

```
& $py -m sim.bridge --ecu renode --kernel 3 --background --warmup-samples 3 --show --mpu --inject-faults --plant coppelia --seconds 12 --renode $rn --out build\demo_dry
```

   What to look for on screen: the cart is shoved at 3 s, the orange post moves at 8 s and the cart follows it to the right.
   Expected last lines: `CTL-2 PASS` with max pole angle near 0.13 rad and max cart travel near 0.66 m (CoppeliaSim's physics differ a little from the Python model, so the numbers will be close, not identical), `kernel: ctrl jobs 12000, misses 0, aborted 12, ... MemManage faults 12, canaries intact   [PASS]`, `BRIDGE: ALL CHECKS PASSED`.
   If the orange post is missing, the first lines of the output say why (`target marker ...`); the run itself is not affected.
4. Recorder: OBS with a **Window Capture of CoppeliaSim** (the cleanest), 1080p, 30 fps. If you record the whole screen instead, note the rectangle of the CoppeliaSim window; you will crop to it later.

## Take 1: the show run (about 14 minutes of wall clock)

Start the recording, then in the terminal:

```
& $py -m sim.bridge --ecu renode --kernel 3 --background --warmup-samples 3 --show --mpu --inject-faults --plant coppelia --seconds 60 --renode $rn --out build\demo_live
```

Do not touch the machine. When the summary appears, stop the recording. The last lines should read `CTL-2 PASS`, `kernel: ctrl jobs 60000, misses 0, aborted 60, ... MemManage faults 60, canaries intact   [PASS]`, `wall clock ... for 60 s emulated (ratio 13.8)`, `BRIDGE: ALL CHECKS PASSED`. **Write down the ratio.** Take a screenshot (or a 15 s recording) of the terminal at this point: it is the last frame of the story.

### Make the one-minute clip

Find the moment in the recording when the simulation starts running (CoppeliaSim's simulation clock leaves 00:00:00); call it START seconds from the beginning of the recording. Then:

```
& $py tools\speed_up_recording.py raw.mp4 --ratio 13.8 --start START --seconds 60 --out build\demo_live.mp4
```

Use the ratio the bridge printed for this run. With a whole-screen recording add `--crop W:H:X:Y` (pixels of the CoppeliaSim window). The clip has an **emulated-time clock** in the corner, so the narration table below can be followed by it. The clock is only as exact as START and the ratio: a second off is normal.

| Emulated time | What happens on screen | What to say |
|---|---|---|
| 0 s | the pole starts 2.9 degrees off vertical and is pulled up | "The plant is CoppeliaSim. The controller is real firmware on an emulated STM32H747 and talks to it over CAN, every millisecond, in lock-step." |
| 3 s | a 12 N shove to the right, the pole tilts, ctrl recovers | "A shove. The kernel's control task has to react within 900 microseconds, every time." |
| 8 to 9.5 s | the orange post marks +0.5 m and the cart goes there, the pole leans into the move | "Now we tell it to travel. The orange post is where the controller is asked to put the cart." |
| 14 s | a 12 N shove to the left while parked at +0.5 m | "Shoved again, while it is holding a position." |
| 19 to 21.5 s | the target goes to -0.5 m, the cart crosses the middle of the rail | "The long move: one metre in two and a half seconds. The pole leans about 5 degrees." |
| 25 s, 36 s, 48 s | more shoves, 10, 12 and 8 N | (let it run) |
| 30 s, 40 to 43 s, 53 to 56 s | back to the middle, out to +0.6 m, back to the middle | (let it run) |
| every 1 s | nothing visible | "Once a second another task writes to memory it does not own. The MPU stops it and the kernel kills only that job. Sixty times in this minute. You cannot see it in the plant, and that is the point." |
| 60 s | stop; show the terminal screenshot | point at: `CTL-2 PASS`, `misses 0`, `MemManage faults 60`, `canaries intact`, `BRIDGE: ALL CHECKS PASSED` |

## Take 2: the negative control (about 3.5 minutes of wall clock)

The same writes without the MPU, 15 s is enough. Record it the same way and speed it up with its own ratio.

```
& $py -m sim.bridge --ecu renode --kernel 3 --background --warmup-samples 3 --show --inject-faults --plant coppelia --seconds 15 --renode $rn --out build\demo_nompu
```

Point at `MemManage faults 0, canaries OVERWRITTEN`. Say: "Without the MPU the same writes succeed and nothing complains. The control loop looks perfect, which is why the protection matters." With the Python plant, `py tools\run_all.py show` checks that the control loop's files are identical with the MPU on, with it off and without the rogue task.

## Backup, if CoppeliaSim misbehaves on the day

`demo.mp4` (79 s) is rendered from real runs of the same show profile (Python plant, no CoppeliaSim needed). It shows the target, the shoves, the cart position, the faults and the counters. To render a new one from your own runs (needs ffmpeg: `winget install Gyan.FFmpeg`; about 20 minutes with the three runs at 60 s):

```
& $py tools\run_all.py show --seconds 60 --skip-build --renode $rn
& $py tools\make_demo_video.py build\show\mpu\run1 --baseline build\show\base --no-mpu build\show\nompu --out build\demo.mp4
```

The renderer stops with a message if a claim in the captions would not hold for the data (for example if the control files differ from the baseline). `tools\run_all.py all` includes the show check at the length you give with `--seconds`.

## Talk (about 4 minutes)

1. **The problem (30 s).** A safety-critical controller shares a processor with less trusted tasks. If one of them writes into the wrong memory, the controller must not notice. Show the title slide.
2. **The system (40 s).** EDF scheduling with the Stack Resource Policy, written from scratch, on a Cortex-M7 in Renode. A Python bridge steps the emulated CPU and the physics together, one millisecond at a time, so every run is reproducible. Show the architecture slide.
3. **The live clip (60 s).** Take 1 at the speed of the simulation, narrated with the table above.
4. **The negative control (20 s).** Take 2, or the card in the backup video. "A test that cannot fail proves nothing."
5. **The evidence (30 s).** One command, `py tools\run_all.py all`, runs the kernel tests, the kernel on the M7, the closed loop twice (byte-identical) and the MPU runs. Show the results slide.
6. **The limits (30 s).** Emulated time, not hardware. The MPU regions are coarse. The M4 and the delay-margin experiments are not part of this. Show the limits slide.

## Questions to expect

- *Why does the cart move? Is that in the firmware?* No. The controller regulates the cart position it is told about. In a show run the bridge reports the position relative to a scripted target, so the cart follows the target. The firmware and the control law are the same as in the plain runs.
- *Can you push it live?* Not in this version: the shoves and moves are a fixed script, which is what makes a take repeatable. Pushing from the keyboard would be a small addition to the bridge.
- *Why not run on hardware?* The project is specified in Renode; the kernel's clock is exact only on hardware, the emulation quantises it to 100 us (documented in `docs/evidence/phase4.md`).
- *Is the delay of 595 us the kernel?* No, mostly the bus model and one lock-step sub-step per direction.
- *What if the control task itself faults?* It is privileged and not contained; the kernel would enter degraded mode (host-tested only).
- *How do you know the MPU run is not just luck?* 60 illegal writes, 60 faults, and the same run without the MPU shows overwritten canaries and 0 faults.
- *Why does it take 14 minutes?* CoppeliaSim waits for the emulator at every millisecond, and the emulator waits for CoppeliaSim. That is the price of lock-step; it is also why the result does not depend on the speed of the computer.
