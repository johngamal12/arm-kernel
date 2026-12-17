# CoppeliaSim plant and recorded video

The bridge can use CoppeliaSim for the physics instead of the Python model. Nothing else changes: the same CAN frames, the same firmware
in Renode, the same checks. Sensor noise, quantisation, force saturation and the CTL-2 limits stay in Python, so the two runs differ only in the physics engine.

## Run it (CoppeliaSim open on the same computer; its ZeroMQ remote API server starts with the program, port 23000)

```
py -m pip install coppeliasim-zmqremoteapi-client matplotlib
py tools\coppelia_check.py                      # first contact: signs, masses, free-fall rate, 5 s closed loop. Paste any FAIL line back.
py -m sim.bridge --ecu renode --kernel 3 --background --warmup-samples 3 --plant coppelia --seconds 20 --renode C:\renode\renode_1.17.0-portable\renode.exe
```

The scene is built by the program each time the plant resets (objects named rt_rail, rt_slider, rt_cart, rt_hinge, rt_pole; the default
floor and camera stay), so no scene file has to be loaded. Leave the CoppeliaSim window open and watch the cart-pole move while the
emulated STM32 balances it. Lock-step: CoppeliaSim is in stepping mode and advances one 1 ms step per plant step, never on its own.

## Recorded video (no CoppeliaSim needed, any length of run)

```
py tools\render_animation.py build\phase4\run1\plant.csv --out build\phase4.gif --seconds 20
py tools\render_animation.py build\phase4\run1\plant.csv --out build\phase4.mp4 --seconds 20 --fps 30    (needs ffmpeg)
```

For the demo: record the CoppeliaSim window with the screen recorder of your choice during a 20 s run, or use this renderer for the long runs.

## What was and was not tested (updated 2026-12-16)

- Tested against a stand-in of the CoppeliaSim API (Linux, no CoppeliaSim needed): scene layout, joint axes and signs, force and friction bookkeeping, lock-step call count,
  a whole bridge run, optional settings that a version rejects, the renderer, the connect timeout. These are the `sim/tests/test_coppelia_adapter.py` tests.
- Tested with the real program (CoppeliaSim 4.10 on the Windows machine):
  - `tools\coppelia_check.py`: all steps passed. Masses come out exact, the signs of force and angle are right, and the free-fall rate of the pole is 3.966 against 3.971 in the Python model
    (step 4, the one that shows whether mass, inertia and hinge position are right), and the 5 s closed loop passes CTL-2.
  - The full loop, kernel in Renode and plant in CoppeliaSim, 10 s of emulated time: CTL-2 pass, 9999 actuator frames. It took 137.6 s of wall clock (13.8 s per emulated second).
- Not tested: CoppeliaSim together with `--mpu --inject-faults` (each half is tested, the combination is the dry run in [demo_runbook.md](demo_runbook.md)); other CoppeliaSim versions;
  runs longer than 20 s with CoppeliaSim (use the Python plant and the recorded video for those).
