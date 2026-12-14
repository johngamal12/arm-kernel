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

## What was and was not tested (2026-12-14)

- Tested: the adapter against a stand-in of the CoppeliaSim API (scene layout, joint axes and signs, force and friction bookkeeping, lock-step call
  count, a whole bridge run, optional settings that a version rejects), the renderer, the connect timeout.
- Not tested: the real program. The adapter was written from the CoppeliaSim API documentation without it at hand, so the first run of
  `tools\coppelia_check.py` is the real test. Step 4 of the check (free-fall rate against the model) is the one that tells whether
  mass, inertia and hinge position came out right.
