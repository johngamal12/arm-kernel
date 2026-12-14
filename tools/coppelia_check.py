#!/usr/bin/env python3
"""Does the CoppeliaSim plant behave like the model? Run it once with CoppeliaSim open (any scene, the ZeroMQ remote API server runs
by default on port 23000):    py tools\\coppelia_check.py [--host localhost] [--port 23000]

The adapter was written without the real program at hand (it is tested against a stand-in), so this is the first contact. Every step prints
PASS or FAIL with the number behind it, and stops at the first call CoppeliaSim rejects with its own error text: paste that text back.
  1  connect and read the version
  2  build the scene (reports the optional settings this version did not accept)
  3  signs: +x force moves the cart to +x, the pole leans to +x for a positive angle
  4  free fall: the pole falls at the model's rate (unstable pole 3.97 per second): checks the mass, inertia and hinge position
  5  closed loop: the Python LQR controller balances the pole for 5 s (CTL-2)
"""
import argparse, math, sys, time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from sim.plants.cartpole import NO_NOISE, CartPoleConfig
from sim.plants.coppelia import CoppeliaCartPole, CoppeliaError

RATE = 3.971          # growth rate of the free pole in the model (sim/tests/test_plant.py), 1/s
OK = True


def report(name, ok, detail):
    global OK
    OK &= ok
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=23000)
    a = ap.parse_args()

    print("1  connect")
    try:
        plant = CoppeliaCartPole(CartPoleConfig(noise=NO_NOISE, theta0=0.001), host=a.host, port=a.port)
    except CoppeliaError as e:
        print("FAIL ", e); return 1
    except Exception as e:           # the remote API raises plain Exceptions carrying CoppeliaSim's Lua error text
        print(f"FAIL  CoppeliaSim rejected a call while the scene was built: {e}")
        print("      paste this line back, it names the function and the argument.")
        return 1
    sim = plant._sim
    try:
        ver = sim.getInt32Param(sim.intparam_program_full_version)
        report("connect", True, f"CoppeliaSim version code {ver}")
    except Exception as e:
        report("connect", True, f"connected (version not readable: {e})")
    print("2  scene")
    report("scene", True, "built" + (", optional settings not accepted: " + "; ".join(plant.setup_log) if plant.setup_log else ", all settings accepted"))
    try:
        mc, mp = (sim.getShapeMass(plant._h.cart), sim.getShapeMass(plant._h.pole))
        report("masses", abs(mc - 1.0) < 1e-6 and abs(mp - 0.1) < 1e-6, f"cart {mc:.4f} kg (want 1), pole {mp:.4f} kg (want 0.1)")
    except Exception as e:
        print(f"      (masses not readable: {e})")

    print("3  signs")
    plant.reset(1)
    for _ in range(100):
        plant.step(1e-3, 10.0)
    s = plant.true_state()
    report("force +10 N moves the cart to +x", s.x > 0 and s.x_dot > 0, f"x {s.x:+.4f} m, x_dot {s.x_dot:+.3f} m/s after 0.1 s")
    report("pole tips back when the cart accelerates", s.theta_dot < 0, f"theta_dot {s.theta_dot:+.3f} rad/s")
    plant.reset(1)
    s0 = plant.true_state()
    report("initial angle positive = leans to +x", abs(s0.theta - 0.001) < 1e-6, f"theta after reset {s0.theta:+.5f} rad (want +0.00100)")
    for _ in range(200):
        plant.step(1e-3, 0.0)
    report("a +x lean keeps growing to +x", plant.true_state().theta > 0.001, f"theta after 0.2 s {plant.true_state().theta:+.5f} rad")

    print("4  free fall (no force, friction on)")
    plant.reset(1)
    th = {}
    for k in range(1, 1201):
        plant.step(1e-3, 0.0)
        if k in (800, 1200):
            th[k] = plant.true_state().theta
    rate = math.log(th[1200] / th[800]) / 0.4 if th[800] > 0 and th[1200] > 0 else float("nan")
    report("pole growth rate", abs(rate - RATE) < 0.25, f"{rate:.3f} per second, the model says {RATE} (tolerance 0.25)")

    print("5  closed loop: LQR controller, 5 s")
    from sim import bridge
    from sim.plants.cartpole import CartPoleConfig as C
    from sim.pyecu import PythonEcu
    plant = CoppeliaCartPole(C(), host=a.host, port=a.port)
    t0 = time.time()
    res = bridge.Bridge(PythonEcu(), bridge.BridgeConfig(seconds=5.0), plant=plant).run()
    wall = time.time() - t0
    plant.close()
    sm = res.summary
    report("CTL-2", sm["ctl2_pass"], f"max |theta| {sm['peak_theta_rad']:.4f} rad (limit 0.2), max |x| {sm['peak_x_m']:.3f} m (limit 1), max force {sm['peak_force_N']:.2f} N")
    print(f"      speed: {wall:.1f} s wall for 5 s of physics ({wall / 5:.1f} s per simulated second)")
    print("\nCOPPELIA CHECK:", "ALL PASSED" if OK else "FAILED (see the FAIL lines)")
    return 0 if OK else 1


if __name__ == "__main__":
    sys.exit(main())
