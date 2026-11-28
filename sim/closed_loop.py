"""P1.3: the Python-only closed loop (plant + LQR + a one-sample delay, no Renode, no bus). The reference for every
later run.   python -m sim.closed_loop [--seconds 60] [--seed 1] [--delay 1] [--push 3.0] [--csv out.csv]

Per 1 ms step: sense, compute the force, quantise it like the 0x200 frame (1 mN), apply it `delay_steps` steps later.
delay_steps = 1 is the one-sample delay that lock-step plus the bus produce."""
import argparse
import sys
from collections import deque
from dataclasses import dataclass, field

from sim import can_codec as cc
from sim.plants.cartpole import CartPole, CartPoleConfig
from tools.lqr_design import design

PLANT_DT = 1e-3
# Push disturbance: 3 N for 20 ms every 3 s. The roadmap gives the amplitude and the period; the duration is my choice.
PUSH_N, PUSH_PERIOD_S, PUSH_LEN_S = 3.0, 3.0, 0.02


@dataclass
class LoopResult:
    seconds: float
    peak_theta: float
    peak_x: float
    peak_force: float
    saturated_steps: int
    ok: bool                                  # CTL-2: within 0.2 rad and inside the track the whole time
    log: list = field(default_factory=list)   # (t, theta, x, force) per step when record=True


def run_closed_loop(seconds=60.0, seed=1, delay_steps=1, push_n=PUSH_N, push_period_s=PUSH_PERIOD_S,
                    push_len_s=PUSH_LEN_S, config=CartPoleConfig(), record=False):
    d = design(config.params)
    K = tuple(float(v) for v in d.K)
    lim = config.params.force_limit
    plant = CartPole(config)
    plant.reset(seed)
    pending = deque([0.0] * delay_steps)
    n_steps = int(round(seconds / PLANT_DT))
    period, plen = int(round(push_period_s / PLANT_DT)), int(round(push_len_s / PLANT_DT))
    peak_f, log = 0.0, []
    for k in range(n_steps):
        plant.set_disturbance(push_n if (push_n and k >= period and k % period < plen) else 0.0)
        s = plant.state().as_tuple()
        f = -sum(ki * si for ki, si in zip(K, s))
        f = cc.quantise(max(-lim, min(lim, f)), cc.SCALE_FORCE)
        pending.append(f)
        u = pending.popleft()
        plant.step(PLANT_DT, u)
        peak_f = max(peak_f, abs(u))
        if record:
            ts = plant.true_state()
            log.append((plant.t, ts.theta, ts.x, u))
    return LoopResult(seconds, plant.peak_theta, plant.peak_x, peak_f, plant.saturation_count, plant.within_limits, log)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--delay", type=int, default=1, help="delay in 1 ms steps")
    ap.add_argument("--push", type=float, default=PUSH_N, help="push amplitude in N (0 = none)")
    ap.add_argument("--csv", help="write t, theta, x, force per step")
    a = ap.parse_args(argv)
    r = run_closed_loop(a.seconds, a.seed, a.delay, push_n=a.push, record=bool(a.csv))
    print(f"{a.seconds:g} s, seed {a.seed}, delay {a.delay} step(s): max |theta| {r.peak_theta:.4f} rad, max |x| {r.peak_x:.3f} m, "
          f"max force {r.peak_force:.2f} N, saturated steps {r.saturated_steps}, CTL-2 {'PASS' if r.ok else 'FAIL'}")
    if a.csv:
        with open(a.csv, "w", encoding="utf-8", newline="\n") as f:
            f.write("t_s,theta_rad,x_m,force_N\n")
            for row in r.log:
                f.write("%.6f,%.6f,%.6f,%.6f\n" % row)
        print("wrote", a.csv)
    return 0 if r.ok else 1


if __name__ == "__main__":
    sys.exit(main())
