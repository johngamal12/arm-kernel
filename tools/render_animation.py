#!/usr/bin/env python3
"""Turn a bridge run into a video of the cart-pole, with no CoppeliaSim needed (the animation fallback of the SRS cut line, and the
way to record long runs: a 60 s run is rendered in about a minute).

    py tools\\render_animation.py build\\phase4\\run1\\plant.csv --out build\\phase4.gif [--start 0 --seconds 10 --fps 25 --speed 1.0]

Reads plant.csv (step, t_us, theta_rad, x_m, force_applied_N). Needs matplotlib:  py -m pip install matplotlib
Writes .gif (Pillow) or .mp4 (when ffmpeg is installed and the name ends in .mp4)."""
import argparse, csv, math, shutil, sys
from pathlib import Path

POLE_LEN = 1.0          # m, the model's pole (2 l)
CART_W, CART_H = 0.30, 0.10
TRACK = 1.0             # CTL-2 track limit, m
THETA_LIMIT = 0.2       # CTL-2, rad


def load(path):
    t, th, x, f = [], [], [], []
    with open(path, newline="") as fh:
        for r in csv.DictReader(fh):
            t.append(int(r["t_us"]) / 1e6); th.append(float(r["theta_rad"])); x.append(float(r["x_m"])); f.append(float(r["force_applied_N"]))
    if not t:
        sys.exit(f"{path} has no rows")
    return t, th, x, f


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("plant_csv")
    ap.add_argument("--out", default="cartpole.gif")
    ap.add_argument("--start", type=float, default=0.0, help="first second to show")
    ap.add_argument("--seconds", type=float, default=10.0, help="how many simulated seconds to show")
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--speed", type=float, default=1.0, help="simulated seconds per video second (1 = real time, 0.25 = slow motion)")
    ap.add_argument("--title", default="Cart-pole under the EDF kernel (STM32H747 in Renode)")
    a = ap.parse_args(argv)
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
        from matplotlib.patches import Rectangle
    except ImportError:
        sys.exit("pip install matplotlib   (Pillow comes with it)")

    t, th, x, f = load(a.plant_csv)
    dt = t[1] - t[0] if len(t) > 1 else 1e-3
    i0 = min(len(t) - 1, max(0, int(round(a.start / dt))))
    i1 = min(len(t), i0 + int(round(a.seconds / dt)))
    n_frames = max(2, int((t[i1 - 1] - t[i0]) / a.speed * a.fps))
    step = (i1 - 1 - i0) / (n_frames - 1)
    idx = [i0 + int(round(k * step)) for k in range(n_frames)]
    ts, ths, xs = t[i0:i1], th[i0:i1], x[i0:i1]
    fmax = max(1.0, max(abs(v) for v in f[i0:i1]))

    fig = plt.figure(figsize=(8, 5.2), dpi=100)
    ax = fig.add_axes([0.06, 0.40, 0.9, 0.46])
    ax.set_xlim(-1.6, 1.6); ax.set_ylim(-0.25, 1.25); ax.set_aspect("equal"); ax.set_yticks([]); ax.set_xlabel("x [m]", labelpad=1)
    fig.suptitle(a.title, fontsize=11, y=0.985)
    ax.axhline(0.0, color="#444", lw=2)
    for edge in (-TRACK, TRACK):
        ax.axvline(edge, ymin=0.15, ymax=0.3, color="#c0392b", lw=2)
    ax.text(TRACK + 0.03, -0.18, "track limit", color="#c0392b", fontsize=7)
    cart = Rectangle((0, 0.0), CART_W, CART_H, fc="#2c6fbb", ec="#1b3f6b")
    ax.add_patch(cart)
    (pole,) = ax.plot([], [], color="#d35400", lw=5, solid_capstyle="round")
    (bob,) = ax.plot([], [], "o", color="#d35400", ms=9)
    (arrow,) = ax.plot([], [], color="#27ae60", lw=3)
    label = fig.text(0.5, 0.915, "", fontsize=9, family="monospace", ha="center", va="center")

    ax2 = fig.add_axes([0.1, 0.1, 0.8, 0.2])
    ax2.plot(ts, ths, color="#d35400", lw=1, label="theta [rad]")
    ax2.axhline(THETA_LIMIT, color="#d35400", ls=":", lw=0.8); ax2.axhline(-THETA_LIMIT, color="#d35400", ls=":", lw=0.8)
    ax2.set_ylabel("theta [rad]", color="#d35400"); ax2.set_xlabel("time [s]"); ax2.set_ylim(-0.25, 0.25)
    ax3 = ax2.twinx()
    ax3.plot(ts, xs, color="#2c6fbb", lw=1); ax3.set_ylabel("x [m]", color="#2c6fbb"); ax3.set_ylim(-1.1, 1.1)
    cursor = ax2.axvline(ts[0], color="k", lw=1)
    ax2.set_xlim(ts[0], ts[-1])

    def draw(k):
        i = idx[k]
        xc, tc, fc = x[i], th[i], f[i]
        cart.set_xy((xc - CART_W / 2, 0.0))
        px, py = xc, CART_H
        tipx, tipy = px + POLE_LEN * math.sin(tc), py + POLE_LEN * math.cos(tc)
        pole.set_data([px, tipx], [py, tipy]); bob.set_data([tipx], [tipy])
        arrow.set_data([xc, xc + 0.35 * fc / fmax], [0.05, 0.05])
        label.set_text(f"t = {t[i]:6.2f} s   theta = {math.degrees(tc):+6.2f} deg   x = {xc:+.3f} m   force = {fc:+5.2f} N")
        cursor.set_xdata([t[i], t[i]])
        return cart, pole, bob, arrow, label, cursor

    anim = FuncAnimation(fig, draw, frames=n_frames, blit=False)
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.suffix.lower() == ".mp4":
        if not shutil.which("ffmpeg"):
            sys.exit("ffmpeg not found: use a .gif name, or install ffmpeg")
        from matplotlib.animation import FFMpegWriter
        anim.save(out, writer=FFMpegWriter(fps=a.fps))
    else:
        from matplotlib.animation import PillowWriter
        anim.save(out, writer=PillowWriter(fps=a.fps))
    print(f"wrote {out}: {n_frames} frames, {n_frames / a.fps:.1f} s of video for {ts[-1] - ts[0]:.1f} s of simulated time ({out.stat().st_size / 1e6:.1f} MB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
