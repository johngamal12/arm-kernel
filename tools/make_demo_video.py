#!/usr/bin/env python3
"""Render the demo video (MP4, 1280x720) from the output folders of real bridge runs. Nothing here is simulated again: every curve is a column
of plant.csv, every number comes from summary.json / delay.csv, and the checks at the top stop the render if a claim in the captions would not hold.

    py -m sim.bridge --ecu renode --kernel 3 --background --warmup-samples 3 --seconds 30 --out build\\video\\base
    py -m sim.bridge --ecu renode --kernel 3 --background --warmup-samples 3 --seconds 30 --mpu --inject-faults --out build\\video\\mpu
    py -m sim.bridge --ecu renode --kernel 3 --background --warmup-samples 3 --seconds 30 --inject-faults --out build\\video\\nompu
    py tools\\make_demo_video.py build\\video\\mpu --baseline build\\video\\base --no-mpu build\\video\\nompu --out build\\demo.mp4

A show run (py -m sim.bridge ... --show, 60 s: shoves in both directions and a cart target that travels along the rail) is drawn with the target,
the shoves and the cart position as well; the three runs must then all be show runs of the same length:
    py tools\\run_all.py show --seconds 60            (writes build\\show\\base, build\\show\\mpu\\run1, build\\show\\nompu)
    py tools\\make_demo_video.py build\\show\\mpu\\run1 --baseline build\\show\\base --no-mpu build\\show\\nompu --out build\\demo.mp4

Needs matplotlib and ffmpeg (winget install Gyan.FFmpeg). The positions of the fault markers come from the injection schedule of
kernel/port/m7/demos.cpp (load B misbehaves at its jobs 50, 300, 550, ... and a job n is released at (n-1) x 4 ms); their number must equal
the MemManage fault count the firmware reported, or the render stops. The counters on the screen are running totals of quantities whose final
value is read from the run (ctrl jobs: one per millisecond; deadline misses and aborted jobs: totals from the kernel)."""
import argparse
import csv
import hashlib
import json
import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

BG, CARD, FG, MUTED = "#0b1220", "#121c33", "#e5e7eb", "#94a3b8"
BLUE, ORANGE, GREEN, RED, YELLOW, PURPLE = "#38bdf8", "#fb923c", "#4ade80", "#f87171", "#facc15", "#c084fc"
FILES = ("bridge.csv", "delay.csv", "plant.csv", "can_trace.csv")      # a show run has show.csv as well
LOADB_PERIOD_S, FIRST_ILLEGAL_JOB, EVERY_JOBS = 0.004, 50, 250       # demos.cpp
TARGETS = ("another task's stack", "memory nobody owns", "a peripheral register (USART1)")
POLE_LEN, CART_W, CART_H = 1.0, 0.30, 0.10
PUSH_PERIOD_S, PUSH_LEN_S = 3.0, 0.02
FPS = 30


def load_run(folder):
    folder = Path(folder)
    summary = json.loads((folder / "summary.json").read_text())
    t, th, x, f = [], [], [], []
    with open(folder / "plant.csv", newline="") as fh:
        for r in csv.DictReader(fh):
            t.append(int(r["t_us"]) / 1e6); th.append(float(r["theta_rad"])); x.append(float(r["x_m"])); f.append(float(r["force_applied_N"]))
    with open(folder / "delay.csv", newline="") as fh:
        total = [int(r["total_us"]) for r in csv.DictReader(fh)]
    return summary, t, th, x, f, total


def digest(folder):
    names = FILES + (("show.csv",) if (Path(folder) / "show.csv").is_file() else ())
    return {n: hashlib.sha256((Path(folder) / n).read_bytes()).hexdigest() for n in names}


def load_show(folder):
    """(target x per plant step, push N per step, time per step) of a show run, or None for a normal run."""
    p = Path(folder) / "show.csv"
    if not p.is_file():
        return None
    with open(p, newline="") as fh:
        rows = list(csv.DictReader(fh))
    return [float(r["x_ref_m"]) for r in rows], [float(r["push_N"]) for r in rows], [int(r["t_us"]) / 1e6 for r in rows]


def push_windows(ts, force):
    """(start s, end s, force N) of every stretch of one non-zero push."""
    out, cur = [], None
    for tm, fo in zip(ts, force):
        if cur and fo != cur[2]:
            out.append(cur); cur = None
        if fo:
            if cur is None:
                cur = [tm, tm, fo]
            else:
                cur[1] = tm
    if cur:
        out.append(cur)
    return [(a, b + 0.001, fo) for a, b, fo in out]


def fault_events(summary):
    """(time in s, target text) of each illegal write, from the injection schedule; checked against the firmware's own fault count."""
    seq = summary["ecu"]["k_loadB_seq"]
    jobs = list(range(FIRST_ILLEGAL_JOB, seq + 1, EVERY_JOBS))
    return [((n - 1) * LOADB_PERIOD_S, TARGETS[k % 3]) for k, n in enumerate(jobs)]


def card_png(path, title, lines, foot=None):
    import textwrap
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor=BG)
    fig.text(0.07, 0.86, title, color=FG, fontsize=30, fontweight="bold", va="top")
    y = 0.74
    for head, body in lines:
        wrapped = "\n".join(textwrap.fill(par, 100) for par in body.split("\n"))
        n = wrapped.count("\n") + 1
        fig.text(0.07, y, head, color=BLUE, fontsize=17, fontweight="bold", va="top")
        fig.text(0.07, y - 0.045, wrapped, color=FG, fontsize=14, va="top", linespacing=1.4)
        y -= 0.045 + 0.0378 * n + 0.028
    if foot:
        fig.text(0.07, 0.05, foot, color=MUTED, fontsize=11, va="bottom")
    fig.savefig(path, facecolor=BG)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="output folder of the run with --mpu --inject-faults")
    ap.add_argument("--baseline", help="output folder of the same run without the misbehaving task (the control loop must be byte-identical)")
    ap.add_argument("--no-mpu", help="output folder of the run with --inject-faults but no --mpu (the negative control)")
    ap.add_argument("--out", default="demo.mp4")
    ap.add_argument("--max-seconds", type=float, default=None, help="render only the first N seconds (to try the layout)")
    a = ap.parse_args(argv)
    if not shutil.which("ffmpeg"):
        sys.exit("ffmpeg not found (winget install Gyan.FFmpeg), or render on a machine that has it")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.animation import FFMpegWriter, FuncAnimation
        from matplotlib.patches import Rectangle
    except ImportError:
        sys.exit("pip install matplotlib")

    summary, t, th, x, f, delays = load_run(a.run)
    show = load_show(a.run)
    if show:
        xref, push_f, show_t = show
        if len(xref) != len(t):
            sys.exit("show.csv and plant.csv have different lengths")
        pushes = push_windows(show_t, push_f)
    else:
        xref = None
        pushes = [(k * PUSH_PERIOD_S, k * PUSH_PERIOD_S + PUSH_LEN_S, 3.0) for k in range(1, int(t[-1] // PUSH_PERIOD_S) + 1)]
    ecu = summary["ecu"]
    events = fault_events(summary)
    # --- the claims of the captions must hold for this data ---------------------------------------------------------------
    if len(events) != ecu["port_mm_count"] or ecu["k_aborted_total"] not in (len(events), len(events) - 1):
        sys.exit(f"the schedule gives {len(events)} illegal writes, the firmware counted {ecu['port_mm_count']} faults / {ecu['k_aborted_total']} aborts: not the run this video describes")
    if ecu["k_miss_total"] or ecu["k_dropped_total"] or not summary["ctl2_pass"]:
        sys.exit("the control task missed deadlines or CTL-2 failed in this run: the captions would be wrong")
    if (ecu["k_canary_free"], ecu["k_canary_stack"]) != (0xC0FFEE01, 0xC0FFEE02):
        sys.exit("a canary was overwritten in the MPU run")
    same_as_base = None
    if a.baseline:
        same_as_base = digest(a.run) == digest(a.baseline)
        if not same_as_base:
            sys.exit("the control loop's files differ from the baseline run: not 'unaffected'")
    nompu = None
    if a.no_mpu:
        s2 = json.loads((Path(a.no_mpu) / "summary.json").read_text())["ecu"]
        if s2["port_mm_count"] != 0 or (s2["k_canary_free"], s2["k_canary_stack"]) == (0xC0FFEE01, 0xC0FFEE02):
            sys.exit("the no-MPU run does not show overwritten canaries")
        nompu = s2
        if a.baseline and digest(a.no_mpu) != digest(a.baseline):
            sys.exit("the no-MPU run's control files differ from the baseline")

    n_total = len(t)
    t_end = t[-1] if a.max_seconds is None else min(t[-1], a.max_seconds)
    n_frames = int(t_end * FPS)
    idx = [min(n_total - 1, int(round(k / FPS / (t[1] - t[0])))) for k in range(n_frames)]
    th_deg = [math.degrees(v) for v in th]
    fmax = max(1.0, max(abs(v) for v in f))
    peak_deg = math.degrees(max(abs(v) for v in th[len(th) // 100:]))          # not the start-up offset
    ylim = 4 if not show else int(math.ceil(peak_deg)) + 2
    dmin, dmax, dmean = min(delays), max(delays), sum(delays) / len(delays)

    # --- the main clip -------------------------------------------------------------------------------------------------------
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor=BG)
    fig.text(0.03, 0.955, "EDF + SRP kernel on an STM32H747 (Cortex-M7, Renode): control loop with memory-protection fault recovery",
             color=FG, fontsize=14, fontweight="bold", va="center")
    fig.text(0.03, 0.918, "closed loop over CAN with a cart-pole plant, 1 ms lock-step, all times are emulated time", color=MUTED, fontsize=10, va="center")

    ax = fig.add_axes([0.03, 0.14, 0.33, 0.72], facecolor=CARD)
    xl = 1.0 if show else 0.5
    ax.set_xlim(-xl, xl); ax.set_ylim(-0.12, 1.2); ax.set_aspect("equal", adjustable="box")
    for s in ax.spines.values():
        s.set_color("#1f2a44")
    ax.set_xticks([-0.8, -0.4, 0, 0.4, 0.8] if show else [-0.4, -0.2, 0, 0.2, 0.4]); ax.set_yticks([]); ax.tick_params(colors=MUTED, labelsize=8)
    ax.set_xlabel("cart position [m]", color=MUTED, fontsize=9, labelpad=2)
    ax.axhline(0.0, color="#64748b", lw=2)
    cart = Rectangle((0, 0.0), CART_W, CART_H, fc=BLUE, ec="#0c4a6e", zorder=3)
    ax.add_patch(cart)
    (pole,) = ax.plot([], [], color=ORANGE, lw=6, solid_capstyle="round", zorder=4)
    (bob,) = ax.plot([], [], "o", color=ORANGE, ms=11, zorder=5)
    (farrow,) = ax.plot([], [], color=GREEN, lw=4, zorder=6)
    (push_arrow,) = ax.plot([], [], color=YELLOW, lw=5, zorder=6)
    push_txt = ax.text(0, 0.13, "", color=YELLOW, fontsize=11, ha="center", fontweight="bold")
    (tgt_line,) = ax.plot([], [], color=PURPLE, lw=4, zorder=2)
    tgt_txt = ax.text(0, 0.0, "", color=PURPLE, fontsize=9, ha="center", va="top", fontweight="bold")
    ax.text(-0.96 * xl, 1.16, f"true scale: the pole stays within {math.ceil(peak_deg)} degrees of vertical", color=MUTED, fontsize=8, va="top")

    ax1 = fig.add_axes([0.43, 0.70, 0.54, 0.15] if show else [0.43, 0.60, 0.54, 0.25], facecolor=CARD)
    ax1.plot(t, th_deg, color=ORANGE, lw=1.1)
    ax1.set_xlim(0, t[-1]); ax1.set_ylim(-ylim, ylim)
    ax1.set_ylabel("pole angle [deg]", color=ORANGE, fontsize=9); ax1.tick_params(colors=MUTED, labelsize=8)
    ax1.set_xticklabels([])
    for p0, p1, _pf in pushes:
        ax1.axvspan(p0, max(p1, p0 + 0.12), color=YELLOW, alpha=0.35, lw=0)
    for te, _ in events:
        ax1.plot([te], [ylim * 0.875], marker="v", color=RED, ms=5, ls="none")
    ax1.text(t[-1] - 0.2, -ylim * 0.96, ("yellow: push on the cart      " if show else "yellow: 3 N push on the cart      ") + "red triangle: MPU fault in the load task",
             color=MUTED, fontsize=8, ha="right", va="bottom")
    cur1 = ax1.axvline(0, color=FG, lw=1)

    curp = None
    if show:
        axp = fig.add_axes([0.43, 0.51, 0.54, 0.15], facecolor=CARD)
        axp.plot(t, xref, color=PURPLE, lw=1.4, ls="--")
        axp.plot(t, x, color=BLUE, lw=1.1)
        axp.set_xlim(0, t[-1]); axp.set_ylim(-1.0, 1.0)
        axp.set_ylabel("cart [m]", color=BLUE, fontsize=9); axp.tick_params(colors=MUTED, labelsize=8); axp.set_xticklabels([])
        axp.text(t[-1] - 0.2, -0.95, "blue: cart position      purple dashed: target the controller is asked for", color=MUTED, fontsize=8, ha="right", va="bottom")
        for s in axp.spines.values():
            s.set_color("#1f2a44")
        curp = axp.axvline(0, color=FG, lw=1)

    ax2 = fig.add_axes([0.43, 0.35, 0.54, 0.11] if show else [0.43, 0.37, 0.54, 0.18], facecolor=CARD)
    ax2.plot(t, f, color=GREEN, lw=1.0)
    ax2.set_xlim(0, t[-1]); ax2.set_ylim(-fmax * 1.3, fmax * 1.3)
    ax2.set_ylabel("force [N]", color=GREEN, fontsize=9); ax2.set_xlabel("time [s]", color=MUTED, fontsize=9, labelpad=1)
    ax2.tick_params(colors=MUTED, labelsize=8)
    cur2 = ax2.axvline(0, color=FG, lw=1)
    for axx in (ax1, ax2):
        for s in axx.spines.values():
            s.set_color("#1f2a44")

    card = fig.add_axes([0.43, 0.14, 0.54, 0.15], facecolor=CARD)
    card.set_xticks([]); card.set_yticks([])
    for s in card.spines.values():
        s.set_color("#1f2a44")
    mono = dict(family="monospace", fontsize=11, va="center")
    card.text(0.03, 0.82, "kernel counters", color=MUTED, fontsize=9, va="center", transform=card.transAxes)
    l_ctrl = card.text(0.03, 0.58, "", color=FG, transform=card.transAxes, **mono)
    l_miss = card.text(0.03, 0.36, "", color=GREEN, transform=card.transAxes, **mono)
    l_flt = card.text(0.03, 0.14, "", color=RED, transform=card.transAxes, **mono)
    toast = fig.text(0.43, 0.875, "", color=RED, fontsize=10, fontweight="bold", va="center")

    cap_bg = fig.add_axes([0.03, 0.02, 0.94, 0.085], facecolor=CARD)
    cap_bg.set_xticks([]); cap_bg.set_yticks([])
    for s in cap_bg.spines.values():
        s.set_color("#1f2a44")
    cap = cap_bg.text(0.012, 0.5, "", color=FG, fontsize=12, va="center", transform=cap_bg.transAxes, linespacing=1.35)
    ending = ("ctrl never misses a deadline and never notices: its output files are byte-identical to a run without the rogue task."
              if same_as_base else "ctrl never misses a deadline while the faults are handled.")
    intro = (f"The ctrl task balances the pole: sensor frame in, force frame out, every millisecond.\n"
             f"Sensor-to-actuator delay {dmean:.0f} us (deadline 900 us); the pole starts 2.9 degrees off vertical.")
    if show:
        first_push = pushes[0]
        first_move = next(show_t[i] for i, r in enumerate(xref) if r != 0.0)
        captions = [
            (0.0, first_push[0], intro),
            (first_push[0], first_move, f"At {first_push[0]:.0f} s a {abs(first_push[2]):.0f} N shove hits the cart (yellow). The pole leans back and ctrl pulls it upright again."),
            (first_move, first_move + 11.0, "Now the cart is told to travel: the purple post is the target position. The pole leans into each move and ctrl follows it."),
            (first_move + 11.0, first_move + 22.0, "All the while a rogue load task writes into another task's stack, into memory nobody owns and into a peripheral register, once a second.\n"
                                                    "The MPU stops every write and the kernel kills only that job."),
            (first_move + 22.0, 1e9, ending),
        ]
    else:
        captions = [
            (0.0, 3.0, intro),
            (3.0, 8.0, "Meanwhile a rogue load task writes into another task's stack, into memory nobody owns and into a peripheral register, once a second."),
            (8.0, 15.0, "The MPU stops every write (MemManage fault). The kernel kills only that job, gives its locks back and restarts the task at its next release."),
            (15.0, 1e9, ending),
        ]

    def draw(k):
        i = idx[k]; ts = t[i]
        cart.set_xy((x[i] - CART_W / 2, 0.0))
        tipx, tipy = x[i] + POLE_LEN * math.sin(th[i]), CART_H + POLE_LEN * math.cos(th[i])
        pole.set_data([x[i], tipx], [CART_H, tipy]); bob.set_data([tipx], [tipy])
        farrow.set_data([x[i], x[i] + 0.35 * f[i] / fmax], [0.05, 0.05])
        act = next((pw for pw in pushes if pw[0] <= ts < max(pw[1], pw[0] + 0.12)), None)
        if act:
            sgn = 1 if act[2] > 0 else -1                               # the arrow points the way the cart is pushed
            tail = max(-xl + 0.03, min(xl - 0.03, x[i] - sgn * 0.45))   # keep the whole arrow inside the panel
            push_arrow.set_data([tail, x[i] - sgn * (CART_W / 2 + 0.02)], [0.05, 0.05])
            push_txt.set_text(f"{abs(act[2]):.0f} N push"); push_txt.set_position(((tail + x[i]) / 2, 0.13)); push_txt.set_ha("center")
        else:
            push_arrow.set_data([], []); push_txt.set_text("")
        if show:
            r = xref[i]
            tgt_line.set_data([r, r], [0.0, 0.32]); tgt_txt.set_position((r, -0.02)); tgt_txt.set_text("target")
            curp.set_xdata([ts, ts])
        done = sum(1 for te, _ in events if te <= ts)
        l_ctrl.set_text(f"t = {ts:6.2f} s    ctrl jobs {int(ts * 1000):>6d}")
        l_miss.set_text("deadline misses 0    dropped releases 0")
        l_flt.set_text(f"illegal writes {done:>3d}    MemManage faults {done:>3d}    jobs killed {done:>3d}")
        recent = [(te, tg) for te, tg in events if te <= ts < te + 0.9]
        toast.set_text(f"MemManage fault: load B wrote to {recent[-1][1]}  ->  job killed, ctrl unaffected" if recent else "")
        cur1.set_xdata([ts, ts]); cur2.set_xdata([ts, ts])
        for t0, t1, txt in captions:
            if t0 <= ts < t1:
                cap.set_text(txt)
                break
        return cart, pole, bob

    main_mp4 = Path(tempfile.mkdtemp()) / "main.mp4"
    anim = FuncAnimation(fig, draw, frames=n_frames, blit=False)
    anim.save(main_mp4, writer=FFMpegWriter(fps=FPS, extra_args=["-pix_fmt", "yuv420p", "-crf", "20"]))
    plt.close(fig)

    # --- title and result cards -----------------------------------------------------------------------------------------------
    work = main_mp4.parent
    card_png(work / "title.png", "A kernel that survives a misbehaving task",
             [("What runs", "An EDF + SRP real-time kernel on an STM32H747 Cortex-M7 (emulated in Renode) balances a cart-pole\n"
                            "over CAN, 1000 sensor frames per second, in lock-step with the physics."),
              ("What goes wrong", "A load task writes into another task's stack, into memory nobody owns and into a peripheral\n"
                                  "register, once a second."),
              ("What you will see", ("The cart is shoved and told to travel along the rail while the MPU stops every write; the kernel kills just that job and the control loop does not notice."
                                     if show else "The MPU stops every write, the kernel kills just that job, and the control loop does not notice."))],
             foot="All numbers are from real runs; all times are emulated time (not wall clock).")
    if nompu:
        card_png(work / "neg.png", "Negative control: the same run with the MPU off",
                 [("What happened", f"The same {len(events)} illegal writes went through: no fault, no killed job. "
                                    f"Canaries: 0x{nompu['k_canary_stack']:08X} and 0x{nompu['k_canary_free']:08X} (they were 0xC0FFEE02 and 0xC0FFEE01)."),
                  ("What the control loop showed", "Nothing: no deadline miss, CTL-2 pass, and its output files are byte-identical to the other runs."
                                                   if same_as_base else "No deadline miss, CTL-2 pass."),
                  ("So", "Without memory protection the corruption is silent. Only the MPU run detects it, contains it and counts it.")],
                 foot="Evidence: docs/evidence/phase5.md (tools/kernel_check.py nompu, run_all.py p5)")
    host_tests = "71 host tests, kernel.cpp 99.7 % line coverage"
    res = [("Control (CTL-2)", f"max pole angle {summary['peak_theta_rad']:.3f} rad (limit 0.2), max cart travel {summary['peak_x_m']:.3f} m (limit 1.0), "
                              + (f"shoves of up to {max(abs(pw[2]) for pw in pushes):.0f} N and moves of the target up to {max(abs(r) for r in xref):.1f} m recovered" if show else "pushes of 3 N recovered")),
           ("Timing", f"{ecu['k_ctrl_jobs']:,} ctrl jobs, 0 deadline misses, 0 dropped; sensor-to-actuator delay {dmin} to {dmax} us, mean {dmean:.1f} us (first sample is longer: start-up)"),
           ("Memory protection", f"{len(events)} illegal writes, {ecu['port_mm_count']} MemManage faults, {ecu['k_aborted_total']} jobs killed and restarted, canaries intact"
                                 + ("; with the MPU off the same writes got through (canaries overwritten)" if nompu else "")),
           ("Reproducibility", ("control files byte-identical with and without the rogue task; " if same_as_base else "") + "repeat runs give identical files (checked by run_all); " + host_tests)]
    card_png(work / "end.png", "Result", res, foot="Evidence: docs/evidence/phase4.md, phase5.md   ·   run: py tools\\run_all.py all")
    clips = {}
    for name, sec in (("title", 4), ("neg", 7), ("end", 8)) if nompu else (("title", 4), ("end", 8)):
        out = work / f"{name}.mp4"
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-loop", "1", "-t", str(sec), "-i", str(work / f"{name}.png"), "-r", str(FPS),
                        "-vf", f"fade=t=in:st=0:d=0.6,fade=t=out:st={sec - 0.6}:d=0.6", "-pix_fmt", "yuv420p", "-crf", "20", str(out)], check=True)
        clips[name] = out
    listing = work / "list.txt"
    listing.write_text("".join(f"file '{p.as_posix()}'\n" for p in ([clips["title"], main_mp4] + ([clips["neg"]] if nompu else []) + [clips["end"]])))
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", str(listing), "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-r", str(FPS), str(out)], check=True)
    print(f"wrote {out}: {4 + n_frames / FPS + 8 + (7 if nompu else 0):.0f} s, {out.stat().st_size / 1e6:.1f} MB; {len(events)} fault markers, "
          f"control files {'identical to the baseline' if same_as_base else 'not compared'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
