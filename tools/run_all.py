#!/usr/bin/env python3
"""One command per phase, any OS:   python tools/run_all.py phase0|can|p2|p4|p5|show|all [--skip-build] [--renode PATH] [--nm PATH] [--ratio] [--write-evidence]
Replaces tools/run_all.sh (bash). Run it from anywhere; it works from the repository root."""
import argparse, shutil, subprocess, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def sh(cmd):
    print("$ " + " ".join(cmd), flush=True)
    r = subprocess.run(cmd, cwd=ROOT)
    if r.returncode:
        sys.exit(r.returncode)


def phase0(a):
    if a.skip_build:
        print("== build skipped (using the ELFs already in CM7/build and CM4/build)")
    else:
        if not shutil.which("cmake"):
            sys.exit("cmake not found. Install CMake and Ninja and put them on PATH, or rerun with --skip-build to test the ELFs you already built.")
        print("== build both cores")
        sh(["cmake", "--preset", "Debug"])
        sh(["cmake", "--build", "--preset", "Debug"])
    print("== phase 0 checks")
    cmd = [sys.executable, str(ROOT / "tools" / "phase0_check.py")]
    for flag in ("renode", "nm"):
        v = getattr(a, flag)
        if v:
            cmd += [f"--{flag}", v]
    if a.ratio:
        cmd.append("--ratio")
    if a.write_evidence:
        cmd.append("--write-evidence")
    sh(cmd)


def can(a):
    """The CAN link without Linux: needs the P1.7 CAN probe in the M7 firmware (see docs / p1_7_can_probe.patch)."""
    if not a.skip_build:
        if not shutil.which("cmake"):
            sys.exit("cmake not found; install CMake and Ninja or use --skip-build.")
        sh(["cmake", "--preset", "Debug"])
        sh(["cmake", "--build", "--preset", "Debug"])
    cmd = [sys.executable, str(ROOT / "tools" / "can_gateway_selftest.py")]
    for flag in ("renode", "nm"):
        v = getattr(a, flag)
        if v:
            cmd += [f"--{flag}", v]
    sh(cmd)


def p2(a):
    """Phase 2 on the target: host tests, build both cores, then the FPU / negative-control / EDF-order checks in Renode."""
    print("== kernel host tests")
    sh([sys.executable, str(ROOT / "tools" / "run_host_tests.py")])
    if not a.skip_build:
        if not shutil.which("cmake"):
            sys.exit("cmake not found; install CMake and Ninja or use --skip-build.")
        sh(["cmake", "--preset", "Debug"])
        sh(["cmake", "--build", "--preset", "Debug"])
    print("== kernel on the M7 in Renode")
    cmd = [sys.executable, str(ROOT / "tools" / "kernel_check.py"), "p2"]
    for flag in ("renode", "nm"):
        v = getattr(a, flag)
        if v:
            cmd += [f"--{flag}", v]
    if a.write_evidence:
        cmd.append("--write-evidence")
    sh(cmd)


def p4(a):
    """Phase 4: the closed loop (Python plant, CAN gateway, lock-step) with the control task running under the kernel.
    Builds, then runs the bridge twice with the same seed and compares the output files (AC-5), with the background CAN traffic on."""
    if not a.skip_build:
        if not shutil.which("cmake"):
            sys.exit("cmake not found; install CMake and Ninja or use --skip-build.")
        sh(["cmake", "--preset", "Debug"])
        sh(["cmake", "--build", "--preset", "Debug"])
    cmd = [sys.executable, "-m", "sim.bridge", "--ecu", "renode", "--kernel", "3", "--background", "--warmup-samples", "3",
           "--seconds", str(a.seconds), "--repeat", "2", "--out", str(ROOT / "build" / "phase4")]
    for flag in ("renode", "nm"):
        v = getattr(a, flag)
        if v:
            cmd += [f"--{flag}", v]
    sh(cmd)


def p5(a):
    """Phase 5: memory protection and fault recovery. Host tests (fault handling in the kernel), build, the on-target checks (MPU on:
    every illegal write faults; MPU off: the negative control), then the whole closed loop twice with a misbehaving load task (the control
    loop must not notice: CTL-2, delay, no misses; the output files must be byte-identical), and once without the MPU as the negative control."""
    print("== kernel host tests")
    sh([sys.executable, str(ROOT / "tools" / "run_host_tests.py")])
    if not a.skip_build:
        if not shutil.which("cmake"):
            sys.exit("cmake not found; install CMake and Ninja or use --skip-build.")
        sh(["cmake", "--preset", "Debug"])
        sh(["cmake", "--build", "--preset", "Debug"])
    tools = []
    for flag in ("renode", "nm"):
        v = getattr(a, flag)
        if v:
            tools += [f"--{flag}", v]
    print("== memory protection on the M7 in Renode")
    for what in ("mpu", "nompu"):
        sh([sys.executable, str(ROOT / "tools" / "kernel_check.py"), what] + tools)
    print("== closed loop, MPU on, load B writes outside its memory once a second")
    base = [sys.executable, "-m", "sim.bridge", "--ecu", "renode", "--kernel", "3", "--background", "--warmup-samples", "3",
            "--seconds", str(a.seconds), "--inject-faults"]
    sh(base + ["--mpu", "--repeat", "2", "--out", str(ROOT / "build" / "phase5")] + tools)
    print("== negative control: the same misbehaviour without the MPU")
    sh(base + ["--out", str(ROOT / "build" / "phase5_nompu")] + tools)


def show(a):
    """The show profile (scripted shoves in both directions, a cart target that travels along the rail; sim/show.py) through the kernel:
    once as it is, once with the MPU on and load B writing outside its memory (twice, to check the files repeat), once with the same writes and no MPU.
    The control loop must not notice the misbehaving task, so its files must be byte-identical in all three. --seconds 60 plays the whole profile."""
    import hashlib
    if not a.skip_build:
        if not shutil.which("cmake"):
            sys.exit("cmake not found; install CMake and Ninja or use --skip-build.")
        sh(["cmake", "--preset", "Debug"])
        sh(["cmake", "--build", "--preset", "Debug"])
    tools = []
    for flag in ("renode", "nm"):
        v = getattr(a, flag)
        if v:
            tools += [f"--{flag}", v]
    base = [sys.executable, "-m", "sim.bridge", "--ecu", "renode", "--kernel", "3", "--background", "--warmup-samples", "3", "--show", "--seconds", str(a.seconds)]
    out = ROOT / "build" / "show"
    print("== show profile, as it is")
    sh(base + ["--out", str(out / "base")] + tools)
    print("== show profile, MPU on, load B writes outside its memory once a second")
    sh(base + ["--mpu", "--inject-faults", "--repeat", "2", "--out", str(out / "mpu")] + tools)
    print("== show profile, negative control: the same writes without the MPU")
    sh(base + ["--inject-faults", "--out", str(out / "nompu")] + tools)
    runs = {"base": out / "base", "MPU on, faults": out / "mpu" / "run1", "MPU off, faults": out / "nompu"}
    files = ("bridge.csv", "delay.csv", "plant.csv", "can_trace.csv", "show.csv")
    digest = {k: {f: hashlib.sha256((d / f).read_bytes()).hexdigest() for f in files} for k, d in runs.items()}
    print("== the control loop must not notice (sha256, first 12 digits)")
    print(f"  {'':14s}" + "".join(f"{k:18s}" for k in runs))
    same = True
    for f in files:
        row = [digest[k][f] for k in runs]
        same &= len(set(row)) == 1
        print(f"  {f:14s}" + "".join(f"{h[:12]:18s}" for h in row) + ("identical" if len(set(row)) == 1 else "DIFFERENT"))
    if not same:
        sys.exit("SHOW: FAILED, the control loop's files differ between the runs")
    print("SHOW: PASS, identical control files with and without the misbehaving task")


def all_phases(a):
    """Everything that does not need the CAN probe firmware or CoppeliaSim, in one go: the Python tests of the tools, then Phase 2 (kernel on the M7),
    Phase 4 (closed loop under the kernel) and Phase 5 (memory protection). Builds once. Stops at the first failure."""
    print("== python tests of the tools (adapter, renderer, bridge checks)")
    sh([sys.executable, "-m", "pytest", "-q"])
    print("== phase 2")
    p2(a)
    rest = argparse.Namespace(**vars(a))
    rest.skip_build = True                                    # p2 has just built the firmware
    print("== phase 4")
    p4(rest)
    print("== phase 5")
    p5(rest)
    print("== show profile")
    show(rest)
    print("\nALL PHASES PASSED: tests, Phase 2 (FPU, EDF order), Phase 4 (closed loop, deterministic), Phase 5 (MPU fault recovery), show profile (pushes and moving target)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("phase", nargs="?", default="phase0", choices=["phase0", "can", "p2", "p4", "p5", "show", "all"])
    ap.add_argument("--skip-build", action="store_true")
    ap.add_argument("--renode")
    ap.add_argument("--nm")
    ap.add_argument("--ratio", action="store_true")
    ap.add_argument("--write-evidence", action="store_true")
    ap.add_argument("--seconds", type=float, default=20.0, help="p4/p5/show: emulated seconds per run (default 20; the whole show profile is 60)")
    a = ap.parse_args()
    {"phase0": phase0, "can": can, "p2": p2, "p4": p4, "p5": p5, "show": show, "all": all_phases}[a.phase](a)


if __name__ == "__main__":
    main()
