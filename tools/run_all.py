#!/usr/bin/env python3
"""One command per phase, any OS:   python tools/run_all.py phase0|can [--skip-build] [--renode PATH] [--nm PATH] [--ratio] [--write-evidence]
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("phase", nargs="?", default="phase0", choices=["phase0", "can"])
    ap.add_argument("--skip-build", action="store_true")
    ap.add_argument("--renode")
    ap.add_argument("--nm")
    ap.add_argument("--ratio", action="store_true")
    ap.add_argument("--write-evidence", action="store_true")
    a = ap.parse_args()
    {"phase0": phase0, "can": can}[a.phase](a)


if __name__ == "__main__":
    main()
