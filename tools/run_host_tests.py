#!/usr/bin/env python3
"""Build the kernel for the host, run its unit tests and check the line coverage (NFR-5: at least 90% of kernel/src).
Needs only g++ and gcov (MSYS2: C:\\msys64\\ucrt64\\bin). No CMake, no test framework to install.

    py tools\\run_host_tests.py                 build, run, coverage gate
    py tools\\run_host_tests.py --gate 95       another threshold
    py tools\\run_host_tests.py --no-coverage   just run the tests
    py tools\\run_host_tests.py --show          also list the lines that no test reaches

The library is compiled with the firmware's flags (-fno-exceptions -fno-rtti -Wall -Wextra -Werror), so a warning that
the ARM build would reject stops the host build too."""
import argparse
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build" / "host"
LIB_FLAGS = ["-std=c++17", "-Wall", "-Wextra", "-Werror", "-fno-exceptions", "-fno-rtti", "-I", str(ROOT / "kernel" / "include")]


def run(cmd, **kw):
    print("$ " + " ".join(str(c) for c in cmd), flush=True)
    return subprocess.run([str(c) for c in cmd], **kw)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gate", type=float, default=90.0)
    ap.add_argument("--no-coverage", action="store_true")
    ap.add_argument("--show", action="store_true", help="list uncovered lines")
    a = ap.parse_args(argv)
    cxx = shutil.which("g++") or shutil.which("c++")
    if not cxx:
        print("ERROR: g++ not found on PATH (MSYS2: C:\\msys64\\ucrt64\\bin).", file=sys.stderr)
        return 2
    gcov = shutil.which("gcov")
    if not a.no_coverage and not gcov:
        print("ERROR: gcov not found (it ships with g++); use --no-coverage to skip the gate.", file=sys.stderr)
        return 2
    shutil.rmtree(BUILD, ignore_errors=True)
    BUILD.mkdir(parents=True)
    cov = [] if a.no_coverage else ["--coverage", "-O0"]
    objs = []
    for name in ("kernel", "edf"):
        obj = BUILD / f"{name}.o"
        if run([cxx, *LIB_FLAGS, *cov, "-c", ROOT / "kernel" / "src" / f"{name}.cpp", "-o", obj]).returncode:
            return 1
        objs.append(obj)
    tests = sorted((ROOT / "tests" / "host").glob("*.cpp"))
    exe = BUILD / "unit_tests"
    if run([cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-O1", "-I", ROOT / "kernel" / "include", "-I", ROOT / "tests" / "host",
            *cov, *tests, *objs, "-o", exe]).returncode:
        return 1
    r = run([exe], cwd=ROOT)
    if r.returncode:
        print("HOST TESTS: FAILED")
        return 1
    if a.no_coverage:
        print("HOST TESTS: PASSED")
        return 0
    # coverage of kernel/src only: tests and system headers do not count
    total = hit = 0
    print(f"{'file':28s} {'lines':>6s} {'covered':>8s}")
    for name in ("kernel", "edf"):
        src = ROOT / "kernel" / "src" / f"{name}.cpp"
        g = subprocess.run([gcov, "-o", str(BUILD), str(src)], cwd=BUILD, capture_output=True, text=True)
        m = re.search(r"File '[^']*kernel[/\\]src[/\\]" + name + r"\.cpp'\s+Lines executed:([0-9.]+)% of (\d+)", g.stdout)
        if not m:
            print("ERROR: could not read the gcov report for", src.name, "\n" + g.stdout + g.stderr)
            return 1
        pct, n = float(m.group(1)), int(m.group(2))
        total += n
        hit += round(pct * n / 100)
        print(f"kernel/src/{name + '.cpp':17s} {n:>6d} {pct:>7.1f}%")
        if a.show:
            report = BUILD / f"{name}.cpp.gcov"
            if report.exists():
                missed = [ln.split(":")[1].strip() for ln in report.read_text(errors="replace").splitlines() if ln.lstrip().startswith("#####")]
                print("    not reached, lines:", ", ".join(missed) or "none")
    pct = 100.0 * hit / total
    print(f"{'total':28s} {total:>6d} {pct:>7.1f}%   gate {a.gate:.0f}%")
    ok = pct >= a.gate
    print("HOST TESTS: PASSED, coverage gate " + ("met" if ok else "NOT met"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
