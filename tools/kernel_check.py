#!/usr/bin/env python3
"""On-target checks of the kernel port in Renode (P2.9, P2.12). One ELF serves every variant: the selector word at
0x24000000 (kernel/port/m7/kport.h) is written after the ELF is loaded, so there is no rebuild between runs.

    py tools\\kernel_check.py p2 --renode C:\\renode\\renode.exe        all three variants below
    py tools\\kernel_check.py fpu | nofp | edf  [--run-s 0.3]
    add --write-evidence to write docs/evidence/phase2.md

  fpu    two tasks keep all 32 FPU registers live across ~600 preemptions: the number of changed registers must be 0
  nofp   the negative control: PendSV does not save s16-s31, so the same test must report errors above 0 (a test that cannot
         fail proves nothing)
  edf    three periodic tasks; the order and times of the job starts must agree with the independent Python reference
         (tools/sched_tools.py) within a tolerance that covers the 100 us heartbeat and the switch overhead
"""
import argparse
import datetime
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import phase0_check as p0                                    # noqa: E402
import sched_tools as st                                     # noqa: E402

ROOT = p0.ROOT
M7_ELF = p0.M7_ELF
SELECT_ADDR, MAGIC, NOFP = 0x24000000, 0xD3A00000, 0x100
EDF_TOL_US = 400                                             # 100 us heartbeat + switch and ISR overhead of the on-target run
EDF_SET = [(6000, 6000, 1500, 1000), (8000, 3000, 1500, 1000), (12000, 12000, 2000, 1500)]   # period, deadline, budget, work (kernel/port/m7/demos.cpp)
LOG_CAP = 96


def symbols(nm, names):
    out = subprocess.run([nm, str(M7_ELF)], capture_output=True, text=True, check=True).stdout
    found = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] in names:
            found[parts[2]] = int(parts[0], 16)
    missing = [n for n in names if n not in found]
    if missing:
        p0.die(f"symbols {missing} not found in {M7_ELF.name}: is the kernel port built in (CM7 CMake option KERNEL_PORT, default ON)?")
    return found


def run_target(renode, selector, run_s, addrs):
    """Boot with the selector written, run run_s of emulated time, read 32-bit words. Retries when Renode's logger interleaves a line."""
    script = "include @platform/ecu.resc\n" + f"sysbus WriteDoubleWord 0x{SELECT_ADDR:08x} 0x{selector:08x}\n" \
        + f'emulation RunFor "{run_s}"\n' + "".join(f"sysbus ReadDoubleWord 0x{a:08x}\n" for a in addrs) + "quit\n"
    for attempt in range(1, 4):
        lines, _ = p0.run_renode(renode, script, "kernel_check.resc")
        vals = p0.monitor_values(lines)
        if len(vals) == len(addrs):
            return vals
        print(f"  attempt {attempt}: expected {len(addrs)} values, got {len(vals)} (log output interleaved); the run is deterministic, retrying")
    p0.die("could not read the register values from Renode's output")


COUNTERS = ("g_port_status", "g_port_switches", "g_fpu_errors", "g_fpu_jobs_a", "g_fpu_jobs_b")


def check_fpu(renode, nm, run_s, negative):
    syms = symbols(nm, COUNTERS)
    sel = MAGIC | 1 | (NOFP if negative else 0)
    v = dict(zip(COUNTERS, run_target(renode, sel, run_s, [syms[n] for n in COUNTERS])))
    status = v["g_port_status"] if v["g_port_status"] < 2**31 else v["g_port_status"] - 2**32
    sw, err, ja, jb = v["g_port_switches"], v["g_fpu_errors"], v["g_fpu_jobs_a"], v["g_fpu_jobs_b"]
    exp_a, exp_b = int(run_s / 0.008), int(run_s / 0.001)
    ran = status == 0 and abs(ja - exp_a) <= 2 and abs(jb - exp_b) <= 3 and sw >= exp_b
    detail = f"kernel status {status}, job counts A {ja} (expect ~{exp_a}) B {jb} (expect ~{exp_b}), context switches {sw}, changed FPU registers {err}"
    if negative:
        ok = ran and err > 0
        return ok, "negative control (s16-s31 not saved): " + detail + ("" if err > 0 else "  <- must be above 0, the test is blind")
    ok = ran and err == 0
    return ok, "FPU context across preemption: " + detail


def reference_starts(horizon_us):
    sc = st.Scenario("EDF", horizon_us, [st.TaskDef(p, d, c, 0, w) for p, d, c, w in EDF_SET])
    res = st.simulate(sc)
    first = {}
    for start, end, task, job in res.segments:                 # first segment of each job = when the job starts
        first.setdefault((task, job), (start, end))
    return sorted((s, t, j) for (t, j), (s, e) in first.items()), res


def check_edf(renode, nm, run_s):
    names = ("g_port_status", "g_ed_n", "g_ed_log", "g_ed_misses")
    syms = symbols(nm, names)
    addrs = [syms["g_port_status"], syms["g_ed_n"]] + [syms["g_ed_misses"] + 4 * i for i in range(3)] \
        + [syms["g_ed_log"] + 4 * k for k in range(LOG_CAP * 3)]
    v = run_target(renode, MAGIC | 2, run_s, addrs)
    status = v[0] if v[0] < 2**31 else v[0] - 2**32
    n, misses = min(v[1], LOG_CAP), v[2:5]
    log = [(v[5 + 3 * i], v[6 + 3 * i], v[7 + 3 * i]) for i in range(n)]       # task, start, end
    ref, res = reference_starts(int(run_s * 1e6) + 20000)
    log.sort(key=lambda r: (r[1], r[0]))
    problems = []
    if status != 0:
        problems.append(f"kernel status {status}")
    if n < 10:
        problems.append(f"only {n} jobs logged")
    if any(misses):
        problems.append(f"deadline misses on target {misses}")
    shown = min(n, len(ref))
    for i in range(shown):
        t_task, t_start, t_end = log[i]
        r_start, r_task, r_job = ref[i]
        if t_task != r_task:
            problems.append(f"job {i}: target started task {t_task} at {t_start}, the reference says task {r_task} at {r_start}")
            break
        if abs(t_start - r_start) > EDF_TOL_US:
            problems.append(f"job {i} (task {t_task}): target start {t_start} us, reference {r_start} us (tolerance {EDF_TOL_US})")
    worst = max((abs(log[i][1] - ref[i][0]) for i in range(shown)), default=0)
    detail = f"{shown} job starts compared, same order as the reference, worst start-time difference {worst} us (tolerance {EDF_TOL_US}), deadline misses on target {tuple(misses)}, reference misses {len(res.misses)}"
    return not problems, ("EDF order vs tools/sched_tools.py: " + detail) if not problems else "EDF order: " + "; ".join(problems)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("p2", "fpu", "nofp", "edf"))
    ap.add_argument("--renode")
    ap.add_argument("--nm")
    ap.add_argument("--run-s", type=float, default=0.3, help="emulated seconds per variant")
    ap.add_argument("--write-evidence", action="store_true")
    a = ap.parse_args(argv)
    renode = p0.find_tool(a.renode, "RENODE", ["renode", "renode.exe"], "Pass --renode C:\\renode\\renode.exe.")
    nm = p0.find_tool(a.nm, "ARM_NM", ["arm-none-eabi-nm", "arm-none-eabi-nm.exe"], "Pass --nm or put the Arm toolchain on PATH.")
    todo = ("fpu", "nofp", "edf") if a.what == "p2" else (a.what,)
    results = []
    for w in todo:
        ok, detail = {"fpu": lambda: check_fpu(renode, nm, a.run_s, False), "nofp": lambda: check_fpu(renode, nm, a.run_s, True),
                      "edf": lambda: check_edf(renode, nm, a.run_s)}[w]()
        results.append((w, ok, detail))
        print(f"{'PASS' if ok else 'FAIL'}  {w}: {detail}")
    ok = all(r[1] for r in results)
    if a.write_evidence:
        rows = "\n".join(f"| {w} | {'PASS' if k else 'FAIL'} | {d} |" for w, k, d in results)
        out = ROOT / "docs" / "evidence"
        out.mkdir(parents=True, exist_ok=True)
        (out / "phase2.md").write_text(f"# Phase 2 evidence: the kernel on the M7 in Renode\n\nGenerated by `tools/kernel_check.py p2 --write-evidence` on {datetime.date.today().isoformat()}.\n\n"
                                       f"| Variant | Result | Detail |\n|---|---|---|\n{rows}\n\nTime base: DWT cycle counter / 64 (Phase 0: 64 MHz); heartbeat: SysTick 10 kHz, so a release is noticed up to 100 us late.\n", encoding="utf-8")
        print("wrote docs/evidence/phase2.md")
    print("PHASE 2 ON TARGET: " + ("ALL CHECKS PASSED" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
