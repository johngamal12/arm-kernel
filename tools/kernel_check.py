#!/usr/bin/env python3
"""On-target checks of the kernel port in Renode (P2.9, P2.12). One ELF serves every variant: the selector word at
0x24000000 (kernel/port/m7/kport.h) is written after the ELF is loaded, so there is no rebuild between runs.

    py tools\\kernel_check.py p2 --renode C:\\renode\\renode.exe        all three variants below
    py tools\\kernel_check.py fpu | nofp | edf  [--run-s 0.3]
    py tools\\kernel_check.py mpu | nompu  [--run-s 3.2]      (Phase 5: memory protection and fault recovery)
    add --write-evidence to write docs/evidence/phase2.md

  fpu    two tasks keep all 32 FPU registers live across ~600 preemptions: the number of changed registers must be 0
  nofp   the negative control: PendSV does not save s16-s31, so the same test must report errors above 0 (a test that cannot
         fail proves nothing)
  mpu    the control demo with the MPU on and load B misbehaving (a write into another task's stack, into unowned memory, into a
         peripheral register, once a second): every write must fault, the kernel kills only that job, nothing else is disturbed
  nompu  the negative control: the same misbehaviour with the MPU off; the writes must succeed (canaries overwritten, no fault)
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
MPU_FLAG, INJECT_FLAG = 0x200, 0x400                          # kernel/port/m7/kport.h
CANARY_FREE, CANARY_STACK = 0xC0FFEE01, 0xC0FFEE02            # kernel/port/m7/demos.cpp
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


MPU_NAMES = ("g_port_status", "g_port_mpu", "g_port_mm_count", "g_port_mm_task", "g_port_mm_addr", "g_port_mm_pc", "g_port_mm_cfsr",
             "g_k_canary_free", "g_k_canary_stack", "g_k_loadA_jobs", "g_k_loadB_jobs", "g_k_loadB_seq", "g_k_tlm_jobs", "g_k_srp_errors",
             "g_k_miss_total")
MM_LOG_WORDS = 8 * 4                                          # g_port_mm_log[8][4]: task, address, pc, MMFSR


def check_mpu(renode, nm, run_s, negative):
    syms = symbols(nm, MPU_NAMES + ("g_port_mm_log",))
    sel = MAGIC | 3 | INJECT_FLAG | (0 if negative else MPU_FLAG)
    addrs = [syms[n] for n in MPU_NAMES] + [syms["g_port_mm_log"] + 4 * i for i in range(MM_LOG_WORDS)]
    raw = run_target(renode, sel, run_s, addrs)
    v = dict(zip(MPU_NAMES, raw))
    log = [tuple(raw[len(MPU_NAMES) + 4 * i: len(MPU_NAMES) + 4 * i + 4]) for i in range(8)]
    status = v["g_port_status"] if v["g_port_status"] < 2**31 else v["g_port_status"] - 2**32
    n_expected = int(run_s * 1e6 / 4000)                       # load B jobs started
    inj = len([k for k in range(50, v["g_k_loadB_seq"] + 1, 250)])
    canaries_ok = v["g_k_canary_free"] == CANARY_FREE and v["g_k_canary_stack"] == CANARY_STACK
    detail = (f"kernel status {status}, MPU {'on' if v['g_port_mpu'] else 'off'}, illegal accesses attempted {inj}, MemManage faults {v['g_port_mm_count']}, "
              f"canaries {'intact' if canaries_ok else 'OVERWRITTEN'}, jobs A {v['g_k_loadA_jobs']} B {v['g_k_loadB_jobs']} (started {v['g_k_loadB_seq']}) tlm {v['g_k_tlm_jobs']}, "
              f"misses {v['g_k_miss_total']}, SRP errors {v['g_k_srp_errors']}")
    if negative:
        ok = status == 0 and not v["g_port_mpu"] and v["g_port_mm_count"] == 0 and inj >= 3 and not canaries_ok
        return ok, "negative control (MPU off, same misbehaviour): " + detail + ("" if ok else "  <- the writes must succeed here, otherwise the check is blind")
    problems = []
    if status != 0:
        problems.append(f"kernel status {status}")
    if not v["g_port_mpu"]:
        problems.append("the MPU did not start")
    if inj < 3:
        problems.append(f"only {inj} illegal accesses were attempted, run longer")
    if v["g_port_mm_count"] != inj:
        problems.append(f"{v['g_port_mm_count']} faults for {inj} illegal accesses")
    if not canaries_ok:
        problems.append("a canary was overwritten: an illegal write got through")
    lost = v["g_k_loadB_seq"] - v["g_k_loadB_jobs"]                    # started but not finished: the killed jobs (+1 if one is running at the end)
    if not (inj <= lost <= inj + 1):
        problems.append(f"load B started {v['g_k_loadB_seq']} jobs and finished {v['g_k_loadB_jobs']}: {lost} lost for {inj} faults")
    if v["g_k_miss_total"] != 0 or v["g_k_srp_errors"] != 0:
        problems.append("the other tasks were disturbed (deadline misses or SRP errors)")
    if abs(v["g_k_loadA_jobs"] - int(run_s * 1e6 / 2500)) > 3 or abs(v["g_k_tlm_jobs"] - int(run_s * 1e6 / 10000)) > 2:
        problems.append("load A / telemetry job counts are off: the faulting task disturbed them")
    if v["g_k_loadB_jobs"] < 0.9 * n_expected:
        problems.append("load B did not restart after its faults")
    tasks = {r[0] for r in log[:min(v["g_port_mm_count"], 8)]}
    if tasks - {2}:
        problems.append(f"faults were attributed to tasks {sorted(tasks)}, only load B (2) misbehaves")
    shown = "; ".join(f"task {r[0]} addr 0x{r[1]:08x} pc 0x{r[2]:08x} MMFSR 0x{r[3]:02x}" for r in log[:min(v["g_port_mm_count"], 3)])
    return not problems, "memory protection: " + detail + (f". Faults: {shown}" if shown else "") if not problems else "memory protection: " + "; ".join(problems) + ". " + detail


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("p2", "fpu", "nofp", "edf", "mpu", "nompu"))
    ap.add_argument("--renode")
    ap.add_argument("--nm")
    ap.add_argument("--run-s", type=float, default=None, help="emulated seconds per variant (default 0.3; 3.2 for mpu/nompu)")
    ap.add_argument("--write-evidence", action="store_true")
    a = ap.parse_args(argv)
    renode = p0.find_tool(a.renode, "RENODE", ["renode", "renode.exe"], "Pass --renode C:\\renode\\renode.exe.")
    nm = p0.find_tool(a.nm, "ARM_NM", ["arm-none-eabi-nm", "arm-none-eabi-nm.exe"], "Pass --nm or put the Arm toolchain on PATH.")
    todo = ("fpu", "nofp", "edf") if a.what == "p2" else (a.what,)
    run_s = a.run_s if a.run_s is not None else (3.2 if a.what in ("mpu", "nompu") else 0.3)
    results = []
    for w in todo:
        ok, detail = {"fpu": lambda: check_fpu(renode, nm, run_s, False), "nofp": lambda: check_fpu(renode, nm, run_s, True),
                      "edf": lambda: check_edf(renode, nm, run_s),
                      "mpu": lambda: check_mpu(renode, nm, run_s, False), "nompu": lambda: check_mpu(renode, nm, run_s, True)}[w]()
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
    print("KERNEL ON TARGET: " + ("ALL CHECKS PASSED" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
