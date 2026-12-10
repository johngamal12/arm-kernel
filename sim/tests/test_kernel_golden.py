"""KRN-1 to KRN-10, KRN-13, T-02, T-05 to T-08 (AC-2): the C++ kernel against the independent Python reference scheduler.
The kernel (compiled for the host, driven by a fake CPU) and tools/sched_tools.py (a 1 us simulator written separately) are
given the same task sets. Every segment, miss, fault and statistic must be identical. Skipped without a host C++ compiler."""
import os
import pathlib
import shutil
import subprocess
import tempfile

import pytest

from tools import sched_tools as st

ROOT = pathlib.Path(__file__).resolve().parent.parent.parent
_RUNNER = {}


def _runner():
    if "exe" in _RUNNER:
        return _RUNNER["exe"]
    cxx = shutil.which("g++") or shutil.which("c++") or shutil.which("clang++")
    if not cxx:
        pytest.skip("no host C++ compiler on PATH (g++, c++ or clang++)")
    out = pathlib.Path(tempfile.mkdtemp(prefix="kernel_golden_"))
    exe = str(out / ("scenario_runner.exe" if os.name == "nt" else "scenario_runner"))
    cmd = [cxx, "-std=c++17", "-O1", f"-I{ROOT / 'kernel' / 'include'}", f"-I{ROOT / 'tests' / 'host'}",
           str(ROOT / "kernel" / "src" / "kernel.cpp"), str(ROOT / "kernel" / "src" / "edf.cpp"),
           str(ROOT / "tests" / "host" / "tools" / "scenario_runner.cpp"), "-o", exe]
    r = subprocess.run(cmd, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    _RUNNER["exe"] = exe
    return exe


def run_cpp(sc, *flags):
    r = subprocess.run([_runner(), *flags], input=sc.to_text(), capture_output=True, text=True, check=True)
    out, stats = st.Result(), {}
    for line in r.stdout.splitlines():
        p = line.split()
        if p[0] == "admission":
            out.admission = int(p[1])
        elif p[0] == "seg":
            out.segments.append(tuple(map(int, p[1:5])))
        elif p[0] == "miss":
            out.misses.append(tuple(map(int, p[1:6])))
        elif p[0] == "fault":
            out.faults.append(tuple(map(int, p[1:5])))
        elif p[0] == "stat":
            stats[int(p[1])] = tuple(map(int, p[2:7]))
        elif p[0] == "mode":
            out.mode = int(p[1])
        elif p[0] == "violations":
            out.violations = int(p[1])
    out.stats = [stats[i] for i in sorted(stats)]
    return out


FAULT_LOG_CAP, MISS_LOG_CAP = 32, 64                      # the kernel's fixed-size logs (kFaultLogCap, kMissLogCap)


def compare(sc, label, *flags):
    py, cpp = st.simulate(sc), run_cpp(sc, *flags)
    py.faults, py.misses = py.faults[:FAULT_LOG_CAP], py.misses[:MISS_LOG_CAP]       # the reference keeps everything
    for field in ("admission", "segments", "misses", "faults", "stats", "mode", "violations"):
        a, b = getattr(py, field), getattr(cpp, field)
        if a != b:
            if isinstance(a, list):
                first = next((i for i, (x, y) in enumerate(zip(a, b)) if x != y), min(len(a), len(b)))
                detail = f"first difference at index {first}: python {a[first:first + 2]} C++ {b[first:first + 2]} (lengths {len(a)} / {len(b)})"
            else:
                detail = f"python {a} C++ {b}"
            raise AssertionError(f"{label}: {field} differs: {detail}\n--- scenario ---\n{sc.to_text()}")
    return py


# ------------------------------------------------------------------------------------------------ the roadmap's sets
def test_roadmap_sets_agree_with_the_reference():
    for stress in (False, True):
        for policy in ("EDF", "RM"):
            compare(st.roadmap_set(stress, policy, 60_000), f"roadmap set stress={stress} {policy}")


def test_golden_first_20_ms_of_the_nominal_set():
    r = compare(st.roadmap_set(False, "EDF", 20_000), "nominal, 20 ms")
    # all four are released at 0: ctrl (deadline 1000), loadA (2500), loadB (4000), tlm (10000) run in that order,
    # except that ctrl's second job (deadline 2000) preempts loadB at 1000
    assert r.segments[:5] == [(0, 100, 0, 1), (100, 400, 1, 1), (400, 1000, 2, 1), (1000, 1100, 0, 2), (1100, 1300, 2, 1)]


def test_edf_versus_rm_on_the_stress_set_over_ten_hyperperiods():
    edf = compare(st.roadmap_set(True, "EDF", 200_000), "stress EDF")
    rm = compare(st.roadmap_set(True, "RM", 200_000), "stress RM")
    assert [s[3] for s in edf.stats] == [0, 0, 0, 0]
    assert [s[3] for s in rm.stats] == [0, 0, 0, 10]
    assert {m[3] for m in rm.misses} == {800}
    assert rm.stats[3][4] == 10_800 == st.rm_response_time(st.roadmap_set(True).tasks, 3)


def test_blocking_probe_agrees():
    sc = st.roadmap_set(False, "EDF", 3_000)
    for i in range(3):
        sc.tasks[i].offset = 100
    r = compare(sc, "blocking probe")
    assert r.stats[0][4] == 200 <= 250


def test_three_periodic_tasks_run_in_edf_order():          # P2.11: periods 2, 3 and 5 ms
    sc = st.Scenario("EDF", 50_000, [st.TaskDef(2000, 2000, 400, 0, 400), st.TaskDef(3000, 3000, 600, 0, 600),
                                      st.TaskDef(5000, 5000, 900, 0, 900)], [])
    r = compare(sc, "2/3/5 ms")
    assert all(s[3] == 0 for s in r.stats)
    # at 0 all three are released: deadlines 2000, 3000, 5000 -> task 0, 1, 2 in that order
    assert [s[2] for s in r.segments[:3]] == [0, 1, 2]
    # EDF: at t = 2000 task 0 (deadline 4000) goes before task 2 (deadline 5000) and task 1 (deadline 6000 at t = 3000)
    starts = {(s[2], s[3]): s[0] for s in r.segments}
    assert starts[(0, 2)] == 2000


def test_a_set_the_admission_test_rejects_is_rejected_by_both():
    sc = st.roadmap_set(True, "EDF", 1_000)
    sc.tasks[1].budget = sc.tasks[1].work = 1000
    py, cpp = st.simulate(sc), run_cpp(sc)
    assert py.admission == cpp.admission == st.NOT_SCHEDULABLE


# ------------------------------------------------------------------------------------------------ random sets
SEEDS = range(150)


def test_random_task_sets_agree_with_the_reference():
    ran = 0
    seen = dict(aborted=0, dropped=0, late_continue=0, late_skip_next=0, abort_at_deadline=0, hi_overrun_fault=0,
                hi_miss_fault=0, degraded_runs=0, with_resources=0, with_offsets=0, rm_runs=0)
    for seed in SEEDS:
        sc = st.random_scenario(seed)
        r = compare(sc, f"random seed {seed}")
        assert r.violations == 0
        if r.admission != 0:
            continue
        ran += 1
        seen["aborted"] += sum(s[2] for s in r.stats)
        seen["dropped"] += sum(s[1] for s in r.stats)
        seen["late_continue"] += sum(m[4] == st.CONT for m in r.misses)
        seen["late_skip_next"] += sum(m[4] == st.SKIP for m in r.misses)
        seen["abort_at_deadline"] += sum(m[4] == st.ABORT for m in r.misses)
        seen["hi_overrun_fault"] += sum(f[1] == 5 for f in r.faults)
        seen["hi_miss_fault"] += sum(f[1] == 3 for f in r.faults)
        seen["degraded_runs"] += r.mode
        seen["with_resources"] += bool(sc.resources)
        seen["with_offsets"] += any(t.offset for t in sc.tasks)
        seen["rm_runs"] += sc.policy == "RM"
    assert ran >= 100, f"only {ran} of {len(SEEDS)} generated sets were admitted"
    # the comparison is only worth something if the generated sets exercise the interesting paths
    for key, value in seen.items():
        assert value > 0, f"the random sets never exercised: {key}"


def test_jumping_between_events_and_dispatching_lazily_give_the_same_results_on_random_sets():
    for seed in range(100, 120):
        sc = st.random_scenario(seed, 20_000)
        step = run_cpp(sc)
        for flags in (("--jump",), ("--always",), ("--jump", "--always")):
            other = run_cpp(sc, *flags)
            assert (step.segments, step.misses, step.faults, step.stats) == (other.segments, other.misses, other.faults, other.stats), \
                f"seed {seed} flags {flags}\n{sc.to_text()}"
