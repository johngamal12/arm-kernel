#!/usr/bin/env python3
"""Reference scheduler for the kernel (KRN-1 to KRN-13): an independent, deliberately plain 1 us simulator of EDF or RM
with the Stack Resource Policy, budgets, deadline policies and the degraded mode. It is NOT the kernel; it is the
second, separately written implementation that the C++ kernel is compared against (sim/tests/test_kernel_golden.py).

    py tools\\sched_tools.py e1      EDF against RM on the roadmap's stress set over 10 hyperperiods (experiment E1, AC-2)

Rules (the same as the C++ kernel, SRS section 3.2):
  - jobs: periodic, released at offset + k*period, deadline = release + D, one job per task (a release that finds its
    predecessor unfinished is dropped), budget C enforced on running time
  - the earliest key (deadline for EDF, period for RM; ties lowest id) runs; it may START only if its level is above the
    system ceiling, otherwise the started job with the best key continues
  - at one instant: script events and completion first, then budget expiry, deadline checks, releases, then the dispatch
  - LO job over budget: aborted. HI job over budget or past its deadline: fault, degraded mode (LO tasks no longer released)
  - deadline policies: continue (miss logged when the job ends), skip (drop the next release), abort (kill at the deadline)
"""
import argparse
import random
import sys
from dataclasses import dataclass, field
from fractions import Fraction

CONT, SKIP, ABORT = 0, 1, 2
POLICY_CODE = {"cont": CONT, "skip": SKIP, "abort": ABORT}
NOT_SCHEDULABLE = -3


@dataclass
class TaskDef:
    period: int
    deadline: int
    budget: int
    offset: int
    work: int
    crit: str = "LO"                    # "HI" or "LO"
    policy: str = "cont"                # "cont", "skip", "abort"
    cs: list = field(default_factory=list)    # (resource, offset, length) by execution progress


@dataclass
class Scenario:
    policy: str = "EDF"                 # "EDF" or "RM"
    horizon: int = 0
    tasks: list = field(default_factory=list)
    resources: list = field(default_factory=list)   # each: [(task, cs_us), ...]

    def to_text(self):
        out = [f"policy {self.policy}", f"horizon {self.horizon}"]
        for t in self.tasks:
            line = f"task {t.period} {t.deadline} {t.budget} {t.offset} {t.work} {t.crit} {t.policy}"
            for r, o, l in t.cs:
                line += f" cs {r} {o} {l}"
            out.append(line)
        for users in self.resources:
            out.append("resource " + " ".join(f"{u}:{c}" for u, c in users))
        return "\n".join(out) + "\n"


@dataclass
class Result:
    admission: int = 0
    segments: list = field(default_factory=list)    # (start, end, task, job)
    misses: list = field(default_factory=list)      # (t, task, job, lateness, action)
    faults: list = field(default_factory=list)      # (t, code, task, count)
    stats: list = field(default_factory=list)       # per task: (completed, dropped, aborted, misses, max_response)
    mode: int = 0
    violations: int = 0


def ranks(keys):
    """level = 1 + number of DISTINCT larger keys."""
    return [1 + len({k for k in keys if k > keys[i]}) for i in range(len(keys))]


def baker_ok(tasks, resources):
    """SRS section 3.2, exact (Fractions). Always by deadline, also for the RM build."""
    n = len(tasks)
    order = sorted(range(n), key=lambda i: (tasks[i].deadline, i))
    dl = ranks([t.deadline for t in tasks])
    ceil = [max(dl[u] for u, _ in users) for users in resources]
    total = Fraction(0)
    for i in order:
        total += Fraction(tasks[i].budget, tasks[i].deadline)
        b = 0
        for r, users in enumerate(resources):
            if ceil[r] < dl[i]:
                continue
            for u, cs in users:
                if tasks[u].deadline > tasks[i].deadline:
                    b = max(b, cs)
        if total + Fraction(b, tasks[i].deadline) > 1:
            return False
    return True


def admit(sc):
    """The kernel's create_task / create_resource sequence: the test runs after every addition."""
    for k in range(1, len(sc.tasks) + 1):
        if not baker_ok(sc.tasks[:k], []):
            return NOT_SCHEDULABLE
    for k in range(1, len(sc.resources) + 1):
        if not baker_ok(sc.tasks, sc.resources[:k]):
            return NOT_SCHEDULABLE
    return 0


def simulate(sc):
    res = Result()
    res.admission = admit(sc)
    tasks, n = sc.tasks, len(sc.tasks)
    res.stats = [(0, 0, 0, 0, 0)] * n
    if res.admission != 0:
        return res
    edf = sc.policy == "EDF"
    level = ranks([t.deadline if edf else t.period for t in tasks])
    ceilings = [max(level[u] for u, _ in users) for users in sc.resources]
    users_of = [{u for u, _ in users} for users in sc.resources]

    S = [dict(state="wait", job=0, release=0, dl=0, started=False, checked=False, skip=False, overrun=False,
              budget=0, next_release=t.offset, progress=0, work=0, ev=[], completed=0, dropped=0, aborted=0,
              misses=0, max_resp=0, faults=0) for t in tasks]
    owner = [None] * len(sc.resources)
    stack = []                                   # (resource, owner, ceiling_after)
    st = {"running": None, "mode": 0, "viol": 0, "seg": None}
    faults, misses, segments = [], [], []

    def ceiling():
        return stack[-1][2] if stack else 0

    def close_seg(t):
        if st["seg"] and t > st["seg"][0]:
            segments.append((st["seg"][0], t, st["seg"][1], st["seg"][2]))
        st["seg"] = None

    def raise_fault(code, i, t):
        S[i]["faults"] += 1
        faults.append((t, code, i, S[i]["faults"]))

    def degrade():
        st["mode"] = 1

    def unwind(i):
        while stack and stack[-1][1] == i:
            owner[stack[-1][0]] = None
            stack.pop()

    def abort_job(i, t):
        unwind(i)
        s = S[i]
        s["state"], s["started"] = "wait", False
        s["aborted"] += 1
        if st["running"] == i:
            close_seg(t)
            st["running"] = None

    def release(i, nominal):
        s, td = S[i], tasks[i]
        if s["state"] in ("ready", "run"):
            s["skip"] = False
            s["dropped"] += 1
            return
        if st["mode"] == 1 and td.crit == "LO":
            s["dropped"] += 1
            return
        if s["skip"]:
            s["skip"] = False
            s["dropped"] += 1
            return
        s["job"] += 1
        s["release"], s["dl"] = nominal, nominal + td.deadline
        s["budget"] = td.budget
        s["started"] = s["checked"] = s["overrun"] = False
        s["state"] = "ready"
        s["progress"], s["work"] = 0, td.work
        ev = []
        for r, o, l in td.cs:
            ev.append((o, 1, r))
            ev.append((o + l, 0, r))
        s["ev"] = sorted(ev, key=lambda e: (e[0], e[1]))      # at equal progress: unlock (0) before lock (1)

    def on_deadline(i, t):
        s, td = S[i], tasks[i]
        s["checked"] = True
        s["misses"] += 1
        if td.crit == "HI":
            raise_fault(3, i, t)
            degrade()
        p = POLICY_CODE[td.policy]
        if p == SKIP:
            s["skip"] = True
        elif p == ABORT:
            misses.append((t, i, s["job"], t - s["dl"], ABORT))
            abort_job(i, t)

    def on_budget(i, t):
        S[i]["overrun"] = True
        if tasks[i].crit == "LO":
            abort_job(i, t)
        else:
            raise_fault(5, i, t)
            degrade()

    def advance(t):
        while True:
            cands = []
            r = st["running"]
            if r is not None and S[r]["state"] == "run" and not S[r]["overrun"] and S[r]["budget"] == 0:
                cands.append((t, 0, r))
            for i in range(n):
                s = S[i]
                if s["state"] in ("ready", "run") and not s["checked"] and s["dl"] <= t:
                    cands.append((s["dl"], 1, i))
                if s["next_release"] <= t:
                    cands.append((s["next_release"], 2, i))
            if not cands:
                return
            te, ty, i = min(cands)
            if ty == 0:
                on_budget(i, te)
            elif ty == 1:
                on_deadline(i, t)
            else:
                S[i]["next_release"] = te + tasks[i].period
                release(i, te)

    def task_done(i, t):
        s, td = S[i], tasks[i]
        if stack and stack[-1][1] == i:
            st["viol"] += 1
            unwind(i)
        resp = t - s["release"]
        s["max_resp"] = max(s["max_resp"], resp)
        if t > s["dl"]:
            misses.append((t, i, s["job"], t - s["dl"], POLICY_CODE[td.policy]))
        s["state"], s["started"] = "wait", False
        s["completed"] += 1
        close_seg(t)
        st["running"] = None

    def lock(i, r):
        if owner[r] is not None or i not in users_of[r]:
            st["viol"] += 1
            return
        stack.append((r, i, max(ceiling(), ceilings[r])))
        owner[r] = i

    def unlock(i, r):
        if not stack or stack[-1][0] != r or stack[-1][1] != i:
            st["viol"] += 1
            return
        owner[r] = None
        stack.pop()

    def pick():
        best = best_started = None
        bk = bsk = None
        for i in range(n):
            s = S[i]
            if s["state"] not in ("ready", "run"):
                continue
            key = (s["dl"] if edf else tasks[i].period, i)
            if bk is None or key < bk:
                best, bk = i, key
            if s["started"] and (bsk is None or key < bsk):
                best_started, bsk = i, key
        if best is None:
            return None
        if S[best]["started"] or level[best] > ceiling():
            return best
        return best_started if best_started is not None else best

    for t in range(sc.horizon):
        r = st["running"]
        if r is not None:
            s = S[r]
            while s["ev"] and s["ev"][0][0] == s["progress"]:
                _, is_lock, rid = s["ev"].pop(0)
                lock(r, rid) if is_lock else unlock(r, rid)
            if s["progress"] == s["work"]:
                task_done(r, t)
        advance(t)
        prev = st["running"]
        if prev is not None and S[prev]["state"] == "run":
            S[prev]["state"] = "ready"
        nx = pick()
        new_job = nx is not None and st["seg"] is not None and st["seg"][2] != S[nx]["job"]
        if nx != prev or new_job:
            close_seg(t)
        if nx is not None:
            S[nx]["started"] = True
            S[nx]["state"] = "run"
            if st["seg"] is None:
                st["seg"] = (t, nx, S[nx]["job"])
        st["running"] = nx
        if nx is not None:
            S[nx]["progress"] += 1
            S[nx]["budget"] = max(0, S[nx]["budget"] - 1)
    close_seg(sc.horizon)
    res.segments, res.misses, res.faults = segments, misses, faults
    res.stats = [(s["completed"], s["dropped"], s["aborted"], s["misses"], s["max_resp"]) for s in S]
    res.mode, res.violations = st["mode"], st["viol"]
    return res


# ----------------------------------------------------------------------------------------- scenario builders
def roadmap_set(stress, policy="EDF", horizon=200_000):
    """Roadmap section 5.4: ctrl 1000, loadA 2500, loadB 4000, tlm 10000. ctrl and tlm share resource 0 (20 us and 150 us)."""
    c = [100, 500 if stress else 300, 1400 if stress else 800, 3000 if stress else 1500]
    tasks = [TaskDef(1000, 1000, c[0], 0, c[0], "HI", cs=[(0, 10, 20)]),
             TaskDef(2500, 2500, c[1], 0, c[1]),
             TaskDef(4000, 4000, c[2], 0, c[2]),
             TaskDef(10000, 10000, c[3], 0, c[3], cs=[(0, 50, 150)])]
    return Scenario(policy, horizon, tasks, [[(0, 20), (3, 150)]])


PERIODS = [1000, 2000, 2500, 4000, 5000, 10000]       # all divide 10^9, so the kernel's fixed-point test is exact


def random_scenario(seed, horizon=30_000):
    """A seeded random task set with shared resources, offsets, overruns, mixed criticality and deadline policies."""
    rng = random.Random(seed)
    n = rng.randint(2, 5)
    target = rng.uniform(0.4, 1.0)                    # total C/D: high enough that RM misses and overruns hurt
    shape = [(rng.choice(PERIODS), rng.random() < 0.6, rng.uniform(0.5, 1.5)) for _ in range(n)]
    total_w = sum(w for _, _, w in shape)
    tasks = []
    for p, full_deadline, w in shape:
        d = p if full_deadline else p // 2
        c = max(10, int(d * target * w / total_w) // 10 * 10)
        work = c if rng.random() < 0.75 else rng.choice([c + 50, c + 200, c + 500, d + 100])   # the last one outlives the deadline
        tasks.append(TaskDef(p, d, c, rng.choice([0, 0, 100, 250, 500, 1000]), work,
                             rng.choice(["HI", "LO", "LO"]), rng.choice(["cont", "cont", "skip", "abort"])))
    resources = []
    for r in range(rng.choice([0, 1, 1, 2])):
        users = rng.sample(range(n), rng.randint(2, min(3, n)))
        decl = []
        for u in users:
            t = tasks[u]
            length = rng.randrange(10, max(20, t.work // 3), 10)
            length = min(length, t.work - 10)
            if length < 10:
                continue
            taken = [(o, o + l) for _, o, l in t.cs]
            for _ in range(10):                                   # a window that does not overlap the task's other windows
                off = rng.randrange(0, t.work - length + 1, 10)
                if all(off + length <= a or off >= b for a, b in taken):
                    t.cs.append((r, off, length))
                    decl.append((u, length))
                    break
        if len(decl) >= 1:
            resources.append(decl)
        else:
            resources.append([])
    resources = [u for u in resources if u]
    # renumber the resource ids in the scripts after dropping empty ones
    used = sorted({r for t in tasks for r, _, _ in t.cs})
    remap = {old: new for new, old in enumerate(used)}
    for t in tasks:
        t.cs = [(remap[r], o, l) for r, o, l in t.cs]
    sc = Scenario(rng.choice(["EDF", "EDF", "RM"]), horizon, tasks, [])
    by_res = {}
    for ti, t in enumerate(tasks):
        for r, o, l in t.cs:
            by_res.setdefault(r, {})
            by_res[r][ti] = max(by_res[r].get(ti, 0), l)
    sc.resources = [sorted(by_res[r].items()) for r in sorted(by_res) if len(by_res[r]) >= 1]
    return sc


# ----------------------------------------------------------------------------------------- analysis and E1
def rm_response_time(tasks, i):
    """Classic fixed-priority response time of task i (priority by period, ties by index); blocking ignored."""
    hp = [t for j, t in enumerate(tasks) if (t.period, j) < (tasks[i].period, i)]
    r = tasks[i].budget
    while True:
        nxt = tasks[i].budget + sum(-(-r // t.period) * t.budget for t in hp)
        if nxt == r:
            return r
        if nxt > 10 * tasks[i].period:
            return None
        r = nxt


def e1(horizon=200_000):
    print("E1: stress set (95% utilisation), 10 hyperperiods of 20 ms, emulated time")
    for pol in ("EDF", "RM"):
        r = simulate(roadmap_set(True, pol, horizon))
        late = [m for m in r.misses]
        print(f"  {pol}: deadline misses per task {[s[3] for s in r.stats]}, worst response per task {[s[4] for s in r.stats]} us")
        if late:
            print(f"      late jobs: {len(late)}, lateness {sorted({m[3] for m in late})} us")
    sc = roadmap_set(True)
    print("  RM response-time analysis, tlm:", rm_response_time(sc.tasks, 3), "us against its deadline of", sc.tasks[3].deadline, "us")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["e1"])
    ap.parse_args(argv)
    return e1()


if __name__ == "__main__":
    sys.exit(main())
