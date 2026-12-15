// A fake CPU for the kernel: runs job scripts in emulated microseconds and calls the kernel exactly as the port will.
//   1 script events of the running job (lock, unlock) and its completion
//   2 kernel.advance(t)       releases, deadline checks, budget expiry
//   3 kernel.schedule(t)      only when the kernel asked for it (take_resched), like PendSV
//   4 the running job executes
// Drive::Step does this every microsecond; Drive::Jump only at the instants where something can change. The two must
// give identical results: that checks next_event_us() and the reschedule requests.
#pragma once
#include <algorithm>
#include <cstdint>
#include <functional>
#include <vector>

#include "kernel/kernel.hpp"

namespace harness {

struct Cs { uint8_t res; uint32_t offset, length; };   // a critical section inside a job, by execution progress

struct TaskDef {
  rtk::TaskSpec spec;
  uint32_t work = 0;                                    // execution time of each job (us), including its critical sections
  std::vector<Cs> cs;
  std::function<uint32_t(uint32_t job)> work_of;        // optional: work of job number n (1-based), for overrun tests
  std::function<int64_t(uint32_t job)> fault_at;        // optional: progress (us) at which job n makes an illegal access (MPU fault); -1 = never
};

struct Scenario {
  rtk::Policy policy = rtk::Policy::Edf;
  std::vector<TaskDef> tasks;
  std::vector<std::vector<rtk::ResourceUser>> resources;
  uint64_t horizon_us = 0;
  bool enforce_start_rule = true;
};

struct Segment { uint64_t start, end; int task; uint32_t job; };

struct Stat { uint32_t completed = 0, dropped = 0, aborted = 0, misses = 0; uint64_t max_response = 0; };

struct Result {
  rtk::Err admission = rtk::Err::Ok;
  std::vector<Segment> segments;
  std::vector<rtk::MissRecord> misses;
  std::vector<rtk::FaultRecord> faults;
  std::vector<rtk::TraceRecord> trace;
  std::vector<Stat> stats;
  rtk::Mode mode = rtk::Mode::Normal;
  uint32_t violations = 0;
  std::vector<uint64_t> abort_times;                    // when the kernel killed a job
};

enum class Drive { Step, Jump };

inline bool operator==(const Segment& a, const Segment& b) { return a.start == b.start && a.end == b.end && a.task == b.task && a.job == b.job; }

namespace detail {

struct Ev { uint32_t progress; bool lock; uint8_t res; };

struct Job {
  bool active = false;
  uint32_t job_no = 0, work = 0, progress = 0;
  int64_t fault_at = -1;
  size_t next_ev = 0;
  std::vector<Ev> events;
};

struct Ctx {
  const Scenario* sc;
  rtk::Kernel* k;
  Result* r;
  Job jobs[rtk::kMaxTasks];
  int running = -1;
  bool seg_open = false;
  Segment seg{};
  uint64_t now = 0;
};

inline void close_seg(Ctx& c, uint64_t t) {
  if (c.seg_open && t > c.seg.start) { c.seg.end = t; c.r->segments.push_back(c.seg); }
  c.seg_open = false;
}

inline void on_abort(void* p, uint8_t task) {
  Ctx& c = *static_cast<Ctx*>(p);
  c.jobs[task].active = false;
  c.r->abort_times.push_back(c.now);
  if (c.running == task) { close_seg(c, c.now); c.running = -1; }
}

inline void bind_job(Ctx& c, const rtk::Tcb& tcb) {
  Job& j = c.jobs[tcb.id];
  if (j.active && j.job_no == tcb.job_no) return;
  const auto& def = c.sc->tasks[tcb.id];
  j = Job{};
  j.active = true;
  j.job_no = tcb.job_no;
  j.work = def.work_of ? def.work_of(tcb.job_no) : def.work;
  j.fault_at = def.fault_at ? def.fault_at(tcb.job_no) : -1;
  for (const Cs& s : def.cs) {
    j.events.push_back({s.offset, true, s.res});
    j.events.push_back({s.offset + s.length, false, s.res});
  }
  std::stable_sort(j.events.begin(), j.events.end(), [](const Ev& a, const Ev& b) {
    return a.progress != b.progress ? a.progress < b.progress : (!a.lock && b.lock);   // unlock before lock at the same point
  });
}

inline void step_at(Ctx& c, uint64_t t, bool always) {
  rtk::Kernel& k = *c.k;
  c.now = t;
  if (c.running >= 0) {
    Job& j = c.jobs[c.running];
    while (j.next_ev < j.events.size() && j.events[j.next_ev].progress == j.progress) {
      const Ev& e = j.events[j.next_ev++];
      if (e.lock) k.srp_lock(e.res, t); else k.srp_unlock(e.res, t);
    }
    if (j.fault_at >= 0 && j.progress == static_cast<uint32_t>(j.fault_at)) {
      j.fault_at = -1;
      k.fault_current(rtk::kFaultMemory, t);                 // the on_abort hook ends the job and the segment
    }
    if (c.running >= 0 && j.progress == j.work) {
      const rtk::Tcb* tcb = k.task(static_cast<uint8_t>(c.running));
      const uint64_t resp = t - tcb->release_time;
      Stat& s = c.r->stats[c.running];
      if (resp > s.max_response) s.max_response = resp;
      k.task_done(t);
      j.active = false;
      close_seg(c, t);
      c.running = -1;
    }
  }
  k.advance(t);
  const bool want = k.take_resched();
  if (want || always) {
    const rtk::Tcb* nx = k.schedule(t);
    const int id = nx ? nx->id : -1;
    const bool new_job = nx && !(c.jobs[id].active && c.jobs[id].job_no == nx->job_no);
    if (id != c.running || new_job) close_seg(c, t);
    if (nx) {
      bind_job(c, *nx);
      if (!c.seg_open) { c.seg = {t, t, id, nx->job_no}; c.seg_open = true; }
    }
    c.running = id;
  }
}

}  // namespace detail

inline Result run(const Scenario& sc, Drive drive = Drive::Step, bool always_schedule = false) {
  Result r;
  rtk::KernelConfig cfg;
  cfg.policy = sc.policy;
  cfg.enforce_start_rule = sc.enforce_start_rule;
  rtk::Kernel k(cfg);
  r.stats.assign(sc.tasks.size(), Stat{});
  for (const auto& t : sc.tasks) {
    const int id = k.create_task(t.spec);
    if (id < 0) { r.admission = static_cast<rtk::Err>(id); return r; }
  }
  for (const auto& users : sc.resources) {
    const int id = k.create_resource(users.data(), users.size());
    if (id < 0) { r.admission = static_cast<rtk::Err>(id); return r; }
  }
  const rtk::Err e = k.start(0);
  if (e != rtk::Err::Ok) { r.admission = e; return r; }

  detail::Ctx c;
  c.sc = &sc; c.k = &k; c.r = &r;
  rtk::Hooks h;
  h.ctx = &c;
  h.on_abort = detail::on_abort;
  k.set_hooks(h);

  uint64_t t = 0;
  while (t < sc.horizon_us) {
    detail::step_at(c, t, always_schedule);
    uint64_t next = t + 1;
    if (drive == Drive::Jump) {
      uint64_t local = rtk::kNever;
      if (c.running >= 0) {
        const detail::Job& j = c.jobs[c.running];
        uint32_t to_event = j.work - j.progress;
        if (j.next_ev < j.events.size()) to_event = std::min(to_event, j.events[j.next_ev].progress - j.progress);
        if (j.fault_at >= 0 && static_cast<uint32_t>(j.fault_at) > j.progress) to_event = std::min(to_event, static_cast<uint32_t>(j.fault_at) - j.progress);
        local = t + to_event;
      }
      next = std::min({local, k.next_event_us(), sc.horizon_us});
      if (next <= t) next = t + 1;
    }
    if (c.running >= 0) c.jobs[c.running].progress += static_cast<uint32_t>(next - t);
    t = next;
  }
  detail::close_seg(c, sc.horizon_us);
  for (size_t i = 0; i < k.miss_count(); ++i) r.misses.push_back(k.miss_at(i));
  for (size_t i = 0; i < k.fault_count(); ++i) r.faults.push_back(k.fault_at(i));
  for (size_t i = 0; i < k.trace_size(); ++i) r.trace.push_back(k.trace_at(i));
  for (size_t i = 0; i < sc.tasks.size(); ++i) {
    const rtk::Tcb* tcb = k.task(static_cast<uint8_t>(i));
    r.stats[i].completed = tcb->jobs_completed;
    r.stats[i].dropped = tcb->jobs_dropped;
    r.stats[i].aborted = tcb->jobs_aborted;
    r.stats[i].misses = tcb->deadline_misses;
  }
  r.mode = k.mode();
  r.violations = k.violations();
  return r;
}

// ---- helpers to build the roadmap's task sets (section 5.4) ----
inline TaskDef periodic(uint32_t period, uint32_t work, uint32_t budget, rtk::Criticality crit = rtk::Criticality::Lo,
                        uint32_t offset = 0, uint32_t deadline = 0) {
  TaskDef d;
  d.spec.period_us = period;
  d.spec.deadline_us = deadline ? deadline : period;
  d.spec.budget_us = budget;
  d.spec.offset_us = offset;
  d.spec.crit = crit;
  d.work = work;
  return d;
}

// ctrl 1000, loadA 2500, loadB 4000, tlm 10000 (us). ctrl and tlm share resource 0: ctrl holds it 20 us, tlm 150 us.
// nominal: C = 100, 300, 800, 1500.  stress: C = 100, 500, 1400, 3000.  Budget = C (the load tasks burn exactly C).
inline Scenario roadmap_set(bool stress, rtk::Policy policy, uint64_t horizon_us) {
  Scenario s;
  s.policy = policy;
  s.horizon_us = horizon_us;
  const uint32_t c[4] = {100, stress ? 500u : 300u, stress ? 1400u : 800u, stress ? 3000u : 1500u};
  s.tasks.push_back(periodic(1000, c[0], c[0], rtk::Criticality::Hi));
  s.tasks.push_back(periodic(2500, c[1], c[1]));
  s.tasks.push_back(periodic(4000, c[2], c[2]));
  s.tasks.push_back(periodic(10000, c[3], c[3]));
  s.tasks[0].cs.push_back({0, 10, 20});
  s.tasks[3].cs.push_back({0, 50, 150});
  s.resources.push_back({{0, 20}, {3, 150}});
  return s;
}

}  // namespace harness
