#include "kernel/kernel.hpp"

namespace rtk {

namespace {

constexpr uint64_t kScale = 1'000'000'000ull;       // fixed point for the admission test

uint64_t ceil_div(uint64_t a, uint64_t b) { return (a + b - 1) / b; }

// level = 1 + the number of DISTINCT keys that are larger: the largest key (longest deadline) gets level 1.
void rank_levels(const uint64_t* keys, size_t n, Level* out) {
  for (size_t i = 0; i < n; ++i) {
    unsigned count = 0;
    for (size_t j = 0; j < n; ++j) {
      if (keys[j] <= keys[i]) continue;
      bool first = true;
      for (size_t k = 0; k < j; ++k) {
        if (keys[k] == keys[j]) { first = false; break; }
      }
      if (first) ++count;
    }
    out[i] = static_cast<Level>(1 + count);
  }
}

}  // namespace

Kernel::Kernel(const KernelConfig& cfg) : cfg_(cfg) {}

// ------------------------------------------------------------------------------------------------ set-up
int Kernel::create_task(const TaskSpec& s) {
  if (started_) return static_cast<int>(Err::Started);
  if (n_ >= kMaxTasks) return static_cast<int>(Err::TooManyTasks);
  if (s.period_us == 0 || s.deadline_us == 0 || s.deadline_us > s.period_us || s.budget_us == 0 || s.budget_us > s.deadline_us)
    return static_cast<int>(Err::BadSpec);
  Tcb& t = tcb_[n_];
  t = Tcb{};
  t.id = n_;
  t.spec = s;
  t.control = s.control;
  ++n_;
  const Err e = admit();
  if (e != Err::Ok) {
    --n_;
    assign_levels();
    return static_cast<int>(e);
  }
  return n_ - 1;
}

int Kernel::create_resource(const ResourceUser* users, size_t n_users) {
  if (started_) return static_cast<int>(Err::Started);
  if (n_res_ >= kMaxResources) return static_cast<int>(Err::TooManyResources);
  if (users == nullptr || n_users == 0 || n_users > kMaxTasks) return static_cast<int>(Err::BadResource);
  for (size_t i = 0; i < n_users; ++i) {
    if (users[i].task >= n_ || users[i].cs_us == 0) return static_cast<int>(Err::BadResource);
  }
  Resource& r = res_[n_res_];
  r = Resource{};
  for (size_t i = 0; i < n_users; ++i) r.users[i] = users[i];
  r.n_users = static_cast<uint8_t>(n_users);
  ++n_res_;
  const Err e = admit();
  if (e != Err::Ok) {
    --n_res_;
    assign_levels();
    return static_cast<int>(e);
  }
  return n_res_ - 1;
}

void Kernel::assign_levels() {
  uint64_t keys[kMaxTasks] = {};
  Level lv[kMaxTasks] = {};
  for (size_t i = 0; i < n_; ++i)
    keys[i] = cfg_.policy == Policy::Edf ? tcb_[i].spec.deadline_us : tcb_[i].spec.period_us;
  rank_levels(keys, n_, lv);
  for (size_t i = 0; i < n_; ++i) tcb_[i].level = lv[i];
  for (size_t r = 0; r < n_res_; ++r) {
    Level c = 0;
    for (size_t u = 0; u < res_[r].n_users; ++u) {
      const Level l = tcb_[res_[r].users[u].task].level;
      if (l > c) c = l;
    }
    res_[r].ceiling = c;
  }
}

Err Kernel::admit() {
  assign_levels();
  return baker_ok() ? Err::Ok : Err::NotSchedulable;
}

// Baker's test (SRS section 3.2): tasks by non-decreasing relative deadline, for every task i
//   sum_{k<=i} C_k / D_k  +  B_i / D_i  <=  1
// B_i = the longest critical section of a task with a LONGER relative deadline on a resource whose ceiling is at least
// the preemption level of i. Integers, rounded up: the result is exact enough to be only ever pessimistic.
// The test always uses deadlines, also under the RM policy, so the RM build can create the same task sets as EDF.
bool Kernel::baker_ok() const {
  uint8_t order[kMaxTasks] = {};
  uint64_t d[kMaxTasks] = {};
  Level dl[kMaxTasks] = {};
  for (size_t i = 0; i < n_; ++i) {
    d[i] = tcb_[i].spec.deadline_us;
    order[i] = static_cast<uint8_t>(i);
  }
  for (size_t i = 1; i < n_; ++i) {                       // insertion sort by (deadline, id)
    const uint8_t v = order[i];
    size_t j = i;
    while (j > 0 && (d[order[j - 1]] > d[v])) { order[j] = order[j - 1]; --j; }
    order[j] = v;
  }
  rank_levels(d, n_, dl);
  Level ceil[kMaxResources] = {};
  for (size_t r = 0; r < n_res_; ++r) {
    Level c = 0;
    for (size_t u = 0; u < res_[r].n_users; ++u)
      if (dl[res_[r].users[u].task] > c) c = dl[res_[r].users[u].task];
    ceil[r] = c;
  }
  uint64_t sum = 0;
  for (size_t k = 0; k < n_; ++k) {
    const uint8_t i = order[k];
    sum += ceil_div(static_cast<uint64_t>(tcb_[i].spec.budget_us) * kScale, d[i]);
    uint64_t blocking = 0;
    for (size_t r = 0; r < n_res_; ++r) {
      if (ceil[r] < dl[i]) continue;
      for (size_t u = 0; u < res_[r].n_users; ++u) {
        const ResourceUser& ru = res_[r].users[u];
        if (d[ru.task] > d[i] && ru.cs_us > blocking) blocking = ru.cs_us;
      }
    }
    if (sum + ceil_div(blocking * kScale, d[i]) > kScale) return false;
  }
  return true;
}

Err Kernel::start(uint64_t now) {
  if (started_) return Err::Started;
  if (n_ == 0) return Err::BadSpec;
  const Err e = admit();
  if (e != Err::Ok) return e;
  for (size_t i = 0; i < n_; ++i) {
    Tcb& t = tcb_[i];
    t.state = State::Waiting;
    t.next_release = t.spec.sporadic ? kNever : now + t.spec.offset_us;
  }
  started_ = true;
  mode_ = Mode::Normal;
  current_ = -1;
  return Err::Ok;
}

// ------------------------------------------------------------------------------------------------ events
void Kernel::trace(Ev e, int task, uint32_t job, uint16_t arg, uint64_t t) {
  const size_t slot = (trace_head_ + trace_count_) % kTraceCap;
  if (trace_count_ == kTraceCap) {                   // full: overwrite the oldest
    trace_head_ = (trace_head_ + 1) % kTraceCap;
    ++trace_dropped_;
  } else {
    ++trace_count_;
  }
  trace_[slot] = TraceRecord{t, job, static_cast<uint8_t>(e), static_cast<uint8_t>(task < 0 ? 0xFF : task), arg};
}

void Kernel::account(uint64_t now) {
  if (current_ < 0) return;
  Tcb& t = tcb_[current_];
  if (t.state != State::Running || now <= t.run_start) return;
  const uint64_t ran = now - t.run_start;
  t.budget_left = ran >= t.budget_left ? 0 : static_cast<uint32_t>(t.budget_left - ran);
  t.run_start = now;
}

// Earliest pending event. At equal times: budget expiry, then deadline checks, then releases (lowest task id first).
bool Kernel::find_event(uint64_t& t_out, EventType& type_out, int& who_out) const {
  uint64_t best = kNever;
  EventType type = kNone;
  int who = -1;
  auto consider = [&](uint64_t t, EventType ty, int i) {
    if (t < best || (t == best && ty < type)) { best = t; type = ty; who = i; }
  };
  if (!started_) return false;
  if (current_ >= 0) {
    const Tcb& c = tcb_[current_];
    if (c.state == State::Running && !c.overrun_reported) consider(c.run_start + c.budget_left, kBudget, current_);
  }
  for (size_t i = 0; i < n_; ++i) {
    const Tcb& t = tcb_[i];
    if ((t.state == State::Ready || t.state == State::Running) && !t.deadline_checked) consider(t.abs_deadline, kDeadline, static_cast<int>(i));
    if (t.state == State::Dead) continue;
    const uint64_t r = t.spec.sporadic ? t.pending_release : t.next_release;
    if (r != kNever) consider(r, kRelease, static_cast<int>(i));
  }
  if (type == kNone) return false;
  t_out = best; type_out = type; who_out = who;
  return true;
}

uint64_t Kernel::next_event_us() const {
  uint64_t t; EventType ty; int who;
  return find_event(t, ty, who) ? t : kNever;
}

void Kernel::advance(uint64_t now) {
  if (!started_) return;
  account(now);
  for (;;) {
    uint64_t t; EventType ty; int who;
    if (!find_event(t, ty, who) || t > now) break;
    const uint8_t i = static_cast<uint8_t>(who);
    switch (ty) {
      case kBudget:   on_budget_expiry(i, t); break;
      case kDeadline: on_deadline(i, now); break;
      case kRelease: {
        Tcb& tk = tcb_[i];
        if (tk.spec.sporadic) {
          tk.pending_release = kNever;
        } else {
          tk.next_release = t + tk.spec.period_us;
        }
        do_release(i, t);
        break;
      }
      case kNone: return;
    }
  }
}

void Kernel::do_release(uint8_t i, uint64_t nominal) {
  Tcb& t = tcb_[i];
  if (t.state == State::Ready || t.state == State::Running) {      // the previous job is still unfinished: no job queue
    t.skip_next = false;
    ++t.jobs_dropped;
    trace(Ev::Drop, i, t.job_no, 1, nominal);
    return;
  }
  if (mode_ == Mode::Degraded && t.spec.crit == Criticality::Lo) {  // KRN-10
    ++t.jobs_dropped;
    trace(Ev::Drop, i, t.job_no, 2, nominal);
    return;
  }
  if (t.skip_next) {                                                // MissPolicy::SkipNext
    t.skip_next = false;
    ++t.jobs_dropped;
    trace(Ev::Drop, i, t.job_no, 3, nominal);
    return;
  }
  ++t.job_no;
  t.release_time = nominal;
  t.abs_deadline = nominal + t.spec.deadline_us;
  t.budget_left = t.spec.budget_us;
  t.started = false;
  t.deadline_checked = false;
  t.overrun_reported = false;
  t.last_release = nominal;                     // (restart_pending stays: an aborted job must restart from the entry function even if the next release comes first)
  t.state = State::Ready;
  trace(Ev::Release, i, t.job_no, 0, nominal);
  resched_ = true;
}

Err Kernel::release_from_isr(uint8_t i, uint64_t now) {
  if (!started_) return Err::NotStarted;
  if (i >= n_ || !tcb_[i].spec.sporadic) return Err::BadSpec;
  Tcb& t = tcb_[i];
  const uint64_t earliest = t.last_release == kNever ? 0 : t.last_release + t.spec.period_us;
  if (now >= earliest) {
    t.pending_release = kNever;                 // a deferred request that is due now is served by this one
    do_release(i, now);
  } else {
    t.pending_release = earliest;               // too early: deferred to the minimum inter-arrival time, not lost
  }
  return Err::Ok;
}

void Kernel::record_miss(uint8_t i, uint64_t t, uint32_t lateness, MissPolicy action) {
  if (n_miss_ < kMissLogCap) misses_[n_miss_++] = MissRecord{t, i, tcb_[i].job_no, lateness, action};
}

void Kernel::on_deadline(uint8_t i, uint64_t now) {
  Tcb& t = tcb_[i];
  t.deadline_checked = true;
  ++t.deadline_misses;
  trace(Ev::Miss, i, t.job_no, 0, t.abs_deadline);
  if (t.spec.crit == Criticality::Hi) {
    raise_fault(kFaultHiDeadlineMiss, i, now);
    enter_degraded(now);
  }
  switch (t.spec.miss_policy) {
    case MissPolicy::Continue: break;                                   // recorded when the job ends
    case MissPolicy::SkipNext: t.skip_next = true; break;
    case MissPolicy::Abort:
      record_miss(i, now, static_cast<uint32_t>(now - t.abs_deadline), MissPolicy::Abort);
      abort_job(i, now);
      break;
  }
}

void Kernel::on_budget_expiry(uint8_t i, uint64_t t) {
  Tcb& tk = tcb_[i];
  tk.overrun_reported = true;
  trace(Ev::Overrun, i, tk.job_no, 0, t);
  if (tk.spec.crit == Criticality::Lo) {
    abort_job(i, t);                            // KRN-9: a LO job is aborted at its budget
  } else {
    raise_fault(kFaultHiBudgetOverrun, i, t);   // a HI job runs on; the system degrades
    enter_degraded(t);
  }
}

void Kernel::unwind_locks(uint8_t owner) {
  while (n_locks_ > 0 && locks_[n_locks_ - 1].owner == owner) {
    res_[locks_[n_locks_ - 1].res].owner = -1;
    --n_locks_;
  }
}

void Kernel::abort_job(uint8_t i, uint64_t now) {
  Tcb& t = tcb_[i];
  unwind_locks(i);
  t.state = State::Waiting;
  t.started = false;
  t.restart_pending = true;
  ++t.jobs_aborted;
  trace(Ev::Abort, i, t.job_no, 0, now);
  if (current_ == i) current_ = -1;
  if (hooks_.on_abort) hooks_.on_abort(hooks_.ctx, i);
  resched_ = true;
}

void Kernel::raise_fault(uint8_t code, uint8_t task, uint64_t t) {
  Tcb& tk = tcb_[task];
  if (tk.fault_count < 0xFFFF) ++tk.fault_count;
  if (n_fault_ < kFaultLogCap) faults_[n_fault_++] = FaultRecord{t, code, task, tk.fault_count};
  trace(Ev::Fault, task, tk.job_no, code, t);
  if (hooks_.on_fault) hooks_.on_fault(hooks_.ctx, code, task, tk.fault_count, t);
}

void Kernel::enter_degraded(uint64_t t) {
  if (mode_ == Mode::Degraded) return;
  mode_ = Mode::Degraded;
  trace(Ev::Mode, -1, 0, static_cast<uint16_t>(Mode::Degraded), t);
  if (hooks_.on_mode) hooks_.on_mode(hooks_.ctx, mode_);
}

void Kernel::violation(uint8_t task, uint16_t what, uint64_t t) {
  ++violations_;
  trace(Ev::Fault, task, 0, static_cast<uint16_t>(100 + what), t);
}

// A fault in the running job (the MPU refused an access): the job is killed, its locks are given back, and it starts again from its entry
// point at its next release. A fault in a HI job also degrades the system (the LO load is shed, like a HI budget overrun). One bad task
// never stops the others: nothing else is touched.
Err Kernel::fault_current(uint8_t code, uint64_t now) {
  if (!started_) return Err::NotStarted;
  if (current_ < 0) { violation(0xFF, 2, now); return Err::Violation; }
  account(now);
  const uint8_t i = static_cast<uint8_t>(current_);
  raise_fault(code, i, now);
  if (tcb_[i].spec.crit == Criticality::Hi) enter_degraded(now);
  abort_job(i, now);
  return Err::Ok;
}

Err Kernel::task_done(uint64_t now) {
  if (!started_) return Err::NotStarted;
  if (current_ < 0) { violation(0xFF, 1, now); return Err::Violation; }
  account(now);
  const uint8_t i = static_cast<uint8_t>(current_);
  Tcb& t = tcb_[i];
  Err result = Err::Ok;
  if (n_locks_ > 0 && locks_[n_locks_ - 1].owner == i) {      // a job must release what it locked
    violation(i, 2, now);
    unwind_locks(i);
    result = Err::Violation;
  }
  uint16_t lateness16 = 0;
  if (now > t.abs_deadline) {                                 // finished late
    if (!t.deadline_checked) {                                // the deadline event did not run yet: do it now
      t.deadline_checked = true;
      ++t.deadline_misses;
      trace(Ev::Miss, i, t.job_no, 0, t.abs_deadline);
      if (t.spec.crit == Criticality::Hi) { raise_fault(kFaultHiDeadlineMiss, i, now); enter_degraded(now); }
      if (t.spec.miss_policy == MissPolicy::SkipNext) t.skip_next = true;
    }
    const uint64_t late = now - t.abs_deadline;
    lateness16 = late > 0xFFFF ? uint16_t(0xFFFF) : static_cast<uint16_t>(late);
    record_miss(i, now, static_cast<uint32_t>(late), t.spec.miss_policy);
  }
  t.state = State::Waiting;
  t.started = false;
  ++t.jobs_completed;
  trace(Ev::End, i, t.job_no, lateness16, now);
  current_ = -1;
  resched_ = true;
  return result;
}

// ------------------------------------------------------------------------------------------------ SRP
Err Kernel::srp_lock(uint8_t res, uint64_t now) {
  if (!started_) return Err::NotStarted;
  if (current_ < 0 || res >= n_res_) { violation(0xFF, 3, now); return Err::Violation; }
  Resource& r = res_[res];
  bool user = false;
  for (size_t u = 0; u < r.n_users; ++u) user |= r.users[u].task == current_;
  // The start rule guarantees a free resource. A held one means a job started under a ceiling it should not have (KRN-7).
  if (!user || r.owner >= 0 || n_locks_ >= kMaxLocks) { violation(static_cast<uint8_t>(current_), 4, now); return Err::Violation; }
  const Level prev = sys_ceiling();
  locks_[n_locks_++] = LockEntry{res, static_cast<uint8_t>(current_), r.ceiling > prev ? r.ceiling : prev};
  r.owner = current_;
  return Err::Ok;
}

Err Kernel::srp_unlock(uint8_t res, uint64_t now) {
  if (!started_) return Err::NotStarted;
  if (current_ < 0 || n_locks_ == 0 || locks_[n_locks_ - 1].res != res || locks_[n_locks_ - 1].owner != current_) {
    violation(current_ < 0 ? uint8_t(0xFF) : static_cast<uint8_t>(current_), 5, now);     // unlock out of order, or not held
    return Err::Violation;
  }
  res_[res].owner = -1;
  --n_locks_;
  resched_ = true;                              // the ceiling dropped: a blocked job may start
  return Err::Ok;
}

// ------------------------------------------------------------------------------------------------ dispatch
const Tcb* Kernel::schedule(uint64_t now) {
  account(now);
  resched_ = false;
  if (current_ >= 0 && tcb_[current_].state == State::Running) tcb_[current_].state = State::Ready;   // preemptable again
  const Tcb* next = pick_next(tcb_, n_, cfg_.enforce_start_rule ? sys_ceiling() : Level(0), cfg_.policy);
  const int next_id = next ? next->id : -1;
  if (next_id != current_) {
    if (current_ >= 0 && tcb_[current_].state == State::Ready) trace(Ev::Preempt, current_, tcb_[current_].job_no, static_cast<uint16_t>(next_id < 0 ? 0xFF : next_id), now);
    if (next_id >= 0 && !tcb_[next_id].started) {
      tcb_[next_id].started = true;
      trace(Ev::Start, next_id, tcb_[next_id].job_no, 0, now);
    }
  }
  if (next_id >= 0) {
    tcb_[next_id].state = State::Running;
    tcb_[next_id].run_start = now;
  }
  current_ = next_id;
  return next_id >= 0 ? &tcb_[next_id] : nullptr;
}

}  // namespace rtk
