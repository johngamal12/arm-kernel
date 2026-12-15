// The scheduler core: EDF (or RM) with the Stack Resource Policy, Baker admission, budgets, deadline checks, degraded mode.
// Hardware independent: the port (or a host test harness) supplies the time `now` (microseconds) to every call and acts on
// the answers. Nothing here blocks, allocates, or touches a register.
#pragma once
#include "kernel/edf.hpp"
#include "kernel/types.hpp"

namespace rtk {

constexpr uint8_t kFaultMemory = 1;   // fault code 0x1 of the 0x700 frame: the MPU stopped the running job (MemManage), reported by the port

struct ResourceUser {
  uint8_t task;
  uint32_t cs_us;          // the longest critical section this task spends holding the resource
};

struct KernelConfig {
  Policy policy = default_policy();
  bool enforce_start_rule = true;     // test knob: false lets jobs start under a ceiling, to prove that KRN-7's assertion fires
};

struct Hooks {                        // all optional; called from the kernel's own context
  void* ctx = nullptr;
  void (*on_mode)(void* ctx, Mode mode) = nullptr;
  void (*on_fault)(void* ctx, uint8_t code, uint8_t task, uint16_t count, uint64_t t_us) = nullptr;
  void (*on_abort)(void* ctx, uint8_t task) = nullptr;     // the job was killed: rebuild its stack frame
};

class Kernel {
 public:
  Kernel() : Kernel(KernelConfig{}) {}
  explicit Kernel(const KernelConfig& cfg);

  void set_hooks(const Hooks& h) { hooks_ = h; }

  // ---- set-up (before start). Both run the Baker admission test and roll back on failure (KRN-3). ----
  int create_task(const TaskSpec& spec);                                   // task id, or a negative Err
  int create_resource(const ResourceUser* users, size_t n_users);          // resource id, or a negative Err
  Err start(uint64_t now);

  // ---- events. Each may change who should run: afterwards call take_resched() and, if true, pend PendSV. ----
  void advance(uint64_t now);                       // releases, deadline checks, budget expiry that are due at or before now
  Err release_from_isr(uint8_t task, uint64_t now); // sporadic release; too early a request is deferred, never lost
  Err fault_current(uint8_t code, uint64_t now);    // the port caught a fault in the running job (MPU): log it, abort the job, restart it at its next release
  Err task_done(uint64_t now);                      // the running job has finished (KRN: job_done)
  Err srp_lock(uint8_t res, uint64_t now);          // never blocks (KRN-7)
  Err srp_unlock(uint8_t res, uint64_t now);
  bool take_resched() { const bool r = resched_; resched_ = false; return r; }

  // ---- the context switch asks: who runs next? nullptr = idle ----
  const Tcb* schedule(uint64_t now);

  // when to wake the event timer: the earliest release, deadline or budget expiry (kNever if none)
  uint64_t next_event_us() const;

  // ---- inspection ----
  bool started() const { return started_; }
  Mode mode() const { return mode_; }
  size_t task_count() const { return n_; }
  size_t resource_count() const { return n_res_; }
  Tcb* task(uint8_t id) { return id < n_ ? &tcb_[id] : nullptr; }
  const Tcb* task(uint8_t id) const { return id < n_ ? &tcb_[id] : nullptr; }
  const Tcb* tasks() const { return tcb_; }
  int current() const { return current_; }
  Level sys_ceiling() const { return n_locks_ ? locks_[n_locks_ - 1].ceiling_after : Level(0); }
  Level resource_ceiling(uint8_t res) const { return res < n_res_ ? res_[res].ceiling : Level(0); }
  Policy policy() const { return cfg_.policy; }
  uint32_t violations() const { return violations_; }

  size_t trace_size() const { return trace_count_; }
  const TraceRecord& trace_at(size_t i) const { return trace_[(trace_head_ + i) % kTraceCap]; }   // 0 = oldest kept
  uint32_t trace_dropped() const { return trace_dropped_; }
  size_t miss_count() const { return n_miss_; }
  const MissRecord& miss_at(size_t i) const { return misses_[i]; }
  size_t fault_count() const { return n_fault_; }
  const FaultRecord& fault_at(size_t i) const { return faults_[i]; }

 private:
  struct Resource {
    ResourceUser users[kMaxTasks];
    uint8_t n_users = 0;
    Level ceiling = 0;
    int owner = -1;
  };
  struct LockEntry {
    uint8_t res;
    uint8_t owner;
    Level ceiling_after;
  };
  enum EventType { kBudget = 0, kDeadline = 1, kRelease = 2, kNone = 3 };   // order = priority at equal times

  Err admit();
  void assign_levels();
  bool baker_ok() const;
  bool find_event(uint64_t& t, EventType& type, int& who) const;
  void account(uint64_t now);
  void do_release(uint8_t i, uint64_t nominal);
  void on_deadline(uint8_t i, uint64_t now);
  void on_budget_expiry(uint8_t i, uint64_t t);
  void abort_job(uint8_t i, uint64_t now);
  void unwind_locks(uint8_t owner);
  void raise_fault(uint8_t code, uint8_t task, uint64_t t);
  void enter_degraded(uint64_t t);
  void record_miss(uint8_t i, uint64_t t, uint32_t lateness, MissPolicy action);
  void violation(uint8_t task, uint16_t what, uint64_t t);
  void trace(Ev e, int task, uint32_t job, uint16_t arg, uint64_t t);

  KernelConfig cfg_;
  Hooks hooks_;
  Tcb tcb_[kMaxTasks];
  Resource res_[kMaxResources];
  LockEntry locks_[kMaxLocks];
  uint8_t n_ = 0, n_res_ = 0, n_locks_ = 0;
  int current_ = -1;
  bool started_ = false, resched_ = false;
  Mode mode_ = Mode::Normal;
  uint32_t violations_ = 0;
  TraceRecord trace_[kTraceCap];
  size_t trace_head_ = 0, trace_count_ = 0;
  uint32_t trace_dropped_ = 0;
  MissRecord misses_[kMissLogCap];
  size_t n_miss_ = 0;
  FaultRecord faults_[kFaultLogCap];
  size_t n_fault_ = 0;
};

}  // namespace rtk
