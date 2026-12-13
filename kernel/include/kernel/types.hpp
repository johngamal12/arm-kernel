// Hardware-independent kernel types (NFR-5, NFR-6): C++17, no exceptions, no RTTI, no heap, no STL.
#pragma once
#include <cstddef>
#include <cstdint> // standard data types

// This avoids naming conflicts with other libraries
namespace rtk {

constexpr size_t kMaxTasks = 8;
constexpr size_t kMaxResources = 4;
constexpr size_t kMaxLocks = 8;        // depth of the SRP ceiling stack

#ifndef KERNEL_TRACE_CAP
#define KERNEL_TRACE_CAP 1024
#endif
// ring buffer of scheduling events
constexpr size_t kTraceCap = KERNEL_TRACE_CAP;
constexpr size_t kMissLogCap = 64;
constexpr size_t kFaultLogCap = 32;

using Level = uint8_t;                 // preemption level: 0 = idle, higher = shorter relative deadline (or period under RM)
constexpr uint64_t kNever = UINT64_MAX;

// Dead MUST stay 1: the PendSV assembly compares the state word with the constant 1 (STATE_DEAD).
enum class State : uint32_t { Waiting = 0, Dead = 1, Ready = 2, Running = 3 };
enum class Criticality : uint8_t { Lo = 0, Hi = 1 }; // in cases of time faults what to do
enum class MissPolicy : uint8_t { Continue = 0, SkipNext = 1, Abort = 2 };
enum class Policy : uint8_t { Edf = 0, Rm = 1 };
enum class Mode : uint8_t { Normal = 0, Degraded = 1 };

enum class Err : int {
  Ok = 0,
  TooManyTasks = -1,
  BadSpec = -2,
  NotSchedulable = -3,       // KRN-3: the admission test failed
  TooManyResources = -4,
  BadResource = -5,
  NotStarted = -6,
  Started = -7,
  Violation = -8,            // KRN-7: a request that must never happen (a lock that would block, a bad unlock order)
};

// Fault codes: the 0x700 frame (roadmap section 5.2).
constexpr uint8_t kFaultHiDeadlineMiss = 3;
constexpr uint8_t kFaultHiBudgetOverrun = 5;

// describes the task's predefined requirements and configuration.
struct TaskSpec {
  uint32_t period_us = 0;             // period, or the minimum inter-arrival time of a sporadic task
  uint32_t deadline_us = 0;           // relative deadline D <= period
  uint32_t budget_us = 0;             // C: the enforced execution budget of one job
  uint32_t offset_us = 0;             // first release, relative to start() (periodic tasks)
  Criticality crit = Criticality::Lo;
  bool sporadic = false;              // released by release_from_isr(), not by time
  MissPolicy miss_policy = MissPolicy::Continue;
  // used by the port only:
  void (*entry)() = nullptr;
  uint32_t* stack_base = nullptr;
  uint32_t stack_words = 0;
  uint32_t control = 0;               // 0 = privileged, 1 = unprivileged in thread mode
};

// contains a copy of TaskSpec plus runtime information about the task and its current job
struct Tcb {
  uint32_t sp = 0;                    // offset 0: MUST be first, the context-switch assembly relies on it
  State state = State::Waiting;       // offset 4
  uint32_t control = 0;               // offset 8 (privileged or unprivileged)
  uint8_t id = 0;
  Level level = 0;
  bool started = false;               // the current job has been dispatched at least once
  bool deadline_checked = false;      // the deadline of the current job has been examined
  bool overrun_reported = false;      // Has its budget overrun already been reported?
  bool skip_next = false;             // MissPolicy::SkipNext: drop the next release
  bool restart_pending = false;       // the job was aborted: the port rebuilds the stack frame before the next dispatch
  uint32_t job_no = 0;                // number of jobs released so far; the current job's number
  uint64_t release_time = 0;
  uint64_t abs_deadline = 0;
  uint64_t next_release = kNever;     // periodic tasks
  uint64_t pending_release = kNever;  // sporadic: a release deferred to honour the minimum inter-arrival time
  uint64_t last_release = kNever;     // sporadic: time of the last release
  uint32_t budget_left = 0;           // us of execution left in this job's budget
  uint64_t run_start = 0;
  uint32_t jobs_completed = 0;
  uint32_t jobs_dropped = 0;          // releases that were skipped
  uint32_t jobs_aborted = 0;
  uint32_t deadline_misses = 0;
  uint16_t fault_count = 0;
  TaskSpec spec;
};
static_assert(offsetof(Tcb, sp) == 0, "the context switch needs sp at offset 0");
static_assert(offsetof(Tcb, state) == 4, "the context switch needs state at offset 4");
static_assert(offsetof(Tcb, control) == 8, "the context switch needs control at offset 8");
static_assert(static_cast<uint32_t>(State::Dead) == 1, "STATE_DEAD in the assembly is 1");

enum class Ev : uint8_t { Release = 1, Start, Preempt, End, Miss, Overrun, Abort, Fault, Mode, Drop };

struct TraceRecord {
  uint64_t t_us;
  uint32_t job;
  uint8_t event;      // Ev
  uint8_t task;       // 0xFF = none
  uint16_t arg;       // Preempt: the task that took over. End: lateness (saturated). Drop: 1 busy, 2 degraded, 3 skip-next, 4 held.
                      // Fault: the fault code, or 100+ for a kernel violation. Mode: the new mode.
};

struct MissRecord {   // exactly one per late job (KRN-8)
  uint64_t t_us;      // when the miss was resolved: the job's end, or the abort
  uint8_t task;
  uint32_t job;
  uint32_t lateness_us;
  MissPolicy action;
};

struct FaultRecord {
  uint64_t t_us;
  uint8_t code;
  uint8_t task;
  uint16_t count;
};

}  // namespace rtk
