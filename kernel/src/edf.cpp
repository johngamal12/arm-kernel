#include "kernel/edf.hpp"

namespace rtk {

namespace {

uint64_t key_of(const Tcb& t, Policy p) {
  return p == Policy::Edf ? t.abs_deadline : static_cast<uint64_t>(t.spec.period_us);
}

bool better(const Tcb& a, const Tcb* b, Policy p) {
  if (b == nullptr) return true;
  const uint64_t ka = key_of(a, p), kb = key_of(*b, p);
  return ka < kb || (ka == kb && a.id < b->id);
}

bool runnable(const Tcb& t) { return t.state == State::Ready || t.state == State::Running; }

}  // namespace

const Tcb* pick_next(const Tcb* tasks, size_t n, Level sys_ceiling, Policy policy) {
  const Tcb* best = nullptr;           // best key among all runnable jobs
  const Tcb* best_started = nullptr;   // best key among the runnable jobs that have already started
  for (size_t i = 0; i < n; ++i) {
    const Tcb& t = tasks[i];
    if (!runnable(t)) continue;
    if (better(t, best, policy)) best = &t;
    if (t.started && better(t, best_started, policy)) best_started = &t;
  }
  if (best == nullptr) return nullptr;
  if (best->started || best->level > sys_ceiling) return best;
  return best_started != nullptr ? best_started : best;   // best_started is never null while the ceiling is above 0
}

}  // namespace rtk
