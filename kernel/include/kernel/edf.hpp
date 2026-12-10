#pragma once
#include "kernel/types.hpp"

namespace rtk {

constexpr Policy default_policy() {
#ifdef KERNEL_POLICY_RM
  return Policy::Rm;                  // -DKERNEL_POLICY_RM: fixed priority by period, for the EDF comparison (KRN-13)
#else
  return Policy::Edf;
#endif
}

// The job to run now, or nullptr for idle (KRN-1, KRN-6).
// Ordering key: absolute deadline (EDF) or period (RM); ties go to the lowest task ID.
// SRP start rule: the best runnable job may START only if its level is above the system ceiling. While it may not,
// the started job with the best key continues (that job is what holds the ceiling up).
// Note: this is the SRS wording. A shortcut that lets some later-key job start instead would add a second blocking.
const Tcb* pick_next(const Tcb* tasks, size_t n, Level sys_ceiling, Policy policy);

}  // namespace rtk
