// KRN-11 (memory protection): a fault in one job (the MPU refused an access) kills that job and nothing else.
#include "harness.hpp"
#include "minitest.hpp"

using namespace harness;
using rtk::Criticality;

namespace {
Scenario ctrl_and_rogue(Criticality rogue_crit) {
  Scenario s;
  s.horizon_us = 20000;
  s.tasks.push_back(periodic(1000, 100, 150, Criticality::Hi));          // ctrl
  s.tasks.push_back(periodic(4000, 800, 1000, rogue_crit));              // rogue: every second job touches memory it does not own
  s.tasks[1].fault_at = [](uint32_t job) -> int64_t { return job % 2 == 0 ? 300 : -1; };
  return s;
}
}  // namespace

TEST(fault_a_lo_job_that_faults_is_killed_and_the_next_release_runs_again_and_ctrl_never_notices) {
  const Result r = run(ctrl_and_rogue(Criticality::Lo));
  CHECK(r.admission == rtk::Err::Ok);
  REQUIRE(r.faults.size() == 2);                                         // jobs 2 and 4 of the rogue (releases at 4000 and 12000)
  CHECK_EQ(r.faults[0].code, rtk::kFaultMemory);
  CHECK_EQ(r.faults[0].task, 1);
  CHECK_EQ(r.faults[1].count, 2);
  CHECK_EQ(r.stats[1].aborted, 2);
  CHECK_EQ(r.stats[1].completed, 3);                                     // jobs 1, 3, 5 ran to the end
  REQUIRE(r.abort_times.size() == 2);
  CHECK_EQ(r.abort_times[0], 4000 + 100 + 300);                          // ctrl first (100 us), then 300 us of the rogue
  CHECK_EQ(r.stats[0].misses, 0);
  CHECK_EQ(r.stats[0].completed, 20);
  CHECK(r.mode == rtk::Mode::Normal);                                    // a LO fault does not degrade the system
}

TEST(fault_a_hi_job_that_faults_also_degrades_the_system) {
  const Result r = run(ctrl_and_rogue(Criticality::Hi));
  REQUIRE(r.faults.size() >= 1);
  CHECK_EQ(r.faults[0].code, rtk::kFaultMemory);
  CHECK(r.mode == rtk::Mode::Degraded);
  CHECK_EQ(r.stats[0].misses, 0);
}

TEST(fault_gives_back_the_locks_of_the_job_that_faulted) {
  Scenario s;
  s.horizon_us = 6000;
  s.tasks.push_back(periodic(1000, 100, 100, Criticality::Hi));          // ctrl: locks the resource at 1010
  s.tasks.push_back(periodic(4000, 800, 1000, Criticality::Lo));
  s.tasks[0].cs.push_back({0, 10, 20});
  s.tasks[1].cs.push_back({0, 200, 300});                                // the rogue holds the resource from 200 to 500 ...
  s.tasks[1].fault_at = [](uint32_t) -> int64_t { return 250; };         // ... and faults inside the critical section
  s.resources.push_back({{0, 20}, {1, 300}});
  const Result r = run(s);
  CHECK(r.admission == rtk::Err::Ok);
  CHECK_EQ(r.violations, 0);                                             // ctrl's lock at 1010 is not refused
  CHECK_EQ(r.stats[0].misses, 0);
  CHECK_EQ(r.stats[1].aborted, 2);
}

TEST(fault_with_nothing_running_or_before_start_is_a_violation_or_refused) {
  rtk::Kernel k;
  CHECK(k.fault_current(rtk::kFaultMemory, 0) == rtk::Err::NotStarted);
  rtk::TaskSpec t;
  t.period_us = 1000; t.deadline_us = 1000; t.budget_us = 100;
  CHECK(k.create_task(t) == 0);
  CHECK(k.start(0) == rtk::Err::Ok);
  CHECK(k.fault_current(rtk::kFaultMemory, 0) == rtk::Err::Violation);   // nothing has been dispatched yet
  CHECK_EQ(k.violations(), 1);
}

TEST(fault_the_restart_request_survives_the_next_release_until_the_port_has_used_it) {
  rtk::Kernel k;
  rtk::TaskSpec t;
  t.period_us = 1000; t.deadline_us = 1000; t.budget_us = 400;
  CHECK(k.create_task(t) == 0);
  CHECK(k.start(0) == rtk::Err::Ok);
  k.advance(0);
  const rtk::Tcb* run = k.schedule(0);
  REQUIRE(run != nullptr);
  CHECK(k.fault_current(rtk::kFaultMemory, 50) == rtk::Err::Ok);
  CHECK(k.task(0)->restart_pending);
  k.advance(1000);                                                       // the next release arrives before anybody dispatched the task
  CHECK(k.task(0)->restart_pending);                                     // still: the port must rebuild the frame, not resume the killed job
  CHECK(k.schedule(1000) != nullptr);
  CHECK_EQ(k.task(0)->job_no, 2);
}
