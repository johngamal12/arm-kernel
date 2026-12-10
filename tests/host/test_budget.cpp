// KRN-8, KRN-9, KRN-10, T-07, T-08: budgets, deadline policies and the degraded mode, with the fake CPU.
#include "harness.hpp"
#include "minitest.hpp"

using namespace harness;
using rtk::Criticality;
using rtk::MissPolicy;

TEST(budget_a_lo_job_is_aborted_at_its_budget_and_nobody_else_loses_a_deadline) {
  Scenario s;
  s.horizon_us = 20000;
  s.tasks.push_back(periodic(1000, 100, 100, Criticality::Hi));          // ctrl
  s.tasks.push_back(periodic(4000, 3000, 500, Criticality::Lo));         // hog: wants 3000 us, is allowed 500
  const Result r = run(s);
  CHECK(r.admission == rtk::Err::Ok);
  CHECK_EQ(r.stats[1].aborted, 5);
  CHECK_EQ(r.stats[1].completed, 0);
  CHECK_EQ(r.stats[0].misses, 0);
  CHECK_EQ(r.stats[0].completed, 20);
  CHECK(r.mode == rtk::Mode::Normal);
  REQUIRE(r.abort_times.size() == 5);
  CHECK_EQ(r.abort_times[0], 600);                                       // ctrl [0,100), then the hog runs 500 us
  CHECK_EQ(r.abort_times[1], 4600);
  for (const Segment& g : r.segments) if (g.task == 1) CHECK_EQ(g.end - g.start, 500);
  size_t overruns = 0, aborts = 0;
  for (const auto& t : r.trace) { overruns += t.event == static_cast<uint8_t>(rtk::Ev::Overrun); aborts += t.event == static_cast<uint8_t>(rtk::Ev::Abort); }
  CHECK_EQ(overruns, 5);
  CHECK_EQ(aborts, 5);
}

TEST(budget_a_lo_job_that_holds_a_lock_gives_it_back_when_aborted) {
  Scenario s;
  s.horizon_us = 3000;
  s.tasks.push_back(periodic(1000, 100, 100, Criticality::Hi));          // ctrl: locks the resource at 1010
  s.tasks.push_back(periodic(4000, 3000, 500, Criticality::Lo));         // hog: budget 500
  s.tasks[0].cs.push_back({0, 10, 20});
  s.tasks[1].cs.push_back({0, 300, 400});                                // the hog locks at progress 300 and would hold to 700
  s.resources.push_back({{0, 20}, {1, 400}});
  const Result r = run(s);
  CHECK(r.admission == rtk::Err::Ok);
  REQUIRE(r.abort_times.size() == 1);
  CHECK_EQ(r.abort_times[0], 600);                                       // aborted at 500 us of execution, inside the critical section
  // if the abort had left the resource locked, ctrl's lock at 1010 would be refused as a violation
  CHECK_EQ(r.violations, 0);
  CHECK_EQ(r.stats[0].misses, 0);
  CHECK_EQ(r.stats[0].completed, 3);
}

TEST(budget_a_hi_overrun_raises_a_fault_degrades_the_system_and_the_job_runs_on) {
  Scenario s;
  s.horizon_us = 5000;
  s.tasks.push_back(periodic(1000, 300, 100, Criticality::Hi));          // ctrl needs 300 us, was given 100
  s.tasks.push_back(periodic(2000, 200, 200, Criticality::Lo));
  const Result r = run(s);
  CHECK(r.mode == rtk::Mode::Degraded);
  REQUIRE(r.faults.size() == 5);                                         // one per ctrl job
  CHECK_EQ(r.faults[0].code, rtk::kFaultHiBudgetOverrun);
  CHECK_EQ(r.faults[0].t_us, 100);
  CHECK_EQ(r.faults[4].count, 5);
  CHECK_EQ(r.stats[0].completed, 5);                                     // never aborted
  CHECK_EQ(r.stats[0].aborted, 0);
  CHECK_EQ(r.stats[0].misses, 0);
  CHECK_EQ(r.stats[1].completed, 1);                                     // released before the degradation
  CHECK_EQ(r.stats[1].dropped, 2);                                       // the releases at 2000 and 4000 are not made
  size_t modes = 0, drops_degraded = 0;
  for (const auto& t : r.trace) {
    modes += t.event == static_cast<uint8_t>(rtk::Ev::Mode);
    drops_degraded += t.event == static_cast<uint8_t>(rtk::Ev::Drop) && t.arg == 2;
  }
  CHECK_EQ(modes, 1);
  CHECK_EQ(drops_degraded, 2);
}

namespace {

// Y (id 0): period 5000, C 2400 (higher RM priority).  X (id 1): period 10000, D 7000, C 3400.  RM makes X late.
// EDF Baker admits it (0.48 + 0.486), so only the policy decides.
Scenario late_set(MissPolicy policy, Criticality x_crit, bool with_bystander) {
  Scenario s;
  s.policy = rtk::Policy::Rm;
  s.horizon_us = 30000;
  s.tasks.push_back(periodic(5000, 2400, 2400, Criticality::Hi));
  s.tasks.push_back(periodic(10000, 3400, 3400, x_crit, 0, 7000));
  s.tasks[1].spec.miss_policy = policy;
  if (with_bystander) s.tasks.push_back(periodic(20000, 500, 500, Criticality::Lo));      // Z
  return s;
}

}  // namespace

TEST(deadline_continue_logs_one_record_per_late_job_with_the_true_lateness) {
  const Result r = run(late_set(MissPolicy::Continue, Criticality::Lo, false));
  CHECK(r.admission == rtk::Err::Ok);
  CHECK_EQ(r.stats[1].misses, 3);
  REQUIRE(r.misses.size() == 3);
  // Y [0,2400)  X [2400,5000)  Y [5000,7400)  X [7400,8200): finished at 8200, deadline 7000
  CHECK_EQ(r.misses[0].t_us, 8200);
  CHECK_EQ(r.misses[0].lateness_us, 1200);
  CHECK_EQ(r.misses[0].task, 1);
  CHECK_EQ(r.misses[0].job, 1);
  CHECK_EQ(r.misses[1].job, 2);
  CHECK_EQ(r.stats[1].completed, 3);
  CHECK_EQ(r.stats[0].misses, 0);
  CHECK(r.mode == rtk::Mode::Normal);                                    // a LO miss does not degrade
}

TEST(deadline_skip_next_drops_the_next_release) {
  const Result r = run(late_set(MissPolicy::SkipNext, Criticality::Lo, false));
  CHECK_EQ(r.stats[1].misses, 2);                                        // the jobs at 0 and 20000; the one at 10000 was skipped
  CHECK_EQ(r.stats[1].dropped, 1);
  CHECK_EQ(r.stats[1].completed, 2);
  size_t skip_drops = 0;
  for (const auto& t : r.trace) skip_drops += t.event == static_cast<uint8_t>(rtk::Ev::Drop) && t.arg == 3;
  CHECK_EQ(skip_drops, 1);
}

TEST(deadline_abort_kills_the_job_at_its_deadline) {
  const Result r = run(late_set(MissPolicy::Abort, Criticality::Lo, false));
  CHECK_EQ(r.stats[1].aborted, 3);
  CHECK_EQ(r.stats[1].completed, 0);
  REQUIRE(!r.abort_times.empty());
  CHECK_EQ(r.abort_times[0], 7000);
  REQUIRE(r.misses.size() == 3);
  CHECK_EQ(r.misses[0].t_us, 7000);
  CHECK_EQ(r.misses[0].lateness_us, 0);                                  // detected on time
  CHECK(r.misses[0].action == MissPolicy::Abort);
}

TEST(deadline_a_hi_miss_raises_a_fault_and_degrades_the_system) {
  const Result r = run(late_set(MissPolicy::Continue, Criticality::Hi, true));
  CHECK(r.admission == rtk::Err::Ok);
  CHECK(r.mode == rtk::Mode::Degraded);
  REQUIRE(!r.faults.empty());
  CHECK_EQ(r.faults[0].code, rtk::kFaultHiDeadlineMiss);
  CHECK_EQ(r.faults[0].task, 1);
  CHECK_EQ(r.faults[0].t_us, 7000);
  CHECK_EQ(r.stats[0].misses, 0);                                        // the other HI task is untouched
  CHECK_EQ(r.stats[2].completed, 1);                                     // Z, released at 0, ran before the degradation
  CHECK_EQ(r.stats[2].dropped, 1);                                       // its release at 20000 is not made
}
