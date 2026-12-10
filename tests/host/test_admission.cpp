// KRN-3, KRN-6, T-03, T-06: levels, ceilings and Baker admission. Test vectors from the roadmap (sections 5.4 and 9).
#include "kernel/kernel.hpp"
#include "minitest.hpp"

using namespace rtk;

namespace {

TaskSpec spec(uint32_t period, uint32_t c, uint32_t deadline = 0, Criticality crit = Criticality::Lo) {
  TaskSpec s;
  s.period_us = period; s.deadline_us = deadline ? deadline : period; s.budget_us = c; s.crit = crit;
  return s;
}

struct Set { uint32_t c_ctrl = 100, c_a = 300, c_b = 800, c_tlm = 1500, cs_ctrl = 20, cs_tlm = 150; };

// returns the first failing step (0 = all accepted): 1..4 = create_task of that task, 5 = create_resource, 6 = start
int build(Kernel& k, const Set& s) {
  if (k.create_task(spec(1000, s.c_ctrl, 0, Criticality::Hi)) < 0) return 1;
  if (k.create_task(spec(2500, s.c_a)) < 0) return 2;
  if (k.create_task(spec(4000, s.c_b)) < 0) return 3;
  if (k.create_task(spec(10000, s.c_tlm)) < 0) return 4;
  const ResourceUser users[2] = {{0, s.cs_ctrl}, {3, s.cs_tlm}};
  if (k.create_resource(users, 2) < 0) return 5;
  if (k.start(0) != Err::Ok) return 6;
  return 0;
}

}  // namespace

TEST(admission_the_nominal_set_is_accepted) {
  Kernel k;
  CHECK_EQ(build(k, Set{}), 0);
}

TEST(admission_the_stress_set_is_accepted) {
  Kernel k;
  Set s; s.c_a = 500; s.c_b = 1400; s.c_tlm = 3000;
  CHECK_EQ(build(k, s), 0);
}

TEST(admission_the_stress_set_with_load_a_at_1000_is_rejected) {
  Kernel k;
  Set s; s.c_a = 1000; s.c_b = 1400; s.c_tlm = 3000;                 // utilisation 1.15
  CHECK_EQ(build(k, s), 4);
  CHECK_EQ(k.task_count(), 3);                                       // the rejected task was rolled back
  CHECK_EQ(k.create_task(spec(10000, 100)), 3);                      // and its slot is free again
}

TEST(admission_blocking_alone_can_reject_a_set_at_57_percent) {
  Kernel k;
  Set s; s.cs_tlm = 950;                                             // ctrl would see 0.10 + 0.95 = 1.05
  CHECK_EQ(build(k, s), 5);
  CHECK_EQ(k.resource_count(), 0);
  CHECK_EQ(k.start(0), Err::Ok);                                     // the kernel is still usable without the resource
}

TEST(admission_a_critical_section_of_900_us_is_still_fine) {
  Kernel k;
  Set s; s.cs_tlm = 890;                                             // 0.10 + 0.89 = 0.99
  CHECK_EQ(build(k, s), 0);
}

TEST(admission_utilisation_of_exactly_one_is_accepted_and_one_microsecond_more_is_not) {
  Kernel k;
  CHECK(k.create_task(spec(1000, 500)) >= 0);
  CHECK(k.create_task(spec(1000, 500)) >= 0);
  CHECK_EQ(k.create_task(spec(1000, 1)), static_cast<int>(Err::NotSchedulable));
}

TEST(admission_blocking_by_a_task_with_the_same_deadline_does_not_count) {
  Kernel k;
  CHECK(k.create_task(spec(1000, 600)) >= 0);
  CHECK(k.create_task(spec(1000, 300)) >= 0);
  const ResourceUser users[2] = {{0, 400}, {1, 400}};                // equal deadlines: no blocking between them
  CHECK(k.create_resource(users, 2) >= 0);
}

TEST(levels_follow_the_relative_deadline_and_the_ceiling_is_the_highest_user) {
  Kernel k;
  CHECK_EQ(build(k, Set{}), 0);
  CHECK_EQ(k.task(0)->level, 4);                                     // ctrl > loadA > loadB > tlm
  CHECK_EQ(k.task(1)->level, 3);
  CHECK_EQ(k.task(2)->level, 2);
  CHECK_EQ(k.task(3)->level, 1);
  CHECK_EQ(k.resource_ceiling(0), 4);                                // users: ctrl (4) and tlm (1)
  CHECK_EQ(k.resource_ceiling(9), 0);
}

TEST(levels_equal_deadlines_share_a_level) {
  Kernel k;
  k.create_task(spec(2000, 100, 1000));
  k.create_task(spec(5000, 100, 1000));
  k.create_task(spec(5000, 100, 4000));
  CHECK_EQ(k.task(0)->level, 2);
  CHECK_EQ(k.task(1)->level, 2);
  CHECK_EQ(k.task(2)->level, 1);
}

TEST(levels_under_rm_follow_the_period) {
  KernelConfig cfg; cfg.policy = Policy::Rm;
  Kernel k(cfg);
  k.create_task(spec(2000, 100, 500));                               // short deadline but the longer period
  k.create_task(spec(1000, 100, 1000));
  CHECK_EQ(k.task(0)->level, 1);
  CHECK_EQ(k.task(1)->level, 2);
}

TEST(admission_the_rm_build_accepts_the_same_sets_as_edf) {
  KernelConfig cfg; cfg.policy = Policy::Rm;
  Kernel k(cfg);
  Set s; s.c_a = 500; s.c_b = 1400; s.c_tlm = 3000;
  CHECK_EQ(build(k, s), 0);
}

TEST(setup_rejects_bad_specifications) {
  Kernel k;
  CHECK_EQ(k.create_task(spec(0, 100)), static_cast<int>(Err::BadSpec));
  CHECK_EQ(k.create_task(spec(1000, 0)), static_cast<int>(Err::BadSpec));
  CHECK_EQ(k.create_task(spec(1000, 100, 2000)), static_cast<int>(Err::BadSpec));     // D > P
  CHECK_EQ(k.create_task(spec(1000, 600, 500)), static_cast<int>(Err::BadSpec));      // C > D
  TaskSpec z = spec(1000, 100);
  z.deadline_us = 0;
  CHECK_EQ(k.create_task(z), static_cast<int>(Err::BadSpec));                         // a zero deadline is not a deadline
  CHECK_EQ(k.task_count(), 0);
}

TEST(setup_limits_and_order) {
  Kernel k;
  for (size_t i = 0; i < kMaxTasks; ++i) CHECK(k.create_task(spec(100000, 10)) >= 0);
  CHECK_EQ(k.create_task(spec(100000, 10)), static_cast<int>(Err::TooManyTasks));
  const ResourceUser u[1] = {{0, 5}};
  for (size_t i = 0; i < kMaxResources; ++i) CHECK(k.create_resource(u, 1) >= 0);
  CHECK_EQ(k.create_resource(u, 1), static_cast<int>(Err::TooManyResources));
  CHECK_EQ(k.start(0), Err::Ok);
  CHECK_EQ(k.start(0), Err::Started);
  CHECK_EQ(k.create_task(spec(1000, 10)), static_cast<int>(Err::Started));
  CHECK_EQ(k.create_resource(u, 1), static_cast<int>(Err::Started));
}

TEST(setup_resource_arguments_are_checked) {
  Kernel k;
  k.create_task(spec(1000, 100));
  const ResourceUser ok[1] = {{0, 5}}, unknown[1] = {{3, 5}}, zero[1] = {{0, 0}};
  CHECK_EQ(k.create_resource(nullptr, 1), static_cast<int>(Err::BadResource));
  CHECK_EQ(k.create_resource(ok, 0), static_cast<int>(Err::BadResource));
  CHECK_EQ(k.create_resource(unknown, 1), static_cast<int>(Err::BadResource));
  CHECK_EQ(k.create_resource(zero, 1), static_cast<int>(Err::BadResource));
  CHECK_EQ(k.create_resource(ok, kMaxTasks + 1), static_cast<int>(Err::BadResource));
}

TEST(setup_start_needs_at_least_one_task_and_calls_before_start_are_refused) {
  Kernel k;
  CHECK_EQ(k.start(0), Err::BadSpec);
  CHECK_EQ(k.task_done(0), Err::NotStarted);
  CHECK_EQ(k.srp_lock(0, 0), Err::NotStarted);
  CHECK_EQ(k.srp_unlock(0, 0), Err::NotStarted);
  CHECK_EQ(k.release_from_isr(0, 0), Err::NotStarted);
  CHECK(k.next_event_us() == kNever);
  k.advance(100);                                                    // harmless before start
  CHECK(!k.take_resched());
}
