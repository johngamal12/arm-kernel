// KRN-6, KRN-7, T-06: system ceiling, the start rule, and the assertion that no request ever blocks.
#include "kernel/kernel.hpp"
#include "minitest.hpp"

using namespace rtk;

namespace {

TaskSpec spec(uint32_t period, uint32_t c, uint32_t offset = 0, uint32_t deadline = 0) {
  TaskSpec s;
  s.period_us = period; s.deadline_us = deadline ? deadline : period; s.budget_us = c; s.offset_us = offset;
  return s;
}

size_t count_events(const Kernel& k, Ev e) {
  size_t n = 0;
  for (size_t i = 0; i < k.trace_size(); ++i) n += k.trace_at(i).event == static_cast<uint8_t>(e);
  return n;
}

// A (id 0): D 1000, released at 100.  B (id 1): D 5000, released at 0.  Resource 0 is used by both.
void make_ab(Kernel& k) {
  k.create_task(spec(1000, 300, 100));
  k.create_task(spec(5000, 2000, 0));
  const ResourceUser u[2] = {{0, 100}, {1, 400}};
  k.create_resource(u, 2);
  k.start(0);
}

}  // namespace

TEST(srp_a_job_that_would_hit_a_held_resource_does_not_start) {
  Kernel k;
  make_ab(k);
  k.advance(0);
  CHECK(k.take_resched());
  CHECK_EQ(k.schedule(0)->id, 1);                         // B runs
  CHECK_EQ(k.srp_lock(0, 10), Err::Ok);
  CHECK_EQ(k.sys_ceiling(), 2);                           // the ceiling of the resource: the level of A
  k.advance(100);                                         // A released, earlier deadline
  CHECK(k.take_resched());
  CHECK_EQ(k.schedule(100)->id, 1);                       // but it may not start: B continues
  CHECK_EQ(count_events(k, Ev::Preempt), 0);
  CHECK_EQ(k.srp_unlock(0, 150), Err::Ok);
  CHECK_EQ(k.sys_ceiling(), 0);
  CHECK(k.take_resched());                                // dropping the ceiling asks for a reschedule
  CHECK_EQ(k.schedule(150)->id, 0);                       // now A starts, B is preempted
  CHECK_EQ(count_events(k, Ev::Preempt), 1);
  CHECK_EQ(k.violations(), 0);
}

TEST(srp_the_assertion_fires_if_a_job_is_let_start_under_a_ceiling) {
  KernelConfig cfg; cfg.enforce_start_rule = false;       // break the start rule on purpose
  Kernel k(cfg);
  make_ab(k);
  k.advance(0);
  k.schedule(0);
  CHECK_EQ(k.srp_lock(0, 10), Err::Ok);
  k.advance(100);
  CHECK_EQ(k.schedule(100)->id, 0);                       // A starts although the resource is held ...
  CHECK_EQ(k.srp_lock(0, 110), Err::Violation);           // ... and its request would block: KRN-7
  CHECK_EQ(k.violations(), 1);
  CHECK_EQ(k.sys_ceiling(), 2);                           // nothing was changed by the refused request
}

TEST(srp_bad_requests_are_violations_and_change_nothing) {
  Kernel k;
  k.create_task(spec(1000, 100));
  k.create_task(spec(5000, 100));
  k.create_task(spec(9000, 100));
  const ResourceUser u[1] = {{0, 10}};
  k.create_resource(u, 1);
  k.start(0);
  CHECK_EQ(k.srp_lock(0, 0), Err::Violation);             // no job is running
  CHECK_EQ(k.srp_unlock(0, 0), Err::Violation);
  k.advance(0);
  k.schedule(0);                                           // task 0 runs
  CHECK_EQ(k.srp_lock(7, 1), Err::Violation);             // no such resource
  CHECK_EQ(k.srp_unlock(0, 1), Err::Violation);           // not held
  CHECK_EQ(k.srp_lock(0, 2), Err::Ok);
  CHECK_EQ(k.srp_lock(0, 3), Err::Violation);             // already held by this job
  CHECK_EQ(k.violations(), 5);
  CHECK_EQ(count_events(k, Ev::Fault), 5);
}

TEST(srp_a_task_that_is_not_a_user_cannot_lock) {
  Kernel k;
  k.create_task(spec(1000, 100));
  k.create_task(spec(5000, 100));
  const ResourceUser u[1] = {{1, 10}};                    // only task 1 uses the resource
  k.create_resource(u, 1);
  k.start(0);
  k.advance(0);
  CHECK_EQ(k.schedule(0)->id, 0);
  CHECK_EQ(k.srp_lock(0, 1), Err::Violation);
}

TEST(srp_resources_nest_and_unlock_in_reverse_order) {
  Kernel k;
  k.create_task(spec(1000, 100, 0));                      // A: level 2
  k.create_task(spec(5000, 100, 0));                      // B: level 1
  const ResourceUser r0[1] = {{1, 10}};                   // used by B only: ceiling 1
  const ResourceUser r1[2] = {{0, 10}, {1, 10}};          // ceiling 2
  k.create_resource(r0, 1);
  k.create_resource(r1, 2);
  k.start(0);
  k.advance(0);
  // both released at 0: A (earlier deadline) runs; finish it so that B runs
  CHECK_EQ(k.schedule(0)->id, 0);
  k.task_done(50);
  k.take_resched();
  CHECK_EQ(k.schedule(50)->id, 1);
  CHECK_EQ(k.srp_lock(0, 60), Err::Ok);
  CHECK_EQ(k.sys_ceiling(), 1);
  CHECK_EQ(k.srp_lock(1, 61), Err::Ok);
  CHECK_EQ(k.sys_ceiling(), 2);
  CHECK_EQ(k.srp_unlock(0, 62), Err::Violation);          // not the innermost lock
  CHECK_EQ(k.srp_unlock(1, 63), Err::Ok);
  CHECK_EQ(k.sys_ceiling(), 1);
  CHECK_EQ(k.srp_unlock(0, 64), Err::Ok);
  CHECK_EQ(k.sys_ceiling(), 0);
}

TEST(srp_a_job_that_ends_while_holding_a_lock_is_a_violation_and_the_lock_is_released) {
  Kernel k;
  make_ab(k);
  k.advance(0);
  k.schedule(0);
  k.srp_lock(0, 10);
  CHECK_EQ(k.task_done(500), Err::Violation);
  CHECK_EQ(k.sys_ceiling(), 0);
  CHECK_EQ(k.violations(), 1);
}

TEST(srp_task_done_without_a_running_job_is_refused) {
  Kernel k;
  make_ab(k);
  CHECK_EQ(k.task_done(0), Err::Violation);
}
