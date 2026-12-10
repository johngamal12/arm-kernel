#include "kernel/edf.hpp"
#include "minitest.hpp"

using namespace rtk;

namespace {
Tcb mk(uint8_t id, State st, uint64_t deadline, Level level = 1, bool started = false, uint32_t period = 1000) {
  Tcb t;
  t.id = id; t.state = st; t.abs_deadline = deadline; t.level = level; t.started = started; t.spec.period_us = period;
  return t;
}
}  // namespace

TEST(edf_earliest_deadline_wins) {
  Tcb t[3] = {mk(0, State::Ready, 300), mk(1, State::Ready, 100), mk(2, State::Ready, 200)};
  CHECK_EQ(pick_next(t, 3, 0, Policy::Edf)->id, 1);
}

TEST(edf_equal_deadlines_go_to_the_lowest_id) {
  Tcb t[3] = {mk(0, State::Ready, 500), mk(1, State::Ready, 100), mk(2, State::Ready, 100)};
  CHECK_EQ(pick_next(t, 3, 0, Policy::Edf)->id, 1);
}

TEST(edf_skips_jobs_that_are_not_ready) {
  Tcb t[3] = {mk(0, State::Waiting, 10), mk(1, State::Dead, 20), mk(2, State::Ready, 900)};
  CHECK_EQ(pick_next(t, 3, 0, Policy::Edf)->id, 2);
}

TEST(edf_running_job_counts_as_runnable) {
  Tcb t[2] = {mk(0, State::Running, 100, 1, true), mk(1, State::Ready, 200)};
  CHECK_EQ(pick_next(t, 2, 0, Policy::Edf)->id, 0);
}

TEST(edf_empty_ready_set_means_idle) {
  Tcb t[2] = {mk(0, State::Waiting, 10), mk(1, State::Waiting, 20)};
  CHECK(pick_next(t, 2, 0, Policy::Edf) == nullptr);
  CHECK(pick_next(t, 0, 0, Policy::Edf) == nullptr);
}

TEST(srp_a_job_starts_only_above_the_ceiling) {
  Tcb t[2] = {mk(0, State::Ready, 100, 3), mk(1, State::Ready, 500, 1)};
  CHECK_EQ(pick_next(t, 2, 2, Policy::Edf)->id, 0);      // level 3 > ceiling 2: may start
  CHECK_EQ(pick_next(t, 2, 3, Policy::Edf)->id, 0);      // level 3 is not above ceiling 3, but nothing has started: falls back to the best job, never idles
}

TEST(srp_the_blocked_job_waits_and_the_started_job_continues) {
  // job 0 (earliest deadline, level 3) is blocked by ceiling 3; job 1 holds the resource and has started
  Tcb t[2] = {mk(0, State::Ready, 100, 3), mk(1, State::Ready, 500, 1, true)};
  CHECK_EQ(pick_next(t, 2, 3, Policy::Edf)->id, 1);
}

TEST(srp_a_later_deadline_job_may_not_jump_the_queue_of_a_blocked_one) {
  // SRS wording: a job starts only if it has the earliest deadline AND its level exceeds the ceiling.
  // job 0 is the earliest but blocked; job 2 has a high level but a later deadline: it must NOT start.
  Tcb t[3] = {mk(0, State::Ready, 100, 2), mk(1, State::Ready, 900, 1, true), mk(2, State::Ready, 200, 5)};
  CHECK_EQ(pick_next(t, 3, 3, Policy::Edf)->id, 1);
}

TEST(srp_a_started_job_is_always_eligible_whatever_its_level) {
  Tcb t[2] = {mk(0, State::Ready, 100, 1, true), mk(1, State::Ready, 200, 9)};
  CHECK_EQ(pick_next(t, 2, 9, Policy::Edf)->id, 0);
}

TEST(srp_without_a_started_job_the_best_job_is_returned_rather_than_idling) {
  Tcb t[1] = {mk(0, State::Ready, 100, 1)};
  CHECK_EQ(pick_next(t, 1, 5, Policy::Edf)->id, 0);      // cannot happen with a consistent kernel; must not deadlock
}

TEST(rm_orders_by_period_and_ignores_deadlines) {
  Tcb t[3] = {mk(0, State::Ready, 100, 1, false, 5000), mk(1, State::Ready, 900, 1, false, 1000), mk(2, State::Ready, 50, 1, false, 1000)};
  CHECK_EQ(pick_next(t, 3, 0, Policy::Rm)->id, 1);       // period 1000, lowest id of the two
}
