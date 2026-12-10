// KRN-2, KRN-8, T-02, T-07: releases, deadlines, sporadic tasks, the trace and the logs.
#include "kernel/kernel.hpp"
#include "minitest.hpp"

using namespace rtk;

namespace {

TaskSpec periodic(uint32_t period, uint32_t c, uint32_t offset = 0, uint32_t deadline = 0) {
  TaskSpec s;
  s.period_us = period; s.deadline_us = deadline ? deadline : period; s.budget_us = c; s.offset_us = offset;
  return s;
}

TaskSpec sporadic(uint32_t min_interarrival, uint32_t c, uint32_t deadline) {
  TaskSpec s = periodic(min_interarrival, c, 0, deadline);
  s.sporadic = true;
  return s;
}

}  // namespace

TEST(release_periodic_task_with_an_offset) {
  Kernel k;
  k.create_task(periodic(1000, 100, 300, 800));
  CHECK_EQ(k.start(0), Err::Ok);
  CHECK_EQ(k.next_event_us(), 300);
  k.advance(299);
  CHECK(!k.take_resched());
  CHECK(k.task(0)->state == State::Waiting);
  k.advance(300);
  CHECK(k.take_resched());
  CHECK(k.task(0)->state == State::Ready);
  CHECK_EQ(k.task(0)->abs_deadline, 1100);                // release + relative deadline
  CHECK_EQ(k.task(0)->job_no, 1);
  CHECK_EQ(k.task(0)->next_release, 1300);
  CHECK_EQ(k.next_event_us(), 1100);                      // the deadline check comes before the next release
}

TEST(release_start_time_is_the_base_of_every_offset) {
  Kernel k;
  k.create_task(periodic(1000, 100, 50));
  k.start(7000);
  CHECK_EQ(k.next_event_us(), 7050);
}

TEST(release_a_job_still_running_when_its_next_release_comes_is_dropped_and_logged) {
  Kernel k;
  k.create_task(periodic(1000, 100, 300));
  k.start(0);
  k.advance(1500);                                        // late call: releases at 300 and 1300, deadline at 1300
  CHECK_EQ(k.task(0)->job_no, 1);                         // the job never ran, so the second release found it unfinished
  CHECK_EQ(k.task(0)->jobs_dropped, 1);
  CHECK_EQ(k.task(0)->deadline_misses, 1);
  CHECK_EQ(k.task(0)->next_release, 2300);
  CHECK_EQ(k.trace_size(), 3);
  CHECK_EQ(k.trace_at(0).event, static_cast<uint8_t>(Ev::Release));
  CHECK_EQ(k.trace_at(1).event, static_cast<uint8_t>(Ev::Miss));    // at equal times: the deadline check first,
  CHECK_EQ(k.trace_at(2).event, static_cast<uint8_t>(Ev::Drop));    // then the release that has to be dropped
  CHECK_EQ(k.trace_at(2).arg, 1);
  CHECK_EQ(k.trace_at(1).t_us, 1300);
}

TEST(release_events_are_handled_in_time_order_even_when_advance_is_called_late) {
  Kernel k;
  k.create_task(periodic(1000, 100, 0));
  k.create_task(periodic(1500, 100, 0));
  k.start(0);
  k.advance(3000);
  uint64_t last = 0;
  for (size_t i = 0; i < k.trace_size(); ++i) {
    CHECK(k.trace_at(i).t_us >= last);
    last = k.trace_at(i).t_us;
  }
}

TEST(sporadic_release_from_an_isr_respects_the_minimum_inter_arrival_time) {
  Kernel k;
  k.create_task(sporadic(5000, 300, 2000));
  k.start(0);
  CHECK(k.next_event_us() == kNever);                     // nothing is pending
  CHECK_EQ(k.release_from_isr(0, 1000), Err::Ok);         // the first request is served at once
  CHECK(k.take_resched());
  CHECK_EQ(k.task(0)->abs_deadline, 3000);
  k.schedule(1000);
  k.task_done(1300);
  CHECK_EQ(k.release_from_isr(0, 3000), Err::Ok);         // too early: 1000 + 5000 is the earliest
  CHECK(k.task(0)->state == State::Waiting);
  CHECK_EQ(k.next_event_us(), 6000);                      // deferred, not lost
  CHECK_EQ(k.release_from_isr(0, 4000), Err::Ok);         // a second early request coalesces with the first
  CHECK_EQ(k.next_event_us(), 6000);
  k.advance(6000);
  CHECK(k.task(0)->state == State::Ready);
  CHECK_EQ(k.task(0)->job_no, 2);
  CHECK_EQ(k.task(0)->release_time, 6000);
  CHECK_EQ(k.task(0)->abs_deadline, 8000);
}

TEST(sporadic_a_request_that_is_already_due_is_served_by_itself_and_not_twice) {
  Kernel k;
  k.create_task(sporadic(5000, 300, 2000));
  k.start(0);
  k.release_from_isr(0, 1000);
  k.schedule(1000);
  k.task_done(1300);
  k.release_from_isr(0, 3000);                            // deferred to 6000
  k.release_from_isr(0, 6500);                            // due now, before advance() ran: released at 6500
  CHECK_EQ(k.task(0)->job_no, 2);
  CHECK_EQ(k.task(0)->release_time, 6500);
  k.advance(7000);
  CHECK_EQ(k.task(0)->job_no, 2);                         // no second release
}

TEST(sporadic_requests_are_rejected_for_the_wrong_task) {
  Kernel k;
  k.create_task(periodic(1000, 100));
  k.create_task(sporadic(5000, 100, 2000));
  k.start(0);
  CHECK_EQ(k.release_from_isr(0, 10), Err::BadSpec);      // periodic task
  CHECK_EQ(k.release_from_isr(9, 10), Err::BadSpec);      // no such task
  CHECK_EQ(k.release_from_isr(1, 10), Err::Ok);
}

TEST(release_next_event_covers_budget_and_deadline_of_the_running_job) {
  Kernel k;
  k.create_task(periodic(10000, 400, 0, 5000));
  k.start(0);
  k.advance(0);
  k.schedule(0);
  CHECK_EQ(k.next_event_us(), 400);                       // budget expiry of the running job
  k.schedule(100);                                        // still the same job: 300 us of budget left
  CHECK_EQ(k.next_event_us(), 400);
  k.task_done(300);
  k.take_resched();
  CHECK_EQ(k.next_event_us(), 10000);                     // next release
}

TEST(trace_is_a_ring_that_keeps_the_newest_records) {
  Kernel k;
  k.create_task(periodic(1000, 100));
  k.start(0);
  for (uint64_t t = 0; t < 1300ull * 1000; t += 1000) k.advance(t);   // a Miss and a Drop every period
  CHECK_EQ(k.trace_size(), kTraceCap);
  CHECK(k.trace_dropped() > 0);
  CHECK(k.trace_at(kTraceCap - 1).t_us >= k.trace_at(0).t_us);
  CHECK(k.trace_at(kTraceCap - 1).t_us >= 1290ull * 1000);
}

TEST(miss_log_stops_at_its_capacity_without_losing_the_kernel) {
  Kernel k;
  TaskSpec s = periodic(1000, 100);
  s.miss_policy = MissPolicy::Abort;
  k.create_task(s);
  k.start(0);
  for (uint64_t t = 0; t < 100ull * 1000; t += 1000) { k.advance(t); k.advance(t + 999); }
  CHECK_EQ(k.miss_count(), kMissLogCap);
  CHECK_EQ(k.miss_at(0).action, MissPolicy::Abort);
}

TEST(fault_log_stops_at_its_capacity) {
  Kernel k;
  TaskSpec s = periodic(1000, 100);
  s.crit = Criticality::Hi;
  s.miss_policy = MissPolicy::Abort;                      // every job misses its deadline and is aborted: a fault per job
  k.create_task(s);
  k.start(0);
  for (uint64_t t = 0; t < 60ull * 1000; t += 1000) k.advance(t);
  CHECK_EQ(k.fault_count(), kFaultLogCap);
  CHECK_EQ(k.fault_at(0).code, kFaultHiDeadlineMiss);
  CHECK_EQ(k.fault_at(kFaultLogCap - 1).count, kFaultLogCap);
  CHECK(k.mode() == Mode::Degraded);
}

TEST(done_late_before_the_deadline_event_ran_is_still_recorded_as_a_miss) {
  Kernel k;
  TaskSpec s = periodic(5000, 100, 0, 1000);
  s.crit = Criticality::Hi;
  s.miss_policy = MissPolicy::SkipNext;
  k.create_task(s);
  k.start(0);
  k.advance(0);
  k.schedule(0);
  CHECK_EQ(k.task_done(1500), Err::Ok);                   // no advance(1000) in between: the deadline event never ran
  CHECK_EQ(k.miss_count(), 1);
  CHECK_EQ(k.miss_at(0).lateness_us, 500);
  CHECK_EQ(k.task(0)->deadline_misses, 1);
  CHECK_EQ(k.fault_count(), 1);
  CHECK_EQ(k.fault_at(0).code, kFaultHiDeadlineMiss);
  CHECK(k.mode() == Mode::Degraded);
  k.advance(5000);                                        // SkipNext: the next release is dropped
  CHECK_EQ(k.task(0)->jobs_dropped, 1);
  CHECK(k.task(0)->state == State::Waiting);
}
