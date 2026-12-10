// KRN-1, KRN-3, KRN-6, KRN-13, T-02, T-03, T-05, T-06: whole task sets on the fake CPU.
#include "harness.hpp"
#include "minitest.hpp"

using namespace harness;
using rtk::Policy;

TEST(scenario_nominal_set_meets_every_deadline_under_edf) {
  const Result r = run(roadmap_set(false, Policy::Edf, 200000));
  CHECK(r.admission == rtk::Err::Ok);
  for (const Stat& s : r.stats) CHECK_EQ(s.misses, 0);
  CHECK_EQ(r.stats[0].completed, 200);
  CHECK_EQ(r.stats[3].completed, 20);
  CHECK_EQ(r.violations, 0);
}

TEST(scenario_stress_set_95_percent_misses_nothing_under_edf_over_ten_hyperperiods) {
  const Result r = run(roadmap_set(true, Policy::Edf, 200000));        // hyperperiod 20 ms, 10 of them
  CHECK(r.admission == rtk::Err::Ok);
  for (const Stat& s : r.stats) { CHECK_EQ(s.misses, 0); CHECK_EQ(s.dropped, 0); CHECK_EQ(s.aborted, 0); }
  CHECK(r.misses.empty());
  CHECK_EQ(r.violations, 0);
}

TEST(scenario_the_same_stress_set_misses_under_rm_one_tlm_job_per_hyperperiod) {   // AC-2, E1
  const Result r = run(roadmap_set(true, Policy::Rm, 200000));
  CHECK(r.admission == rtk::Err::Ok);                                  // the EDF admission test still accepts it
  CHECK_EQ(r.stats[0].misses, 0);
  CHECK_EQ(r.stats[1].misses, 0);
  CHECK_EQ(r.stats[2].misses, 0);
  CHECK_EQ(r.stats[3].misses, 10);                                     // the roadmap's reference run: 10 of 10 hyperperiods
  REQUIRE(r.misses.size() == 10);
  for (const auto& m : r.misses) { CHECK_EQ(m.task, 3); CHECK_EQ(m.lateness_us, 800); }   // response 10,800 us against a deadline of 10,000
}

TEST(scenario_blocking_probe_ctrl_waits_once_for_the_critical_section) {            // P3.9
  Scenario s = roadmap_set(false, Policy::Edf, 3000);
  s.tasks[3].spec.offset_us = 0;                                       // tlm starts 100 us before the others
  for (int i = 0; i < 3; ++i) s.tasks[i].spec.offset_us = 100;
  const Result r = run(s);
  CHECK(r.admission == rtk::Err::Ok);
  CHECK_EQ(r.stats[0].max_response, 200);                              // 100 us blocked + 100 us C, within the analytic 250 us
  CHECK(r.stats[0].max_response <= 250);
  // tlm owns the resource from 50 to 200: ctrl (released at 100) starts at 200 and then runs to the end, uninterrupted
  const Segment* first_ctrl = nullptr;
  for (const Segment& g : r.segments) if (g.task == 0) { first_ctrl = &g; break; }
  CHECK(first_ctrl != nullptr);
  CHECK_EQ(first_ctrl->start, 200);
  CHECK_EQ(first_ctrl->end, 300);
  size_t preempted_ctrl = 0, start_ctrl = 0;
  for (const auto& t : r.trace) {
    if (t.task == 0 && t.job == 1 && t.event == static_cast<uint8_t>(rtk::Ev::Preempt)) ++preempted_ctrl;
    if (t.task == 0 && t.job == 1 && t.event == static_cast<uint8_t>(rtk::Ev::Start)) { ++start_ctrl; CHECK_EQ(t.t_us, 200); }
  }
  CHECK_EQ(preempted_ctrl, 0);                                         // no wait after the job started (KRN-7)
  CHECK_EQ(start_ctrl, 1);
  CHECK_EQ(r.violations, 0);
}

TEST(scenario_letting_ctrl_start_under_the_ceiling_trips_the_assertion) {            // P3.3
  Scenario s = roadmap_set(false, Policy::Edf, 3000);
  for (int i = 0; i < 3; ++i) s.tasks[i].spec.offset_us = 100;
  s.enforce_start_rule = false;
  const Result r = run(s);
  CHECK(r.violations >= 1);
}

TEST(scenario_a_set_that_fails_admission_never_runs) {
  Scenario s = roadmap_set(true, Policy::Edf, 1000);
  s.tasks[1].spec.budget_us = 1000;                                    // loadA 1000: utilisation 1.15
  s.tasks[1].work = 1000;
  const Result r = run(s);
  CHECK(r.admission == rtk::Err::NotSchedulable);
  CHECK(r.segments.empty());
}

TEST(scenario_idle_cpu_runs_nothing) {
  Scenario s;
  s.horizon_us = 5000;
  s.tasks.push_back(periodic(1000, 100, 100, rtk::Criticality::Hi, 4000));
  const Result r = run(s);
  REQUIRE(r.segments.size() == 1);
  CHECK_EQ(r.segments[0].start, 4000);
}

namespace {

bool same(const Result& a, const Result& b) {
  if (a.segments.size() != b.segments.size() || a.misses.size() != b.misses.size() || a.trace.size() != b.trace.size()) return false;
  for (size_t i = 0; i < a.segments.size(); ++i) if (!(a.segments[i] == b.segments[i])) return false;
  for (size_t i = 0; i < a.misses.size(); ++i)
    if (a.misses[i].t_us != b.misses[i].t_us || a.misses[i].lateness_us != b.misses[i].lateness_us) return false;
  for (size_t i = 0; i < a.trace.size(); ++i)
    if (a.trace[i].t_us != b.trace[i].t_us || a.trace[i].event != b.trace[i].event || a.trace[i].task != b.trace[i].task) return false;
  for (size_t i = 0; i < a.stats.size(); ++i)
    if (a.stats[i].completed != b.stats[i].completed || a.stats[i].misses != b.stats[i].misses || a.stats[i].max_response != b.stats[i].max_response) return false;
  return a.violations == b.violations && a.mode == b.mode;
}

}  // namespace

TEST(scenario_jumping_between_events_gives_the_same_result_as_stepping_every_microsecond) {
  // checks next_event_us(): if it ever returned a time that is too late, the jumping run would differ
  for (int variant = 0; variant < 5; ++variant) {
    Scenario s = variant < 2 ? roadmap_set(variant == 1, Policy::Edf, 60000)
              : variant == 2 ? roadmap_set(true, Policy::Rm, 60000)
              : roadmap_set(false, Policy::Edf, 20000);
    if (variant == 3) { for (int i = 0; i < 3; ++i) s.tasks[i].spec.offset_us = 100; }
    if (variant == 4) { s.tasks[1].work = 900; s.tasks[1].spec.budget_us = 400; }        // loadA overruns and is aborted
    const Result step = run(s, Drive::Step);
    const Result jump = run(s, Drive::Jump);
    CHECK(same(step, jump));
    if (variant == 4) CHECK(step.stats[1].aborted > 0);
  }
}

TEST(scenario_dispatching_only_when_asked_gives_the_same_result_as_dispatching_at_every_step) {
  // checks take_resched(): if the kernel ever forgot to ask for a reschedule, the lazy run would differ
  for (int variant = 0; variant < 4; ++variant) {
    Scenario s = variant == 0 ? roadmap_set(false, Policy::Edf, 40000)
               : variant == 1 ? roadmap_set(true, Policy::Edf, 40000)
               : variant == 2 ? roadmap_set(true, Policy::Rm, 40000)
               : roadmap_set(false, Policy::Edf, 20000);
    if (variant == 3) { for (int i = 0; i < 3; ++i) s.tasks[i].spec.offset_us = 100; }
    CHECK(same(run(s, Drive::Step, false), run(s, Drive::Step, true)));
  }
}
