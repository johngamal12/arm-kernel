// Reads one scenario on stdin, runs it on the fake CPU, prints the result. Used by sim/tests/test_kernel_golden.py to compare
// the C++ kernel with the independent Python reference in tools/sched_tools.py.
//   policy EDF|RM            horizon <us>
//   task <period> <deadline> <budget> <offset> <work> HI|LO cont|skip|abort [cs <res> <offset> <len>]...
//   resource <task>:<cs_us> ...
#include <cstdio>
#include <iostream>
#include <sstream>
#include <string>

#include "harness.hpp"

int main(int argc, char** argv) {
  harness::Scenario sc;
  harness::Drive drive = harness::Drive::Step;
  bool always = false;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--jump") drive = harness::Drive::Jump;
    if (std::string(argv[i]) == "--always") always = true;
  }
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream in(line);
    std::string key;
    in >> key;
    if (key == "policy") { std::string p; in >> p; sc.policy = p == "RM" ? rtk::Policy::Rm : rtk::Policy::Edf; }
    else if (key == "horizon") { in >> sc.horizon_us; }
    else if (key == "task") {
      harness::TaskDef t;
      std::string crit, pol, w;
      in >> t.spec.period_us >> t.spec.deadline_us >> t.spec.budget_us >> t.spec.offset_us >> t.work >> crit >> pol;
      t.spec.crit = crit == "HI" ? rtk::Criticality::Hi : rtk::Criticality::Lo;
      t.spec.miss_policy = pol == "skip" ? rtk::MissPolicy::SkipNext : pol == "abort" ? rtk::MissPolicy::Abort : rtk::MissPolicy::Continue;
      while (in >> w) {
        if (w == "cs") { unsigned r, o, l; in >> r >> o >> l; t.cs.push_back({static_cast<uint8_t>(r), o, l}); }
      }
      sc.tasks.push_back(t);
    } else if (key == "resource") {
      std::vector<rtk::ResourceUser> users;
      std::string tok;
      while (in >> tok) {
        unsigned task, cs;
        if (std::sscanf(tok.c_str(), "%u:%u", &task, &cs) == 2) users.push_back({static_cast<uint8_t>(task), cs});
      }
      sc.resources.push_back(users);
    }
  }
  const harness::Result r = harness::run(sc, drive, always);
  std::printf("admission %d\n", static_cast<int>(r.admission));
  for (const auto& g : r.segments) std::printf("seg %llu %llu %d %u\n", (unsigned long long)g.start, (unsigned long long)g.end, g.task, g.job);
  for (const auto& m : r.misses) std::printf("miss %llu %d %u %u %d\n", (unsigned long long)m.t_us, m.task, m.job, m.lateness_us, static_cast<int>(m.action));
  for (const auto& f : r.faults) std::printf("fault %llu %d %d %u\n", (unsigned long long)f.t_us, f.code, f.task, f.count);
  for (size_t i = 0; i < r.stats.size(); ++i)
    std::printf("stat %zu %u %u %u %u %llu\n", i, r.stats[i].completed, r.stats[i].dropped, r.stats[i].aborted, r.stats[i].misses, (unsigned long long)r.stats[i].max_response);
  std::printf("mode %d\nviolations %u\n", static_cast<int>(r.mode), r.violations);
  return 0;
}
