#include <cstdio>
#include <cstring>
#include "minitest.hpp"

int main(int argc, char** argv) {
  int ran = 0, failed = 0;
  for (const auto& c : mt::registry()) {
    if (argc > 1 && !std::strstr(c.name, argv[1])) continue;
    const int before = mt::failures();
    c.fn();
    ++ran;
    if (mt::failures() != before) { ++failed; std::printf("FAIL %s\n", c.name); }
    else if (argc > 1) std::printf("PASS %s\n", c.name);
  }
  std::printf("%d tests, %d failed\n", ran, failed);
  return failed ? 1 : 0;
}
