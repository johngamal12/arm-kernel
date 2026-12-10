// A tiny test framework so the host tests need nothing installed except a C++17 compiler.
#pragma once
#include <cstdio>
#include <vector>

namespace mt {
struct Case { const char* name; void (*fn)(); };
inline std::vector<Case>& registry() { static std::vector<Case> r; return r; }
struct Reg { Reg(const char* n, void (*f)()) { registry().push_back({n, f}); } };
inline int& failures() { static int f = 0; return f; }
}  // namespace mt

#define TEST(name) static void name(); static mt::Reg reg_##name(#name, name); static void name()
#define CHECK(cond) do { if (!(cond)) { std::printf("    CHECK failed: %s  (%s:%d)\n", #cond, __FILE__, __LINE__); ++mt::failures(); } } while (0)
#define CHECK_EQ(a, b) do { const long long va_ = static_cast<long long>(a), vb_ = static_cast<long long>(b); \
  if (va_ != vb_) { std::printf("    CHECK_EQ failed: %s == %s  (%s:%d)\n      got %lld, want %lld\n", #a, #b, __FILE__, __LINE__, va_, vb_); ++mt::failures(); } } while (0)
#define REQUIRE(cond) do { if (!(cond)) { std::printf("    REQUIRE failed: %s  (%s:%d)\n", #cond, __FILE__, __LINE__); ++mt::failures(); return; } } while (0)
