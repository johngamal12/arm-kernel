#include "kernel/time64.hpp"
#include "minitest.hpp"

using rtk::TimeExtender;

TEST(time_counts_microseconds_across_two_wraps_of_the_32_bit_counter) {
  TimeExtender te;
  uint64_t real = 0xFFFFF000ull;                        // 4 ms before the first wrap
  uint64_t checked = 0;
  for (int ms = 0; ms < 8'600'000; ++ms) {              // 2 wraps at a 1 ms tick
    real += 1000;
    te.on_tick(static_cast<uint32_t>(real));
    const uint64_t probe = real + 250;                   // a read 250 us after the tick
    CHECK_EQ(te.now([&] { return static_cast<uint32_t>(probe); }), probe);
    ++checked;
    if (mt::failures()) return;
  }
  CHECK(checked > 0);
}

TEST(time_read_just_after_a_wrap_before_the_next_tick) {
  TimeExtender te;
  te.on_tick(0xFFFFFF00u);
  CHECK_EQ(te.now([] { return 0x10u; }), (1ull << 32) | 0x10u);   // c < last: the counter wrapped since the tick
  CHECK_EQ(te.now([] { return 0xFFFFFFF0u; }), 0xFFFFFFF0ull);
}

TEST(time_a_tick_between_two_reads_does_not_jump_by_2_pow_32) {
  // The sketch in the roadmap read the counter and then 'last': this tick lands between those reads without a wrap.
  TimeExtender te;
  te.on_tick(1000);
  const uint32_t reads[2] = {1500, 1700};
  int n = 0;
  const uint64_t t = te.now([&] {
    const uint32_t v = reads[n++];
    if (n == 1) te.on_tick(1600);                        // the SysTick fires right after the first read
    return v;
  });
  CHECK_EQ(t, 1700);                                     // the snapshot is retried, and is consistent
}

TEST(time_a_tick_with_a_wrap_between_two_reads) {
  TimeExtender te;
  te.on_tick(0xFFFFFF00u);
  const uint32_t reads[2] = {0xFFFFFFF0u, 0x30u};
  int n = 0;
  const uint64_t t = te.now([&] {
    const uint32_t v = reads[n++];
    if (n == 1) te.on_tick(0x20u);                       // wrap detected by the tick
    return v;
  });
  CHECK_EQ(t, (1ull << 32) | 0x30u);
}

TEST(time_two_reads_one_millisecond_apart_differ_by_1000) {
  TimeExtender te;
  uint32_t cnt = 12345;
  te.on_tick(cnt);
  const uint64_t a = te.now([&] { return cnt; });
  cnt += 1000;
  te.on_tick(cnt);
  const uint64_t b = te.now([&] { return cnt; });
  CHECK_EQ(b - a, 1000);
}
