// 64-bit monotonic microseconds from a free-running 32-bit counter (KRN-5, P2.4).
#pragma once
#include <cstdint>

namespace rtk {

// on_tick() is called from the 1 kHz SysTick handler with the counter value, often enough that the counter wraps at
// most once between two ticks. now() may run in any context, also while a tick interrupts it.
//
// Correction to the roadmap sketch: it read the counter and THEN g_last. A tick between those two reads moves g_last
// above the counter value read earlier, c < l is then true without any wrap, and the time jumps by 2^32 us.
// Here g_last is read BEFORE the counter, and the snapshot is repeated unless both the high word and g_last are unchanged.
class TimeExtender {
 public:
  void on_tick(uint32_t cnt) {
    if (cnt < last_) ++hi_;
    last_ = cnt;
  }

  template <typename ReadCounter>
  uint64_t now(ReadCounter read_counter) const {
    uint32_t h, l, c;
    do {
      h = hi_;
      l = last_;
      c = read_counter();
    } while (h != hi_ || l != last_);
    if (c < l) ++h;                    // the counter wrapped since the last tick
    return (static_cast<uint64_t>(h) << 32) | c;
  }

 private:
  volatile uint32_t hi_ = 0;
  volatile uint32_t last_ = 0;
};

}  // namespace rtk
