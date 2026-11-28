#!/usr/bin/env python3
"""CAN response-time analysis and an offline bus simulation (BUS-1, BUS-3, AC-4).

rta()       worst-case response time per message, Davis, Burns, Bril and Lukkien (2007), revised analysis,
            non-preemptive fixed priority (lowest ID wins), at 1 Mbit/s unless told otherwise.
simulate()  a plain event simulation of the same bus; its worst latency must never exceed the rta() bound.
sim/bus.py is the online version of the same arbitration and is tested against run_bus() below.

    python tools/can_rta.py          prints the bound, the simulated worst case and the bus load for the default set

Times are integer microseconds of emulated time.
"""
import math
import random
import sys
from dataclasses import dataclass


def frame_bits(dlc):
    """Worst-case stuffed length of a standard (11-bit ID) data frame, including 3 bits of intermission:
    8n + 44 + floor((34 + 8n - 1) / 4) + 3 bits.  DLC 8 -> 135 bits, DLC 4 -> 95 bits."""
    if not 0 <= dlc <= 8:
        raise ValueError(f"classic CAN DLC is 0..8, got {dlc}")
    return 8 * dlc + 44 + (34 + 8 * dlc - 1) // 4 + 3


def frame_time_us(dlc, bit_time_us=1):
    return frame_bits(dlc) * bit_time_us


@dataclass(frozen=True)
class Message:
    can_id: int
    period_us: int          # period, or minimum inter-arrival time for an event message
    dlc: int = 8
    jitter_us: int = 0      # release jitter J
    event: bool = False     # event-triggered (rare): analysed, but left out of the nominal bus load
    name: str = ""


def default_message_set():
    """Roadmap section 5.2 / 5.5. The control frames are given there. The roadmap does not list the background
    frames, so these four (IDs, periods) are my reconstruction: they reproduce its 28.1% bus load and its
    270 / 365 / 905 us bounds. Replace them if you have the original set."""
    return [
        Message(0x100, 1_000, 8, name="plant state"),
        Message(0x200, 1_000, 4, name="actuator"),
        Message(0x300, 5_000, 8, name="background"),
        Message(0x400, 10_000, 8, name="background"),
        Message(0x500, 20_000, 8, name="background"),
        Message(0x600, 40_000, 8, name="background"),
        Message(0x700, 100_000, 8, event=True, name="ecu fault"),
    ]


def utilisation(messages, bit_time_us=1, include_events=False):
    return sum(frame_time_us(m.dlc, bit_time_us) / m.period_us for m in messages if include_events or not m.event)


def _ceil_div(a, b):
    return -(-a // b)


def rta(messages, bit_time_us=1, max_iter=10_000):
    """{can_id: worst-case response time in us}, measured from release (queued) to the end of the frame.
    A message that cannot be bounded (overload) maps to None."""
    msgs = sorted(messages, key=lambda m: m.can_id)
    c = {m.can_id: frame_time_us(m.dlc, bit_time_us) for m in msgs}
    out = {}
    for i, m in enumerate(msgs):
        hp, lp = msgs[:i], msgs[i + 1:]
        blocking = max((c[k.can_id] for k in lp), default=0)

        def interference(w):
            return sum(_ceil_div(w + k.jitter_us + bit_time_us, k.period_us) * c[k.can_id] for k in hp)

        t = c[m.can_id] + blocking                      # level-m busy period
        for _ in range(max_iter):
            t_new = blocking + interference(t) + _ceil_div(t + m.jitter_us + bit_time_us, m.period_us) * c[m.can_id]
            if t_new == t:
                break
            t = t_new
        else:
            out[m.can_id] = None
            continue
        instances = _ceil_div(t + m.jitter_us, m.period_us)
        worst = 0
        for q in range(instances):
            w = blocking + q * c[m.can_id]
            for _ in range(max_iter):
                w_new = blocking + q * c[m.can_id] + interference(w)
                if w_new == w:
                    break
                w = w_new
            else:
                worst = None
                break
            worst = max(worst, m.jitter_us + w - q * m.period_us + c[m.can_id])
        out[m.can_id] = worst
    return out


# --------------------------------------------------------------------------- offline simulation
def run_bus(releases, bit_time_us=1):
    """releases: iterable of (t_release_us, can_id, dlc). Non-preemptive, lowest ID first, ties by release order.
    Returns [(can_id, t_release, t_start, t_end)] in transmission order."""
    rel = sorted(((t, i, cid, dlc) for i, (t, cid, dlc) in enumerate(releases)))
    pending, out, free, idx = [], [], 0, 0
    while idx < len(rel) or pending:
        if not pending:
            free = max(free, rel[idx][0])
        while idx < len(rel) and rel[idx][0] <= free:
            pending.append(rel[idx])
            idx += 1
        pick = min(pending, key=lambda r: (r[2], r[1]))
        pending.remove(pick)
        t, _, cid, dlc = pick
        end = free + frame_time_us(dlc, bit_time_us)
        out.append((cid, t, free, end))
        free = end
    return out


def periodic_releases(messages, horizon_us, seed=0, random_phase=True):
    """Release pattern of the message set: a seeded random phase in [0, period) per message, plus a random
    jitter in [0, J] per frame."""
    rng = random.Random(seed)
    rel = []
    for m in sorted(messages, key=lambda m: m.can_id):
        t = rng.randrange(m.period_us) if random_phase else 0
        while t < horizon_us:
            rel.append((t + (rng.randint(0, m.jitter_us) if m.jitter_us else 0), m.can_id, m.dlc))
            t += m.period_us
    return rel


def worst_latency(frames):
    """{can_id: max(t_end - t_release)} from run_bus() output."""
    w = {}
    for cid, t, _, end in frames:
        w[cid] = max(w.get(cid, 0), end - t)
    return w


def simulate(messages, horizon_us=200_000, seed=0, random_phase=True, bit_time_us=1):
    return worst_latency(run_bus(periodic_releases(messages, horizon_us, seed, random_phase), bit_time_us))


def critical_instant(messages, target_id, bit_time_us=1):
    """Latency of `target_id` when every message is released together at t = 1 us and the longest lower-priority
    frame started 1 us earlier (so it blocks for its length minus 1 us). This is the worst case the analysis assumes."""
    msgs = sorted(messages, key=lambda m: m.can_id)
    lower = [m for m in msgs if m.can_id > target_id]
    rel = [(1, m.can_id, m.dlc) for m in msgs]
    if lower:
        blocker = max(lower, key=lambda m: frame_time_us(m.dlc, bit_time_us))
        rel.append((0, blocker.can_id, blocker.dlc))
    latencies = [end - t for cid, t, _, end in run_bus(rel, bit_time_us) if cid == target_id and t == 1]
    return latencies[0]


def main():
    msgs = default_message_set()
    bounds = rta(msgs)
    print(f"{'ID':>6} {'period us':>10} {'DLC':>3} {'frame us':>8} {'bound us':>9} {'crit.inst':>9} {'sim worst':>9}")
    sims = [simulate(msgs, 400_000, seed=s) for s in range(50)]
    for m in sorted(msgs, key=lambda m: m.can_id):
        worst = max(s[m.can_id] for s in sims)
        print(f"{m.can_id:#06x} {m.period_us:>10} {m.dlc:>3} {frame_time_us(m.dlc):>8} {bounds[m.can_id]:>9} "
              f"{critical_instant(msgs, m.can_id):>9} {worst:>9}")
    print(f"nominal bus load {utilisation(msgs) * 100:.1f}% (event frames left out)")
    ok = all(critical_instant(msgs, m.can_id) <= bounds[m.can_id] and max(s[m.can_id] for s in sims) <= bounds[m.can_id] for m in msgs)
    print("AC-4 (modelled worst latency <= analytic bound):", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
