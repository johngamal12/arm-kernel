"""Online CAN bus model (BUS-1, BUS-2, BUS-3): one shared medium, non-preemptive frames, lowest ID wins.
This is the online version of run_bus() in tools/can_rta.py, and is tested against it frame by frame.

How the bridge uses it (all times are integer microseconds of emulated time):
    bus.submit(frame, t_us, source)        a node queues a frame at t_us ("bridge" or "ecu")
    bus.deliver_due(t_us, dest="ecu")      frames that have FINISHED on the bus by t_us, addressed to dest, once each
    bus.newest_actuator(before_us)         newest 0x200 frame that has finished by before_us (for the plant)
Rule: you may submit a frame at time t only if t is not earlier than the largest time already passed to
deliver_due() or newest(); the bus raises ValueError otherwise. The bridge loop satisfies this by construction.
(Why: a transmission is committed as soon as the bus starts it, so a frame queued 'in the past' would change history.)
"""
import random
from dataclasses import dataclass

from sim import can_codec as cc
from tools.can_rta import frame_time_us

SOURCES = ("bridge", "ecu")


@dataclass(frozen=True)
class Frame:
    can_id: int
    data: bytes = b""
    ext: bool = False

    def __post_init__(self):
        if not self.ext and not 0 <= self.can_id <= 0x7FF:
            raise ValueError(f"11-bit ID expected, got {self.can_id:#x}")
        if len(self.data) > 8:
            raise ValueError("classic CAN carries at most 8 data bytes")


@dataclass(frozen=True)
class Delivered:
    frame: Frame
    source: str
    t_submit: int
    t_start: int
    t_end: int

    @property
    def latency_us(self):
        return self.t_end - self.t_submit


@dataclass
class _Pending:
    frame: Frame
    source: str
    t_submit: int
    seq: int


class Bus:
    def __init__(self, bit_time_us=1):
        self.bit_time_us = bit_time_us
        self._pending = []
        self._log = []                        # every committed transmission, in bus order (t_end increasing)
        self._cursor = {"ecu": 0, "bridge": 0}
        self._free_at = 0
        self._horizon = 0
        self._seq = 0

    # ---- nodes -------------------------------------------------------------------
    def submit(self, frame, t_us, source):
        if source not in SOURCES:
            raise ValueError(f"source must be one of {SOURCES}")
        if t_us < self._horizon:
            raise ValueError(f"cannot queue a frame at {t_us} us: the bus has already been advanced to {self._horizon} us")
        self._pending.append(_Pending(frame, source, t_us, self._seq))
        self._seq += 1

    def deliver_due(self, t_us, dest="ecu"):
        """Finished frames for `dest` ('ecu' receives what the bridge sent, 'bridge' what the ECU sent), each once."""
        if dest not in SOURCES:
            raise ValueError(f"dest must be one of {SOURCES}")
        self._advance(t_us)
        out, i = [], self._cursor[dest]
        while i < len(self._log) and self._log[i].t_end <= t_us:
            if self._log[i].source != dest:
                out.append(self._log[i])
            i += 1
        self._cursor[dest] = i
        return out

    def newest(self, can_id, before_us):
        """Newest finished frame with this ID whose last bit is at or before `before_us`, or None."""
        self._advance(before_us)
        for rec in reversed(self._log):
            if rec.t_end <= before_us and rec.frame.can_id == can_id:
                return rec
        return None

    def newest_actuator(self, before_us):
        return self.newest(cc.ID_ACTUATOR, before_us)

    # ---- inspection --------------------------------------------------------------
    @property
    def log(self):
        """Every transmission the bus has started so far (a frame still on the wire has t_end in the future)."""
        return list(self._log)

    def busy_fraction(self, t0_us, t1_us):
        busy = sum(max(0, min(r.t_end, t1_us) - max(r.t_start, t0_us)) for r in self._log)
        return busy / (t1_us - t0_us)

    # ---- internals ---------------------------------------------------------------
    def _advance(self, t_us):
        """Start every transmission that begins strictly before t_us. A frame that would start exactly at t_us is
        left alone, so a frame submitted at t_us can still take part in that arbitration."""
        while self._pending:
            start = max(self._free_at, min(p.t_submit for p in self._pending))
            if start >= t_us:
                break
            ready = [p for p in self._pending if p.t_submit <= start]
            win = min(ready, key=lambda p: (p.frame.can_id, p.seq))
            self._pending.remove(win)
            end = start + frame_time_us(len(win.frame.data), self.bit_time_us)
            self._log.append(Delivered(win.frame, win.source, win.t_submit, start, end))
            self._free_at = end
        self._horizon = max(self._horizon, t_us)


# ------------------------------------------------------------------------------ background load (BUS-2)
@dataclass(frozen=True)
class LoadSpec:
    can_id: int
    period_us: int
    dlc: int = 8
    jitter_us: int = 0
    offset_us: int = 0


class LoadGenerator:
    """Seeded background traffic sent by the bridge. release_until(bus, t_us) queues every frame whose nominal
    release time is before t_us, exactly once. Call it once per plant step with the end of that step."""

    def __init__(self, specs, seed=0):
        self.specs = list(specs)
        self._rng = random.Random(seed)
        self._next = [s.offset_us for s in self.specs]

    def release_until(self, bus, t_us):
        due = []
        for i, s in enumerate(self.specs):
            while self._next[i] < t_us:
                jitter = self._rng.randint(0, s.jitter_us) if s.jitter_us else 0
                due.append((self._next[i] + jitter, i))
                self._next[i] += s.period_us
        for t, i in sorted(due):
            bus.submit(Frame(self.specs[i].can_id, bytes(self.specs[i].dlc)), t, "bridge")
