"""The show profile: a scripted sequence of pushes and cart-position targets, so that a run is worth watching.

The normal runs hold the cart at x = 0 with a 3 N tap every 3 s; the pole never moves more than 0.05 rad. That is the right test and a dull picture.
In a show run the bridge does two things, both on the plant side of the CAN link, so the firmware is the same binary and the same control law:

  1. Pushes: forces on the cart (not saturated, like the normal tap) at fixed times, 8 to 12 N for 0.2 to 0.3 s, in both directions.
  2. A moving cart-position target x_ref(t). The controller regulates the cart position it is told about, so the bridge reports
     x - x_ref (and x_dot - x_ref_dot) in the sensor frame: the controller drives that to zero and the cart goes to x_ref.
     The target moves with a raised-cosine ramp (smooth speed and acceleration), so the pole leans into every move instead of being jerked.

Nothing here reads a clock: the profile is a pure function of the emulated time, so a show run is as repeatable as any other (two runs, same files).
The profile repeats every CYCLE_S seconds. The CTL-2 limits (0.2 rad, +-1 m) are checked on the true plant state as always.

The pushes of the profile replace the periodic tap in show runs. Files of a show run are not comparable with those of a normal run (the input differs);
compare a show run with MPU and injected faults against a show run without them, as phase 5 does for the normal profile."""
import math
from dataclasses import dataclass

CYCLE_S = 60.0

# (start s, target x m, ramp s): the target holds its last value until the start, then moves with a raised-cosine ramp
MOVES = (
    (8.0, +0.50, 1.5),
    (19.0, -0.50, 2.5),
    (30.0, 0.00, 1.5),
    (40.0, +0.60, 3.0),
    (53.0, 0.00, 3.0),
)
# (time s, force N on the cart, length s): shoves of 8 to 12 N for 0.2 to 0.3 s, never during a move or the settling after it
PUSHES = (
    (3.0, +12.0, 0.20),
    (14.0, -12.0, 0.20),
    (25.0, +10.0, 0.30),
    (36.0, -12.0, 0.20),
    (48.0, -8.0, 0.30),
)


@dataclass(frozen=True)
class ShowProfile:
    moves: tuple = MOVES
    pushes: tuple = PUSHES
    cycle_s: float = CYCLE_S

    def _t(self, t_us):
        return (t_us % round(self.cycle_s * 1e6)) / 1e6          # the cycle in whole microseconds, so a repeat is exactly the same time

    def reference(self, t_us):
        """(x_ref m, x_ref_dot m/s) at an emulated time in microseconds."""
        t, x0 = self._t(t_us), 0.0
        for start, target, ramp in self.moves:
            if t < start:
                return x0, 0.0
            if t < start + ramp:
                u = (t - start) / ramp
                x = x0 + (target - x0) * 0.5 * (1.0 - math.cos(math.pi * u))
                v = (target - x0) * 0.5 * math.pi * math.sin(math.pi * u) / ramp
                return x, v
            x0 = target
        return x0, 0.0

    def push(self, t_us):
        """Extra force on the cart in newtons at an emulated time in microseconds."""
        t = self._t(t_us)
        for at, force, length in self.pushes:
            if at <= t < at + length:
                return force
        return 0.0

    def describe(self):
        return {"profile": "show", "cycle_s": self.cycle_s, "moves": len(self.moves), "pushes": len(self.pushes),
                "peak_target_m": max((abs(m[1]) for m in self.moves), default=0.0), "peak_push_N": max((abs(p[1]) for p in self.pushes), default=0.0)}
