"""Nonlinear cart-pole plant (PLN-1, PLN-2). The dynamics live in tools/lqr_design.py so the model that designs the
controller and the model that simulates it can never drift apart. Adds seeded Gaussian sensor noise, int16
quantisation on the CAN grid, and force saturation."""
import math
from dataclasses import dataclass

import numpy as np

from sim import can_codec as cc
from sim.plants.base import Plant, PlantState
from tools.lqr_design import Params, rk4_step


@dataclass(frozen=True)
class SensorNoise:
    """Standard deviations of the Gaussian sensor noise. These defaults are my choice (about 2 LSB); move them to
    config/scenario.yaml and treat them as parameters, not as results."""
    theta: float = 2e-4         # rad
    theta_dot: float = 2e-3     # rad/s
    x: float = 2e-4             # m
    x_dot: float = 2e-3         # m/s


NO_NOISE = SensorNoise(0.0, 0.0, 0.0, 0.0)


@dataclass(frozen=True)
class CartPoleConfig:
    params: Params = Params()
    noise: SensorNoise = SensorNoise()
    theta0: float = 0.05            # initial pole angle [rad]
    max_internal_dt: float = 1e-3   # RK4 step never larger than this (PLN-1: no larger than the plant step)
    theta_limit: float = 0.2        # CTL-2


class CartPole(Plant):
    def __init__(self, config=CartPoleConfig()):
        self.cfg = config
        self.reset(0)

    # ---- adapter interface -------------------------------------------------
    def reset(self, seed):
        self._rng = np.random.default_rng(seed)
        self._s = (self.cfg.theta0, 0.0, 0.0, 0.0)
        self._disturbance = 0.0
        self.t = 0.0
        self.last_force = 0.0
        self.saturation_count = 0
        self.peak_theta = abs(self._s[0])
        self.peak_x = 0.0
        self._sense()

    def step(self, dt, u):
        if not math.isfinite(u):
            raise ValueError(f"actuator command {u!r}")
        lim = self.cfg.params.force_limit
        f = max(-lim, min(lim, u))
        if f != u:
            self.saturation_count += 1
        self.last_force = f
        n = max(1, math.ceil(dt / self.cfg.max_internal_dt - 1e-9))
        h = dt / n
        for _ in range(n):
            self._s = rk4_step(self._s, f + self._disturbance, h, self.cfg.params)
            self.peak_theta = max(self.peak_theta, abs(self._s[0]))
            self.peak_x = max(self.peak_x, abs(self._s[2]))
        self.t += dt
        self._sense()

    def state(self):
        return self._meas

    # ---- extras (not part of the adapter interface) ---------------------------
    def true_state(self):
        return PlantState(*self._s)

    def set_disturbance(self, force_n):
        """Extra force on the cart, not saturated, held until changed (the '3 N pushes')."""
        self._disturbance = float(force_n)

    @property
    def within_limits(self):
        """CTL-2 over the whole run so far: |theta| <= theta_limit and |x| <= track limit."""
        return self.peak_theta <= self.cfg.theta_limit and self.peak_x <= self.cfg.params.track_limit

    # ---- sensor -------------------------------------------------------------
    def _sense(self):
        n = self.cfg.noise
        z = self._rng.standard_normal(4)          # always four draws, so the stream does not depend on the noise setting
        th, thd, x, xd = self._s
        self._meas = PlantState(
            cc.quantise(th + n.theta * z[0], cc.SCALE_THETA),
            cc.quantise(thd + n.theta_dot * z[1], cc.SCALE_THETA_DOT),
            cc.quantise(x + n.x * z[2], cc.SCALE_X),
            cc.quantise(xd + n.x_dot * z[3], cc.SCALE_X_DOT))
