"""The one plant adapter interface (SYN-7): reset(seed), step(dt, u), state().
The Python plant and the CoppeliaSim plant (phase 8) both implement it, so the bridge never changes."""
from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass(frozen=True)
class PlantState:
    theta: float        # rad, 0 = upright, > 0 leans towards +x
    theta_dot: float    # rad/s
    x: float            # m
    x_dot: float        # m/s

    def as_tuple(self):
        return (self.theta, self.theta_dot, self.x, self.x_dot)


class Plant(ABC):
    @abstractmethod
    def reset(self, seed):
        """Back to the initial state; the seed fixes every random draw."""

    @abstractmethod
    def step(self, dt, u):
        """Advance dt seconds with actuator command u (newtons)."""

    @abstractmethod
    def state(self):
        """What the sensor sees now (PlantState): noisy and quantised. Same value until the next step()."""
