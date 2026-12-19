"""Ballistic primitives and Quintic from Miao Shaoxiang's cascade_controller.py (MIT, assets/G1.LICENSE)."""

from dataclasses import dataclass

import numpy as np

GRAVITY = 9.81
DOWN = np.array([0.0, 0.0, -GRAVITY])


def predict_landing(
    position: np.ndarray, velocity: np.ndarray, catch_z: float, gravity: float = GRAVITY
) -> tuple[np.ndarray, float] | None:
    """Return the later (descending) intersection with a horizontal catch plane."""
    discriminant = velocity[2] ** 2 + 2.0 * gravity * (position[2] - catch_z)
    if discriminant < 0.0:
        return None
    remaining = (velocity[2] + np.sqrt(discriminant)) / gravity
    if remaining <= 0.0:
        return None
    landing = position + remaining * velocity
    landing[2] = catch_z
    return landing, float(remaining)


def launch_velocity(
    start: np.ndarray, target: np.ndarray, duration: float
) -> np.ndarray:
    return (target - start) / duration - 0.5 * DOWN * duration


@dataclass
class Quintic:
    """Minimum-jerk segment with endpoint position, velocity, and acceleration."""

    start: float
    end: float
    coefficients: np.ndarray

    @classmethod
    def between(
        cls,
        start: float,
        end: float,
        p0: np.ndarray,
        v0: np.ndarray,
        a0: np.ndarray,
        p1: np.ndarray,
        v1: np.ndarray,
        a1: np.ndarray,
    ) -> "Quintic":
        duration = end - start
        if duration <= 0.0:
            raise ValueError("quintic duration must be positive")
        c0 = p0.copy()
        c1 = duration * v0
        c2 = 0.5 * duration**2 * a0
        dp = p1 - (c0 + c1 + c2)
        dv = duration * v1 - (c1 + 2.0 * c2)
        da = duration**2 * a1 - 2.0 * c2
        return cls(
            start,
            end,
            np.stack(
                (
                    c0,
                    c1,
                    c2,
                    10 * dp - 4 * dv + 0.5 * da,
                    -15 * dp + 7 * dv - da,
                    6 * dp - 3 * dv + 0.5 * da,
                )
            ),
        )

    def at(self, time: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        duration = self.end - self.start
        u = float(np.clip((time - self.start) / duration, 0.0, 1.0))
        p0, p1, p2, p3, p4, p5 = self.coefficients
        position = p0 + u * (p1 + u * (p2 + u * (p3 + u * (p4 + u * p5))))
        velocity = (
            p1 + u * (2 * p2 + u * (3 * p3 + u * (4 * p4 + 5 * u * p5)))
        ) / duration
        acceleration = (
            2 * p2 + u * (6 * p3 + u * (12 * p4 + 20 * u * p5))
        ) / duration**2
        return position, velocity, acceleration
