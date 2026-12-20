"""Construct desired-body kinematics from world thrust and heading."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from isaac_drone.a_infrastructure.common.rotations import desired_attitude_kinematics
from isaac_drone.a_infrastructure.common.types import TrajectorySetpoint
from isaac_drone.a_infrastructure.common.validation import finite_scalar


@dataclass(frozen=True)
class AttitudeTarget:
    rotation_w: np.ndarray
    angular_velocity_d: np.ndarray
    angular_acceleration_d: np.ndarray
    thrust_n: float


def _limit_yaw(rate: float, acceleration: float, limit: float) -> tuple[float, float]:
    beyond_limit = abs(rate) > limit
    pushing_outward = abs(rate) == limit and rate * acceleration > 0
    if limit == 0 or beyond_limit or pushing_outward:
        acceleration = 0.0
    return float(np.clip(rate, -limit, limit)), acceleration


class AttitudeReference:
    """Use the complete force for attitude and trajectory derivatives for feedforward."""

    def __init__(self, mass_kg: float, max_yaw_rate_rad_s: float):
        self.mass_kg = mass_kg
        self.max_yaw_rate_rad_s = max_yaw_rate_rad_s
        self.reset()

    def reset(self) -> None:
        self.source = "uninitialized"
        self.target = AttitudeTarget(np.eye(3), np.zeros(3), np.zeros(3), 0.0)

    def compute(
        self, rotation: np.ndarray, reference: TrajectorySetpoint, force: np.ndarray, limited: bool
    ) -> AttitudeTarget:
        yaw = finite_scalar(reference.yaw_rad, "setpoint.yaw_rad")
        yaw_rate, yaw_acceleration = _limit_yaw(
            finite_scalar(reference.yaw_rate_rad_s, "setpoint.yaw_rate_rad_s"),
            finite_scalar(reference.yaw_acceleration_rad_s2, "setpoint.yaw_acceleration_rad_s2"),
            self.max_yaw_rate_rad_s,
        )

        # Hold the feedback correction fixed for the local kinematic calculation.
        # Projection invalidates the unconstrained jerk and snap for this tick.
        if not limited and reference.jerk_w is not None:
            dforce = self.mass_kg * reference.jerk_w
            ddforce = self.mass_kg * reference.snap_w
            source = "analytic_reference"
        else:
            dforce = np.zeros(3)
            ddforce = np.zeros(3)
            source = "disabled_limited" if limited else "unavailable"

        # Only a degenerate attitude needs a previous orientation.
        fallback = rotation if self.source == "uninitialized" else self.target.rotation_w
        desired, omega, alpha = desired_attitude_kinematics(
            force, dforce, ddforce, yaw, yaw_rate, yaw_acceleration, fallback
        )
        thrust = max(0.0, float(force @ rotation[:, 2]))
        self.target = AttitudeTarget(desired, omega, alpha, thrust)
        self.source = source
        return self.target
