"""Construct desired-body kinematics from world thrust and heading."""

from __future__ import annotations

from collections import deque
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


def _derivatives(force, dt, history, previous_dt) -> tuple[np.ndarray, np.ndarray]:
    """Backward differences at variable dt, with zero for unavailable derivatives."""
    if not history:
        return np.zeros(3), np.zeros(3)
    first = (force - history[-1]) / dt
    if len(history) == 1:
        return first, np.zeros(3)
    previous_first = (history[-1] - history[-2]) / previous_dt
    second = 2.0 * (first - previous_first) / (dt + previous_dt)
    return first + 0.5 * dt * second, second


class AttitudeReference:
    def __init__(self, mass_kg: float, max_yaw_rate_rad_s: float, derivative_tau_s: float = 0.0):
        self.derivative_tau_s = derivative_tau_s
        self.mass_kg = mass_kg
        self.max_yaw_rate_rad_s = max_yaw_rate_rad_s
        self.reset()

    def reset(self) -> None:
        self.force_history = deque(maxlen=2)
        self.feedback_history = deque(maxlen=2)
        self.limited_history = deque(maxlen=2)
        self.previous_dt = None
        self._stage1 = np.zeros((2, 3))
        self._stage2 = np.zeros((2, 3))
        self.source = "uninitialized"
        self.target = AttitudeTarget(np.eye(3), np.zeros(3), np.zeros(3), 0.0)

    def _numerical(self, force, dt, history):
        derivatives = _derivatives(force, dt, history, self.previous_dt)
        if self.derivative_tau_s == 0:
            return derivatives
        # Two real poles attenuate noise amplified by second differences.
        # Keep the thrust, target orientation and analytical jerk/snap unchanged.
        weight = dt / (self.derivative_tau_s + dt)
        self._stage1 += weight * (np.asarray(derivatives) - self._stage1)
        self._stage2 += weight * (self._stage1 - self._stage2)
        return self._stage2.copy()

    def compute(
        self, rotation: np.ndarray, reference: TrajectorySetpoint, force: np.ndarray, limited: bool, dt: float
    ) -> AttitudeTarget:
        yaw = finite_scalar(reference.yaw_rad, "setpoint.yaw_rad")
        yaw_rate, yaw_acceleration = _limit_yaw(
            finite_scalar(reference.yaw_rate_rad_s, "setpoint.yaw_rate_rad_s"),
            finite_scalar(reference.yaw_acceleration_rad_s2, "setpoint.yaw_acceleration_rad_s2"),
            self.max_yaw_rate_rad_s,
        )

        # Once a force has been projected, jerk/snap no longer describe that sample.
        feedback = force - self.mass_kg * reference.acceleration_w
        if reference.jerk_w is not None and not limited and not any(self.limited_history):
            dfeedback, ddfeedback = self._numerical(feedback, dt, self.feedback_history)
            dforce = self.mass_kg * reference.jerk_w + dfeedback
            ddforce = self.mass_kg * reference.snap_w + ddfeedback
            self.source = "analytic_reference_and_numerical_feedback"
        else:
            dforce, ddforce = self._numerical(force, dt, self.force_history)
            self.source = "numerical_total_force"

        if self.derivative_tau_s:
            self.source += "_lowpass"
        fallback = self.target.rotation_w if self.force_history else rotation
        desired, omega, alpha = desired_attitude_kinematics(
            force, dforce, ddforce, yaw, yaw_rate, yaw_acceleration, fallback
        )
        thrust = max(0.0, float(force @ rotation[:, 2]))
        self.target = AttitudeTarget(desired, omega, alpha, thrust)
        self.force_history.append(force.copy())
        self.feedback_history.append(feedback)
        self.limited_history.append(limited)
        self.previous_dt = dt
        return self.target
