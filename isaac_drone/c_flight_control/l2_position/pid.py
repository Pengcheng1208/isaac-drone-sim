"""World-frame position PID. Integral growth stops when thrust authority is exhausted."""

from __future__ import annotations

import numpy as np

from isaac_drone.a_infrastructure.common.types import TrajectorySetpoint, VehicleState
from isaac_drone.a_infrastructure.common.validation import finite_array

from .shaping import limited_thrust_vector


class PositionPID:
    def __init__(self, kp, kd, ki, integral_limit_m_s, *, mass_kg, gravity_w, max_tilt_rad, max_acceleration_m_s2):
        self.kp, self.kd, self.ki = kp, kd, ki
        self.integral_limit_m_s = integral_limit_m_s
        self.mass_kg = mass_kg
        self.gravity_w = gravity_w
        self.max_tilt_rad = max_tilt_rad
        self.max_acceleration_m_s2 = max_acceleration_m_s2
        self.reset()

    def reset(self) -> None:
        self.integral = np.zeros(3)
        self.integral_before = np.zeros(3)
        self.allocation_limited = False
        self.signals = {}

    def _undo_growth(self) -> None:
        # A saturated command may still unwind an existing integral.
        growing = np.abs(self.integral) > np.abs(self.integral_before)
        self.integral[growing] = self.integral_before[growing]

    def notify_allocation(self, residual: np.ndarray) -> None:
        error = finite_array(residual, (6,), "allocation residual")
        self.allocation_limited = bool(np.linalg.norm(error) > 1e-8)
        if self.allocation_limited:
            self._undo_growth()

    def _force(self, acceleration: np.ndarray) -> tuple[np.ndarray, bool]:
        return limited_thrust_vector(
            acceleration, self.mass_kg, self.gravity_w, self.max_tilt_rad, self.max_acceleration_m_s2
        )

    def compute(self, state: VehicleState, target: TrajectorySetpoint, dt: float) -> tuple[np.ndarray, bool]:
        """Return the limited world thrust and whether a limit affected the command."""
        position_error = target.position_w - state.position_w
        velocity_error = target.velocity_w - state.linear_velocity_w
        self.integral_before = self.integral
        limit = self.integral_limit_m_s
        self.integral = np.clip(self.integral + position_error * dt, -limit, limit)
        self.integral[self.ki == 0] = 0.0
        if self.allocation_limited:
            self._undo_growth()

        proportional = self.kp * position_error
        derivative = self.kd * velocity_error
        base = proportional + derivative + target.acceleration_w
        acceleration = base + self.ki * self.integral
        force, limited = self._force(acceleration)
        if limited:
            self._undo_growth()
            acceleration = base + self.ki * self.integral
            force, _ = self._force(acceleration)

        # Snapshot the integral used by this command, before downstream allocation feedback.
        self.signals = {
            "position_error_w_m": position_error,
            "velocity_error_w_m_s": velocity_error,
            "integral_before_m_s": self.integral_before,
            "integral_used_m_s": self.integral.copy(),
            "p_term_w_m_s2": proportional,
            "d_term_w_m_s2": derivative,
            "i_term_w_m_s2": self.ki * self.integral,
            "feedforward_w_m_s2": target.acceleration_w,
            "acceleration_command_w_m_s2": acceleration,
            "force_raw_w_n": self.mass_kg * (acceleration - self.gravity_w),
            "force_command_w_n": force,
            "force_limited": limited,
            "previous_allocation_limited": self.allocation_limited,
        }
        return force, limited
