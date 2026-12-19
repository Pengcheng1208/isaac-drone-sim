"""RISE-inspired 3-D feedback. CAPE (15)-(16) are for steering, not aircraft gains."""

from dataclasses import dataclass

import numpy as np

from .shaping import limited_thrust_vector


@dataclass(frozen=True)
class RiseParams:
    lambda_s_inv: float
    damping_s_inv: float
    sign_gain_m_s3: float
    smoothing_m_s: float
    integral_limit_m_s2: float

    def __post_init__(self):
        if (
            min(
                self.lambda_s_inv, self.damping_s_inv, self.sign_gain_m_s3, self.smoothing_m_s, self.integral_limit_m_s2
            )
            <= 0
        ):
            raise ValueError("RISE gains, smoothing width and integral bound must be positive")


class PositionRISE:
    def __init__(self, params, vehicle, limits):
        self.params, self.vehicle, self.limits = params, vehicle, limits
        self.reset()

    def reset(self):
        self.bias = self.before = np.zeros(3)
        self.saturated = False
        self.signals = {}

    def notify_allocation(self, residual):
        self.saturated = bool(np.linalg.norm(residual) > 1e-8)
        if self.saturated:
            self.bias = self.before

    def compute(self, state, target, dt):
        p = self.params
        ep = target.position_w - state.position_w
        ev = target.velocity_w - state.linear_velocity_w
        filtered = ev + p.lambda_s_inv * ep
        self.before = self.bias
        if not self.saturated:
            update = p.sign_gain_m_s3 * np.tanh(filtered / p.smoothing_m_s)
            self.bias = np.clip(self.before + dt * update, -p.integral_limit_m_s2, p.integral_limit_m_s2)

        def thrust():
            acceleration = target.acceleration_w + p.lambda_s_inv * ev + p.damping_s_inv * filtered + self.bias
            return limited_thrust_vector(
                acceleration,
                self.vehicle.mass_properties.mass_kg,
                self.vehicle.gravity_w,
                self.limits.max_tilt_rad,
                self.limits.max_acceleration_m_s2,
            )

        force, limited = thrust()
        if limited:
            self.bias = self.before
            force, _ = thrust()
        self.signals = {
            "position_error_w_m": ep,
            "velocity_error_w_m_s": ev,
            "filtered_error_w_m_s": filtered,
            "sign_integral_w_m_s2": self.bias.copy(),
            "force_command_w_n": force,
            "force_limited": limited,
        }
        return force, limited
