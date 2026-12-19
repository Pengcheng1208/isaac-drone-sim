"""Experimental UAV adaptations of CAPE IV.C-E. NumPy, batched direct shooting.

Controls are held over each prediction interval. Replan every control tick.
No offline predictor, EKF, real-time guarantee or invariant-tube claim.
"""

from collections import deque
from dataclasses import dataclass

import numpy as np

from isaac_drone.a_infrastructure.common.rotations import quaternion_to_matrix
from isaac_drone.a_infrastructure.common.validation import positive_dt

from ..l2_position.shaping import limited_thrust_vector
from .base import ControllerDiagnostics


@dataclass(frozen=True)
class Prediction:
    horizon: int = 8
    stride: int = 4
    iterations: int = 3
    position_weight: float = 16.0
    velocity_weight: float = 1.0
    slew_weight: float = 0.04
    corridor_m: float = 2.0

    def __post_init__(self):
        if not 2 <= self.horizon <= 32 or not 1 <= self.stride <= 20 or not 1 <= self.iterations <= 20:
            raise ValueError("invalid horizon [2,32], stride [1,20] or iterations [1,20]")
        if min(self.position_weight, self.velocity_weight, self.slew_weight, self.corridor_m) <= 0:
            raise ValueError("weights and tracking corridor must be positive")


@dataclass(frozen=True)
class Adaptive(Prediction):
    window: int = 20
    min_scale: float = 0.65
    max_scale: float = 1.35

    def __post_init__(self):
        super().__post_init__()
        if self.window < 1 or not 0 < self.min_scale < 1 < self.max_scale:
            raise ValueError("positive identification window and bounds bracketing 1 required")


@dataclass(frozen=True)
class Robust(Prediction):
    margin_m: float = 0.1
    radius_max_m: float = 0.35
    gamma: float = 0.5
    disturbance_limit_m_s2: float = 3.0

    def __post_init__(self):
        super().__post_init__()
        if self.margin_m < 0 or min(self.radius_max_m, self.gamma, self.disturbance_limit_m_s2) <= 0:
            raise ValueError("invalid mismatch parameters")
        if self.margin_m + self.gamma * self.radius_max_m >= self.corridor_m:
            raise ValueError("robust margin exhausts the tracking corridor")


class ModelUpdate:
    """Only previous feedback, nominal allocated force and current feedback are available."""

    def __init__(self, params):
        self.params = params
        self.samples = deque(maxlen=params.window if isinstance(params, Adaptive) else 1)
        self.scale = 1.0
        self.disturbance = np.zeros(3)
        self.margin = params.margin_m if isinstance(params, Robust) else 0.0

    def update(self, state, previous, specific_force, gravity, saturated):
        dt = positive_dt(state.time_s - previous.time_s)
        p = self.params
        if saturated:
            return  # e.g. launch ramp, no identification on clipped commands
        if isinstance(p, Adaptive):
            observed = (state.linear_velocity_w - previous.linear_velocity_w) / dt - gravity
            self.samples.append((specific_force @ observed, specific_force @ specific_force))
            numerator, denominator = np.sum(self.samples, axis=0)
            if denominator > 1e-8:
                self.scale = float(np.clip(numerator / denominator, p.min_scale, p.max_scale))
        elif isinstance(p, Robust):
            nominal = gravity + specific_force
            predicted = previous.position_w + dt * previous.linear_velocity_w + 0.5 * dt**2 * nominal
            radius = min(float(np.linalg.norm(state.position_w - predicted)), p.radius_max_m)
            self.margin = p.margin_m + p.gamma * radius
            dv = state.linear_velocity_w - previous.linear_velocity_w - dt * nominal
            self.disturbance = np.clip(dv / dt, -p.disturbance_limit_m_s2, p.disturbance_limit_m_s2)


def _shoot(initial, residuals, project, iterations):
    """Damped Gauss-Newton with feasible backtracking. Batch all finite differences."""
    u = initial.copy()
    eps = 1e-5
    delta = eps * np.eye(u.size).reshape(-1, *u.shape)
    for _ in range(iterations):
        values = residuals(np.concatenate([u[None], u + delta]))
        jac = (values[1:] - values[0]).T / eps
        step = np.linalg.solve(jac.T @ jac + 1e-4 * np.eye(u.size), -jac.T @ values[0])
        candidates = project(u + np.array([1, 0.5, 0.25, 0.125, 0])[:, None, None] * step.reshape(u.shape))
        costs = np.sum(residuals(candidates) ** 2, axis=1)
        if not np.isfinite(costs).all():
            raise FloatingPointError("non-finite NMPC rollout")
        best = int(np.argmin(costs))
        u = candidates[best]
        if best == len(costs) - 1 or np.linalg.norm(step) < 1e-7:
            break
    return u, float(costs[best])


def _rotate(rotation, vector):
    """Right-multiply a batch of body-to-world matrices by Exp(vector)."""
    x, y, z = vector.T
    zero = np.zeros_like(x)
    skew = np.stack([zero, -z, y, z, zero, -x, -y, x, zero], axis=1).reshape(-1, 3, 3)
    angle = np.linalg.norm(vector, axis=1)[:, None, None]
    return rotation @ (
        np.eye(3) + np.sinc(angle / np.pi) * skew + 0.5 * np.sinc(angle / (2 * np.pi)) ** 2 * (skew @ skew)
    )


class ShootingController:
    def __init__(self, params, vehicle, limits):
        self.params, self.vehicle, self.limits = params, vehicle, limits
        self.mass = vehicle.mass_properties.mass_kg
        self.gravity = vehicle.gravity_w
        self.weight = -self.mass * self.gravity[2]
        self.sample = None
        self.reset()

    def bind_reference(self, sample):
        self.sample = sample

    def reset(self):
        self.model = ModelUpdate(self.params)
        self.previous = None
        self.saturated = False
        self.plan = None
        self.signals = {}

    def solve(self, state, target, dt):
        p = self.params
        step = positive_dt(dt) * p.stride
        if self.previous is not None:
            self.model.update(state, self.previous, self.specific_force, self.gravity, self.saturated)
        refs = [self.sample(state.time_s + step * (i + 1)) if self.sample else target for i in range(p.horizon)]
        positions = np.array([r.position_w for r in refs])
        velocities = np.array([r.velocity_w for r in refs])
        if self.plan is None:
            self.plan = np.tile(self.hover, (p.horizon, 1))

        def residuals(inputs):
            pos, vel, extra = self.predict(state, refs, inputs, step)
            error = pos - positions
            distance = np.linalg.norm(error, axis=-1)
            violation = np.maximum(0, distance - (p.corridor_m - self.model.margin))
            change = np.diff(inputs, axis=1, prepend=np.broadcast_to(self.plan[0], inputs[:, :1].shape))
            terms = [
                np.sqrt(p.position_weight) * error,
                np.sqrt(p.velocity_weight) * (vel - velocities),
                np.sqrt(p.slew_weight) * change,
                20 * violation,
                *extra,
            ]
            return np.concatenate([a.reshape(len(inputs), -1) for a in terms], axis=1)

        # Shift by the actual elapsed fraction of one prediction interval.
        fraction = 1 / p.stride
        warm = self.plan + fraction * np.diff(self.plan, axis=0, append=self.plan[-1:])
        self.plan, cost = _shoot(warm, residuals, self.project, p.iterations)
        self.previous = state
        self.saturated = False
        self.signals = {
            "prediction_cost": cost,
            "horizon_s": step * p.horizon,
            "preview": self.sample is not None,
            "thrust_scale": self.model.scale,
            "disturbance_w_m_s2": self.model.disturbance.tolist(),
            "margin_m": self.model.margin,
        }
        return self.plan[0]

    def translation(self, state, specific_force, step):
        accel = self.gravity + self.model.scale * specific_force + self.model.disturbance
        vel = state.linear_velocity_w + step * np.cumsum(accel, axis=1)
        pos = state.position_w + step * np.cumsum(vel - 0.5 * step * accel, axis=1)
        extra = []
        if self.limits.max_acceleration_m_s2 is not None:
            extra.append(10 * np.maximum(0, np.linalg.norm(accel, axis=-1) - self.limits.max_acceleration_m_s2))
        return pos, vel, extra


class PositionNMPC(ShootingController):
    """Optimize tilt-vector radians and collective thrust / nominal weight."""

    def __init__(self, params, vehicle, limits):
        super().__init__(params, vehicle, limits)
        self.hover = self.project(np.array([0.0, 0.0, 1.0]))

    def project(self, u):
        tilt = np.linalg.norm(u[..., :2], axis=-1, keepdims=True)
        u[..., :2] /= np.maximum(1, tilt / self.limits.max_tilt_rad)
        u[..., 2] = np.clip(
            u[..., 2], np.sum(self.vehicle.thrust_min_n) / self.weight, np.sum(self.vehicle.thrust_max_n) / self.weight
        )
        return u

    def force(self, u):
        angle = np.linalg.norm(u[..., :2], axis=-1, keepdims=True)
        axis = np.concatenate([u[..., :2] * np.sinc(angle / np.pi), np.cos(angle)], axis=-1)
        return axis * u[..., 2:] * self.weight

    def predict(self, state, refs, inputs, step):
        return self.translation(state, self.force(inputs) / self.mass, step)

    def compute(self, state, target, dt):
        raw = self.force(self.solve(state, target, dt))
        force, limited = limited_thrust_vector(
            self.gravity + raw / self.mass,
            self.mass,
            self.gravity,
            self.limits.max_tilt_rad,
            self.limits.max_acceleration_m_s2,
        )
        # The inner loop projects onto current body +Z. Avoid treating attitude
        # lag as mass error or a disturbance in the next identification step.
        axis = quaternion_to_matrix(state.quaternion_wxyz)[:, 2]
        self.specific_force = axis * max(0.0, axis @ force) / self.mass
        self.saturated = limited
        self.signals.update(force_command_w_n=force.tolist(), force_limited=limited)
        return force, limited

    def notify_allocation(self, residual):
        self.saturated |= bool(np.linalg.norm(residual) > 1e-6)


class FullStateNMPC(ShootingController):
    """Optimize four normalized rotor forces with coupled rigid-body prediction."""

    output = "rotor_thrust"

    def __init__(self, params, vehicle, limits):
        super().__init__(params, vehicle, limits)
        self.inertia = vehicle.mass_properties.inertia_com_b
        self.inverse = np.linalg.inv(self.inertia)
        self.unit = self.weight / 4
        self.mixer = vehicle.allocation_matrix_b[2:]
        if np.linalg.matrix_rank(self.mixer) != 4:
            raise ValueError("full-state NMPC needs independent collective thrust and three body moments")
        self.hover = self.project(np.linalg.solve(self.mixer, [4.0, 0, 0, 0]))

    def project(self, u):
        return np.clip(u, self.vehicle.thrust_min_n / self.unit, self.vehicle.thrust_max_n / self.unit)

    def predict(self, state, refs, inputs, step):
        wrench = (self.unit * inputs) @ self.mixer.T
        rotation = quaternion_to_matrix(state.quaternion_wxyz)
        rate = state.angular_velocity_b
        forces, rates, headings, tilts = [], [], [], []
        for k, ref in enumerate(refs):
            moment = wrench[:, k, 1:] - np.cross(rate, rate @ self.inertia.T)
            next_rate = rate + step * (moment @ self.inverse.T)
            next_rotation = _rotate(rotation, 0.5 * step * (rate + next_rate))
            axis = 0.5 * (rotation[..., 2] + next_rotation[..., 2])
            forces.append(axis * wrench[:, k, :1] / self.mass)
            rotation, rate = next_rotation, next_rate
            yaw = np.arctan2(rotation[:, 1, 0], rotation[:, 0, 0])
            headings.append(2 * np.sin(0.5 * (yaw - ref.yaw_rad)))
            yaw_rate = np.clip(ref.yaw_rate_rad_s, -self.limits.max_yaw_rate_rad_s, self.limits.max_yaw_rate_rad_s)
            rates.append(rate - rotation[:, 2, :] * yaw_rate)
            tilts.append(np.maximum(0, np.cos(self.limits.max_tilt_rad) - rotation[:, 2, 2]))
        pos, vel, extra = self.translation(state, np.stack(forces, axis=1), step)
        extra.extend([np.stack(headings, axis=1), 0.08 * np.stack(rates, axis=1), 20 * np.stack(tilts, axis=1)])
        return pos, vel, extra

    def compute(self, state, setpoint, dt_s):
        thrust = self.unit * self.solve(state, setpoint, dt_s)
        self.axis = quaternion_to_matrix(state.quaternion_wxyz)[:, 2]
        self.specific_force = self.axis * np.sum(thrust) / self.mass
        self.signals["rotor_thrust_n"] = thrust.tolist()
        return thrust

    def notify_allocation(self, result):
        self.saturated |= bool(result.saturated)
        self.specific_force = self.axis * result.achieved_wrench.force_b[2] / self.mass

    def diagnostics(self):
        return ControllerDiagnostics(details={"full_state": self.signals.copy()})
