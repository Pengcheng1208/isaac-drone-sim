"""15-state inertial error filter. ENU position/velocity, right-local attitude, body gyro/accel biases."""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from isaac_drone.a_infrastructure.common.params import Vec3
from isaac_drone.a_infrastructure.common.rotations import hat, rotation_exp, rpy_to_rotation
from isaac_drone.e_sensing.sensors import resolve_gps_parameters

POS, VEL, ATT, BG, BA = (slice(i, i + 3) for i in range(0, 15, 3))
I3 = np.eye(3)
I15 = np.eye(15)


@dataclass(frozen=True)
class EskfParams:
    # Prior standard deviations per axis, for a known launch pose.
    initial_position_m: float = 0.025
    initial_velocity_m_s: float = 0.02
    initial_attitude_rad: float = 0.005
    initial_gyro_bias_rad_s: float = 0.003
    initial_accel_bias_m_s2: float = 0.25
    # Effective continuous noise amplitudes per sqrt(second), including vibration.
    velocity_rw: float = 0.018
    angle_rw: float = 0.0015
    gyro_bias_rw: float = 0.0005
    accel_bias_rw: float = 0.005
    mag_std_ut: float = 10.0
    baro_std_m: float = 0.8
    gps_position_scale: float = 2.4
    gps_position_std_m: Vec3 | None = None
    gps_velocity_std_m_s: float | None = None
    nis_limit_mag: float = 25.0
    nis_limit_baro: float = 16.0
    nis_limit_gps: float = 36.0

    def __post_init__(self):
        for key, value in vars(self).items():
            if value is not None and np.any(np.asarray(value) <= 0):
                raise ValueError(f"{key} must be positive")

    def prior(self):
        std = [
            self.initial_position_m,
            self.initial_velocity_m_s,
            self.initial_attitude_rad,
            self.initial_gyro_bias_rad_s,
            self.initial_accel_bias_m_s2,
        ]
        return np.diag(np.repeat(np.square(std), 3))


@dataclass(frozen=True)
class Snapshot:
    """Posterior at one acquisition time. Never modify an array shared with an earlier snapshot."""

    p: np.ndarray
    v: np.ndarray
    rotation: np.ndarray
    bg: np.ndarray
    ba: np.ndarray
    gyro: np.ndarray
    cov: np.ndarray

    @property
    def omega(self):
        return self.gyro - self.bg


def _symmetric(matrix):
    return (matrix + matrix.T) * 0.5


def _inject(s, residual, h, noise, limit):
    """NIS gate, Joseph update, nominal-state injection and right-error covariance reset."""
    pht = s.cov @ h.T
    innovation_cov = h @ pht + noise
    solved = np.linalg.solve(innovation_cov, np.column_stack((residual, pht.T)))
    nis = float(residual @ solved[:, 0])
    if not np.isfinite(nis):
        raise FloatingPointError("nonfinite ESKF innovation")
    if nis > limit:
        return s, nis, False
    gain = solved[:, 1:].T
    dx = gain @ residual
    a = I15 - gain @ h
    posterior = a @ s.cov @ a.T + gain @ noise @ gain.T
    reset = I15.copy()
    reset[ATT, ATT] -= 0.5 * hat(dx[ATT])
    return (
        replace(
            s,
            p=s.p + dx[POS],
            v=s.v + dx[VEL],
            rotation=s.rotation @ rotation_exp(dx[ATT]),
            bg=s.bg + dx[BG],
            ba=s.ba + dx[BA],
            cov=_symmetric(reset @ posterior @ reset.T),
        ),
        nis,
        True,
    )


class InertialModel:
    """Fixed geometry and noise assumptions. No vehicle backend or simulated bias samples."""

    def __init__(self, params, sensors, gravity, dt, com_b, pairing):
        self.dt = dt
        self.gravity = np.asarray(gravity, dtype=float)
        self.midpoint = pairing == "midpoint"
        self.imu_axes = rpy_to_rotation(*sensors["imu"]["orientation_rpy_rad"])
        self.mag_axes = rpy_to_rotation(*sensors["magnetometer"]["orientation_rpy_rad"])
        self.field = np.asarray(sensors["magnetometer"]["field_w_ut"])
        self.arms = {k: np.asarray(sensors[k]["position_b_m"]) - com_b for k in ("imu", "barometer", "gps")}
        q = [0.0, params.velocity_rw, params.angle_rw, params.gyro_bias_rw, params.accel_bias_rw]
        self.qdt = np.diag(np.repeat(np.square(q) * dt, 3))
        gps = resolve_gps_parameters(sensors["gps"])
        # AR(1) driving sigma differs from marginal position sigma. Keep a nonzero noise floor.
        xy = gps["horizontal_accuracy_m"]
        z = gps["vertical_accuracy_m"]
        std = params.gps_position_std_m
        if std is None:
            decay = gps["decay_factor"]
            # A disabled random-walk receiver never fuses. Enabled random walks require explicit std.
            marginal = np.array([xy, xy, z]) / np.sqrt(1 - decay**2) if decay < 1 else np.zeros(3)
            std = np.maximum(params.gps_position_scale * marginal, 0.001)
        vel = params.gps_velocity_std_m_s or max(gps["velocity_accuracy_m_s"], 0.001)
        self.noise = {
            "gps": np.diag(np.square([*std, vel, vel, vel])),
            "magnetometer": I3 * params.mag_std_ut**2,
            "barometer": np.array([[params.baro_std_m**2]]),
        }
        self.limit = {
            "gps": params.nis_limit_gps,
            "magnetometer": params.nis_limit_mag,
            "barometer": params.nis_limit_baro,
        }

    def predict(self, s, imu):
        dt = self.dt
        gyro = self.imu_axes @ imu["gyroscope_rad_s"]
        w = gyro - s.bg
        angle = (s.omega + w) * (0.5 * dt)
        dr = rotation_exp(angle)
        r = s.rotation @ rotation_exp(0.5 * angle) if self.midpoint else s.rotation
        # Convert specific force at the IMU to the nominal CoM.
        alpha = (w - dr.T @ s.omega) / dt
        arm = self.arms["imu"]
        wx = hat(w)
        f = self.imu_axes @ imu["accelerometer_m_s2"] - s.ba - (hat(alpha) + wx @ wx) @ arm
        dv = (r @ f + self.gravity) * dt

        # Second-order transition, trapezoidal integral of continuous process noise.
        fdt = np.zeros((15, 15))
        fdt[POS, VEL] = dt * I3
        fdt[VEL, ATT] = -dt * r @ hat(f)
        fdt[VEL, BA] = -dt * r
        fdt[ATT, ATT] = -hat(angle)
        fdt[ATT, BG] = -dt * I3
        phi = I15 + fdt + 0.5 * (fdt @ fdt)
        cov = phi @ (s.cov + 0.5 * self.qdt) @ phi.T + 0.5 * self.qdt
        return Snapshot(s.p + dt * (s.v + 0.5 * dv), s.v + dv, s.rotation @ dr, s.bg, s.ba, gyro, _symmetric(cov))

    def correct(self, s, name, sample):
        """Linearize z-h(x) at the sample's acquisition time."""
        r = s.rotation
        noise = self.noise[name]
        h = np.zeros((len(noise), 15))
        if name == "magnetometer":
            predicted = r.T @ self.field
            residual = self.mag_axes @ sample["magnetic_field_ut"] - predicted
            h[:, ATT] = hat(predicted)
        elif name == "barometer":
            arm = self.arms[name]
            residual = np.array([sample["altitude_m"] - s.p[2] - r[2] @ arm])
            h[0, 2] = 1
            h[0, ATT] = -r[2] @ hat(arm)
        else:
            arm = self.arms["gps"]
            spin = hat(s.omega) @ arm
            residual = np.concatenate(
                (sample["position_w_m"] - s.p - r @ arm, sample["velocity_w_m_s"] - s.v - r @ spin)
            )
            h[:3, POS] = h[3:, VEL] = I3
            h[:3, ATT] = -r @ hat(arm)
            h[3:, ATT] = -r @ hat(spin)
            h[3:, BG] = r @ hat(arm)
        return _inject(s, residual, h, noise, self.limit[name])
