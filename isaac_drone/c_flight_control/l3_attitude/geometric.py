"""Lee-style SO(3) attitude feedback with full-inertia compensation for upright flight."""

from __future__ import annotations

import numpy as np

from isaac_drone.a_infrastructure.common.rotations import vee

from .reference import AttitudeTarget


class GeometricAttitude:
    def __init__(self, kp: np.ndarray, kd: np.ndarray, inertia_com_b: np.ndarray):
        self.kp, self.kd = kp, kd
        self.inertia = inertia_com_b
        self.signals = {}

    def compute(self, rotation: np.ndarray, omega: np.ndarray, target: AttitudeTarget) -> np.ndarray:
        # Transport desired rates from desired body axes to the current body axes.
        relative = rotation.T @ target.rotation_w
        attitude_error = 0.5 * vee(relative.T - relative)
        desired_rate = relative @ target.angular_velocity_d
        rate_error = omega - desired_rate
        feedforward_acceleration = relative @ target.angular_acceleration_d - np.cross(omega, desired_rate)

        feedback = -self.kp * attitude_error - self.kd * rate_error
        gyroscopic = np.cross(omega, self.inertia @ omega)
        feedforward = self.inertia @ feedforward_acceleration
        torque = feedback + gyroscopic + feedforward

        self.signals = {
            "desired_rotation_w": target.rotation_w,
            "desired_angular_velocity_d_rad_s": target.angular_velocity_d,
            "desired_angular_acceleration_d_rad_s2": target.angular_acceleration_d,
            "attitude_error_b": attitude_error,
            "rate_error_b_rad_s": rate_error,
            "feedback_torque_b_nm": feedback,
            "gyroscopic_torque_b_nm": gyroscopic,
            "feedforward_torque_b_nm": feedforward,
            "torque_command_b_nm": torque,
            "thrust_command_n": target.thrust_n,
        }
        return torque
