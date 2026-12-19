"""A constant-radius helical path relative to the common stationary handoff.

Align the heading during acceleration. The flight before the handoff is
independent of the helix geometry, target speed, acceleration and yaw mode.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

import numpy as np

from isaac_drone.a_infrastructure.common.types import TrajectorySetpoint

from .base import TRAJECTORIES, Segment
from .takeoff import FlightParams, FlightTrajectory
from .timing import CruiseTimeLaw, _progress_derivatives


@dataclass(frozen=True)
class HelixParams(FlightParams):
    """Reference cruise speed along the 3D helix and peak absolute tangential acceleration."""

    radius_m: float
    turns: float
    climb_height_m: float
    initial_phase_rad: float
    yaw_mode: Literal["fixed", "tangent"]
    yaw_offset_rad: float

    def __post_init__(self):
        for name in ("radius_m", "climb_height_m"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive")
        if self.turns == 0:
            raise ValueError("turns must be nonzero")
        # Reject unrepresentable differentiation scales instead of emitting NaN/Inf in flight.
        angle = 2.0 * math.pi * self.turns
        scales = [angle, self.initial_phase_rad + angle, self.takeoff_height_m + self.climb_height_m]
        super().__post_init__()
        if not np.all(np.isfinite(scales)):
            raise ValueError("helix parameters produce nonfinite derivative scales")

    @property
    def length_m(self) -> float:
        return math.hypot(self.radius_m * (2.0 * math.pi * self.turns), self.climb_height_m)


def _yaw_peak(steady: float, alignment: float, ramp_s: float) -> float:
    """Peak |w S(u) + b S'(u)| during alignment or subsequent cruise/braking.

    S'' / S' = 4(1-2u)/(u(1-u)). The sole interior extremum solves
    w u(1-u) + 4 b (1-2u) = 0. Use the stable root nearest either end.
    """
    b = alignment / ramp_s
    if b == 0:
        return abs(steady)
    fraction = 8 * abs(b) / (abs(steady) + 8 * abs(b) + math.hypot(steady, 8 * b))
    u = 1 - fraction if steady * b > 0 else fraction
    value, derivative = _progress_derivatives(u, 1.0)[:2]
    return max(abs(steady), abs(steady * value + b * derivative))


class HelixTrajectory(FlightTrajectory):
    params: HelixParams

    def _build_path(self, entry: TrajectorySetpoint, law: CruiseTimeLaw) -> Segment:
        p = self.params
        self.turn_angle_rad = 2.0 * math.pi * p.turns
        position_w, yaw_rad = entry.position_w, entry.yaw_rad
        phase = p.initial_phase_rad
        center = position_w[:2] - p.radius_m * np.array([math.cos(phase), math.sin(phase)])
        if p.yaw_mode == "fixed":
            yaw_helix = yaw_rad + p.yaw_offset_rad
        else:
            tangent = phase + math.copysign(math.pi / 2, self.turn_angle_rad) + p.yaw_offset_rad
            difference = tangent - yaw_rad
            if not np.isfinite(difference):
                raise ValueError("Tangent heading exceeds finite numerical range")
            yaw_helix = yaw_rad + math.atan2(math.sin(difference), math.cos(difference))
        helix_yaw_change = self.turn_angle_rad if p.yaw_mode == "tangent" else 0.0
        if not np.all(np.isfinite(np.r_[center, yaw_helix])):
            raise ValueError("Helix positions or headings exceed finite numerical range")
        self._center_xy, self._path_start = center, position_w.copy()
        self._yaw_initial = yaw_rad
        self._alignment = yaw_helix - yaw_rad
        self._cruise_rate = law.cruise_rate
        return Segment(
            "helix",
            self._helix_setpoint,
            p.length_m,
            helix_yaw_change,
            law,
            revolutions=abs(p.turns),
            is_path=True,
            yaw_rate_peak_rad_s=_yaw_peak(helix_yaw_change * law.cruise_rate, self._alignment, law.accelerate_s),
        )

    def _helix_setpoint(self, progress) -> TrajectorySetpoint:
        """Helix reference for progress [sigma, sigma', ..., sigma''''] in [0, 1]."""
        p = self.params
        derivatives = np.zeros((4, 3))
        yaw_rate = yaw_acceleration = 0.0
        phase = float(p.initial_phase_rad) + self.turn_angle_rad * progress[0]
        theta1, theta2, theta3, theta4 = self.turn_angle_rad * np.asarray(progress[1:])
        radial = np.array([math.cos(phase), math.sin(phase), 0.0])
        tangent = np.array([-math.sin(phase), math.cos(phase), 0.0])
        radius = float(p.radius_m)
        position = np.r_[self._center_xy, self._path_start[2]] + radius * radial
        position[2] += float(p.climb_height_m) * progress[0]
        if progress[0] == 0:
            position = self._path_start.copy()
        derivatives[0] = radius * theta1 * tangent
        derivatives[1] = radius * (theta2 * tangent - theta1**2 * radial)
        derivatives[2] = radius * ((theta3 - theta1**3) * tangent - 3.0 * theta1 * theta2 * radial)
        derivatives[3] = radius * (
            (theta4 - 6.0 * theta1**2 * theta2) * tangent
            + (theta1**4 - 3.0 * theta2**2 - 4.0 * theta1 * theta3) * radial
        )
        derivatives[:, 2] = float(p.climb_height_m) * np.asarray(progress[1:])
        # Symmetric ramps put all acceleration in the first half of arc length.
        # sigma'/r equals S while accelerating and one on the plateau.
        yaw = self._yaw_initial + self._alignment
        if progress[0] < 0.5:
            scale = self._alignment / self._cruise_rate
            yaw = self._yaw_initial + scale * progress[1]
            yaw_rate, yaw_acceleration = scale * progress[2:4]
        if p.yaw_mode == "tangent":
            yaw += self.turn_angle_rad * progress[0]
            yaw_rate += theta1
            yaw_acceleration += theta2
        return TrajectorySetpoint(
            position_w=position,
            velocity_w=derivatives[0],
            acceleration_w=derivatives[1],
            yaw_rad=float(yaw),
            yaw_rate_rad_s=float(yaw_rate),
            yaw_acceleration_rad_s2=float(yaw_acceleration),
            jerk_w=derivatives[2],
            snap_w=derivatives[3],
        )


@TRAJECTORIES.register("helix", params=HelixParams)
def build_helix(params: HelixParams) -> HelixTrajectory:
    """Vertical takeoff, constant-radius 3D helix climb, endpoint hold."""
    return HelixTrajectory(params)
