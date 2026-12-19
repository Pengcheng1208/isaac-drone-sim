"""Vertical takeoff followed by a constant-radius 3D cylindrical helix, then endpoint hold.

The cylinder axis is offset so the helix starts exactly where the vertical
takeoff ends. Positive turns are counterclockwise viewed from world +Z;
negative and fractional turns are allowed. In ``tangent`` yaw mode the heading
follows the helix tangent (after turning to it smoothly during takeoff); in
``fixed`` mode it keeps the initial heading plus ``yaw_offset_rad``.
See docs/spiral_math.md for the derivation.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

import numpy as np

from isaac_drone.a_infrastructure.common.types import TrajectorySetpoint

from .base import TRAJECTORIES, Segment, SegmentedTrajectory
from .timing import CruiseTimeLaw


@dataclass(frozen=True)
class HelixParams:
    """Reference cruise speed along the 3D helix and peak absolute tangential acceleration."""

    takeoff_height_m: float
    radius_m: float
    turns: float
    climb_height_m: float
    cruise_speed_m_s: float
    max_tangential_acceleration_m_s2: float
    initial_phase_rad: float
    yaw_mode: Literal["fixed", "tangent"]
    yaw_offset_rad: float
    rest_speed_tolerance_m_s: float
    rest_angular_speed_tolerance_rad_s: float

    def __post_init__(self):
        for name in (
            "takeoff_height_m",
            "radius_m",
            "climb_height_m",
            "cruise_speed_m_s",
            "max_tangential_acceleration_m_s2",
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive")
        for name in ("rest_speed_tolerance_m_s", "rest_angular_speed_tolerance_rad_s"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} must be nonnegative")
        if self.turns == 0:
            raise ValueError("turns must be nonzero")
        # Reject unrepresentable differentiation scales instead of emitting NaN/Inf in flight.
        angle = 2.0 * math.pi * self.turns
        scales = [angle, self.initial_phase_rad + angle, self.takeoff_height_m + self.climb_height_m]
        try:
            for law in self.time_laws():
                scales.extend((law.duration_s, law.cruise_rate))
                scales.extend(law.cruise_rate / law.accelerate_s**order for order in range(1, 4))
        except (ZeroDivisionError, OverflowError) as error:
            raise ValueError("helix parameters produce nonfinite derivative scales") from error
        if not np.all(np.isfinite(scales)):
            raise ValueError("helix parameters produce nonfinite derivative scales")

    @property
    def length_m(self) -> float:
        return math.hypot(self.radius_m * (2.0 * math.pi * self.turns), self.climb_height_m)

    def time_laws(self) -> tuple[CruiseTimeLaw, CruiseTimeLaw]:
        acceleration = self.max_tangential_acceleration_m_s2
        return (
            CruiseTimeLaw.vertical_takeoff(self.takeoff_height_m, acceleration),
            CruiseTimeLaw.from_speed(self.length_m, self.cruise_speed_m_s, acceleration),
        )

    @property
    def motion_duration_s(self) -> float:
        return sum(law.duration_s for law in self.time_laws())


class HelixTrajectory(SegmentedTrajectory):
    """Segments ``takeoff`` (vertical line, yaw turns to the helix heading) and ``helix``."""

    def __init__(self, params: HelixParams):
        super().__init__(
            rest_speed_tolerance_m_s=params.rest_speed_tolerance_m_s,
            rest_angular_speed_tolerance_rad_s=params.rest_angular_speed_tolerance_rad_s,
        )
        self.params = params
        self.turn_angle_rad = 2.0 * math.pi * params.turns

    def _build(self, position_w, yaw_rad):
        p = self.params
        phase = p.initial_phase_rad
        center = position_w[:2] - p.radius_m * np.array([math.cos(phase), math.sin(phase)])
        takeoff_end = position_w + np.array([0.0, 0.0, p.takeoff_height_m])
        final_phase = phase + self.turn_angle_rad
        endpoint = np.r_[
            center + p.radius_m * np.array([math.cos(final_phase), math.sin(final_phase)]),
            takeoff_end[2] + p.climb_height_m,
        ]
        if p.yaw_mode == "fixed":
            yaw_helix = yaw_rad + p.yaw_offset_rad
        else:
            tangent = phase + math.copysign(math.pi / 2, self.turn_angle_rad) + p.yaw_offset_rad
            difference = tangent - yaw_rad
            if not np.isfinite(difference):
                raise ValueError("Tangent heading exceeds finite numerical range")
            yaw_helix = yaw_rad + math.atan2(math.sin(difference), math.cos(difference))
        helix_yaw_change = self.turn_angle_rad if p.yaw_mode == "tangent" else 0.0
        if not np.all(np.isfinite(np.r_[center, takeoff_end, yaw_helix])):
            raise ValueError("Helix positions or headings exceed finite numerical range")
        self._center_xy, self._takeoff_end = center, takeoff_end
        self._yaw_initial, self._yaw_helix = yaw_rad, yaw_helix
        ascent, spiral = p.time_laws()
        takeoff = Segment(
            "takeoff",
            self._takeoff_setpoint,
            abs(p.takeoff_height_m),
            yaw_helix - yaw_rad,
            ascent,
            revolutions=0.0,
        )
        helix = Segment(
            "helix",
            self._helix_setpoint,
            p.length_m,
            helix_yaw_change,
            spiral,
            revolutions=abs(p.turns),
        )
        return [takeoff, helix], endpoint, yaw_helix + helix_yaw_change

    def _takeoff_setpoint(self, progress) -> TrajectorySetpoint:
        """Vertical takeoff reference for progress [sigma, sigma', ..., sigma''''] in [0, 1]."""
        height = self.params.takeoff_height_m
        derivatives = np.zeros((4, 3))
        position = self._start_position + np.array([0.0, 0.0, height * progress[0]])
        derivatives[:, 2] = float(height) * progress[1:]
        yaw_change = self._yaw_helix - self._yaw_initial
        yaw = self._yaw_initial + yaw_change * progress[0]
        yaw_rate, yaw_acceleration = yaw_change * progress[1:3]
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
        position = np.r_[self._center_xy, self._takeoff_end[2]] + radius * radial
        position[2] += float(p.climb_height_m) * progress[0]
        if progress[0] == 0:
            position = self._takeoff_end.copy()
        derivatives[0] = radius * theta1 * tangent
        derivatives[1] = radius * (theta2 * tangent - theta1**2 * radial)
        derivatives[2] = radius * ((theta3 - theta1**3) * tangent - 3.0 * theta1 * theta2 * radial)
        derivatives[3] = radius * (
            (theta4 - 6.0 * theta1**2 * theta2) * tangent
            + (theta1**4 - 3.0 * theta2**2 - 4.0 * theta1 * theta3) * radial
        )
        derivatives[:, 2] = float(p.climb_height_m) * np.asarray(progress[1:])
        yaw = self._yaw_helix
        if p.yaw_mode == "tangent":
            yaw += self.turn_angle_rad * progress[0]
            yaw_rate, yaw_acceleration = theta1, theta2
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
