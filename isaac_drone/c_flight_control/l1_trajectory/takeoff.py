"""Shared vertical climb, stationary handoff and measured entry check for path experiments."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from isaac_drone.a_infrastructure.common.rotations import quaternion_to_matrix
from isaac_drone.a_infrastructure.common.types import TrajectorySetpoint, VehicleState

from .base import Segment, SegmentedTrajectory
from .timing import CruiseTimeLaw, HoverTimeLaw

START_HOVER = "start_hover"


@dataclass(frozen=True, kw_only=True)
class FlightParams:
    """Common launch settings and the two independent experimental variables."""

    takeoff_height_m: float
    rest_speed_tolerance_m_s: float
    rest_angular_speed_tolerance_rad_s: float
    cruise_speed_m_s: float
    max_tangential_acceleration_m_s2: float
    takeoff_acceleration_m_s2: float = 3.0
    start_hover_s: float = 2.0
    entry_dwell_s: float = 0.5
    entry_position_tolerance_m: float = 0.10
    entry_speed_tolerance_m_s: float = 0.10
    entry_attitude_tolerance_rad: float = 0.10
    entry_angular_speed_tolerance_rad_s: float = 0.20

    def __post_init__(self):
        for name in (
            "takeoff_height_m",
            "takeoff_acceleration_m_s2",
            "start_hover_s",
            "entry_dwell_s",
            "entry_position_tolerance_m",
            "entry_speed_tolerance_m_s",
            "entry_attitude_tolerance_rad",
            "entry_angular_speed_tolerance_rad_s",
            "cruise_speed_m_s",
            "max_tangential_acceleration_m_s2",
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive")
        for name in ("rest_speed_tolerance_m_s", "rest_angular_speed_tolerance_rad_s"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} must be nonnegative")
        if self.entry_dwell_s > self.start_hover_s or self.entry_attitude_tolerance_rad > math.pi:
            raise ValueError("entry_dwell_s must fit within start_hover_s and attitude tolerance must not exceed pi")
        try:
            for law in self.time_laws():
                if not all(math.isfinite(law.cruise_rate / law.accelerate_s**k) for k in range(1, 4)):
                    raise ValueError("Nonfinite trajectory derivative scales")
        except (ZeroDivisionError, OverflowError) as error:
            raise ValueError("Nonfinite trajectory derivative scales") from error

    @property
    def length_m(self) -> float:
        raise NotImplementedError

    def time_laws(self) -> tuple[CruiseTimeLaw, CruiseTimeLaw]:
        return (
            CruiseTimeLaw.vertical_takeoff(self.takeoff_height_m, self.takeoff_acceleration_m_s2),
            CruiseTimeLaw.from_speed(self.length_m, self.cruise_speed_m_s, self.max_tangential_acceleration_m_s2),
        )

    @property
    def motion_duration_s(self) -> float:
        return self.start_hover_s + sum(law.duration_s for law in self.time_laws())


class FlightTrajectory(SegmentedTrajectory):
    """A path receives a level, stationary CoM reference at the reset heading."""

    def __init__(self, params: FlightParams):
        super().__init__(
            rest_speed_tolerance_m_s=params.rest_speed_tolerance_m_s,
            rest_angular_speed_tolerance_rad_s=params.rest_angular_speed_tolerance_rad_s,
        )
        self.params = params

    def _build_path(self, entry: TrajectorySetpoint, law: CruiseTimeLaw) -> Segment:
        raise NotImplementedError

    def _build(self, position_w, yaw_rad):
        ascent, motion = self.params.time_laws()
        climb = np.array([0.0, 0.0, self.params.takeoff_height_m])

        def vertical(progress):
            return TrajectorySetpoint(
                position_w + climb * progress[0],
                climb * progress[1],
                climb * progress[2],
                yaw_rad=yaw_rad,
                jerk_w=climb * progress[3],
                snap_w=climb * progress[4],
            )

        def stationary(_):
            return TrajectorySetpoint(position_w + climb, yaw_rad=yaw_rad, jerk_w=np.zeros(3), snap_w=np.zeros(3))

        takeoff = Segment("takeoff", vertical, self.params.takeoff_height_m, 0.0, ascent)
        hover = Segment(START_HOVER, stationary, 0.0, 0.0, HoverTimeLaw(self.params.start_hover_s))
        path = self._build_path(stationary(None), motion)
        initial = path.setpoint(motion.derivatives(0.0))
        if (
            not path.is_path
            or path.law is not motion
            or not np.allclose(initial.position_w, position_w + climb, rtol=0.0, atol=1e-10)
            or not math.isclose(initial.yaw_rad, yaw_rad, abs_tol=1e-10)
        ):
            raise ValueError("Path must start at the common hover position and heading with the prescribed time law")
        end = path.setpoint(motion.derivatives(motion.duration_s))
        for boundary in (initial, end):
            if (
                boundary.jerk_w is None
                or boundary.snap_w is None
                or not np.allclose(
                    np.r_[
                        boundary.velocity_w,
                        boundary.acceleration_w,
                        boundary.jerk_w,
                        boundary.snap_w,
                        boundary.yaw_rate_rad_s,
                        boundary.yaw_acceleration_rad_s2,
                    ],
                    0.0,
                    atol=1e-10,
                )
            ):
                raise ValueError("A path must start and end at rest with zero derivatives through snap")
        return [takeoff, hover, path], end.position_w, end.yaw_rad


class EntryCheck:
    """Observe truth during the fixed start hover. Never reset the state or retime a trial."""

    def __init__(self, trajectory: FlightTrajectory):
        self.params = trajectory.params
        self.start = trajectory.path_intervals()[0][1]
        self.hover_start = dict((name, t) for t, name in trajectory.phase_boundaries_s)[START_HOVER]
        self.target = trajectory.sample(self.hover_start)
        self.since = None
        self.released = False
        c, s = math.cos(self.target.yaw_rad), math.sin(self.target.yaw_rad)
        self.level = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

    def observe(self, state: VehicleState) -> dict | None:
        if self.released or state.time_s < self.hover_start:
            return None
        p = self.params
        relative = self.level.T @ quaternion_to_matrix(state.quaternion_wxyz)
        attitude = math.acos(float(np.clip((np.trace(relative) - 1) / 2, -1, 1)))
        position = float(np.linalg.norm(state.position_w - self.target.position_w))
        speed = float(np.linalg.norm(state.linear_velocity_w))
        omega = float(np.linalg.norm(state.angular_velocity_b))
        within = (
            position <= p.entry_position_tolerance_m
            and speed <= p.entry_speed_tolerance_m_s
            and attitude <= p.entry_attitude_tolerance_rad
            and omega <= p.entry_angular_speed_tolerance_rad_s
        )
        if not within:
            self.since = None
        elif self.since is None:
            self.since = state.time_s
        dwell = 0.0 if self.since is None else state.time_s - self.since
        if state.time_s >= self.start:
            if dwell + 1e-12 < p.entry_dwell_s:
                raise RuntimeError(
                    f"Start hover not settled: {dwell:.3f} s within tolerances, "
                    f"need {p.entry_dwell_s:g} s before path entry"
                )
            self.released = True
        return {
            "position_error_m": position,
            "speed_m_s": speed,
            "attitude_error_rad": attitude,
            "angular_speed_rad_s": omega,
            "continuous_dwell_s": dwell,
            "released": self.released,
        }
