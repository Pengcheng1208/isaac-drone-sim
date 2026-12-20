"""Closed paths in the departure frame with configurable headings and a shared arc-length clock."""

import math
from dataclasses import dataclass
from typing import Literal

import numpy as np

from isaac_drone.a_infrastructure.common.types import TrajectorySetpoint

from .base import Segment
from .takeoff import FlightParams, FlightTrajectory
from .timing import PEAK_SLOPE, CruiseTimeLaw, yaw_peak


@dataclass(frozen=True, kw_only=True)
class ClosedPathParams(FlightParams):
    """Whole laps share a single rest-to-rest clock. Accept YAML 5 and 5.0."""

    turns: float = 5.0
    path_rotation_rad: float = 0.0
    yaw_offset_rad: float = 0.0
    yaw_mode: Literal["fixed", "tangent"] = "fixed"

    def __post_init__(self):
        if not math.isfinite(self.turns) or self.turns == 0 or not float(self.turns).is_integer():
            raise ValueError("turns must be a nonzero whole number of laps")
        if not math.isfinite(self.path_rotation_rad) or not math.isfinite(self.yaw_offset_rad):
            raise ValueError("path_rotation_rad and yaw_offset_rad must be finite")
        super().__post_init__()

    @property
    def lap_length_m(self) -> float:
        raise NotImplementedError

    @property
    def length_m(self):
        return self.lap_length_m * abs(self.turns)


def _yaw_derivatives(d1, d2, d3, u1, u2):
    """Analytic derivatives of atan2(y', x'), well defined even at rest."""
    x, y = d1[:2]
    dx, dy = d2[:2]
    ddx, ddy = d3[:2]
    norm2 = x * x + y * y
    first = (x * dy - y * dx) / norm2
    second = (x * ddy - y * ddx - 2 * first * (x * dx + y * dy)) / norm2
    return first * u1, first * u2 + second * u1**2


class ClosedPathTrajectory(FlightTrajectory):
    """Geometry supplies local XYZ and four derivatives in a regular parameter u."""

    kind: str
    params: ClosedPathParams
    lap_screening_progress: tuple[float, ...] = ()

    def tangent_angle(self, tangent, laps):
        # Convex circle/square headings wind once per lap. Unwrap around the
        # mean angle without carrying state between samples or NMPC previews.
        angle = math.atan2(tangent[1], tangent[0])
        return angle + math.tau * round(laps - angle / math.tau)

    def tangent_rate_bound(self):
        return None  # Circle yaw is affine in total progress.

    def geometry(self, distance_m: float) -> np.ndarray:
        """Rows r, dr/du, ..., d⁴r/du⁴ at arc distance s. The start is the local origin."""
        raise NotImplementedError

    def _build_path(self, entry: TrajectorySetpoint, law: CruiseTimeLaw) -> Segment:
        yaw = entry.yaw_rad
        rotation = yaw + self.params.path_rotation_rad
        c, s = math.cos(rotation), math.sin(rotation)
        world = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        length = self.params.length_m
        turns = int(self.params.turns)
        count = abs(turns)
        follow = self.params.yaw_mode == "tangent"
        alignment = self.params.yaw_offset_rad
        winding = 0.0
        bound = None
        if follow:
            first = self.geometry(0.0)[1]
            initial = self.tangent_angle(first, 0.0)
            winding = self.tangent_angle(first, turns) - initial
            alignment += self.params.path_rotation_rad + initial + (math.pi if turns < 0 else 0.0)
            alignment = math.atan2(math.sin(alignment), math.cos(alignment))
            bound = self.tangent_rate_bound()
            if bound is not None:
                bound += abs(alignment) * PEAK_SLOPE / law.accelerate_s
        features = self.lap_screening_progress
        if turns < 0:
            features = tuple(1.0 - value for value in features)
        screening = tuple((lap + value) / count for lap in range(count) for value in features) if features else ()

        def sample(progress):
            _, v, a, j, snap = math.copysign(length, turns) * progress
            # Wrap only the geometry. Never reset speed or the ramp clock at a seam.
            laps = turns * progress[0]
            local = self.geometry((laps % 1.0) * self.params.lap_length_m)
            r, d1, d2, d3, d4 = local @ world.T
            # Differentiate ds/du = q and solve successively for time derivatives of u.
            q = math.sqrt(d1 @ d1)
            q1 = (d1 @ d2) / q
            q2 = (d2 @ d2 + d1 @ d3 - q1**2) / q
            q3 = (3 * (d2 @ d3) + d1 @ d4 - 3 * q1 * q2) / q
            u1 = v / q
            u2 = (a - q1 * u1**2) / q
            u3 = (j - 3 * q1 * u1 * u2 - q2 * u1**3) / q
            cross = 4 * u1 * u3 + 3 * u2**2
            u4 = (snap - q1 * cross - 6 * q2 * u1**2 * u2 - q3 * u1**4) / q
            # As in the helix, align once during acceleration. This preserves
            # the original heading at handoff even when flying in reverse.
            heading, rate, alpha = yaw + alignment, 0.0, 0.0
            if alignment and progress[0] < 0.5:
                scale = alignment / law.cruise_rate
                heading = yaw + scale * progress[1]
                rate, alpha = scale * progress[2:4]
            if follow:
                heading += self.tangent_angle(local[1], laps) - initial
                omega, angular_acceleration = _yaw_derivatives(d1, d2, d3, u1, u2)
                rate += omega
                alpha += angular_acceleration
            return TrajectorySetpoint(
                position_w=entry.position_w + r,
                velocity_w=d1 * u1,
                acceleration_w=d1 * u2 + d2 * u1**2,
                jerk_w=d1 * u3 + 3 * d2 * u1 * u2 + d3 * u1**3,
                snap_w=d1 * u4 + d2 * cross + 6 * d3 * u1**2 * u2 + d4 * u1**4,
                yaw_rad=heading,
                yaw_rate_rad_s=rate,
                yaw_acceleration_rad_s2=alpha,
            )

        return Segment(
            self.kind,
            sample,
            length,
            winding,
            law,
            revolutions=count,
            is_path=True,
            screening_progress=screening,
            yaw_rate_peak_rad_s=yaw_peak(winding * law.cruise_rate, alignment, law.accelerate_s)
            if bound is None
            else None,
            yaw_rate_bound_rad_s=bound,
        )
