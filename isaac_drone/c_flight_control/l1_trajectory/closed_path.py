"""Closed paths in the departure frame with a fixed heading and a shared arc-length clock."""

import math

import numpy as np

from isaac_drone.a_infrastructure.common.types import TrajectorySetpoint

from .base import Segment
from .takeoff import FlightTrajectory
from .timing import CruiseTimeLaw


class ClosedPathTrajectory(FlightTrajectory):
    """Geometry supplies local XYZ and four derivatives in a regular parameter u."""

    kind: str
    screening_progress: tuple[float, ...] = ()

    def geometry(self, distance_m: float) -> np.ndarray:
        """Rows r, dr/du, ..., d⁴r/du⁴ at arc distance s. The start is the local origin."""
        raise NotImplementedError

    def _build_path(self, entry: TrajectorySetpoint, law: CruiseTimeLaw) -> Segment:
        yaw = entry.yaw_rad
        c, s = math.cos(yaw), math.sin(yaw)
        world = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        length = self.params.length_m

        def sample(progress):
            distance, v, a, j, snap = length * progress
            # Same point on the periodic curve at departure and at rest after one lap.
            r, d1, d2, d3, d4 = self.geometry(0.0 if progress[0] == 1.0 else distance) @ world.T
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
            return TrajectorySetpoint(
                position_w=entry.position_w + r,
                velocity_w=d1 * u1,
                acceleration_w=d1 * u2 + d2 * u1**2,
                jerk_w=d1 * u3 + 3 * d2 * u1 * u2 + d3 * u1**3,
                snap_w=d1 * u4 + d2 * cross + 6 * d3 * u1**2 * u2 + d4 * u1**4,
                yaw_rad=yaw,
            )

        return Segment(
            self.kind,
            sample,
            length,
            0.0,
            law,
            revolutions=1,
            is_path=True,
            screening_progress=self.screening_progress,
        )
