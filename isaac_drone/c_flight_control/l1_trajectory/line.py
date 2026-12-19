"""Horizontal straight line in the common departure heading."""

import math
from dataclasses import dataclass

import numpy as np

from isaac_drone.a_infrastructure.common.types import TrajectorySetpoint

from .base import TRAJECTORIES, Segment
from .takeoff import FlightParams, FlightTrajectory
from .timing import CruiseTimeLaw


@dataclass(frozen=True)
class LineParams(FlightParams):
    distance_m: float

    @property
    def length_m(self):
        return self.distance_m


class LineTrajectory(FlightTrajectory):
    def _build_path(self, entry: TrajectorySetpoint, law: CruiseTimeLaw) -> Segment:
        yaw = entry.yaw_rad
        displacement = self.params.length_m * np.array([math.cos(yaw), math.sin(yaw), 0.0])

        def along(progress):
            return TrajectorySetpoint(
                entry.position_w + displacement * progress[0],
                displacement * progress[1],
                displacement * progress[2],
                yaw_rad=yaw,
                jerk_w=displacement * progress[3],
                snap_w=displacement * progress[4],
            )

        return Segment("line", along, self.params.length_m, 0.0, law, is_path=True)


@TRAJECTORIES.register("line", params=LineParams)
def build_line(params: LineParams) -> LineTrajectory:
    """Common launch, horizontal straight line, endpoint hover."""
    return LineTrajectory(params)
