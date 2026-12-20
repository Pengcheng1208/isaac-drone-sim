"""One horizontal circle, initially moving forward and turning left."""

import math
from dataclasses import dataclass

import numpy as np

from .base import TRAJECTORIES
from .closed_path import ClosedPathTrajectory
from .takeoff import FlightParams


@dataclass(frozen=True)
class CircleParams(FlightParams):
    radius_m: float

    def __post_init__(self):
        if not math.isfinite(self.radius_m) or self.radius_m <= 0:
            raise ValueError("radius_m must be positive and finite")
        super().__post_init__()

    @property
    def length_m(self):
        return math.tau * self.radius_m


class CircleTrajectory(ClosedPathTrajectory):
    kind = "circle"
    params: CircleParams

    def geometry(self, distance_m):
        angle = distance_m / self.params.radius_m
        s, c = math.sin(angle), math.cos(angle)
        return self.params.radius_m * np.array([[s, 1 - c, 0], [c, s, 0], [-s, c, 0], [-c, -s, 0], [s, -c, 0]])


@TRAJECTORIES.register("circle", params=CircleParams)
def build_circle(params: CircleParams) -> CircleTrajectory:
    """Common launch, one level circle and endpoint hover."""
    return CircleTrajectory(params)
