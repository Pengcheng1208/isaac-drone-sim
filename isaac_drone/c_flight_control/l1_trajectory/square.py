"""Level square laps with straight sides and C4 corners parameterized by arc length."""

import math
from dataclasses import dataclass

import numpy as np
from numpy.polynomial.legendre import leggauss

from .base import TRAJECTORIES
from .closed_path import ClosedPathParams, ClosedPathTrajectory

_HALF_PI = math.pi / 2
_NODES, _WEIGHTS = leggauss(24)
_ROTATIONS = np.array([[[1, 0], [0, 1]], [[0, -1], [1, 0]], [[-1, 0], [0, -1]], [[0, 1], [-1, 0]]])


def _heading(u):
    # The tangent angle and its first three derivatives match both straight lines.
    return _HALF_PI * u**4 * (35 + u * (-84 + u * (70 - 20 * u)))


def _displacement(u):
    """Integral of the unit tangent over [0, u] by Gauss-Legendre quadrature."""
    angles = _heading(0.5 * u * (_NODES + 1))
    return 0.5 * u * np.array([_WEIGHTS @ np.cos(angles), _WEIGHTS @ np.sin(angles)])


# Symmetry makes the horizontal and vertical displacements equal over a full corner.
_CORNER_PROJECTION = float(_displacement(1.0)[0])


@dataclass(frozen=True)
class SquareParams(ClosedPathParams):
    side_m: float
    corner_setback_m: float

    def __post_init__(self):
        if not math.isfinite(self.side_m) or self.side_m <= 0:
            raise ValueError("side_m must be positive and finite")
        if not 0 < self.corner_setback_m < self.side_m / 2:
            raise ValueError("corner_setback_m must be positive and smaller than half of side_m")
        super().__post_init__()

    @property
    def corner_length_m(self):
        return self.corner_setback_m / _CORNER_PROJECTION

    @property
    def lap_length_m(self):
        return 4 * (self.side_m - 2 * self.corner_setback_m + self.corner_length_m)


class SquareTrajectory(ClosedPathTrajectory):
    kind = "square"
    params: SquareParams

    @property
    def lap_screening_progress(self):
        # Include the exact curvature peaks and both joins for each corner.
        span = self.params.corner_length_m / self.params.lap_length_m
        return tuple((i + 0.5) / 4 + span * (k / 16 - 0.5) for i in range(4) for k in range(17))

    def tangent_rate_bound(self):
        # Peak curvature occurs halfway through the seventh-degree heading transition.
        return self.params.cruise_speed_m_s * _HALF_PI * (140 / 64) / self.params.corner_length_m

    def geometry(self, distance_m):
        p = self.params
        quarter = p.lap_length_m / 4
        index = min(3, int(distance_m / quarter))
        local = distance_m - index * quarter
        h = p.side_m / 2
        straight = h - p.corner_setback_m
        length = p.corner_length_m
        rows = np.zeros((5, 3))
        # Each quarter goes from a side midpoint to the next side midpoint.
        if local <= straight:
            rows[0, :2] = [local, 0]
            rows[1, 0] = 1
        elif local >= straight + length:
            rows[0, :2] = [h, h + local - quarter]
            rows[1, 1] = 1
        else:
            u = (local - straight) / length
            angle = _heading(u)
            t = np.array([math.cos(angle), math.sin(angle)])
            normal = np.array([-t[1], t[0]])
            w = u * (1 - u)
            k = _HALF_PI * 140 * w**3 / length
            dk = _HALF_PI * 420 * w**2 * (1 - 2 * u) / length**2
            ddk = _HALF_PI * 840 * w * (1 - 5 * w) / length**3
            rows[0, :2] = [straight, 0] + length * _displacement(u)
            rows[1, :2] = t
            rows[2, :2] = k * normal
            rows[3, :2] = dk * normal - k**2 * t
            rows[4, :2] = (ddk - k**3) * normal - 3 * k * dk * t
        rows[0, 1] -= h
        rows[:, :2] = rows[:, :2] @ _ROTATIONS[index].T
        rows[0, 1] += h
        return rows


@TRAJECTORIES.register("square", params=SquareParams)
def build_square(params: SquareParams) -> SquareTrajectory:
    """Common launch, four straight sides with smooth turns and endpoint hover."""
    return SquareTrajectory(params)
