"""3D figure eight with equal crossing heights and a vertical excursion on each lobe."""

import math
from dataclasses import dataclass
from functools import cached_property

import numpy as np
from numpy.polynomial.legendre import leggauss

from .base import TRAJECTORIES
from .closed_path import ClosedPathParams, ClosedPathTrajectory

_NODES, _WEIGHTS = leggauss(16)
_CELLS = 128
_STEP = (math.pi / 2) / _CELLS


@dataclass(frozen=True)
class FigureEightParams(ClosedPathParams):
    x_amplitude_m: float
    y_amplitude_m: float
    height_m: float

    def __post_init__(self):
        for name in ("x_amplitude_m", "y_amplitude_m", "height_m"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive and finite")
        super().__post_init__()

    def _speed(self, angle):
        return np.hypot(
            np.hypot(self.x_amplitude_m * np.cos(angle), 2 * self.y_amplitude_m * np.cos(2 * angle)),
            self.height_m * np.sin(2 * angle),
        )

    def _integral(self, start, span):
        return (0.5 * span) * (self._speed(start + (0.5 * span) * (_NODES + 1)) @ _WEIGHTS)

    @cached_property
    def _arc(self):
        # All four quarters have equal length. Integrate one and reflect at the extrema.
        start = np.arange(_CELLS)[:, None] * _STEP
        widths = self._integral(start, _STEP)
        refined = self._integral(start, _STEP / 2) + self._integral(start + _STEP / 2, _STEP / 2)
        if not np.allclose(widths, refined, rtol=1e-12, atol=0):
            raise ValueError("Figure-eight dimensions exceed arc-length integration accuracy")
        return np.r_[0.0, np.cumsum(refined)]

    @property
    def lap_length_m(self):
        return float(4 * self._arc[-1])

    def angle(self, distance_m):
        """Invert arc length in a bracketed cell, independently for each sample."""
        quarter = self.lap_length_m / 4
        index = min(3, int(distance_m / quarter))
        local = distance_m - index * quarter
        goal = quarter - local if index % 2 else local
        cell = max(0, min(_CELLS - 1, int(np.searchsorted(self._arc, goal)) - 1))
        a, b = self._arc[cell : cell + 2]
        start = cell * _STEP
        low, high = 0.0, _STEP
        step = _STEP * (goal - a) / (b - a)
        for _ in range(48):
            residual = a + self._integral(start, step) - goal
            if abs(residual) <= 2e-15 * quarter:
                break
            if residual > 0:
                high = step
            else:
                low = step
            new = step - residual / self._speed(start + step)
            step = new if low < new < high else (low + high) / 2
        else:
            raise ValueError("Figure-eight arc-length inversion failed")
        theta = start + step
        return (index + 1) * math.pi / 2 - theta if index % 2 else index * math.pi / 2 + theta


class FigureEightTrajectory(ClosedPathTrajectory):
    kind = "figure_eight"
    params: FigureEightParams

    @property
    def lap_screening_progress(self):
        # Uniform angle samples give extra spatial resolution near slow parameter speeds.
        arc = self.params._arc[::4] / self.params.lap_length_m
        return tuple(float(i / 4 + (0.25 - x if i % 2 else x)) for i in range(4) for x in arc)

    def tangent_angle(self, tangent, laps):
        # The horizontal tangent never points along +Y. Put the angle cut there
        # so both lobes and every repeated crossing share a continuous yaw.
        return math.atan2(tangent[0], -tangent[1]) - math.pi / 2

    def tangent_rate_bound(self):
        # For x = cos²(theta), horizontal squared speed in theta is
        # A² x + 4 B² (2x-1)². The planar cross product is at most 2 sqrt(2) AB.
        a, b = self.params.x_amplitude_m, self.params.y_amplitude_m
        x = max(0.0, 0.5 - (a / b) ** 2 / 32)
        minimum = a * a * x + 4 * b * b * (2 * x - 1) ** 2
        return self.params.cruise_speed_m_s * 2 * math.sqrt(2) * a * b / minimum**1.5

    def geometry(self, distance_m):
        p = self.params
        theta = p.angle(distance_m)
        a, b, h = p.x_amplitude_m, p.y_amplitude_m, p.height_m
        s, c = math.sin(theta), math.cos(theta)
        s2, c2 = math.sin(2 * theta), math.cos(2 * theta)
        return np.array(
            [
                [a * s, b * s2, h * s * s],
                [a * c, 2 * b * c2, h * s2],
                [-a * s, -4 * b * s2, 2 * h * c2],
                [-a * c, -8 * b * c2, -4 * h * s2],
                [a * s, 16 * b * s2, -8 * h * c2],
            ]
        )


@TRAJECTORIES.register("figure_eight", params=FigureEightParams)
def build_figure_eight(params: FigureEightParams) -> FigureEightTrajectory:
    """Common launch, two rising and falling lobes with a shared centre and endpoint hover."""
    return FigureEightTrajectory(params)
