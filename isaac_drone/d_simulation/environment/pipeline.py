"""Advance exactly one wind field and apply its body drag once per physics tick."""

from __future__ import annotations

import numpy as np

from isaac_drone.a_infrastructure.common.types import VehicleState, Wrench

from ._math import positive_dt
from .drag import BodyDrag
from .wind import UniformGustWind


class EffectsPipeline:
    def __init__(self, wind: UniformGustWind | None = None, drag: BodyDrag | None = None):
        if (wind is None) != (drag is None):
            raise ValueError("Wind and body drag must be configured together")
        self.wind, self.drag = wind, drag
        self._last_time_s = None
        self._diagnostics = {}

    def reset(self, seed: int | None = None) -> None:
        if self.wind is not None:
            # Preserve the original wind stream for a given environment seed.
            stream = np.random.SeedSequence(seed).spawn(1)[0]
            self.wind.reset(int(stream.generate_state(1)[0]))
        self._last_time_s = None
        self._diagnostics = {}

    def evaluate(self, state: VehicleState, dt_s: float) -> Wrench:
        positive_dt(dt_s)
        if self._last_time_s is not None and state.time_s <= self._last_time_s:
            raise ValueError("evaluate effects only once per increasing physics time, reset first")
        self._last_time_s = state.time_s
        if self.wind is None:
            return Wrench.zero()
        self.wind.advance(state.time_s, dt_s)
        wrench = self.drag.evaluate(state, dt_s, self.wind)
        mean, turbulence = self.wind.components_w(state.position_w, state.time_s)
        self._diagnostics = {
            "wind_mean_w_m_s": mean,
            "wind_turbulence_w_m_s": turbulence,
            "wind_w_m_s": mean + turbulence,
            "force_wind_drag_b_n": wrench.force_b,
            "torque_wind_drag_b_nm": wrench.torque_b,
        }
        return wrench

    def diagnostics(self, state: VehicleState) -> dict:
        if self._last_time_s != state.time_s:
            raise ValueError("evaluate the current physics step before reading diagnostics")
        return self._diagnostics.copy()
