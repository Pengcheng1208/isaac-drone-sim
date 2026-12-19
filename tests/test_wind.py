"""Wind field modes, instant start, step gusts, with synthetic fixtures only."""

from __future__ import annotations

import numpy as np
import pytest

from isaac_drone.d_simulation.environment import (
    Gust,
    UniformGustWind,
    build_effects,
)

BASE = {
    "aerodynamic": {
        "linear_drag_b_kg_s": np.eye(3),
        "quadratic_drag_b_kg_m": [0, 0, 0],
        "angular_linear_drag_b_nm_s": np.zeros((3, 3)),
        "center_of_pressure_b_m": [0, 0, 0],
    }
}


def samples(flow, steps, dt=0.005):
    values = []
    for index in range(steps):
        flow.advance(index * dt, dt)
        values.append(flow.velocity_w(np.zeros(3), index * dt))
    return np.array(values)


def wind_config(**overrides):
    config = {
        "enabled": True,
        "model": "uniform_gusts",
        "velocity_w_m_s": [0.0, 0.0, 0.0],
        "spatial_gradient_per_s": None,
        "reference_position_w_m": None,
        "start_time_s": 0.0,
        "end_time_s": None,
        "gusts": [],
        "turbulence": {
            "enabled": False,
            "mode": "axes",
            "direction_w": None,
            "time_constant_s": None,
            "stationary_std_w_m_s": None,
        },
    }
    config.update(overrides)
    return config


class TestWindField:
    def test_direction_turbulence_moves_only_along_that_direction(self):
        flow = UniformGustWind(
            (0, 0, 0), turbulence_time_constant_s=0.05, turbulence_std_w_m_s=1.5, turbulence_direction_w=(0, 0, 2)
        )
        flow.reset(11)
        values = samples(flow, 100_000)  # ~10k independent samples; tolerance ~4 sigma
        np.testing.assert_array_equal(values[:, :2], 0)
        assert values[:, 2].std() == pytest.approx(1.5, abs=0.06)
        diagonal = UniformGustWind(
            (0, 0, 0), turbulence_time_constant_s=1.0, turbulence_std_w_m_s=1.0, turbulence_direction_w=(1, 1, 0)
        )
        diagonal.reset(2)
        values = samples(diagonal, 50)
        np.testing.assert_allclose(values[:, 0], values[:, 1])
        np.testing.assert_array_equal(values[:, 2], 0)

    def test_axes_mode_with_zero_deviations_randomizes_a_single_axis(self):
        flow = UniformGustWind((1, 0, 0), turbulence_time_constant_s=(1, 1, 1), turbulence_std_w_m_s=(0, 0.8, 0))
        flow.reset(5)
        values = samples(flow, 200)
        np.testing.assert_array_equal(values[:, 0], 1)
        np.testing.assert_array_equal(values[:, 2], 0)
        assert np.ptp(values[:, 1]) > 0

    def test_turbulence_starts_at_full_strength(self):
        # Across seeds the very first sample already has the stationary spread: no build-up from zero.
        flow = UniformGustWind((0, 0, 0), turbulence_time_constant_s=(10, 10, 10), turbulence_std_w_m_s=(2, 2, 2))
        first = []
        for seed in range(4000):
            flow.reset(seed)
            flow.advance(0.0, 0.005)
            first.append(flow.velocity_w(np.zeros(3), 0.0))
        np.testing.assert_allclose(np.std(first, axis=0), 2.0, atol=0.08)

    def test_window_gives_still_air_then_the_full_wind_at_once(self):
        flow = UniformGustWind(
            (3, 0, 0),
            turbulence_time_constant_s=(1, 1, 1),
            turbulence_std_w_m_s=(1, 1, 1),
            start_time_s=1.0,
            end_time_s=2.0,
        )
        flow.reset(9)
        dt, values = 0.005, {}
        for index in range(500):
            flow.advance(index * dt, dt)
            values[index] = flow.velocity_w(np.zeros(3), index * dt)
        np.testing.assert_array_equal(values[199], 0)  # t = 0.995 s
        assert np.linalg.norm(values[200]) > 0 and not np.allclose(values[200], [3, 0, 0])  # mean and OU at 1.0 s
        np.testing.assert_array_equal(values[400], 0)  # t = 2.0 s: the window is half-open
        assert flow.components_w(np.zeros(3), 1.5)[0].tolist() == [3, 0, 0]

    def test_step_gust_appears_at_once_and_may_last_to_the_end(self):
        lasting = Gust(1.0, None, np.array([0, 0, -2]), "step")
        np.testing.assert_array_equal(lasting.velocity_w(0.999), 0)
        np.testing.assert_array_equal(lasting.velocity_w(1.0), [0, 0, -2])
        np.testing.assert_array_equal(lasting.velocity_w(500.0), [0, 0, -2])
        pulse = Gust(1.0, 2.0, np.array([0, 1, 0]), "step")
        np.testing.assert_array_equal(pulse.velocity_w(2.999), [0, 1, 0])
        np.testing.assert_array_equal(pulse.velocity_w(3.0), 0)
        np.testing.assert_array_equal(Gust(1.0, 2.0, np.array([0, 1, 0])).velocity_w(1.0), 0)  # 1-cosine rises from 0
        with pytest.raises(ValueError, match="only a step gust"):
            Gust(1.0, None, np.array([0, 1, 0]))
        with pytest.raises(ValueError, match="shape"):
            Gust(1.0, 1.0, np.array([0, 1, 0]), "square")

    def test_config_builds_each_turbulence_mode_and_rejects_mixed_settings(self):
        direction = {
            "enabled": True,
            "mode": "direction",
            "direction_w": [0, 0, 1],
            "time_constant_s": 1.0,
            "stationary_std_w_m_s": 0.5,
        }
        pipeline = build_effects({**BASE, "wind": wind_config(turbulence=direction, start_time_s=2.0)})
        np.testing.assert_allclose(pipeline.wind.direction_w, [0, 0, 1])
        assert pipeline.wind.start_s == 2.0
        axes = {
            "enabled": True,
            "mode": "axes",
            "direction_w": None,
            "time_constant_s": [1, 1, 1],
            "stationary_std_w_m_s": [0.5, 0, 0],
        }
        assert build_effects({**BASE, "wind": wind_config(turbulence=axes)}).wind.direction_w is None
        for bad in (
            {**direction, "stationary_std_w_m_s": [0.5, 0.5, 0.5]},
            {**direction, "direction_w": [0, 0, 0]},
            {**direction, "direction_w": None},
            {**axes, "direction_w": [1, 0, 0]},
            {**axes, "mode": "diagonal"},
        ):
            with pytest.raises(ValueError):
                build_effects({**BASE, "wind": wind_config(turbulence=bad)})
        gust = {"start_time_s": 1.0, "delta_velocity_w_m_s": [0, 0, -2], "shape": "step"}
        with pytest.raises(ValueError, match="explicit duration_s"):
            build_effects({**BASE, "wind": wind_config(gusts=[gust])})
        lasting = build_effects({**BASE, "wind": wind_config(gusts=[{**gust, "duration_s": None}])})
        assert lasting.wind.gusts[0].duration_s is None
        with pytest.raises(ValueError, match="shape"):
            build_effects({**BASE, "wind": wind_config(gusts=[{**gust, "duration_s": 1.0, "shape": "square"}])})
        with pytest.raises(ValueError, match="end_time_s"):
            build_effects({**BASE, "wind": wind_config(start_time_s=2.0, end_time_s=1.0)})
