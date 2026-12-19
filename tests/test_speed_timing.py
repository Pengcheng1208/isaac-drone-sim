"""Timing and experiment configuration regression tests."""

import numpy as np
import pytest

from isaac_drone.a_infrastructure.config import (
    HELIX_CONFIG,
    ConfigurationError,
    load_config,
    load_yaml_tree,
    resolve_config,
)
from isaac_drone.c_flight_control.l1_trajectory.timing import CruiseTimeLaw, _progress_derivatives, _progress_integral


def test_progress_integral_is_the_antiderivative_with_half_total_area():
    assert _progress_integral(1.0) == pytest.approx(0.5, abs=1e-15)
    for u in np.linspace(0.01, 0.99, 23):
        assert _progress_integral(u) == pytest.approx(u - 0.5 + _progress_integral(1 - u), abs=1e-14)
        slope = (_progress_integral(u + 1e-6) - _progress_integral(u - 1e-6)) / 2e-6
        assert slope == pytest.approx(_progress_derivatives(u, 1.0)[0], abs=1e-8)


def test_cruise_law_is_rest_to_rest_monotone_and_its_derivatives_are_consistent():
    law = CruiseTimeLaw(0.4, 0.7, 1.1)
    assert law.cruise_s == pytest.approx(1 / 0.4 - 0.9)
    assert [name for name, *_ in law.segments] == ["accelerate", "cruise", "decelerate"]
    np.testing.assert_array_equal(law.derivatives(0.0), np.zeros(5))
    np.testing.assert_allclose(law.derivatives(law.duration_s), [1, 0, 0, 0, 0], atol=1e-15)
    np.testing.assert_allclose(law.derivatives(law.duration_s - 1e-9), [1, 0, 0, 0, 0], atol=1e-8)
    junctions = [law.accelerate_s, law.accelerate_s + law.cruise_s]
    times = np.r_[np.linspace(1e-3, law.duration_s - 1e-3, 57), junctions]
    h = 1e-6
    for time in times:
        values = law.derivatives(time)
        assert 0 <= values[0] <= 1 and 0 <= values[1] <= law.cruise_rate + 1e-15
        difference = (law.derivatives(time + h) - law.derivatives(time - h)) / (2 * h)
        np.testing.assert_allclose(difference[:4], values[1:], atol=2e-5 * max(1.0, np.abs(values[1:]).max()))
    for time in junctions:  # rate is C4, so position through snap is continuous at the joins
        np.testing.assert_allclose(law.derivatives(time - 1e-10), law.derivatives(time + 1e-10), atol=1e-7)


def test_cruise_law_rejects_ramps_that_cannot_reach_the_rate():
    with pytest.raises(ValueError, match="too long"):
        CruiseTimeLaw(1.0, 1.5, 1.0)
    with pytest.raises(ValueError, match="positive"):
        CruiseTimeLaw(1.0, 0.0, 0.5)


@pytest.mark.parametrize("speed", [1, 2, 3, 4, 5])
@pytest.mark.parametrize("acceleration", [2, 3, 4])
def test_speed_and_acceleration_are_independent_grid_axes_and_recompute_run_budget(speed, acceleration):
    overrides = [f"trajectory.cruise_speed_m_s={speed}", f"trajectory.max_tangential_acceleration_m_s2={acceleration}"]
    cfg = load_config(HELIX_CONFIG, overrides)
    length = np.hypot(10 * np.pi, 5)
    ramp = (315 / 128) * speed / acceleration
    takeoff = 2 * np.sqrt((315 / 128) / acceleration)
    duration = 2 + takeoff + length / speed + ramp + 10 + 2 * cfg["simulation"]["dt"]
    assert cfg["simulation"]["duration_s"] == pytest.approx(duration)
    law = CruiseTimeLaw.from_speed(length, speed, acceleration)
    assert law.cruise_s == pytest.approx(length / speed - ramp)
    assert law.peak_rate * length == pytest.approx(speed)
    for t, sign in [(ramp / 2, 1), (law.duration_s - ramp / 2, -1)]:
        assert law.derivatives(t)[2] * length == pytest.approx(sign * acceleration)
    assert law.derivatives(law.duration_s / 2)[1] * length == pytest.approx(speed)


def test_exact_fit_is_valid_but_short_paths_never_silently_change_the_target():
    law = CruiseTimeLaw.from_speed(315 / 128, 1, 1)
    assert law.cruise_s == 0
    assert [piece for piece, *_ in law.segments] == ["accelerate", "decelerate"]
    assert law.derivatives(law.accelerate_s)[1] == pytest.approx(128 / 315)
    with pytest.raises(ConfigurationError, match="Path too short"):
        load_config(HELIX_CONFIG, ["trajectory.cruise_speed_m_s=5", "trajectory.max_tangential_acceleration_m_s2=1.5"])


@pytest.mark.parametrize("key", ["cruise_speed_m_s", "max_tangential_acceleration_m_s2"])
def test_required_in_resolved_config(key):
    tree = load_yaml_tree(HELIX_CONFIG)
    del tree["trajectory"][key]
    with pytest.raises(ConfigurationError, match=key):
        resolve_config(tree, run_name="missing")


def test_manual_simulation_cap_does_not_retime_trajectory():
    a = load_config(HELIX_CONFIG)
    b = load_config(HELIX_CONFIG, ["simulation.duration_s=60"])
    assert a["trajectory"] == b["trajectory"]
    assert b["simulation"]["duration_s"] == 60
    with pytest.raises(ConfigurationError, match="duration_s"):
        load_config(overrides=["simulation.duration_s=null"])
