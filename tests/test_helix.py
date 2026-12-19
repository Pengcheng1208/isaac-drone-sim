"""Independent boundary, geometric and derivative tests for the helix reference."""

from dataclasses import replace

import numpy as np
import pytest
from numpy.polynomial import Polynomial

from isaac_drone.a_infrastructure.common.types import VehicleState
from isaac_drone.a_infrastructure.common.validation import ConfigurationError
from isaac_drone.c_flight_control.l1_trajectory import TRAJECTORIES, HelixTrajectory
from isaac_drone.c_flight_control.l1_trajectory.timing import _progress_derivatives


def config(**changes):
    values = {
        "kind": "helix",
        "takeoff_height_m": 1.0,
        "takeoff_acceleration_m_s2": 315 / 512,
        "max_tangential_acceleration_m_s2": 315 / 512,
        "radius_m": 1.0,
        "turns": 2.0,
        "climb_height_m": 3.0,
        "cruise_speed_m_s": 0.75,
        "initial_phase_rad": 0.3,
        "yaw_mode": "fixed",
        "yaw_offset_rad": 0.35,
        "rest_speed_tolerance_m_s": 1e-3,
        "rest_angular_speed_tolerance_rad_s": 1e-3,
    }
    values.update(changes)
    return values


def initial_state(time=0.0, yaw=-0.4):
    return VehicleState(
        time, np.array([2.3, -1.7, 0.42]), np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]), np.zeros(3), np.zeros(3)
    )


def build(**changes) -> HelixTrajectory:
    return TRAJECTORIES.build(config(**changes), "trajectory")


def trajectory(start_time_s=2.0, **changes):
    """Reset at t=0 and start at 2 s, as after a 2 s launch spin-up."""
    result = build(**changes)
    result.reset(initial_state(), start_time_s=start_time_s)
    return result


def derivatives(reference):
    return np.array([reference.velocity_w, reference.acceleration_w, reference.jerk_w, reference.snap_w])


def test_ninth_degree_progress_matches_independent_polynomial_and_boundary_constraints():
    polynomial = Polynomial([0, 0, 0, 0, 0, 126, -420, 540, -315, 70])
    duration = 3.7
    for u in np.linspace(0, 1, 41):
        expected = np.array([polynomial.deriv(order)(u) / duration**order for order in range(5)])
        np.testing.assert_allclose(_progress_derivatives(u, duration), expected, atol=2e-10, rtol=1e-10)
    np.testing.assert_array_equal(_progress_derivatives(-0.1, duration), np.zeros(5))
    np.testing.assert_array_equal(_progress_derivatives(1.1, duration), [1, 0, 0, 0, 0])
    near_end = _progress_derivatives(np.nextafter(1.0, 0.0), duration)
    assert 0 <= near_end[0] <= 1 and near_end[1] >= 0


@pytest.mark.parametrize("yaw_mode", ["fixed", "tangent"])
def test_phase_endpoints_have_exact_zero_first_four_position_derivatives(yaw_mode):
    path = trajectory(yaw_mode=yaw_mode)
    p0 = initial_state().position_w
    end = path.phase_boundaries_s[-1][0]
    assert path.motion_duration_s == pytest.approx(6 + np.hypot(4 * np.pi, 3) / 0.75 + 3)
    for time, name, position in [
        (2, "takeoff", p0),
        (6, "start_hover", p0 + [0, 0, 1]),
        (8, "helix", p0 + [0, 0, 1]),
        (end, "hold", p0 + [0, 0, 4]),
    ]:
        assert path.phase(time) == name
        reference = path.sample(time)
        np.testing.assert_allclose(reference.position_w, position, atol=2e-14)
        np.testing.assert_array_equal(derivatives(reference), np.zeros((4, 3)))
        assert reference.yaw_rate_rad_s == 0
        assert reference.yaw_acceleration_rad_s2 == 0
    np.testing.assert_array_equal(path.sample(1e6).position_w, path.endpoint_position_w)
    np.testing.assert_array_equal(derivatives(path.sample(1e6)), np.zeros((4, 3)))


@pytest.mark.parametrize("yaw_mode", ["fixed", "tangent"])
def test_position_and_heading_are_continuous_across_every_phase(yaw_mode):
    path = trajectory(yaw_mode=yaw_mode, turns=-1.25)
    start = path.sample(2.0)
    np.testing.assert_array_equal(start.position_w, initial_state().position_w)
    np.testing.assert_array_equal(derivatives(start), np.zeros((4, 3)))
    for join in (6.0, 8.0, path.phase_boundaries_s[-1][0]):
        left, middle, right = [path.sample(t) for t in (join - 1e-6, join, join + 1e-6)]
        for neighbor in (left, right):
            np.testing.assert_allclose(neighbor.position_w, middle.position_w, atol=1e-11)
            np.testing.assert_allclose(derivatives(neighbor), derivatives(middle), atol=1e-3)
            assert neighbor.yaw_rad == pytest.approx(middle.yaw_rad, abs=1e-11)
            assert abs(neighbor.yaw_rate_rad_s) < 1e-9
            assert abs(neighbor.yaw_acceleration_rad_s2) < 1e-7


def test_takeoff_is_vertical_and_helix_center_preserves_starting_position():
    cfg = config()
    path = trajectory()
    p0 = initial_state().position_w
    center = p0[:2] - cfg["radius_m"] * np.array([np.cos(cfg["initial_phase_rad"]), np.sin(cfg["initial_phase_rad"])])
    for time in np.linspace(2, 6, 11):
        np.testing.assert_array_equal(path.sample(time).position_w[:2], p0[:2])
    for time in np.linspace(8, path.phase_boundaries_s[-1][0], 101):
        reference = path.sample(time)
        assert np.linalg.norm(reference.position_w[:2] - center) == pytest.approx(cfg["radius_m"], abs=2e-14)
        assert reference.velocity_w[2] >= 0
    assert not np.allclose(center, p0[:2])


@pytest.mark.parametrize("turns", [2.0, -1.5, 0.3])
def test_position_derivatives_through_snap_match_independent_finite_differences(turns):
    path = trajectory(turns=turns, yaw_mode="tangent")
    attributes = ("position_w", "velocity_w", "acceleration_w", "jerk_w", "snap_w")
    step = 2e-4
    end = path.phase_boundaries_s[-1][0]
    for time in (2.7, 3.9, 5.1, 7.8, 9.5, (8 + end) / 2, end - 1.3, end - 0.7):
        samples = {offset: path.sample(time + offset * step) for offset in (-2, -1, 0, 1, 2)}
        for order in range(1, 5):
            numerical = (
                -getattr(samples[2], attributes[order - 1])
                + 8 * getattr(samples[1], attributes[order - 1])
                - 8 * getattr(samples[-1], attributes[order - 1])
                + getattr(samples[-2], attributes[order - 1])
            ) / (12 * step)
            np.testing.assert_allclose(getattr(samples[0], attributes[order]), numerical, atol=3e-8, rtol=3e-8)
        yaw_velocity = (
            -samples[2].yaw_rad + 8 * samples[1].yaw_rad - 8 * samples[-1].yaw_rad + samples[-2].yaw_rad
        ) / (12 * step)
        yaw_acceleration = (
            -samples[2].yaw_rate_rad_s
            + 8 * samples[1].yaw_rate_rad_s
            - 8 * samples[-1].yaw_rate_rad_s
            + samples[-2].yaw_rate_rad_s
        ) / (12 * step)
        assert samples[0].yaw_rate_rad_s == pytest.approx(yaw_velocity, abs=2e-8)
        assert samples[0].yaw_acceleration_rad_s2 == pytest.approx(yaw_acceleration, abs=3e-8)


@pytest.mark.parametrize("turns", [2.0, -2.0])
def test_helix_speed_and_tangential_acceleration_match_both_settings(turns):
    path = trajectory(turns=turns)
    cfg = config(turns=turns)
    end = path.phase_boundaries_s[-1][0]
    # These test parameters give exactly 3 s ramps in both directions.
    times = np.linspace(8, end, 201)
    speeds = np.array([np.linalg.norm(path.sample(t).velocity_w) for t in times])
    assert np.all(np.diff(speeds[times < 11]) > 0)
    assert np.all(np.diff(speeds[times > end - 3]) < 0)
    np.testing.assert_allclose(speeds[(times >= 11) & (times <= end - 3)], cfg["cruise_speed_m_s"], atol=1e-13)
    np.testing.assert_allclose(speeds, speeds[::-1], atol=3e-14)
    for time, sign in [(9.5, 1), ((8 + end) / 2, 0), (end - 1.5, -1)]:
        ref = path.sample(time)
        tangential = np.dot(ref.velocity_w, ref.acceleration_w) / np.linalg.norm(ref.velocity_w)
        assert tangential == pytest.approx(sign * cfg["max_tangential_acceleration_m_s2"], abs=1e-12)
        assert np.linalg.norm(ref.acceleration_w[:2]) > 0.1


def test_fixed_yaw_offset_is_reached_smoothly_during_path_acceleration():
    path = trajectory(yaw_mode="fixed", yaw_offset_rad=0.8)
    assert path.sample(2).yaw_rad == pytest.approx(-0.4)
    assert path.sample(4).yaw_rad == pytest.approx(-0.4)
    assert path.sample(8).yaw_rad == pytest.approx(-0.4)
    assert path.sample(9.5).yaw_rad == pytest.approx(0.0)
    for time in (11, 15, 20, 30, 50):
        result = path.sample(time)
        assert result.yaw_rad == pytest.approx(0.4)
        assert result.yaw_rate_rad_s == 0
        assert result.yaw_acceleration_rad_s2 == 0


@pytest.mark.parametrize("turns", [2.0, -1.5])
def test_tangent_yaw_follows_direction_of_motion_without_wrapping(turns):
    offset = 0.2
    path = trajectory(turns=turns, yaw_mode="tangent", yaw_offset_rad=offset)
    start_yaw = path.sample(8).yaw_rad
    assert abs(start_yaw - (-0.4)) <= np.pi
    yaws = []
    end = path.phase_boundaries_s[-1][0]
    for time in np.linspace(11, end - 0.01, 80):
        result = path.sample(time)
        heading = np.arctan2(result.velocity_w[1], result.velocity_w[0]) + offset
        np.testing.assert_allclose(
            [np.cos(result.yaw_rad), np.sin(result.yaw_rad)], [np.cos(heading), np.sin(heading)], atol=1e-13
        )
        assert result.yaw_rate_rad_s * turns > 0
        yaws.append(result.yaw_rad)
    assert np.all(np.diff(yaws) * turns > 0)
    aligned = 0.3 + np.sign(turns) * np.pi / 2 + offset
    assert path.sample(end).yaw_rad - aligned == pytest.approx(2 * np.pi * turns)


def test_nonzero_reset_time_phase_boundaries_and_pure_order_independent_sampling():
    path = build()
    origin = 7.2
    path.reset(initial_state(time=origin), start_time_s=origin + 2)
    end = path.phase_boundaries_s[-1][0]
    assert path.motion_duration_s == pytest.approx(6 + np.hypot(4 * np.pi, 3) / 0.75 + 3)
    for time, phase in [(origin + 2, "takeoff"), (origin + 6, "start_hover"), (origin + 8, "helix"), (end, "hold")]:
        assert path.phase(time) == phase
    expected = path.sample(origin + 12.3)
    path.sample(origin + 100)
    path.sample(origin + 2)
    again = path.sample(origin + 12.3)
    np.testing.assert_array_equal(again.position_w, expected.position_w)
    np.testing.assert_array_equal(derivatives(again), derivatives(expected))
    endpoint = path.endpoint_position_w
    endpoint[:] = -999
    assert np.all(path.endpoint_position_w > -999)
    with pytest.raises(ValueError, match="precedes"):
        path.sample(origin + 2 - 0.01)
    with pytest.raises(ValueError, match="precedes"):
        path.reset(initial_state(time=2), start_time_s=1.0)
    path.reset(initial_state(time=2, yaw=0.9))
    assert path.sample(2).yaw_rad == pytest.approx(0.9)


def test_immediate_start_and_fractional_turns_end_at_correct_point():
    path = trajectory(start_time_s=None, turns=0.25, initial_phase_rad=0)
    p0 = initial_state().position_w
    assert path.phase(0) == "takeoff"
    np.testing.assert_allclose(path.endpoint_position_w, p0 + [-1, 1, 4], atol=1e-14)


@pytest.mark.parametrize(
    "field,value",
    [
        ("takeoff_height_m", 0),
        ("takeoff_duration_s", 4),
        ("cruise_speed_m_s", 0),
        ("cruise_speed_m_s", -1),
        ("cruise_speed_m_s", None),
        ("max_tangential_acceleration_m_s2", 0),
        ("max_tangential_acceleration_m_s2", -1),
        ("max_tangential_acceleration_m_s2", True),
        ("max_tangential_acceleration_m_s2", None),
        ("radius_m", 0),
        ("turns", 0),
        ("climb_height_m", -1),
        ("helix_duration_s", 0),
        ("initial_phase_rad", np.nan),
        ("yaw_mode", "point_at_center"),
        ("yaw_offset_rad", np.inf),
        ("rest_speed_tolerance_m_s", -1),
        ("rest_angular_speed_tolerance_rad_s", -1),
        ("turns", True),
        ("turns", "2"),
        ("thrust_utilization", 0.5),
        ("helix_duration_s", None),
    ],
)
def test_bad_configuration_is_rejected(field, value):
    with pytest.raises(ConfigurationError):
        build(**{field: value})


def test_missing_unknown_configuration_and_uninitialized_sampling_fail():
    missing = config()
    del missing["radius_m"]
    for invalid in (missing, {**config(), "center_w_m": [0, 0, 0]}, {**config(), "kind": "spiral"}):
        with pytest.raises(ConfigurationError):
            TRAJECTORIES.build(invalid, "trajectory")
    path = build()
    for operation in (lambda: path.sample(0), lambda: path.phase(0), lambda: path.endpoint_position_w):
        with pytest.raises(RuntimeError, match="reset"):
            operation()


def test_initial_motion_outside_explicit_settling_tolerances_is_not_silently_discarded():
    path = trajectory()
    for moving in (
        replace(initial_state(), linear_velocity_w=np.array([0.1, 0, 0])),
        replace(initial_state(), angular_velocity_b=np.array([0, 0.1, 0])),
    ):
        with pytest.raises(ValueError, match="settled"):
            path.reset(moving)
        with pytest.raises(RuntimeError):
            path.sample(0)
    path.reset(replace(initial_state(), linear_velocity_w=np.array([1e-4, 0, 0])))
    # The accepted measured state is never rewritten. The reference starts at rest.
    np.testing.assert_array_equal(path.sample(0).velocity_w, np.zeros(3))


def test_caller_configuration_mutation_does_not_change_mission():
    cfg = config()
    path = TRAJECTORIES.build(cfg, "trajectory")
    cfg["radius_m"] = 100
    path.reset(initial_state())
    assert path.params.radius_m == 1.0
