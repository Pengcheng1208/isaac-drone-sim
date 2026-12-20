"""Geometry, clock, common launch and real configuration handoff for the four experiments."""

import numpy as np
import pytest
from support.synthetic import SyntheticBackend

from isaac_drone.a_infrastructure.common.types import VehicleState
from isaac_drone.a_infrastructure.config import EXPERIMENT_CONFIG, ConfigurationError, load_config
from isaac_drone.b_experiments.loop import MotionControlLoop
from isaac_drone.c_flight_control.l1_trajectory import build_trajectory

CLOSED = ("circle", "square", "figure_eight")
PROFILES = (*CLOSED, "helix_fixed")


def config(name, *overrides):
    return load_config(EXPERIMENT_CONFIG.with_name(f"{name}.yaml"), overrides)


def path(name, *overrides, yaw=0.0):
    trajectory = build_trajectory(config(name, *overrides)["trajectory"])
    q = np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
    trajectory.reset(VehicleState(0.0, np.array([0.3, -0.4, 0.2]), q, np.zeros(3), np.zeros(3)), 2.0)
    return trajectory


def motion(ref):
    return np.array([ref.position_w, ref.velocity_w, ref.acceleration_w, ref.jerk_w, ref.snap_w])


@pytest.mark.parametrize("name", PROFILES)
@pytest.mark.parametrize("speed", [1.7, 3.0, 3.5])
def test_cruise_speed_matches_position_and_has_no_tangential_acceleration(name, speed):
    trajectory = path(name, f"trajectory.cruise_speed_m_s={speed}", yaw=0.38)
    phases = trajectory.path_intervals()
    assert [item[0] for item in phases] == ["accelerate", "cruise", "decelerate"]
    _, start, stop = phases[1]
    for t in np.linspace(start, stop, 129):
        ref = trajectory.sample(t)
        assert np.linalg.norm(ref.velocity_w) == pytest.approx(speed, abs=1e-12)
        assert abs(ref.velocity_w @ ref.acceleration_w) < 1e-11
        assert ref.yaw_rad == pytest.approx(0.38)
        # Independently check traversal via positions. Merely normalizing the reported velocity would fail.
        h = 1e-5
        velocity = (trajectory.sample(t + h).position_w - trajectory.sample(t - h).position_w) / (2 * h)
        np.testing.assert_allclose(velocity, ref.velocity_w, atol=2e-8, rtol=0)


@pytest.mark.parametrize("name", CLOSED)
def test_exact_closure_and_analytic_derivatives_including_ramps(name):
    trajectory = path(name, yaw=-0.51)
    start = trajectory.path_intervals()[0][1]
    stop = trajectory.path_intervals()[-1][2]
    start_ref = motion(trajectory.sample(start))
    np.testing.assert_array_equal(start_ref[1:], 0.0)
    np.testing.assert_array_equal(motion(trajectory.sample(stop + 2)), start_ref)
    for t in np.linspace(start + 0.2, stop - 0.2, 83):
        h = 0.0001
        prev2, prev, current, nxt, nxt2 = (motion(trajectory.sample(t + i * h)) for i in (-2, -1, 0, 1, 2))
        numerical = (prev2 - 8 * prev + 8 * nxt - nxt2) / (12 * h)
        np.testing.assert_allclose(numerical[:-1], current[1:], atol=2e-7, rtol=2e-8)


@pytest.mark.parametrize("name", PROFILES)
def test_real_experiment_profiles_pass_screening_and_share_launch(name):
    cfg = config(name)
    loop = MotionControlLoop(cfg, SyntheticBackend(cfg))
    loop.reset()
    kind = cfg["trajectory"]["kind"]
    assert [phase for _, phase in loop.phase_schedule()] == ["spin_up", "takeoff", "start_hover", kind, "hold"]
    assert loop.feasibility["status"] == "passed_nominal_sampled_checks"
    assert loop.trajectory.path_intervals()[0][1] == pytest.approx(4 + 2 * np.sqrt(315 / 384))
    assert loop.trajectory.time_laws[kind].cruise_s > 8
    assert loop.trajectory.segments[-1].yaw_change_rad == 0
    if kind == "square":
        k_max = (np.pi / 2) * (140 / 64) / loop.trajectory.params.corner_length_m
        assert loop.feasibility["sampled_max_reference_acceleration_m_s2"] == pytest.approx(9 * k_max)


def test_circle_in_departure_frame():
    trajectory = path("circle", "trajectory.radius_m=3.2", yaw=np.pi / 2)
    seg = trajectory.segments[-1]
    assert seg.length_m == pytest.approx(2 * np.pi * 3.2)
    for f in np.linspace(0, 1, 51):
        offset = seg.setpoint(np.array([f, 0, 0, 0, 0])).position_w - trajectory.endpoint_position_w
        assert offset[2] == 0
        assert np.linalg.norm(offset + [3.2, 0, 0]) == pytest.approx(3.2)


def test_both_figure_eight_lobes_climb_and_cross_at_the_same_height():
    trajectory = path("figure_eight", "trajectory.height_m=1.6")
    seg = trajectory.segments[-1]
    for fraction, expected in [
        (0, [0, 0, 0]),
        (0.25, [5, 0, 1.6]),
        (0.5, [0, 0, 0]),
        (0.75, [-5, 0, 1.6]),
        (1, [0, 0, 0]),
    ]:
        offset = seg.setpoint(np.array([fraction, 0, 0, 0, 0])).position_w - trajectory.endpoint_position_w
        np.testing.assert_allclose(offset, expected, atol=1e-12)
    _, start, stop = trajectory.path_intervals()[1]
    cross = trajectory.sample((start + stop) / 2)
    np.testing.assert_allclose(cross.position_w, trajectory.endpoint_position_w, atol=1e-12)
    np.testing.assert_allclose(cross.velocity_w, [-3 / np.sqrt(2), 3 / np.sqrt(2), 0], atol=1e-12)


def test_square_straights_and_all_joins_are_c4_in_distance():
    trajectory = path("square")
    p = trajectory.params
    q = p.length_m / 4
    for i, point in enumerate([[0, 0], [5, 5], [0, 10], [-5, 5]]):
        np.testing.assert_allclose(trajectory.geometry(i * q)[0, :2], point, atol=1e-13)
        for join in (i * q + 2, (i + 1) * q - 2):
            a, b = trajectory.geometry(join - 1e-9), trajectory.geometry(join + 1e-9)
            np.testing.assert_allclose(a, b, atol=2e-8)
            np.testing.assert_allclose(a[2:], 0, atol=2e-8)
        np.testing.assert_array_equal(trajectory.geometry(i * q + 1)[2:], 0)


@pytest.mark.parametrize(
    ("name", "bad"),
    [
        ("circle", "radius_m=0"),
        ("circle", "radius_m=0.1"),
        ("square", "corner_setback_m=5"),
        ("square", "corner_setback_m=0"),
        ("square", "side_m=-1"),
        ("figure_eight", "height_m=0"),
        ("figure_eight", "x_amplitude_m=-1"),
        ("figure_eight", "y_amplitude_m=0"),
    ],
)
def test_invalid_geometry_or_insufficient_distance_fails_before_launch(name, bad):
    with pytest.raises(ConfigurationError):
        config(name, f"trajectory.{bad}")
