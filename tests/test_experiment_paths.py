"""Geometry, clock, common launch and real configuration handoff for the four experiments."""

import numpy as np
import pytest
from support.synthetic import SyntheticBackend

from isaac_drone.a_infrastructure.common.types import VehicleState
from isaac_drone.a_infrastructure.config import EXPERIMENT_CONFIG, ConfigurationError, load_config
from isaac_drone.b_experiments.loop import MotionControlLoop
from isaac_drone.c_flight_control.l1_trajectory import build_trajectory

CLOSED = ("circle", "square", "figure_eight")
PROFILES = (*CLOSED, "helix")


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
    assert seg.length_m == pytest.approx(5 * 2 * np.pi * 3.2)
    for f in np.linspace(0, 1, 51):
        offset = seg.setpoint(np.array([f, 0, 0, 0, 0])).position_w - trajectory.endpoint_position_w
        assert offset[2] == 0
        assert np.linalg.norm(offset + [3.2, 0, 0]) == pytest.approx(3.2)


def test_both_figure_eight_lobes_climb_and_cross_at_the_same_height():
    trajectory = path("figure_eight", "trajectory.height_m=1.6", "trajectory.turns=1")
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
    trajectory = path("square", "trajectory.turns=1")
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


@pytest.mark.parametrize("name", PROFILES)
def test_five_turn_defaults_and_single_rest_to_rest_clock(name):
    cfg = config(name)["trajectory"]
    assert cfg["turns"] == 5 and cfg["yaw_mode"] == "fixed"
    trajectory = path(name, yaw=0.4)
    seg = trajectory.segments[-1]
    assert seg.revolutions == 5
    if name in CLOSED:
        single = path(name, "trajectory.turns=1")
        assert seg.length_m == pytest.approx(5 * single.params.length_m)
        assert len(seg.screening_progress) == 5 * len(single.segments[-1].screening_progress)
    else:
        assert seg.length_m == pytest.approx(np.hypot(10 * np.pi, 5))
    origin = trajectory.sample(trajectory.path_intervals()[0][1]).position_w
    for lap in range(1, 5):
        t = trajectory.path_intervals()[0][1] + lap * seg.length_m / 5 / 3 + seg.law.accelerate_s / 2
        ref = trajectory.sample(t)
        expected = origin + [0, 0, lap if name == "helix" else 0]
        np.testing.assert_allclose(ref.position_w, expected, atol=2e-12)
        assert np.linalg.norm(ref.velocity_w) == pytest.approx(3.0)
        assert ref.yaw_rad == pytest.approx(0.4)
        assert ref.yaw_rate_rad_s == ref.yaw_acceleration_rad_s2 == 0
        np.testing.assert_allclose(motion(trajectory.sample(t - 1e-9)), motion(trajectory.sample(t + 1e-9)), atol=1e-5)
    end = trajectory.sample(trajectory.phase_boundaries_s[-1][0] + 1)
    np.testing.assert_allclose(end.position_w, origin + [0, 0, 5 if name == "helix" else 0], atol=1e-12)
    np.testing.assert_array_equal(motion(end)[1:], 0)


@pytest.mark.parametrize("name", PROFILES)
@pytest.mark.parametrize("turns", [3.0, -3.0])
def test_tangent_mode_is_continuous_and_matches_horizontal_velocity_and_derivatives(name, turns):
    yaw = 0.37
    options = [f"trajectory.turns={turns}"]
    if name in CLOSED:
        options.append("trajectory.path_rotation_rad=0.29")
    traj = path(name, "trajectory.yaw_mode=tangent", *options, yaw=yaw)
    fixed = path(name, *options, yaw=yaw)
    (_, start, cruise), _, (_, _, stop) = traj.path_intervals()
    assert traj.sample(start).yaw_rad == pytest.approx(yaw)
    assert traj.sample(stop).yaw_rate_rad_s == 0
    h = 2e-5
    for t in np.linspace(start + 0.01, stop - 0.01, 161):
        ref = traj.sample(t)
        np.testing.assert_allclose(motion(ref), motion(fixed.sample(t)), atol=1e-12)
        if t >= cruise:
            horizontal = ref.velocity_w[:2]
            np.testing.assert_allclose(
                horizontal / np.linalg.norm(horizontal), [np.cos(ref.yaw_rad), np.sin(ref.yaw_rad)], atol=1e-10
            )
        before, after = traj.sample(t - h), traj.sample(t + h)
        assert (after.yaw_rad - before.yaw_rad) / (2 * h) == pytest.approx(ref.yaw_rate_rad_s, abs=2e-7)
        assert (after.yaw_rate_rad_s - before.yaw_rate_rad_s) / (2 * h) == pytest.approx(
            ref.yaw_acceleration_rad_s2, abs=5e-6
        )
    # Sample out of order across both the +/-pi cut and lap boundaries.
    times = np.linspace(start, stop, 1001)
    angles = [traj.sample(t).yaw_rad for t in times[::-1]]
    assert np.max(np.abs(np.diff(angles))) < 0.2
    if name in CLOSED:
        initial = 0.29 + (np.pi / 4 if name == "figure_eight" else 0) - (np.pi if turns < 0 else 0)
        winding = 0 if name == "figure_eight" else turns * 2 * np.pi
        assert angles[0] - angles[-1] == pytest.approx(initial + winding)


@pytest.mark.parametrize("name", CLOSED)
@pytest.mark.parametrize("bad", ["turns=0", "turns=1.5", "turns=true", "yaw_mode=sideways"])
def test_closed_path_rejects_invalid_laps_and_heading(name, bad):
    with pytest.raises(ConfigurationError):
        config(name, f"trajectory.{bad}")


@pytest.mark.parametrize("name", CLOSED)
def test_tangent_preflight_rejects_insufficient_yaw_rate_authority(name):
    cfg = config(name, "trajectory.yaw_mode=tangent", "limits.max_yaw_rate_rad_s=0.1")
    with pytest.raises(ValueError, match="yaw-rate"):
        MotionControlLoop(cfg, SyntheticBackend(cfg)).reset()


@pytest.mark.parametrize("name", CLOSED)
@pytest.mark.parametrize("mode", ["fixed", "tangent"])
def test_rotation_and_yaw_offset_are_independent_and_only_align_once(name, mode):
    offset = 0.14
    angle = 0.63
    traj = path(
        name,
        f"trajectory.yaw_mode={mode}",
        f"trajectory.path_rotation_rad={angle}",
        f"trajectory.yaw_offset_rad={offset}",
        "trajectory.turns=-2",
    )
    base = path(name, "trajectory.turns=-2")
    (_, start, cruise), (_, _, end), _ = traj.path_intervals()
    center = traj.sample(start).position_w
    rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    assert traj.sample(start).yaw_rad == pytest.approx(0)
    for t in np.linspace(cruise, end, 40):
        target = traj.sample(t)
        np.testing.assert_allclose(
            (target.position_w - center)[:2], rotation @ (base.sample(t).position_w - center)[:2], atol=1e-12
        )
        expected = offset if mode == "fixed" else offset + np.arctan2(target.velocity_w[1], target.velocity_w[0])
        assert np.cos(target.yaw_rad - expected) == pytest.approx(1, abs=1e-12)
