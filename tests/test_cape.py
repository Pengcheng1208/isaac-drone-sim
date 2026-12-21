"""Eight CAPE-inspired configurations exercised through the real simulation scheduler."""

import json
from dataclasses import replace

import numpy as np
import pytest
from support.synthetic import SyntheticBackend

from isaac_drone.a_infrastructure.common.types import TrajectorySetpoint, VehicleState
from isaac_drone.a_infrastructure.common.validation import ConfigurationError
from isaac_drone.a_infrastructure.config import DEFAULT_CONFIG, load_config, load_yaml_tree, resolve_config
from isaac_drone.b_experiments.batch import _overrides, grid_points
from isaac_drone.b_experiments.loop import MotionControlLoop
from isaac_drone.c_flight_control.controllers import normalize_controller
from isaac_drone.c_flight_control.controllers.nmpc import Adaptive, ModelUpdate, Robust
from isaac_drone.c_flight_control.l3_attitude.geometric import GeometricAttitude


def selections(mode):
    spec = load_yaml_tree(DEFAULT_CONFIG.with_name(f"cape_{mode}.yaml"))
    path = DEFAULT_CONFIG.with_name(spec["base"])
    return [
        load_config(path, _overrides(point))["controller"] for point in grid_points(list(spec["variables"].items()))
    ]


OUTER = selections("cascaded")
DIRECT = selections("full_state")


def loop_for(section, trajectory=None):
    tree = load_yaml_tree(DEFAULT_CONFIG)
    tree["controller"] = section
    config = resolve_config(tree, run_name="cape")
    loop = MotionControlLoop(config, SyntheticBackend(config), trajectory=trajectory)
    loop.reset()
    return loop


def test_experiment_matrix():
    methods = ["nominal_nmpc", "adaptive_nmpc", "robust_nmpc"]
    assert [s["position"] for s in OUTER] == ["pid", "rise", *methods]
    assert [s["algorithm"] for s in DIRECT] == methods
    for name in ("attitude", "attitude_kp", "angular_rate_kd"):
        assert all(s[name] == OUTER[0][name] for s in OUTER)
    baseline = load_config(DEFAULT_CONFIG)["controller"]
    for key in ("position_kp", "velocity_kd", "position_ki"):
        assert OUTER[0][key] == baseline[key]
    for section in OUTER:
        with pytest.raises(ConfigurationError, match="unknown"):
            loop_for(dict(section, derivative_tau_s=0.06))
    for name in ("pid", "rise", "rise_geometric", "nominal_nmpc_geometric"):
        with pytest.raises(ConfigurationError):
            normalize_controller({"architecture": "full_state", "algorithm": name})


@pytest.mark.parametrize("section", OUTER + DIRECT, ids=lambda s: normalize_controller(s)["kind"])
def test_cpu_offset_recovery_and_dispatch(section, monkeypatch):
    loop = loop_for(section)
    direct = section["architecture"] == "full_state"
    if direct:
        assert loop.controller.output == "rotor_thrust"

        def fail(*args, **kwargs):
            pytest.fail("full state called a bypassed layer")

        monkeypatch.setattr(GeometricAttitude, "compute", fail)
        monkeypatch.setattr(loop.allocator, "allocate", fail)
    else:
        assert loop.controller.output == "wrench"
        assert isinstance(loop.controller.attitude, GeometricAttitude)
    anchor = loop.backend.position.copy()
    offset = np.array([0.1, -0.05, 0.1])
    loop.backend.position += offset
    for i in range(80):
        rec = loop.prepare_step()
        if i == 0:
            detail = rec["controller"]
            json.dumps(detail, allow_nan=False)
            if direct:
                assert "attitude_control" not in detail
                np.testing.assert_allclose(rec["allocated_thrust_n"], detail["full_state"]["rotor_thrust_n"])
            else:
                assert "attitude_control" in detail
                assert detail["force_derivative_source"] == "analytic_reference"
            if "nmpc" in detail["kind"]:
                assert detail["full_state" if direct else "position_control"]["preview"]
        loop.backend.step()
        loop.finish_step()
    assert np.linalg.norm(loop.backend.position - anchor) < np.linalg.norm(offset)
    loop.reset()
    details = loop.controller.diagnostics().details
    assert details["full_state" if direct else "position_control"] == {}


@pytest.mark.parametrize("section", [OUTER[2], DIRECT[0]])
def test_preview_uses_planned_future_before_target_changes(section):
    loop = loop_for(section)
    state = loop.backend.read_state(0.0)
    target = TrajectorySetpoint(state.position_w)
    controller = loop.controller
    controller.bind_reference(lambda t: TrajectorySetpoint(state.position_w + [0, 0, t**2]))
    command = controller.compute(state, target, 0.01)
    thrust = np.sum(command) if controller.output == "rotor_thrust" else command.force_b[2]
    assert thrust > loop.vehicle.mass_properties.mass_kg * 9.81


def test_model_updates_are_causal_bounded_and_distinct():
    initial = VehicleState(0.0, np.zeros(3), [1, 0, 0, 0], np.zeros(3), np.zeros(3))
    state = replace(initial, time_s=0.01, position_w=[1, 0, 0], linear_velocity_w=[0, 0, 0.02])
    args = (state, initial, np.array([0, 0, 10]), np.array([0, 0, -10]))
    a = ModelUpdate(Adaptive())
    r = ModelUpdate(Robust())
    for model in (a, r):
        model.update(*args, True)
        assert model.scale == 1 and not np.any(model.disturbance)
        model.update(*args, False)
    assert a.scale == pytest.approx(1.2)
    assert a.margin == 0 and not np.any(a.disturbance)
    assert r.scale == 1
    assert r.margin == pytest.approx(0.1 + 0.5 * 0.35)
    np.testing.assert_allclose(r.disturbance, [0, 0, 2])


@pytest.mark.parametrize(
    "bad",
    [
        dict(OUTER[1], smoothing_m_s=0),
        dict(OUTER[2], attitude_kp=[0, -1, 0]),
        dict(DIRECT[0], horizon=0),
        dict(DIRECT[1], window=0),
        dict(DIRECT[2], corridor_m=0.01),
        dict(DIRECT[0], attitude="geometric"),
        dict(DIRECT[0], window=3),
    ],
)
def test_incompatible_settings_are_rejected_before_start(bad):
    with pytest.raises(ConfigurationError):
        loop_for(bad)


class SmoothReference:
    """Small simultaneous translation and yaw excitation, for CPU regression only."""

    def reset(self, initial, start_time_s):
        self.anchor = initial.position_w
        self.start_time_s = start_time_s

    def phase(self, time_s):
        return "move"

    def sample(self, time_s):
        phase = 2 * (time_s - self.start_time_s)
        sine, cosine = np.sin(phase), np.cos(phase)
        d = np.array([0.12, 0.07, 0.08])
        return TrajectorySetpoint(
            self.anchor + d * (1 - cosine),
            2 * d * sine,
            4 * d * cosine,
            yaw_rad=0.1 * (1 - cosine),
            yaw_rate_rad_s=0.2 * sine,
            yaw_acceleration_rad_s2=0.4 * cosine,
            jerk_w=-8 * d * sine,
            snap_w=-16 * d * cosine,
        )


@pytest.mark.slow
@pytest.mark.parametrize("section", OUTER + DIRECT, ids=lambda s: normalize_controller(s)["kind"])
def test_synthetic_moving_reference(section):
    loop = loop_for(section, SmoothReference())
    for _ in range(800):
        loop.prepare_step()
        loop.backend.step()
        loop.finish_step()
        error = loop.backend.position - loop.reference(loop.time_s).position_w
        assert np.linalg.norm(error) < 0.08
