"""Version6 architecture selection and control-signal provenance."""

import json
from dataclasses import dataclass, replace

import numpy as np
import pytest

from isaac_drone.a_infrastructure.common.types import MassProperties, TrajectorySetpoint, VehicleState, Wrench
from isaac_drone.a_infrastructure.common.validation import ConfigurationError
from isaac_drone.c_flight_control.controllers import (
    CONTROLLERS,
    AllocationResult,
    FlightLimits,
    GeometricController,
    VehicleModel,
    build_controller,
    normalize_controller,
)


@pytest.fixture
def vehicle():
    return VehicleModel(
        MassProperties(1.2, np.diag([0.01, 0.02, 0.02]), np.zeros(3)),
        np.array([0.0, 0.0, -9.81]),
        np.zeros((6, 4)),
        np.zeros(4),
        np.full(4, 10.0),
        0.01,
    )


def test_cascaded_signals_match_the_command_and_survive_rollback(vehicle):
    gains = {
        "position_kp": [2.0] * 3,
        "velocity_kd": [1.0] * 3,
        "position_ki": [0.5] * 3,
        "integral_limit_m_s": [1.0] * 3,
        "attitude_kp": [0.7] * 3,
        "angular_rate_kd": [0.1] * 3,
    }
    section = dict(gains, architecture="cascaded", position="pid", attitude="geometric")
    assert normalize_controller(section) == dict(gains, kind="geometric")
    controller = build_controller(section, vehicle=vehicle, limits=FlightLimits(1.0, 1.0, None))
    assert isinstance(controller, GeometricController)
    state = VehicleState(0.0, np.zeros(3), [1, 0, 0, 0], [0.1, 0.0, 0.0], [0.2, 0.1, 0.3])
    target = TrajectorySetpoint([0.3, -0.1, 0.1], acceleration_w=[0.05, 0.02, 0.01])
    command = controller.compute(state, target, 0.01)
    details = controller.diagnostics().details
    json.dumps(details, allow_nan=False)
    pos, att = details["position_control"], details["attitude_control"]
    np.testing.assert_array_equal(pos["integral_before_m_s"], np.zeros(3))
    np.testing.assert_allclose(pos["integral_used_m_s"], target.position_w * 0.01)
    acceleration = np.array(pos["p_term_w_m_s2"]) + pos["d_term_w_m_s2"] + target.acceleration_w + pos["i_term_w_m_s2"]
    np.testing.assert_array_equal(acceleration, pos["acceleration_command_w_m_s2"])
    np.testing.assert_allclose(pos["force_command_w_n"], 1.2 * (acceleration - vehicle.gravity_w))
    np.testing.assert_array_equal(att["desired_rotation_w"], controller.desired_rotation_w)
    torque = np.array(att["feedback_torque_b_nm"]) + att["gyroscopic_torque_b_nm"] + att["feedforward_torque_b_nm"]
    np.testing.assert_array_equal(torque, command.torque_b)
    assert att["thrust_command_n"] == command.force_b[2]

    controller.notify_allocation(AllocationResult(np.zeros(4), Wrench.zero(), command.vector, True))
    np.testing.assert_array_equal(controller.integral_error_m_s, np.zeros(3))
    assert controller.diagnostics().details == details
    controller.compute(replace(state, time_s=0.01), target, 0.01)
    next_pos = controller.diagnostics().details["position_control"]
    assert next_pos["previous_allocation_limited"]
    np.testing.assert_array_equal(next_pos["integral_used_m_s"], np.zeros(3))
    controller.reset()
    assert controller.diagnostics().details["position_control"] == {}
    assert controller.diagnostics().details["attitude_control"] == {}


@pytest.mark.parametrize(
    "selection",
    [
        {"architecture": "unknown"},
        {"architecture": "cascaded", "position": "unavailable", "attitude": "geometric"},
        {"architecture": "cascaded", "position": "pid", "attitude": "geometric", "kind": "other"},
        {"architecture": "full_state", "algorithm": "geometric"},
        {"architecture": "full_state", "algorithm": "unavailable"},
    ],
)
def test_unknown_or_contradictory_selections_fail(selection):
    with pytest.raises(ConfigurationError):
        normalize_controller(selection)


def test_registered_full_state_controller_bypasses_cascade(monkeypatch, vehicle):
    @dataclass
    class Params:
        gain: float

    class Policy:
        output = "rotor_thrust"

    # Use a test-local registry entry only.
    monkeypatch.setattr(CONTROLLERS, "_entries", CONTROLLERS._entries.copy())

    @CONTROLLERS.register("policy", params=Params)
    def build(params, *, vehicle, limits):
        assert params.gain == 1.0
        return Policy()

    section = {"architecture": "full_state", "algorithm": "policy", "gain": 1.0}
    selected = build_controller(section, vehicle=vehicle, limits=FlightLimits(1.0, 1.0, None))
    assert isinstance(selected, Policy)
