"""Verify isolated rotor errors through the native bridge double and the CPU control loop."""

import numpy as np
import pytest
from support.synthetic import SyntheticBackend
from test_backend_contract import make_backend

from isaac_drone.a_infrastructure.common.types import Wrench
from isaac_drone.a_infrastructure.config import EXPERIMENT_CONFIG, load_config
from isaac_drone.b_experiments.loop import MotionControlLoop

EXAMPLE = EXPERIMENT_CONFIG.with_name("helix_motor.yaml")
K0 = 0.00001376312


def bridge(*overrides):
    backend = make_backend()  # Native order differs from the controller order.
    backend.config = load_config(EXAMPLE, list(overrides))
    backend.reset()
    return backend


@pytest.mark.parametrize("ratio", [1.0, 0.8])
@pytest.mark.parametrize("randomize", [False, True])
def test_four_switch_combinations_leave_identical_4n_commands(ratio, randomize):
    backend = bridge(
        "model_mismatch.thrust_coefficient_ratio=0.8",
        f"uncertainty.model.thrust_coefficient={str(ratio != 1).lower()}",
        f"uncertainty.actuator.thrust_coefficient={str(randomize).lower()}",
    )
    command = backend.thrust_to_motor_speeds(np.full(4, 4.0))
    np.testing.assert_allclose(command, np.sqrt(4 / K0))
    kf = backend.motor_parameters()["sampled_kf"]
    deviations = kf / (K0 * ratio) - 1
    if randomize:
        assert np.unique(deviations).size == 4
        assert np.max(abs(deviations)) <= 0.05
        np.testing.assert_allclose(
            kf / ratio, bridge("uncertainty.model.thrust_coefficient=false").motor_parameters()["sampled_kf"]
        )
    else:
        np.testing.assert_allclose(deviations, 0, atol=1e-14)
    backend.apply_motor_speeds(command, Wrench.zero())
    np.testing.assert_allclose(backend.telemetry()["applied_thrust_n"], 4 * ratio * (1 + deviations))
    # Physical limits still apply even when actual coefficients differ.
    backend.robot.data._sim_timestamp += 0.005
    backend.apply_motor_speeds([0, 1, 1e5, 1e5], Wrench.zero())
    np.testing.assert_allclose(backend.telemetry()["applied_thrust_n"], [0, 0.1, 10, 10])
    np.testing.assert_array_equal(backend.motor_parameters()["sampled_kf"], kf)


def test_motor_seed_replays_independent_of_other_domains_and_reset_does_not_compound():
    backend = bridge()
    original = backend.motor_parameters()["sampled_kf"]
    backend.reset()
    np.testing.assert_array_equal(backend.motor_parameters()["sampled_kf"], original)
    paired = bridge("seeds.sensors=42", "seeds.environment=413", "simulation.seed=99")
    np.testing.assert_array_equal(paired.motor_parameters()["sampled_kf"], original)
    other = bridge("seeds.actuator=14")
    assert np.all(other.motor_parameters()["sampled_kf"] != original)
    assert np.allclose(bridge("uncertainty.enabled=false").motor_parameters()["sampled_kf"], K0, atol=1e-15)
    np.testing.assert_array_equal(
        bridge("seeds.actuator=null", "simulation.seed=13").motor_parameters()["sampled_kf"], original
    )


def test_hidden_coefficients_change_physics_and_logged_errors_only_after_command():
    def first_step(enabled):
        cfg = load_config(
            EXPERIMENT_CONFIG,
            [
                f"uncertainty.enabled={enabled}",
                "uncertainty.model.thrust_coefficient=true",
                "model_mismatch.thrust_coefficient_ratio=0.8",
                "uncertainty.actuator.thrust_coefficient=true",
                "seeds.actuator=13",
            ],
        )
        plant = SyntheticBackend(cfg)
        loop = MotionControlLoop(cfg, plant)
        loop.reset()
        loop.prepare_step()
        plant.step()
        return loop.run_metadata(), loop.finish_step()

    base, reference = first_step("false")
    metadata, record = first_step("true")
    key = "nominal_thrust_coefficient_n_per_rps2"
    assert metadata[key] == base[key]
    for name in ("requested_wrench_b", "allocated_thrust_n", "motor_command_rps", "motor_command_thrust_n"):
        np.testing.assert_array_equal(record[name], reference[name])
    basic = record["basic"]
    kf = record["backend"]["motor_thrust_coefficient_n_per_rps2"]
    actual = kf * record["motor_command_rps"] ** 2
    nominal = record["motor_command_thrust_n"]
    np.testing.assert_allclose(basic["motor_thrust_command_n"], nominal)
    np.testing.assert_allclose(basic["motor_thrust_applied_n"], actual)
    np.testing.assert_allclose(basic["motor_thrust_error_n"], nominal - actual)
    assert np.all(np.abs(nominal - actual) > 1e-4)
    assert not np.array_equal(
        record["post_step_state"]["linear_velocity_w"], reference["post_step_state"]["linear_velocity_w"]
    )
