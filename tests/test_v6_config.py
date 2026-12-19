"""Version6 modular profiles, opt-in error sources and isolated batch overrides."""

import numpy as np
import pytest

from isaac_drone.a_infrastructure.common.types import MassProperties, VehicleState
from isaac_drone.a_infrastructure.config import (
    EXPERIMENT_CONFIG,
    HELIX_CONFIG,
    ConfigurationError,
    load_config,
    load_yaml_tree,
    resolve_config,
    seed_for,
)
from isaac_drone.e_sensing.sensors import build_sensor_suite

MASTER = "uncertainty.enabled=true"


def test_multiple_parents_merge_left_to_right_and_validate_each_path(tmp_path):
    (tmp_path / "a.yaml").write_text("one: {a: 1, b: 2}")
    (tmp_path / "b.yaml").write_text("one: {a: 3, b: 4}")
    profile = tmp_path / "mix.yaml"
    profile.write_text("extends: [a.yaml, b.yaml]\none: {a: 5}")
    assert load_yaml_tree(profile) == {"one": {"a": 5, "b": 4}}
    for invalid in ("[]", "[a.yaml, false]", "[a.yaml, mix.yaml]"):
        profile.write_text(f"extends: {invalid}")
        with pytest.raises(ConfigurationError):
            load_yaml_tree(profile)


def test_helix_migration_keeps_the_same_reference_and_gains():
    baseline = load_config(HELIX_CONFIG)
    new = load_config(EXPERIMENT_CONFIG.with_name("helix.yaml"))
    for key in ("trajectory", "limits", "completion", "simulation"):
        assert new[key] == baseline[key]
    assert new["vehicle"]["launch"] == baseline["vehicle"]["launch"]
    assert new["controller"] == dict(
        baseline["controller"], architecture="cascaded", position="pid", attitude="geometric"
    )
    assert baseline["effects"]["ou_wrench"]["enabled"]
    assert not new["effects"]["ou_wrench"]["enabled"]
    assert new["effects"]["ou_wrench"]["start_time_s"] == 2.0


def test_default_run_keeps_all_sensor_channels_and_removes_measurement_errors():
    config = load_config(EXPERIMENT_CONFIG)
    assert config["logging"]["every_n_steps"] == 1
    dt = config["simulation"]["dt"]
    suite = build_sensor_suite(config["sensors"], dt, config["simulation"]["gravity"])
    suite.bind_vehicle(MassProperties(1.0, np.eye(3), np.zeros(3)))
    suite.reset(123)

    def state(step):
        return VehicleState(step * dt, [0, 0, 1.0], [1, 0, 0, 0], np.zeros(3), np.zeros(3))

    for i in range(1, 21):
        readings = suite.sample(i, state(i - 1), state(i), {"applied_thrust_n": [3.0] * 4})
    imu, gps = readings["imu"], readings["gps"]
    np.testing.assert_array_equal(imu["accelerometer_m_s2"], imu["true_specific_force_s_m_s2"])
    np.testing.assert_array_equal(imu["gyroscope_rad_s"], imu["true_angular_velocity_s_rad_s"])
    np.testing.assert_array_equal(gps["position_w_m"], gps["true_position_w_m"])
    np.testing.assert_array_equal(gps["velocity_w_m_s"], gps["true_velocity_w_m_s"])
    mag = readings["magnetometer"]
    np.testing.assert_array_equal(mag["magnetic_field_ut"], mag["true_magnetic_field_s_ut"])
    np.testing.assert_array_equal(mag["motor_interference_s_ut"], np.zeros(3))
    baro = readings["barometer"]
    assert baro["altitude_m"] == baro["true_altitude_m"]


def test_each_grid_point_resolves_from_original_values_and_master_masks_subswitches():
    tree = load_yaml_tree(EXPERIMENT_CONFIG)
    overrides = [
        "uncertainty.model.mass=true",
        "uncertainty.model.inertia_z=true",
        "model_mismatch.mass_ratio=1.1",
        "model_mismatch.inertia_ratio=[0.5, 1.2, 1.1]",
        "uncertainty.environment.ou_torque=true",
        "effects.ou_wrench.torque_std_b_nm=[0,0,0.02]",
        "uncertainty.sensors.accelerometer=true",
        "uncertainty.sensors.measurement_delay=true",
    ]
    off = resolve_config(tree, overrides, run_name="off")
    on = resolve_config(tree, [MASTER, *overrides], run_name="on")
    assert off["model_mismatch"]["mass_ratio"] == 1.0
    assert not off["effects"]["ou_wrench"]["enabled"]
    assert not off["sensors"]["gps"]["delay_s"]
    assert on["model_mismatch"]["mass_ratio"] == 1.1
    assert on["model_mismatch"]["inertia_ratio"] == [1, 1, 1.1]
    ou = on["effects"]["ou_wrench"]
    assert ou["enabled"] and ou["force_mean_w_n"] == ou["force_std_w_n"] == [0, 0, 0]
    assert ou["torque_std_b_nm"] == [0, 0, 0.02]
    imu = on["sensors"]["imu"]
    assert imu["accelerometer"]["noise_density"] > 0
    assert imu["gyroscope"]["noise_density"] == 0
    assert on["sensors"]["gps"]["delay_s"] == 0.12
    assert tree == load_yaml_tree(EXPERIMENT_CONFIG)


def test_actuator_sampling_can_be_switched_separately_from_motor_lag():
    cfg = load_config(EXPERIMENT_CONFIG, ["vehicle.motor_model_enabled=true"])
    fixed = cfg["vehicle"]["thrusters"]
    assert cfg["vehicle"]["motor_model_enabled"]
    assert fixed["thrust_const_range"] == pytest.approx([0.00001376312] * 2)
    assert fixed["tau_inc_range"] == [0.08] * 2
    cfg = load_config(EXPERIMENT_CONFIG, [MASTER, "uncertainty.actuator.thrust_coefficient=true"])
    assert not cfg["vehicle"]["motor_model_enabled"]
    assert (
        cfg["vehicle"]["thrusters"]["thrust_const_range"] == load_config()["vehicle"]["thrusters"]["thrust_const_range"]
    )
    assert cfg["vehicle"]["thrusters"]["tau_inc_range"] == [0.08] * 2


def test_seed_override_does_not_affect_other_domains():
    cfg = load_config(EXPERIMENT_CONFIG, ["simulation.seed=13", "seeds.sensors=0", "seeds.environment=99"])
    assert seed_for(cfg, "sensors") == 0
    assert seed_for(cfg, "environment") == 99
    assert seed_for(cfg, "actuator") == 13
    assert seed_for(load_config(overrides=["simulation.seed=7"]), "sensors") == 7


@pytest.mark.parametrize(
    "override",
    [
        "uncertainty.model.mas=true",
        "uncertainty.enabled=42",
        "uncertainty.sensors.gps=null",
        "seeds.sensor=12",
        "seeds.environment=false",
        "seeds.actuator=-1",
        "model_mismatch.mass_ratio=-1",
        "controller.position=rise",
        "controller.architecture=full_state",
    ],
)
def test_invalid_overrides_rejected_before_flight(override):
    with pytest.raises(ConfigurationError):
        load_config(EXPERIMENT_CONFIG, [override])


def test_reenabling_original_error_sources_reproduces_the_v5_parameters():
    requested = [
        "environment.ou_force",
        "environment.ou_torque",
        "sensors.accelerometer",
        "sensors.gyroscope",
        "sensors.magnetometer",
        "sensors.barometer",
        "sensors.gps",
        "sensors.bias_drift",
        "sensors.vibration",
        "sensors.measurement_delay",
        "actuator.thrust_coefficient",
        "actuator.motor_time_constant",
    ]
    restored = load_config(
        EXPERIMENT_CONFIG.with_name("helix.yaml"), [MASTER, *(f"uncertainty.{key}=true" for key in requested)]
    )
    v5 = load_config(HELIX_CONFIG)
    for section in ("sensors", "effects", "model_mismatch", "vehicle"):
        assert restored[section] == v5[section]
