"""Version6 modular profiles, opt-in error sources and isolated batch overrides."""

import numpy as np
import pytest

from isaac_drone.a_infrastructure.common.types import MassProperties, VehicleState
from isaac_drone.a_infrastructure.config import (
    DEFAULT_CONFIG,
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


def test_helix_experiment_preserves_task_reference_and_gains():
    baseline = load_config(HELIX_CONFIG)
    new = load_config(DEFAULT_CONFIG.with_name("helix.yaml"))
    for key in ("trajectory", "limits", "completion", "simulation"):
        assert new[key] == baseline[key]
    assert new["vehicle"]["launch"] == baseline["vehicle"]["launch"]
    assert new["controller"] == baseline["controller"]
    assert not baseline["effects"]["wind"]["enabled"]
    assert not new["effects"]["wind"]["enabled"]
    assert new["effects"]["wind"]["start_time_s"] == 2.0


def test_default_truth_run_preserves_noisy_measurements_and_delay():
    config = load_config(DEFAULT_CONFIG)
    assert config["logging"]["every_n_steps"] == 1
    dt = config["simulation"]["dt"]
    suite = build_sensor_suite(config["sensors"], dt, config["simulation"]["gravity"])
    suite.bind_vehicle(MassProperties(1.0, np.eye(3), np.zeros(3)))
    suite.reset(123)

    def state(step):
        return VehicleState(step * dt, [0, 0, 1.0], [1, 0, 0, 0], np.zeros(3), np.zeros(3))

    assert set(config["uncertainty"]) == {"enabled", "model", "environment", "actuator"}
    assert not config["uncertainty"]["enabled"]
    for i in range(1, 45):
        readings = suite.sample(i, state(i - 1), state(i), {"applied_thrust_n": [3.0] * 4})
        if i < 44:
            assert readings["gps"] is None
    imu, gps = readings["imu"], readings["gps"]
    assert gps["time_s"] == pytest.approx(0.10)  # Arrives at 0.22 s.
    assert not np.array_equal(imu["accelerometer_m_s2"], imu["true_specific_force_s_m_s2"])
    assert not np.array_equal(imu["gyroscope_rad_s"], imu["true_angular_velocity_s_rad_s"])
    assert not np.array_equal(gps["position_w_m"], gps["true_position_w_m"])
    assert not np.array_equal(gps["velocity_w_m_s"], gps["true_velocity_w_m_s"])
    mag = readings["magnetometer"]
    assert not np.array_equal(mag["magnetic_field_ut"], mag["true_magnetic_field_s_ut"])
    assert np.any(mag["motor_interference_s_ut"])
    baro = readings["barometer"]
    assert baro["altitude_m"] != baro["true_altitude_m"]


def test_each_grid_point_resolves_from_original_values_and_master_masks_subswitches():
    tree = load_yaml_tree(DEFAULT_CONFIG)
    overrides = [
        "uncertainty.model.mass=true",
        "uncertainty.model.inertia_z=true",
        "model_mismatch.mass_ratio=1.1",
        "model_mismatch.inertia_ratio=[0.5, 1.2, 1.1]",
        "uncertainty.environment.wind=true",
        "effects.wind.velocity_w_m_s=[1,0,0]",
        "effects.aerodynamic.linear_drag_b_kg_s=[[1,0,0],[0,1,0],[0,0,1]]",
        "effects.aerodynamic.quadratic_drag_b_kg_m=[0,0,0]",
        "effects.aerodynamic.angular_linear_drag_b_nm_s=[[0,0,0],[0,0,0],[0,0,0]]",
        "effects.aerodynamic.center_of_pressure_b_m=[0,0,0]",
    ]
    off = resolve_config(tree, overrides, run_name="off")
    on = resolve_config(tree, [MASTER, *overrides], run_name="on")
    assert off["model_mismatch"]["mass_ratio"] == 1.0
    assert not off["effects"]["wind"]["enabled"]
    assert off["sensors"] == on["sensors"] == tree["sensors"]
    assert on["model_mismatch"]["mass_ratio"] == 1.1
    assert on["model_mismatch"]["inertia_ratio"] == [1, 1, 1.1]
    assert on["effects"]["wind"]["enabled"]
    assert on["effects"]["wind"]["velocity_w_m_s"] == [1, 0, 0]
    imu = on["sensors"]["imu"]
    assert imu["accelerometer"]["noise_density"] > 0
    assert imu["gyroscope"]["noise_density"] > 0
    assert on["sensors"]["gps"]["delay_s"] == 0.12
    assert tree == load_yaml_tree(DEFAULT_CONFIG)


def test_thrust_coefficient_sampling_remains_independent():
    fixed = load_config(DEFAULT_CONFIG)["vehicle"]["thrusters"]
    assert fixed["thrust_const_range"] == pytest.approx([0.00001376312] * 2)
    assert "tau_inc_range" not in fixed
    cfg = load_config(DEFAULT_CONFIG, [MASTER, "uncertainty.actuator.thrust_coefficient=true"])
    assert (
        cfg["vehicle"]["thrusters"]["thrust_const_range"]
        == load_yaml_tree(DEFAULT_CONFIG)["vehicle"]["thrusters"]["thrust_const_range"]
    )


def test_seed_override_does_not_affect_other_domains():
    cfg = load_config(DEFAULT_CONFIG, ["simulation.seed=13", "seeds.sensors=0", "seeds.environment=99"])
    assert seed_for(cfg, "sensors") == 0
    assert seed_for(cfg, "environment") == 99
    assert seed_for(cfg, "actuator") == 13
    assert seed_for(load_config(overrides=["simulation.seed=7"]), "sensors") == 7


@pytest.mark.parametrize(
    "override",
    [
        "vehicle.motor_model_enabled=true",
        "vehicle.thrusters.tau_inc_range=[0.1,0.2]",
        "uncertainty.actuator.motor_time_constant=true",
        "uncertainty.environment.ou_force=true",
        "uncertainty.environment.rotor_wind=true",
        "uncertainty.model.mas=true",
        "uncertainty.enabled=42",
        "uncertainty.sensors.gps=null",
        "seeds.sensor=12",
        "seeds.environment=false",
        "seeds.actuator=-1",
        "model_mismatch.mass_ratio=-1",
        "controller.position=unknown",
        "controller_defaults.rise.typo=1",
        "controller_defaults.pid.unknown=1",
        "controller.architecture=full_state",
    ],
)
def test_invalid_overrides_rejected_before_flight(override):
    with pytest.raises(ConfigurationError):
        load_config(DEFAULT_CONFIG, [override])


def test_stale_sensor_switch_group_is_rejected_even_when_master_is_off():
    tree = load_yaml_tree(DEFAULT_CONFIG)
    tree["uncertainty"]["sensors"] = {"gps": False}
    with pytest.raises(ConfigurationError, match=r"unknown groups.*sensors"):
        resolve_config(tree, run_name="old")


@pytest.mark.parametrize(
    "name", ["default", "helix", "line", "circle", "square", "figure_eight", "helix_eskf", "helix_wind", "helix_motor"]
)
def test_physical_switches_never_rewrite_the_sensor_profile(name):
    path = DEFAULT_CONFIG.with_name(name + ".yaml")
    profile = load_config(HELIX_CONFIG)["sensors"]
    for enabled in ("false", "true"):
        cfg = load_config(path, [f"uncertainty.enabled={enabled}"])
        assert cfg["sensors"] == profile


def test_position_selection_uses_shared_defaults_without_stale_gains():
    tree = load_yaml_tree(DEFAULT_CONFIG)
    assert "kind" not in tree["controller"]
    tree["controller_defaults"]["pid"]["position_kp"] = [7.0, 7.0, 9.0]
    tree["controller_defaults"]["geometric"]["attitude_kp"] = [1.0, 1.0, 0.5]
    methods = load_yaml_tree(DEFAULT_CONFIG.with_name("cape_cascaded.yaml"))["variables"]["controller.position"]
    for method in methods:
        section = resolve_config(tree, [f"controller.position={method}"], run_name="test")["controller"]
        assert section["attitude_kp"] == [1.0, 1.0, 0.5]
        if method == "pid":
            assert section["position_kp"] == [7.0, 7.0, 9.0]
        else:
            assert "position_kp" not in section
    override = resolve_config(tree, ["controller.position_kp=[1,2,3]"], run_name="override")
    assert override["controller"]["position_kp"] == [1, 2, 3]
    assert load_config(overrides=["controller.position=rise"])["controller"]["kind"] == "rise_geometric"


def test_moving_tasks_share_flight_limits_without_changing_hold():
    for name in ("default", "circle", "square", "line", "figure_eight", "helix"):
        config = load_config(DEFAULT_CONFIG.with_name(f"{name}.yaml"))
        limits = config["limits"]
        tilt, yaw = (60, 60) if name == "default" else (80, 360)
        assert limits["max_tilt_rad"] == pytest.approx(np.deg2rad(tilt))
        assert limits["max_yaw_rate_rad_s"] == pytest.approx(np.deg2rad(yaw))
        assert limits["max_acceleration_m_s2"] is None
