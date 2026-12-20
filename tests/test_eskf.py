"""Numerics, delayed measurement semantics, flight wiring and logging for the V6 ESKF."""

import json
from dataclasses import fields

import numpy as np
import pytest
from support.synthetic import run_simulation
from test_cape import DIRECT, OUTER
from test_estimation_runtime import steps

from isaac_drone.a_infrastructure.common.rotations import rotation_exp, rpy_to_rotation
from isaac_drone.a_infrastructure.config import (
    EXPERIMENT_CONFIG,
    ConfigurationError,
    load_config,
    load_yaml_tree,
    resolve_config,
)
from isaac_drone.c_flight_control.controllers import normalize_controller
from isaac_drone.e_sensing.estimation import ESKF
from isaac_drone.e_sensing.estimation.fusion import EskfParams

PROFILE = EXPERIMENT_CONFIG.with_name("helix_eskf.yaml")
OPTIONS = ["estimation.kind=eskf", "estimation.mode=closed_loop"]
DT = 0.005


def new_filter(*options, com=(0.0, 0.0, 0.0)):
    cfg = load_config(EXPERIMENT_CONFIG, [*OPTIONS, *options])
    f = ESKF(cfg["estimation"], cfg["sensors"], cfg["simulation"], cfg["vehicle"]["initial_state"])
    f.bind(np.array(com), [0, 0, 0], "midpoint")
    f.reset()
    return f


def sample(i, acc=(0.0, 0.0, 9.81), gyro=(0.0, 0.0, 0.0)):
    return {"imu": {"time_s": i * DT, "accelerometer_m_s2": acc, "gyroscope_rad_s": gyro}}


def gps(i, x=0.01):
    return {"time_s": i * DT, "position_w_m": np.array([x, 0.0, 0.05]), "velocity_w_m_s": np.array([0.02, 0.0, 0.0])}


@pytest.mark.parametrize("delay", [0, 1, 24, 47])
def test_replay_matches_chronological_fusion_including_covariance_and_intervening_updates(delay):
    # A finite stream with a tail of IMU/mag/baro only, so no outstanding fixes at comparison time.
    fast = new_filter("sensors.gps.delay_s=0")
    slow = new_filter(f"sensors.gps.delay_s={delay * DT}")
    for i in range(1, 101 + delay):
        events = sample(i, [0.12, -0.05, 9.81], [0.003, 0.01, 0.15])
        if i % 4 == 0:
            events.update(
                barometer={"time_s": i * DT, "altitude_m": 0.04},
                magnetometer={"time_s": i * DT, "magnetic_field_ut": [0.3, 13.0, -49.9]},
            )
        for f, lag in [(fast, 0), (slow, delay)]:
            data = events.copy()
            if i - lag in (20, 40, 60, 80, 100):
                data["gps"] = gps(i - lag)
            f.update(data)
            if "gps" in data:
                assert f.last["accepted"]["gps"] and f.last["replayed_steps"] == lag
                assert f.last["acquisition_time_s"]["gps"] == (i - lag) * DT
            assert len(f.history) <= lag + 1 and len(f.events) <= lag
    s = slow.history[i]
    for item in fields(s):
        np.testing.assert_array_equal(getattr(s, item.name), getattr(fast.history[i], item.name))
    assert s.cov.shape == (15, 15)
    np.testing.assert_array_equal(s.cov, s.cov.T)
    assert np.min(np.linalg.eigvalsh(s.cov)) > 0
    assert np.linalg.norm(s.bg) > 0 and np.linalg.norm(s.ba) > 0


def test_imu_specific_force_mounting_rotation_and_reset():
    axes = rpy_to_rotation(0.2, -0.1, 0.8)
    f = new_filter("sensors.imu.orientation_rpy_rad=[0.2,-0.1,0.8]")
    for i in range(1, 201):
        f.update(sample(i, axes.T @ [1.0, 0.0, 9.81]))
    state = f.read_state(1.0)
    np.testing.assert_allclose(state.position_w, [0.5, 0, 0], atol=1e-10)
    np.testing.assert_allclose(state.linear_velocity_w, [1, 0, 0], atol=1e-10)
    state.position_w[0] = 9
    assert f.read_state(1.0).position_w[0] == pytest.approx(0.5)
    with pytest.raises(ValueError, match="current time"):
        f.read_state(0.0)
    f.reset()
    assert not f.events and list(f.history) == [0]
    assert f.diagnostics()["nis"] == {}
    np.testing.assert_allclose(f.read_state(0.0).position_w, 0)


def test_rotating_rigid_body_lever_arms_have_zero_innovation():
    f = new_filter(
        "vehicle.initial_state.ang_vel=[0,0,2]",
        "sensors.imu.position_b_m=[0.1,0,0]",
        "sensors.gps.position_b_m=[0.2,0,0]",
        "sensors.barometer.position_b_m=[0,0,0.25]",
    )
    for i in range(1, 21):
        r = rotation_exp(np.array([0, 0, 2 * i * DT]))
        data = sample(i, [-0.4, 0, 9.81], [0, 0, 2])
        data.update(
            barometer={"time_s": i * DT, "altitude_m": 0.25},
            magnetometer={"time_s": i * DT, "magnetic_field_ut": r.T @ [0, 13, -50]},
            gps={"time_s": i * DT, "position_w_m": r @ [0.2, 0, 0], "velocity_w_m_s": r @ [0, 0.4, 0]},
        )
        f.update(data)
        assert max(f.last["nis"].values()) < 1e-18
    np.testing.assert_allclose(f.history[20].rotation, r, atol=1e-12)
    np.testing.assert_allclose(f.history[20].p, 0, atol=1e-12)


def test_missing_invalid_duplicate_and_outlier_handling():
    f = new_filter()
    for data in [None, sample(2), sample(1, [0, 0, np.nan])]:
        with pytest.raises(ValueError):
            f.update(data)
    f.update(dict(sample(1), gps=gps(1, 500)))
    assert not f.last["accepted"]["gps"]
    np.testing.assert_allclose(f.read_state(DT).position_w, 0)
    with pytest.raises(ValueError, match="Duplicate"):
        f.update(dict(sample(2), gps=gps(1)))
    for i in range(2, 26):
        f.update(sample(i))
    with pytest.raises(ValueError, match="stale"):
        f.update(dict(sample(26), gps=gps(1)))


@pytest.mark.parametrize(
    "override",
    [
        "sensors.imu.rate_hz=100",
        "sensors.imu.delay_s=0.01",
        "sensors.imu.enabled=false",
        "estimation.params.velocity_rw=0",
        "estimation.params.angle_rw=true",
        "estimation.params.unknown=1",
        "estimation.params.gps_position_std_m=[1,2]",
        "sensors.gps.decay_factor=1",
        "controller.derivative_tau_s=-1",
    ],
)
def test_reject_invalid_config(override):
    with pytest.raises(ConfigurationError):
        load_config(PROFILE, [override])


@pytest.mark.parametrize("section", OUTER + DIRECT, ids=lambda s: normalize_controller(s)["kind"])
def test_every_controller_uses_current_estimate_on_next_tick(section):
    tree = load_yaml_tree(EXPERIMENT_CONFIG)
    tree["controller"] = section
    cfg = resolve_config(tree, OPTIONS, run_name="filter")
    loop, records = steps(cfg, 46)
    assert loop.state_source == "estimate:eskf"
    assert records[42]["sensors"]["gps"] is None
    received = records[43]["estimation"]
    assert received["replayed_steps"] == 24 and received["accepted"]["gps"]
    assert received["acquisition_time_s"]["gps"] == 0.1
    assert records[44]["control_updated"]
    for key, value in received["state"].items():
        np.testing.assert_array_equal(value, records[44]["state"][key])
    assert not np.array_equal(records[44]["state"]["position_w"], records[44]["pre_step_state"]["position_w"])
    loop.reset()
    assert loop.state_provider.step == 0


def test_sensor_diagnostics_and_model_error_do_not_leak_into_filter():
    cfg = load_config(
        PROFILE,
        [
            "uncertainty.enabled=true",
            "uncertainty.model.center_of_mass=true",
            "model_mismatch.com_offset_b_m=[0.002,0,0]",
        ],
    )
    loop, records = steps(cfg, 1)
    f = loop.state_provider
    np.testing.assert_allclose(f.model.arms["imu"], -loop.vehicle.mass_properties.com_b)
    assert not np.array_equal(f.model.arms["imu"], -loop.backend.mass_properties().com_b)
    assert set(f.events[1]["imu"]) == {"accelerometer_m_s2", "gyroscope_rad_s"}
    assert "true_specific_force_s_m_s2" in records[0]["sensors"]["imu"]
    assert f.params == EskfParams()


def test_profile_pair_and_saved_metrics(tmp_path):
    control = load_config(PROFILE.with_name("helix_feedback.yaml"))
    cfg = load_config(PROFILE)
    for key in ("controller", "trajectory", "sensors", "simulation", "completion"):
        assert cfg[key] == control[key]
    assert control["estimation"]["mode"] == "truth"
    cfg = load_config(PROFILE, ["simulation.duration_s=0.3", "completion=null"])
    result = run_simulation(cfg, figures=False, log_root=tmp_path)
    metrics = json.loads((result.run_dir / "metrics.json").read_text())
    assert metrics["run"]["estimation_mode"] == "closed_loop"
    assert metrics["overall"]["estimation_position_error_rms_m"] > 0
    records = [json.loads(line) for line in (result.run_dir / "telemetry.jsonl").read_text().splitlines()]
    fix = next(r["estimation"] for r in records if (r.get("estimation") or {}).get("replayed_steps"))
    assert len(fix["covariance_diag"]) == 15 and len(fix["gyro_bias_b_rad_s"]) == 3
    assert fix["accepted"]["gps"] and fix["nis"]["gps"] >= 0


def test_multiple_late_sensors_and_out_of_order_packets():
    early = new_filter()
    delayed = new_filter("sensors.barometer.delay_s=0.04", "sensors.magnetometer.delay_s=0.02")
    for i in range(1, 65):
        for f, lag in ((early, 0), (delayed, 1)):
            data = sample(i)
            if i in (20 + 24 * lag, 40 + 24 * lag):
                data["gps"] = gps(i - 24 * lag)
            if i == 36 + 8 * lag:
                data["barometer"] = {"time_s": 0.18, "altitude_m": 0.2}
            if i == 40 + 4 * lag:
                data["magnetometer"] = {"time_s": 0.20, "magnetic_field_ut": [0.2, 13, -50]}
            f.update(data)
        if i == 44:
            assert set(delayed.last["nis"]) == {"gps", "barometer", "magnetometer"}
    for k in fields(early.history[64]):
        np.testing.assert_array_equal(getattr(early.history[64], k.name), getattr(delayed.history[64], k.name))


@pytest.mark.slow
def test_eskf_helix_clears_original_entry_and_final_hover_checks():
    from support.synthetic import SyntheticBackend

    from isaac_drone.b_experiments.loop import MotionControlLoop

    cfg = load_config(PROFILE)
    plant = SyntheticBackend(cfg)
    loop = MotionControlLoop(cfg, plant)
    loop.reset()
    metadata = loop.run_metadata()["estimation"]
    assert metadata["delay_steps"]["gps"] == 24 and metadata["params"] == cfg["estimation"]["params"]
    pieces = set()
    for _ in range(int(cfg["simulation"]["duration_s"] / loop.dt_s)):
        loop.prepare_step()
        plant.step()
        row = loop.finish_step()
        pieces.add(row["trajectory_phase"])
        if row["mission"]["achieved"]:
            break
    assert row["mission"]["achieved"] and row["mission"]["continuous_dwell_s"] >= 2
    assert {"accelerate", "cruise", "decelerate"} <= pieces
