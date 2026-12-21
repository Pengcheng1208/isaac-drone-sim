"""Single wind → drag → physical load, across simulation, reporting and plots."""

import numpy as np
import pytest
from support.synthetic import SyntheticBackend, run_simulation

from isaac_drone.a_infrastructure.config import DEFAULT_CONFIG, load_config
from isaac_drone.b_experiments.loop import MotionControlLoop
from isaac_drone.f_data.evaluation.catalog import settings_line

WIND = DEFAULT_CONFIG.with_name("helix_wind.yaml")


def config(*overrides):
    return load_config(
        WIND,
        [
            "trajectory={kind: hold}",
            "completion=null",
            "vehicle.launch.from_ground=false",
            "vehicle.launch.spin_up_s=0",
            "effects.wind.start_time_s=0.0",
            "simulation.duration_s=0.5",
            *overrides,
        ],
    )


def fly(*overrides):
    cfg = config(*overrides)
    plant = SyntheticBackend(cfg)
    loop = MotionControlLoop(cfg, plant)
    loop.reset()
    records = []
    for _ in range(20):
        loop.prepare_step()
        plant.step()
        records.append(loop.finish_step())
    return records


def test_wind_example_and_switch():
    line = settings_line(load_config(WIND))
    assert "wind 0 m/s + OU along (1,0,0) 1 m/s τ 1 s from 2 s" in line
    assert "drag" in line and "rotor wind" not in line and "motor lag" not in line
    for switch in ("uncertainty.enabled=false", "uncertainty.environment.wind=false"):
        basic = fly(switch)[0]["basic"]
        assert basic["wind_w_m_s"] is None
        np.testing.assert_array_equal(basic["force_disturbance_b_n"], 0)


def test_step_wind_changes_body_load_once_without_altering_rotor_commands():
    calm = "effects.wind.turbulence.enabled=false"
    plain = fly(calm)
    windy = fly(
        calm, "effects.wind.gusts=[{start_time_s: 0.05, duration_s: null, delta_velocity_w_m_s: [2,0,0], shape: step}]"
    )
    np.testing.assert_array_equal(windy[9]["basic"]["wind_w_m_s"], 0)
    step = windy[10]
    b = step["basic"]
    np.testing.assert_allclose(b["wind_w_m_s"], [2, 0, 0])
    np.testing.assert_array_equal(b["motor_speed_rps"], plain[10]["basic"]["motor_speed_rps"])
    np.testing.assert_allclose(b["motor_speed_rps"], b["motor_speed_command_rps"])
    np.testing.assert_allclose(b["force_wind_drag_b_n"], [0.4, 0, 0], atol=1e-9)
    np.testing.assert_allclose(b["torque_wind_drag_b_nm"], [0, 0.008, 0], atol=1e-9)
    np.testing.assert_allclose(
        step["backend"]["total_wrench_b"], step["backend"]["motor_wrench_b"] + step["external_wrench_b"]
    )
    assert windy[-1]["basic"]["position_w_m"][0] > plain[-1]["basic"]["position_w_m"][0]


def test_only_wind_is_random_for_fixed_feedback_and_seed():
    a, b, c = fly(), fly(), fly("seeds.environment=14")
    np.testing.assert_array_equal([r["external_wrench_b"] for r in a], [r["external_wrench_b"] for r in b])
    assert not np.array_equal(a[0]["external_wrench_b"], c[0]["external_wrench_b"])
    for rec in a:
        basic = rec["basic"]
        assert not any("rotor_speed_offset" in k or "_ou_" in k for k in basic)
        np.testing.assert_array_equal(
            rec["external_wrench_b"], np.r_[basic["force_wind_drag_b_n"], basic["torque_wind_drag_b_nm"]]
        )


def test_new_wind_plots(tmp_path):
    pytest.importorskip("matplotlib")
    run = run_simulation(config(), figures=True, log=lambda *_: None, log_root=tmp_path).run_dir
    plots = {p.name for p in (run / "plots").glob("*.png")}
    assert {"wind.png", "wind_drag.png", "wind_torque.png"} <= plots
    assert not plots & {"ou_force.png", "ou_torque.png", "rotor_wind.png"}


def test_wind_follows_effective_spin_up_unless_explicitly_scheduled():
    spin = ["vehicle.launch.spin_up_s=3.0"]
    assert load_config(WIND, spin)["effects"]["wind"]["start_time_s"] == 3.0
    assert load_config(WIND, [*spin, "effects.wind.start_time_s=0.0"])["effects"]["wind"]["start_time_s"] == 0.0
    assert load_config(WIND)["effects"]["wind"]["start_time_s"] == 2.0
