"""The launch is common to all paths. Only uncontaminated cruise steps enter comparisons."""

import csv
import json
from dataclasses import replace

import numpy as np
import pytest
from support.synthetic import SyntheticBackend, run_simulation

from isaac_drone.a_infrastructure.common.types import VehicleState
from isaac_drone.a_infrastructure.config import EXPERIMENT_CONFIG, ConfigurationError, load_config
from isaac_drone.b_experiments.loop import MotionControlLoop
from isaac_drone.c_flight_control.l1_trajectory.takeoff import EntryCheck
from isaac_drone.f_data.datasets.export import export_run
from isaac_drone.f_data.evaluation.compare import comparison_rows
from isaac_drone.f_data.evaluation.metrics import compute_metrics, load_records
from isaac_drone.f_data.evaluation.plots import load_basic_csv, phase_starts


def config(name, *overrides):
    return load_config(EXPERIMENT_CONFIG.with_name(name + ".yaml"), overrides)


def flight(name, *overrides):
    cfg = config(name, *overrides)
    loop = MotionControlLoop(cfg, SyntheticBackend(cfg))
    loop.reset()
    return loop


def test_launch_and_handoff_are_independent_of_geometry_speed_acceleration_and_preview():
    line = flight("line")
    helix = flight(
        "helix",
        "trajectory.cruise_speed_m_s=2",
        "trajectory.max_tangential_acceleration_m_s2=2",
        "trajectory.initial_phase_rad=-1.2",
    )
    start = line.trajectory.path_intervals()[0][1]
    assert helix.trajectory.path_intervals()[0][1] == start
    for t in np.linspace(0, start, 43):
        a, b = line.reference(t), helix.reference(t)
        for key in vars(a):
            np.testing.assert_array_equal(getattr(a, key), getattr(b, key))
    for loop in (line, helix):
        target = loop.reference(start)
        assert target.yaw_rad == pytest.approx(0.0)
        np.testing.assert_array_equal(target.velocity_w, np.zeros(3))
        np.testing.assert_array_equal(loop._preview_reference(start + 3).position_w, target.position_w)
        assert not np.allclose(loop.reference(start + 3).position_w, target.position_w)
        end = loop.trajectory.phase_boundaries_s[-1][0]
        assert loop.phase(end) == "hold"
        np.testing.assert_array_equal(loop.reference(end + 4).position_w, loop.reference(end).position_w)


@pytest.mark.parametrize(
    "field,value",
    [
        ("position_w", [1.0, 0.0, 0.0]),
        ("linear_velocity_w", [0.0, 0.0, 0.3]),
        ("angular_velocity_b", [0.0, 0.3, 0.0]),
        ("quaternion_wxyz", [np.cos(0.1), np.sin(0.1), 0.0, 0.0]),
    ],
)
def test_actual_entry_requires_continuous_settling_and_level_attitude(field, value):
    check = EntryCheck(flight("line").trajectory)
    state = VehicleState(
        check.start - 1, check.target.position_w, np.array([1.0, 0.0, 0.0, 0.0]), np.zeros(3), np.zeros(3)
    )
    check.observe(state)
    interrupted = replace(state, time_s=check.start - 0.1, **{field: np.array(value)})
    assert check.observe(interrupted)["continuous_dwell_s"] == 0
    with pytest.raises(RuntimeError, match="Start hover not settled"):
        check.observe(replace(state, time_s=check.start))
    assert not check.released


def test_no_plateau_means_no_cruise_phase_and_short_hover_is_invalid():
    line = flight("line", "trajectory.distance_m=7.3828125")
    assert [name for name, _, _ in line.trajectory.path_intervals()] == ["accelerate", "decelerate"]
    with pytest.raises(ConfigurationError, match="entry_dwell"):
        config("line", "trajectory.start_hover_s=0.25")


@pytest.fixture(scope="module")
def run(tmp_path_factory):
    cfg = config("line", "trajectory.distance_m=9.0", "logging.every_n_steps=17", "completion.max_hold_time_s=2.5")
    result = run_simulation(cfg, figures=False, log_root=tmp_path_factory.mktemp("handoff"))
    assert result.success
    return result.run_dir


def test_cruise_csv_and_metrics_exclude_partial_steps_and_held_ramp_targets(run):
    metadata = json.loads((run / "metadata.json").read_text())
    _, start, stop = metadata["trajectory_intervals"][1]
    assert [name for _, name in phase_starts({}, metadata)] == [
        "spin_up",
        "takeoff",
        "start_hover",
        "accelerate",
        "cruise",
        "decelerate",
        "hold",
    ]
    records, _ = load_records(run)
    assert sum(bool((r.get("start_hover_check") or {}).get("released")) for r in records) == 1
    assert all(not r["mission"]["achieved"] for r in records if r["mission_phase"] == "start_hover")
    expected = [
        r for r in records if start <= r["basic"]["reference_sample_time_s"] and r["basic"]["sample_time_s"] <= stop
    ]
    assert expected and [r["step"] for r in records if r["trajectory_phase"] == "cruise"] == [
        r["step"] for r in expected
    ]
    assert all(r["mission_phase"] == "line" for r in expected)
    with (run / "cruise.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert all(r["trajectory_phase"] == "cruise" and r["mission_phase"] == "line" for r in rows)
    np.testing.assert_array_equal(
        [float(r["sample_time_s"]) for r in rows], [r["basic"]["sample_time_s"] for r in expected]
    )
    np.testing.assert_allclose([np.linalg.norm(r["setpoint"]["velocity_w"]) for r in expected], 3.0)
    rms = np.sqrt(np.mean([float(r["position_error_norm_m"]) ** 2 for r in rows]))
    assert comparison_rows([run], phase="cruise")[0]["position_error_rms_m"] == pytest.approx(rms)
    assert len(load_basic_csv(run / "basic.csv", phase="cruise")["sample_time_s"]) == len(expected)
    phases = compute_metrics(run)["phases"]
    assert set(phases) == {"spin_up", "takeoff", "start_hover", "line", "accelerate", "cruise", "decelerate", "hold"}
    assert phases["cruise"]["duration_s"] == pytest.approx(len(rows) * 0.005)


def test_hdf5_rows_index_the_same_physics_steps(run):
    h5py = pytest.importorskip("h5py")
    with h5py.File(export_run(run)) as data:
        for name in ("accelerate", "cruise", "decelerate"):
            indices = data[f"{name}_rows"][:]
            assert len(indices) > 0
            np.testing.assert_array_equal(data["step"][:][indices], indices)
        with (run / "cruise.csv").open() as stream:
            times = [float(r["sample_time_s"]) for r in csv.DictReader(stream)]
        np.testing.assert_array_equal(data["basic/sample_time_s"][:][data["cruise_rows"][:]], times)
