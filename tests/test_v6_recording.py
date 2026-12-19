"""Full sensor and control history must survive reduced CSV frequency and offline export."""

import csv
import json

import numpy as np
import pytest
from support.synthetic import run_simulation

from isaac_drone.a_infrastructure.config import EXPERIMENT_CONFIG, load_config
from isaac_drone.f_data.datasets.export import export_run
from isaac_drone.f_data.evaluation.metrics import compute_metrics, load_records
from isaac_drone.f_data.recording import RunRecorder


@pytest.fixture
def flight(tmp_path):
    config = load_config(EXPERIMENT_CONFIG, overrides=["simulation.duration_s=0.125", "logging.every_n_steps=10"])
    return run_simulation(config, log_root=tmp_path, figures=False).run_dir


def test_csv_stride_does_not_drop_raw_signals_or_change_metrics(flight):
    records, event = load_records(flight)
    assert event["physics_steps"] == 25
    assert [r["step"] for r in records] == list(range(25))
    for i, row in enumerate(records):
        assert row["control_updated"] is (i % 2 == 0)
        assert (row["compute_time_ms"] is not None) == row["control_updated"]
        assert row["state"] == row["pre_step_state"]
        assert row["controller"]["position_control"]["integral_used_m_s"] is not None
        assert row["controller"]["attitude_control"]["torque_command_b_nm"] == row["requested_wrench_b"][3:]
        if i:
            assert records[i - 1]["post_step_state"] == row["pre_step_state"]
    assert compute_metrics(flight, (records, event)) == json.loads((flight / "metrics.json").read_text())
    with (flight / "basic.csv").open() as file:
        assert len(list(csv.reader(file))) == 5  # header and steps 0, 10, 20, 24
    assert not (flight / "plots").exists()


def test_export_preserves_axes_clocks_and_sparse_sensors(flight):
    h5py = pytest.importorskip("h5py")
    path = export_run(flight)
    records, event = load_records(flight)
    with h5py.File(path) as data:
        assert json.loads(data.attrs["end_event"]) == event
        assert data.attrs["physics_rows"] == 25
        np.testing.assert_array_equal(data["control_rows"], np.arange(0, 25, 2))
        assert data["controller/attitude_control/desired_rotation_w"].shape == (25, 3, 3)
        assert np.isnan(data["compute_time_ms"][1::2]).all()
        assert np.isnan(data["sensors/gps/time_s"][:19]).all()
        assert data["sensors/gps/time_s"][19] == pytest.approx(0.1)
        np.testing.assert_array_equal(data["pre_step_state/position_w"], [r["state"]["position_w"] for r in records])
    with pytest.raises(FileExistsError):
        export_run(flight)


def test_exact_output_never_overwrites_a_previous_run(flight):
    with pytest.raises(FileExistsError):
        RunRecorder(flight.parent, load_config(), {}, name=flight.name, exact=True)
