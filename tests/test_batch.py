"""Isaac batch planning, command construction and recovery without starting Kit."""

import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from isaac_drone.a_infrastructure.cli import main
from isaac_drone.a_infrastructure.config import CONFIG_DIR, DEFAULT_CONFIG, ConfigurationError
from isaac_drone.b_experiments import batch


def run_cli(*argv):
    return main(["sweep", "--config", str(CONFIG_DIR / "04_experiments" / "batch.yaml"), *argv])


@pytest.fixture
def flights(monkeypatch):
    calls = []

    def launch(command, *, check):
        assert command[1:4] == ["-m", "isaac_drone", "run"]
        assert command[command.index("--visualizer") + 1] == "none"
        assert command[command.index("--livestream") + 1] == "0"
        calls.append(command)
        path = Path(command[command.index("--run-dir") + 1])
        path.mkdir()
        event = {"event": "finished", "success": True}
        metrics = {"run": {"success": True, "end_event": "finished"}, "overall": {}, "phases": {}}
        (path / "telemetry.jsonl").write_text(json.dumps(event) + "\n")
        (path / "metrics.json").write_text(json.dumps(metrics))
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr(batch, "subprocess", SimpleNamespace(run=launch))
    return calls


def test_batch_dry_run_checks_grid_without_output(tmp_path, flights, capsys):
    output = tmp_path / "dry-run"
    assert run_cli("--grid", "simulation.seed=[1,2,3]", "--dry-run", "--output", str(output)) == 0
    assert "Validated 6 Isaac Lab runs" in capsys.readouterr().out
    assert not output.exists() and not flights
    with pytest.raises(ConfigurationError):
        run_cli("--grid", "simulation.dt=[0.005,-1]", "--dry-run")
    with pytest.raises(ConfigurationError):
        run_cli("--grid", "controller.position_kp=[[3,3,3]]", "--dry-run")
    with pytest.raises(ConfigurationError):
        run_cli("--workers", "0", "--dry-run")


def test_batch_runs_and_resumes_without_overwriting_attempts(tmp_path, flights):
    output = tmp_path / "experiment"
    args = ["--output", str(output), "--device", "cpu", "--duration", "1.5"]
    assert run_cli(*args) == 0
    assert len(flights) == 2
    for command in flights:
        assert "--figures" not in command
        assert "simulation.duration_s=1.5" in command
        assert any("simulation.device=" in s and "cpu" in s for s in command)
    assert len((output / "manifest.csv").read_text().splitlines()) == 3
    assert (output / "base" / "default.yaml").is_file()
    assert not list(output.rglob("*.png"))
    assert run_cli(*args, "--resume") == 0
    assert len(flights) == 2

    path = output / "points" / "01" / "telemetry.jsonl"
    path.write_text('{"step": 1}\n')
    assert run_cli(*args, "--resume") == 0
    assert path.read_text() == '{"step": 1}\n'
    assert len(flights) == 3
    assert (output / "points" / "01_2" / "metrics.json").is_file()
    assert run_cli(*args, "--resume") == 0
    assert len(flights) == 3
    with pytest.raises(ConfigurationError, match="changed"):
        run_cli(*args, "--resume", "--set", "simulation.seed=3")
    with pytest.raises(ConfigurationError, match="already exists"):
        run_cli(*args)
    with pytest.raises(ConfigurationError, match="requires --output"):
        run_cli("--resume")


def test_batch_flight_failure_is_reported_and_remaining_points_run(tmp_path, flights, monkeypatch):
    output = tmp_path / "experiment"
    launch = batch.subprocess.run

    def launch_with_failure(command, *, check):
        if "simulation.seed=1" in command:
            return SimpleNamespace(returncode=1)
        return launch(command, check=check)

    monkeypatch.setattr(batch.subprocess, "run", launch_with_failure)
    args = ["--config", str(DEFAULT_CONFIG), "--output", str(output), "--grid", "simulation.seed=[1,2]", "--figures"]
    assert run_cli(*args) == 2
    assert len(flights) == 1 and "--figures" in flights[0]
    rows = json.loads((output / "summary.json").read_text())["rows"]
    assert [row["status"] for row in rows] == ["ok", "error"]
    monkeypatch.setattr(batch.subprocess, "run", launch)
    assert run_cli(*args, "--resume") == 0
    assert len(flights) == 2 and "simulation.seed=1" in flights[-1]


def test_legacy_batch_path_resolves_its_relative_base(flights, capsys):
    legacy = CONFIG_DIR / "experiments" / "batch.yaml"
    assert main(["sweep", "--config", str(legacy), "--dry-run"]) == 0
    assert "Validated 2 Isaac Lab runs" in capsys.readouterr().out
    assert not flights


def test_speed_grid_uses_both_experiment_parameters(flights, capsys):
    path = CONFIG_DIR / "04_experiments" / "helix_speed_sweep.yaml"
    assert main(["sweep", "--config", str(path), "--dry-run"]) == 0
    output = capsys.readouterr().out
    assert "Validated 5 Isaac Lab runs" in output
    assert output.count("trajectory.max_tangential_acceleration_m_s2=3.0") == 5
    for speed in range(1, 6):
        assert f"trajectory.cruise_speed_m_s={speed}.0" in output
    assert not flights
