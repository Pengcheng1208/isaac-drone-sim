"""Compatibility checks for launch scripts and repository-relative defaults."""

from pathlib import Path


def test_entry_points_keep_their_original_targets():
    from isaac_drone import assets, cli
    from isaac_drone.a_infrastructure import assets as model_paths
    from isaac_drone.a_infrastructure import cli as command_line
    from isaac_drone.d_simulation.isaaclab import app as application
    from isaac_drone.sim.isaaclab import app

    assert cli.main is command_line.main
    assert assets.asset_path is model_paths.asset_path
    assert app is application


def test_repository_paths_after_moving_packages():
    from isaac_drone.a_infrastructure import REPO_ROOT, assets, config
    from isaac_drone.b_experiments import runner

    root = Path(__file__).resolve().parents[1]
    assert root == REPO_ROOT == config.REPO_ROOT == runner.REPO_ROOT
    assert root / "assets" == assets.ASSETS_DIR
    assert root / "configs/04_experiments/default.yaml" == config.EXPERIMENT_CONFIG
    assert config.load_config(config.EXPERIMENT_CONFIG)["trajectory"]["kind"] == "hold"
