"""YAML composition (extends), kind-aware merging and dotted overrides."""

import pytest

from isaac_drone.a_infrastructure.config import (
    DEFAULT_CONFIG,
    HELIX_CONFIG,
    ConfigurationError,
    apply_override,
    load_config,
    load_yaml_tree,
    merge,
)


def test_merge_recurses_replaces_lists_and_switches_kind_wholesale():
    base = {"a": {"x": 1, "y": [1, 2]}, "plugin": {"kind": "one", "p": 1, "q": 2}}
    child = {"a": {"y": [3]}, "plugin": {"kind": "two", "r": 3}}
    merged = merge(base, child)
    assert merged == {"a": {"x": 1, "y": [3]}, "plugin": {"kind": "two", "r": 3}}
    assert merge(base, {"plugin": {"q": 5}})["plugin"] == {"kind": "one", "p": 1, "q": 5}
    assert base["plugin"]["q"] == 2


def test_helix_config_extends_base_and_only_states_differences():
    base, helix = load_config(DEFAULT_CONFIG), load_config(HELIX_CONFIG)
    assert helix["scene"] == base["scene"]
    assert helix["effects"]["wind"]["start_time_s"] == 2.0  # disturbances start after the spin-up
    helix["effects"]["wind"]["start_time_s"] = base["effects"]["wind"]["start_time_s"]
    assert helix["effects"] == base["effects"]
    assert helix["controller"]["attitude_kp"] == base["controller"]["attitude_kp"]
    assert helix["controller"] == base["controller"]
    assert base["controller"]["position_kp"] == [5.0, 5.0, 8.0]
    assert base["controller"]["velocity_kd"] == [6.0, 6.0, 4.0]
    assert base["controller"]["position_ki"] == [0.5, 0.5, 0.5]
    for config in (base, helix):  # P, I and D all on; model mismatch off
        assert config["controller"]["kind"] == "geometric"
        assert all(min(config["controller"][key]) > 0 for key in ("position_kp", "position_ki", "velocity_kd"))
        assert "motor_model_enabled" not in config["vehicle"]
        assert config["model_mismatch"] == {
            "mass_ratio": 1.0,
            "com_offset_b_m": [0.0, 0.0, 0.0],
            "inertia_ratio": [1.0, 1.0, 1.0],
            "thrust_coefficient_ratio": 1.0,
            "reaction_torque_ratio": 1.0,
        }
    assert base["trajectory"]["kind"] == "hold" and helix["trajectory"]["kind"] == "helix"
    assert "position_w_m" not in helix["trajectory"]
    assert "extends" not in helix


def test_extends_resolves_relative_paths_and_rejects_cycles(tmp_path):
    (tmp_path / "sub").mkdir()
    (tmp_path / "sub" / "child.yaml").write_text(f"extends: {HELIX_CONFIG}\nsimulation:\n  seed: 7\n")
    (tmp_path / "grandchild.yaml").write_text("extends: sub/child.yaml\ncompletion: null\n")
    config = load_config(tmp_path / "grandchild.yaml")
    assert config["simulation"]["seed"] == 7 and config["completion"] is None
    assert config["trajectory"]["kind"] == "helix"
    (tmp_path / "a.yaml").write_text("extends: b.yaml\n")
    (tmp_path / "b.yaml").write_text("extends: a.yaml\n")
    with pytest.raises(ConfigurationError, match="Circular"):
        load_yaml_tree(tmp_path / "a.yaml")


def test_overrides_parse_yaml_values_and_validate_the_result():
    config = load_config(
        HELIX_CONFIG,
        overrides=["controller.position_kp=[10, 10, 6]", "trajectory.turns=2.5", "limits.max_acceleration_m_s2=null"],
    )
    assert config["controller"]["position_kp"] == [10, 10, 6]
    assert config["trajectory"]["turns"] == 2.5 and config["limits"]["max_acceleration_m_s2"] is None
    switched = load_config(
        HELIX_CONFIG, overrides=["trajectory={kind: hold}", "completion=null", "simulation.duration_s=10"]
    )
    assert switched["trajectory"] == {"kind": "hold"}
    with pytest.raises(ConfigurationError):
        load_config(HELIX_CONFIG, overrides=["controller.position_kp=[1, 2]"])
    for bad in ("controller.position_kp", "nosuch.section=1", "=3", "controller..kp=1"):
        with pytest.raises(ConfigurationError):
            apply_override({"controller": {}}, bad)


def test_removed_paths_are_not_redirected():
    from isaac_drone.a_infrastructure.config import CONFIG_DIR

    for name in (
        "helix.yaml",
        "experiments/helix.yaml",
        "03_tasks/arl_robot_1.yaml",
        "04_experiments/helix_feedback.yaml",
        "04_experiments/helix_fixed.yaml",
        "02_modules/controllers/helix.yaml",
    ):
        with pytest.raises(ConfigurationError, match="Cannot read"):
            load_yaml_tree(CONFIG_DIR / name)


def test_all_tasks_and_experiments_resolve():
    from isaac_drone.a_infrastructure.cli import main
    from isaac_drone.a_infrastructure.config import CONFIG_DIR

    for profile in CONFIG_DIR.glob("0[34]_*/*.yaml"):
        tree = load_yaml_tree(profile)
        if profile == CONFIG_DIR / "03_tasks/base.yaml":
            assert "trajectory" not in tree
        elif set(tree) == {"base", "variables"}:
            assert main(["sweep", "--config", str(profile), "--dry-run"]) == 0
        else:
            load_config(profile)


def test_architecture_switch_replaces_cascade_and_uses_only_its_own_parameters(tmp_path):
    p = tmp_path / "direct.yaml"
    p.write_text(f"extends: {DEFAULT_CONFIG}\ncontroller: {{architecture: full_state, algorithm: adaptive_nmpc}}")
    assert load_config(p)["controller"] == {
        "architecture": "full_state",
        "algorithm": "adaptive_nmpc",
        "kind": "adaptive_nmpc",
        "horizon": 8,
        "stride": 4,
        "window": 20,
    }
    with pytest.raises(ConfigurationError, match="architecture"):
        load_config(overrides=["controller={kind: geometric}"])


def test_moderate_helix_changes_only_speed_and_derived_duration():
    slow = load_config(DEFAULT_CONFIG.with_name("helix_moderate.yaml"))
    expected = load_config(HELIX_CONFIG, ["trajectory.cruise_speed_m_s=2.0", "logging.run_name=helix_moderate"])
    assert slow == expected
