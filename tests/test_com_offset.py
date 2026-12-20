"""CoM identification errors change the model's moment arms only."""

import numpy as np
import pytest
from support.synthetic import SyntheticBackend, run_simulation
from test_cape import DIRECT, OUTER

from isaac_drone.a_infrastructure.config import (
    EXPERIMENT_CONFIG,
    ConfigurationError,
    load_config,
    load_yaml_tree,
    resolve_config,
)
from isaac_drone.b_experiments.loop import MotionControlLoop
from isaac_drone.c_flight_control.controllers import normalize_controller
from isaac_drone.d_simulation.vehicle.parameters import nominal_allocation
from isaac_drone.f_data.evaluation.catalog import CARD_FILE, settings_line

EXAMPLE = EXPERIMENT_CONFIG.with_name("helix_com.yaml")
MASTER = "uncertainty.enabled=true"
SWITCH = "uncertainty.model.center_of_mass=true"
OFFSET = "model_mismatch.com_offset_b_m=[0.02,-0.01,0.03]"


def test_offset_needs_both_switches_and_preserves_legacy_configs():
    tree = load_yaml_tree(EXPERIMENT_CONFIG)
    for options in ([], [MASTER], [SWITCH]):
        cfg = resolve_config(tree, [*options, OFFSET], run_name="off")
        assert cfg["model_mismatch"]["com_offset_b_m"] == [0, 0, 0]
        assert "CoM offset" not in settings_line(cfg)
    cfg = resolve_config(tree, [MASTER, SWITCH, OFFSET], run_name="on")
    assert cfg["model_mismatch"]["com_offset_b_m"] == [0.02, -0.01, 0.03]
    assert tree == load_yaml_tree(EXPERIMENT_CONFIG)
    del tree["model_mismatch"]["com_offset_b_m"], tree["uncertainty"]["model"]["center_of_mass"]
    assert resolve_config(tree, run_name="legacy")["model_mismatch"]["com_offset_b_m"] == [0, 0, 0]


@pytest.mark.parametrize("value", ["null", "0", "[1,2]", "[1,2,3,4]", "[0,.nan,0]", "[true,0,0]", "['0',0,0]"])
def test_invalid_offset_rejected_even_with_disabled_switch(value):
    with pytest.raises(ConfigurationError, match="com_offset_b_m"):
        load_config(EXPERIMENT_CONFIG, [f"model_mismatch.com_offset_b_m={value}"])


@pytest.mark.parametrize("section", OUTER + DIRECT, ids=lambda s: normalize_controller(s)["kind"])
def test_controller_and_allocator_share_assumed_center_while_plant_keeps_actual_geometry(section):
    tree = load_yaml_tree(EXPERIMENT_CONFIG)
    tree["controller"] = section
    cfg = resolve_config(tree, [MASTER, SWITCH, OFFSET], run_name="offset")
    plant = SyntheticBackend(cfg)
    original = plant.allocation_matrix_b.copy()
    actual = plant.mass_properties().com_b.copy()
    loop = MotionControlLoop(cfg, plant)
    loop.reset()
    expected = actual - [0.02, -0.01, 0.03]
    np.testing.assert_allclose(loop.vehicle.mass_properties.com_b, expected)
    np.testing.assert_array_equal(loop.vehicle.mass_properties.inertia_com_b, plant.mass.inertia_com_b)
    np.testing.assert_array_equal(plant.mass.com_b, actual)
    np.testing.assert_array_equal(plant.allocation_matrix_b, original)
    model = loop.vehicle.allocation_matrix_b
    np.testing.assert_allclose(model[3], plant.rotor_positions_b[:, 1] - expected[1])
    np.testing.assert_allclose(model[4], expected[0] - plant.rotor_positions_b[:, 0])
    np.testing.assert_array_equal(model[[0, 1, 2, 5]], original[[0, 1, 2, 5]])
    np.testing.assert_array_equal(loop.allocator.matrix, model)
    if section["architecture"] == "full_state":
        np.testing.assert_array_equal(loop.controller.mixer, model[2:])
    rec = loop.prepare_step()
    plant.step()
    applied = loop.finish_step()["backend"]["motor_wrench_b"]
    # The true moment differs from the nominal one by -delta_c cross F.
    diff = applied - rec["allocated_wrench_b"]
    np.testing.assert_allclose(diff, applied[2] * np.array([0, 0, 0, 0.01, 0.02, 0]), atol=1e-12)
    loop.reset()
    np.testing.assert_array_equal(loop.vehicle.allocation_matrix_b, model)


def test_vertical_shift_and_reaction_torque_ratio_do_not_couple_into_other_axes():
    cfg = load_config(EXPERIMENT_CONFIG)
    matrix = SyntheticBackend(cfg).allocation_matrix_b
    mismatch = dict(cfg["model_mismatch"], com_offset_b_m=[0, 0, -0.04])
    np.testing.assert_array_equal(nominal_allocation(matrix, mismatch), matrix)
    mismatch.update(com_offset_b_m=[0.02, 0, 0], reaction_torque_ratio=1.4)
    nominal = nominal_allocation(matrix, mismatch)
    np.testing.assert_allclose(nominal[5], matrix[5] / 1.4)
    np.testing.assert_allclose((matrix - nominal)[4] @ np.full(4, 3.0), 0.24)


def test_helix_screening_and_metadata_use_shifted_model():
    cfg = load_config(EXAMPLE)
    plant = SyntheticBackend(cfg)
    loop = MotionControlLoop(cfg, plant)
    loop.reset()
    thrusts = loop.feasibility["hover_thrusts_n"]
    weight = plant.mass.mass_kg * 9.81
    np.testing.assert_allclose(loop.vehicle.allocation_matrix_b @ thrusts, [0, 0, weight, 0, 0, 0], atol=1e-12)
    assert (plant.allocation_matrix_b @ thrusts)[4] == pytest.approx(0.002 * weight)
    meta = loop.run_metadata()["nominal_vehicle"]
    np.testing.assert_allclose(meta["mass_properties"]["com_b"], plant.mass.com_b - [0.002, 0, 0])


def test_run_card_shows_body_offset_in_metres(tmp_path):
    config = load_config(EXPERIMENT_CONFIG, [MASTER, SWITCH, OFFSET, "simulation.duration_s=0.05"])
    assert "CoM offset (0.02, -0.01, 0.03) m" in settings_line(config)
    run = run_simulation(config, figures=False, log_root=tmp_path)
    card = (run.run_dir / CARD_FILE).read_text()
    assert "CoM offset (plant minus controller, body XYZ) | (0.02, -0.01, 0.03) m" in card
