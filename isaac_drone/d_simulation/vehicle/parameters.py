"""Nominal controller and planner parameters derived from the measured plant at reset."""

import numpy as np

from isaac_drone.a_infrastructure.common.types import MassProperties
from isaac_drone.a_infrastructure.common.validation import finite_array


def nominal_mass(truth: MassProperties, mismatch: dict) -> MassProperties:
    scale = np.diag(1.0 / np.sqrt(np.asarray(mismatch["inertia_ratio"], dtype=float)))
    inertia = scale @ truth.inertia_com_b @ scale
    return MassProperties(truth.mass_kg / mismatch["mass_ratio"], inertia, truth.com_b)


def nominal_motor(parameters: dict, mismatch: dict) -> dict:
    """Motor parameters as the model believes them; rps limits stay hardware limits."""
    ratio = mismatch["thrust_coefficient_ratio"]
    return {
        "sampled_kf": finite_array(parameters["sampled_kf"], (4,), "sampled kf") / ratio,
        "thrust_min_n": finite_array(parameters["thrust_min_n"], (4,), "motor minimum thrust") / ratio,
        "thrust_max_n": finite_array(parameters["thrust_max_n"], (4,), "motor maximum thrust") / ratio,
        "rps_min": parameters["rps_min"],
        "rps_max": parameters["rps_max"],
        "current_rps": finite_array(parameters["current_rps"], (4,), "current motor rps"),
    }
