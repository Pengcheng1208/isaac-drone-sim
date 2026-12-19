"""Nominal vehicle parameters and direct thrust/speed conversion."""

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


def thrust_to_motor_speeds(thrust_n, sampled_kf, thrust_min_n, thrust_max_n):
    """Convert nonnegative rotor thrust requests to limited RPS magnitudes.

    Zero stays zero (motor off); positive requests retain each motor's original
    operating lower bound.
    """
    kf = np.asarray(sampled_kf, dtype=np.float64)
    if kf.ndim != 1:
        raise ValueError("sampled_kf must be a one-dimensional motor array")
    shape = kf.shape
    kf = finite_array(kf, shape, "sampled_kf")
    thrust = finite_array(thrust_n, shape, "rotor thrust request")
    lower = finite_array(thrust_min_n, shape, "minimum running thrust")
    upper = finite_array(thrust_max_n, shape, "maximum thrust")
    if np.any(kf <= 0) or np.any(lower < 0) or np.any(upper <= 0) or np.any(lower > upper):
        raise ValueError("Invalid positive motor coefficient or thrust limits")
    if np.any(thrust < 0):
        raise ValueError("Rotor thrust requests must be nonnegative")
    limited = np.where(thrust == 0, 0.0, np.clip(thrust, lower, upper))
    return finite_array(np.sqrt(limited / kf), shape, "target motor speed rps")


def limited_rotor_speeds(target_rps, parameters):
    """Instantaneous rotor speeds [rev/s] in canonical order, with explicit zero shutdown."""
    target = finite_array(target_rps, (4,), "target motor rps")
    if np.any(target < 0):
        raise ValueError("Motor speed commands must be nonnegative magnitudes")
    return np.where(target == 0, 0.0, np.clip(target, parameters["rps_min"], parameters["rps_max"]))
