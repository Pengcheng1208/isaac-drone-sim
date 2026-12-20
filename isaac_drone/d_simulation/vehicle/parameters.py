"""Nominal vehicle parameters and direct thrust/speed conversion."""

import numpy as np

from isaac_drone.a_infrastructure.common.types import MassProperties
from isaac_drone.a_infrastructure.common.validation import finite_array
from isaac_drone.b_experiments.uncertainty import seed_for


def _com_offset(mismatch: dict) -> np.ndarray:
    """Physical minus assumed centre of mass, in body coordinates [m]."""
    return finite_array(mismatch.get("com_offset_b_m", (0.0, 0.0, 0.0)), (3,), "com_offset_b_m")


def nominal_allocation(matrix: np.ndarray, mismatch: dict) -> np.ndarray:
    """Translate the moment reference from physical CoM to controller CoM.

    For rotor i the assumed arm is (p_i - c_actual) + (c_actual - c_nominal).
    The upright vehicle has reaction torques along body Z. Scale those first,
    so reaction-torque mismatch never rescales a lever-arm correction.
    """
    nominal = finite_array(matrix, (6, 4), "allocation matrix")
    nominal[5] /= mismatch["reaction_torque_ratio"]
    nominal[3:] += np.cross(_com_offset(mismatch), nominal[:3].T).T
    return nominal


def nominal_mass(truth: MassProperties, mismatch: dict) -> MassProperties:
    scale = np.diag(1.0 / np.sqrt(np.asarray(mismatch["inertia_ratio"], dtype=float)))
    inertia = scale @ truth.inertia_com_b @ scale
    # The controller assumes these are central inertias. A CoM identification
    # error does not move the plant or implicitly enable inertia mismatch.
    return MassProperties(truth.mass_kg / mismatch["mass_ratio"], inertia, truth.com_b - _com_offset(mismatch))


def nominal_motor(coefficients, thrust_range) -> dict:
    """Preflight calibration only. All command limits use these fixed coefficients."""
    kf = finite_array(coefficients, (4,), "nominal thrust coefficients").copy()
    lower, upper = finite_array(thrust_range, (2,), "nominal thrust range")
    if np.any(kf <= 0) or lower < 0 or upper <= 0 or upper < lower:
        raise ValueError("Invalid nominal rotor calibration")
    return {
        "nominal_kf": kf,
        "thrust_min_n": np.full(4, lower),
        "thrust_max_n": np.full(4, upper),
        "rps_min": np.sqrt(lower / kf),
        "rps_max": np.sqrt(upper / kf),
    }


def reference_coefficient(thrusters: dict) -> float:
    """The midpoint stays fixed when the uncertainty switch collapses the interval."""
    low, high = thrusters["thrust_const_range"]
    return (low + high) / 2


def actual_motor_coefficients(config: dict, nominal_kf) -> np.ndarray:
    """Plant only. Draw once per run in BL, BR, FL, FR order, independent of simulator RNG."""
    kf = finite_array(nominal_kf, (4,), "nominal thrust coefficients")
    ratio = config["model_mismatch"]["thrust_coefficient_ratio"]
    actual = kf * ratio
    switches = config.get("uncertainty", {})
    if switches.get("enabled") and switches.get("actuator", {}).get("thrust_coefficient"):
        low, high = config["vehicle"]["thrusters"]["thrust_const_range"]
        spread = (high - low) / (high + low)
        seed = np.random.SeedSequence([seed_for(config, "actuator"), 0x4D4F544F])
        rng = np.random.default_rng(seed)
        actual *= 1.0 + rng.uniform(-spread, spread, size=4)
    if not np.isfinite(actual).all() or np.any(actual <= 0):
        raise ValueError("Actual motor coefficients must be finite and positive")
    return actual


def thrust_to_motor_speeds(thrust_n, nominal_kf, thrust_min_n, thrust_max_n):
    """Convert nonnegative rotor thrust requests to limited RPS magnitudes.

    Zero stays zero (motor off); positive requests retain each motor's original
    operating lower bound.
    """
    kf = np.asarray(nominal_kf, dtype=np.float64)
    if kf.ndim != 1:
        raise ValueError("nominal_kf must be a one-dimensional motor array")
    shape = kf.shape
    kf = finite_array(kf, shape, "nominal_kf")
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
