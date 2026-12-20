"""Experiment switches for model, actuator and environmental effects."""

from isaac_drone.a_infrastructure.common.validation import ConfigurationError


def seed_for(config: dict, domain: str) -> int:
    """Use an explicit domain seed or inherit the run seed, including for V5 profiles."""
    value = config.get("seeds", {}).get(domain)
    return config["simulation"]["seed"] if value is None else value


SWITCHES = {
    "model": {"center_of_mass", "mass", "inertia_x", "inertia_y", "inertia_z", "thrust_coefficient", "reaction_torque"},
    "environment": {"wind"},
    "actuator": {"thrust_coefficient"},
}


def validate_switches(switches: dict) -> None:
    """The master and every switch default to false. Reject unknown or truthy non-boolean switches."""
    if not isinstance(switches, dict) or not isinstance(switches.get("enabled", False), bool):
        raise ConfigurationError("uncertainty must be a mapping with a boolean enabled switch")
    unknown = switches.keys() - SWITCHES.keys() - {"enabled"}
    if unknown:
        raise ConfigurationError(f"uncertainty: unknown groups {sorted(unknown)}")
    for group, names in SWITCHES.items():
        values = switches.get(group, {})
        if not isinstance(values, dict):
            raise ConfigurationError(f"uncertainty.{group} must be a mapping")
        for key, value in values.items():
            if key not in names or not isinstance(value, bool):
                raise ConfigurationError(f"uncertainty.{group}.{key} must be a supported boolean switch")


def apply_switches(config: dict) -> None:
    """Gate the chosen physical models once, on this run's private copy of the raw parameters."""
    switches = config["uncertainty"]
    enabled = switches.get("enabled", False)

    def selected(group):
        flags = switches.get(group, {})
        return {name for name in SWITCHES[group] if enabled and flags.get(name, False)}

    model = selected("model")
    mismatch = config["model_mismatch"]
    if "center_of_mass" not in model:
        mismatch["com_offset_b_m"] = [0.0, 0.0, 0.0]
    for key in ("mass", "thrust_coefficient", "reaction_torque"):
        if key not in model:
            mismatch[key + "_ratio"] = 1.0
    for index, axis in enumerate("xyz"):
        if "inertia_" + axis not in model:
            mismatch["inertia_ratio"][index] = 1.0

    actuator = selected("actuator")
    thrusters = config["vehicle"]["thrusters"]
    if "thrust_coefficient" not in actuator:
        low, high = thrusters["thrust_const_range"]
        thrusters["thrust_const_range"] = [(low + high) / 2] * 2
    config["effects"]["wind"]["enabled"] = "wind" in selected("environment")
