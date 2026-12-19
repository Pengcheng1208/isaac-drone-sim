"""Experiment switches for existing physical and measurement error models."""

from isaac_drone.a_infrastructure.common.validation import ConfigurationError


def seed_for(config: dict, domain: str) -> int:
    """Use an explicit domain seed or inherit the run seed, including for V5 profiles."""
    value = config.get("seeds", {}).get(domain)
    return config["simulation"]["seed"] if value is None else value


SWITCHES = {
    "model": {"mass", "inertia_x", "inertia_y", "inertia_z", "thrust_coefficient", "reaction_torque"},
    "sensors": {
        "accelerometer",
        "gyroscope",
        "magnetometer",
        "barometer",
        "gps",
        "vibration",
        "bias_drift",
        "measurement_delay",
    },
    "environment": {"ou_force", "ou_torque", "wind", "aerodynamic", "rotor_wind", "disturbances"},
    "actuator": {"thrust_coefficient", "motor_time_constant"},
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
    if "motor_time_constant" not in actuator:
        # The V5 planner already uses the slowest response, even when motor lag is disabled.
        for key in ("tau_inc_range", "tau_dec_range"):
            thrusters[key] = [max(thrusters[key])] * 2

    _select_sensors(config["sensors"], selected("sensors"))
    _select_effects(config["effects"], selected("environment"))


def _select_sensors(sensors: dict, selected: set[str]) -> None:
    """Keep mounting geometry, sampling and truth channels independent of measurement errors."""
    imu = sensors["imu"]
    mag = sensors["magnetometer"]
    for name, params in (
        ("accelerometer", imu["accelerometer"]),
        ("gyroscope", imu["gyroscope"]),
        ("magnetometer", mag["model"]),
    ):
        if name not in selected:
            params.update(
                measurement_range=None,
                resolution=0.0,
                constant_bias=0.0,
                axes_misalignment=0.0,
                noise_density=0.0,
                temperature_bias=0.0,
                temperature_scale_factor=0.0,
            )
        if "bias_drift" not in selected:
            params.update(bias_instability=0.0, random_walk=0.0)
    if "gyroscope" not in selected:
        imu["gyroscope"]["acceleration_bias"] = 0.0
    imu["vibration"]["enabled"] = "vibration" in selected
    if "magnetometer" not in selected:
        mag["motor_interference_b_ut_per_n15"] = [0.0] * 3
    if "barometer" not in selected:
        sensors["barometer"].update(constant_bias_m=0.0, noise_density_m_sqrt_hz=0.0)
    if "bias_drift" not in selected:
        sensors["barometer"]["bias_instability_m"] = 0.0
    if "gps" not in selected:
        sensors["gps"].update(horizontal_accuracy_m=0.0, vertical_accuracy_m=0.0, velocity_accuracy_m_s=0.0)
    if "measurement_delay" not in selected:
        for name in ("imu", "magnetometer", "barometer", "gps"):
            sensors[name]["delay_s"] = 0.0


def _select_effects(effects: dict, selected: set[str]) -> None:
    ou = effects["ou_wrench"]
    ou["enabled"] = "ou_force" in selected or "ou_torque" in selected
    if "ou_force" not in selected:
        ou.update(force_mean_w_n=[0.0] * 3, force_std_w_n=[0.0] * 3)
    if "ou_torque" not in selected:
        ou.update(torque_mean_b_nm=[0.0] * 3, torque_std_b_nm=[0.0] * 3)
    for name in ("wind", "aerodynamic", "rotor_wind"):
        if name in effects:
            effects[name]["enabled"] = name in selected
        elif name in selected:
            raise ConfigurationError(f"uncertainty.environment.{name} requires effects.{name}")
    if "disturbances" not in selected:
        effects["disturbances"] = []
