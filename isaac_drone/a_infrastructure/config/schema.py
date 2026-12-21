"""Experiment configuration schema (``schema_version: 2``) without importing the simulator.

Sections: simulation, recording (optional), vehicle, limits, controller,
allocation, trajectory, completion, effects, model_mismatch, scene, logging,
sensors (optional), estimation (optional). Plugin sections (``controller``,
``trajectory``) are validated by the parameter dataclass registered for their
``kind``. Native Isaac Lab fields are validated against the installed classes
by the backend builder. Controller defaults are resolved from the final
selection before validation and before the run snapshot is written.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from copy import deepcopy
from pathlib import Path

import numpy as np

from isaac_drone.a_infrastructure import REPO_ROOT
from isaac_drone.a_infrastructure.common.params import parse_params
from isaac_drone.a_infrastructure.common.validation import ConfigurationError, finite_array
from isaac_drone.b_experiments.uncertainty import apply_switches, validate_switches
from isaac_drone.c_flight_control.controllers import CONTROLLERS, FlightLimits, normalize_controller
from isaac_drone.c_flight_control.controllers.base import CASCADED_KINDS
from isaac_drone.c_flight_control.l1_trajectory import TRAJECTORIES, CompletionParams, FlightParams
from isaac_drone.e_sensing.estimation import DEFAULT_ESTIMATION, ESTIMATION_MODES, estimator_factory, validate_eskf

from .loader import CONFIG_DIR, apply_override, load_yaml_tree

DEFAULT_CONFIG = CONFIG_DIR / "04_experiments" / "default.yaml"
HELIX_CONFIG = CONFIG_DIR / "03_tasks" / "helix.yaml"
SCHEMA_VERSION = 2
DEFAULT_RECORDING = {
    "enabled": False,
    "fps": 60,
    "width": 1280,
    "height": 720,
    "cameras": ["overview", "follow", "top"],
}
# Pixhawk 6C sensor set: ICM-42688-P IMU at the root link origin, IST8310 magnetometer, MS5611 barometer,
# ZED-F9P-class RTK GNSS. Datasheet densities are single-sided (RMS = density·√(f_s/2)), which is the MATLAB
# imuSensor default NoiseType "double-sided" (σ per sample = NoiseDensity·√(f_s/s), s = 2).
# Sampling is off if sensors are omitted. The Pixhawk module enables them for every standard task.
DEFAULT_SENSORS = {
    "enabled": False,
    "imu": {
        "enabled": True,
        "rate_hz": 200,
        "delay_s": 0.0,
        "position_b_m": [0.0, 0.0, 0.0],
        "orientation_rpy_rad": [0.0, 0.0, 0.0],
        "temperature_c": 25.0,
        "accelerometer": {
            "measurement_range": 156.9,
            "resolution": 0.004788,
            "constant_bias": [0.10, -0.08, 0.12],
            "axes_misalignment": 0.5,
            "noise_density": 0.000687,
            "bias_instability": 0.0003,
            "bias_instability_time_constant_s": 100.0,
            "random_walk": 0.0,
            "noise_type": "double-sided",
            "temperature_bias": 0.0015,
            "temperature_scale_factor": 0.006,
        },
        "gyroscope": {
            "measurement_range": 34.9,
            "resolution": 0.001065,
            "constant_bias": [0.003, -0.002, 0.004],
            "axes_misalignment": 0.5,
            "noise_density": 0.0000489,
            "bias_instability": 0.000015,
            "bias_instability_time_constant_s": 100.0,
            "random_walk": 0.0,
            "noise_type": "double-sided",
            "temperature_bias": 0.0000873,
            "temperature_scale_factor": 0.005,
            "acceleration_bias": 0.00018,
        },
        "vibration": {
            "enabled": True,
            "accelerometer_std_m_s2": [0.2, 0.2, 0.3],
            "gyroscope_std_rad_s": [0.01, 0.01, 0.01],
            "scale_with_thrust": True,
        },
    },
    "magnetometer": {
        "enabled": True,
        "rate_hz": 50,
        "delay_s": 0.0,
        "orientation_rpy_rad": [0.0, 0.0, 0.0],
        "temperature_c": 25.0,
        "field_w_ut": [0.0, 13.0, -50.0],
        "motor_interference_b_ut_per_n15": [0.05, 0.03, 0.10],
        "model": {
            "measurement_range": 1600.0,
            "resolution": 0.3,
            "constant_bias": [0.5, -0.3, 0.4],
            "axes_misalignment": 0.5,
            "noise_density": 0.06,
            "bias_instability": 0.05,
            "bias_instability_time_constant_s": 100.0,
            "random_walk": 0.0,
            "noise_type": "double-sided",
            "temperature_bias": 0.01,
            "temperature_scale_factor": 0.0,
        },
    },
    "barometer": {
        "enabled": True,
        "rate_hz": 50,
        "delay_s": 0.0,
        "position_b_m": [0.0, 0.0, 0.0],
        "constant_bias_m": 0.2,
        "noise_density_m_sqrt_hz": 0.02,
        "noise_type": "double-sided",
        "bias_instability_m": 0.02,
        "decay_factor": 0.995,
    },
    "gps": {
        "enabled": True,
        "rate_hz": 10,
        "delay_s": 0.12,
        "position_b_m": [0.0, 0.0, 0.05],
        "profile": "rtk",
        "horizontal_accuracy_m": None,
        "vertical_accuracy_m": None,
        "velocity_accuracy_m_s": None,
        "decay_factor": None,
    },
}
ROTOR_ORDER = ["back_left_prop", "back_right_prop", "front_left_prop", "front_right_prop"]
_SECTIONS = {
    "schema_version",
    "simulation",
    "vehicle",
    "limits",
    "controller",
    "allocation",
    "trajectory",
    "completion",
    "effects",
    "model_mismatch",
    "scene",
    "logging",
}


def _keys(data, allowed, required, path):
    if not isinstance(data, Mapping):
        raise ConfigurationError(f"{path} must be a mapping")
    unknown, missing = set(data) - set(allowed), set(required) - set(data)
    if unknown or missing:
        raise ConfigurationError(f"{path}: unknown={sorted(unknown)}, missing={sorted(missing)}")


def _number(value, path, *, positive=False, nonnegative=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ConfigurationError(f"{path} must be a finite number")
    if (positive and value <= 0) or (nonnegative and value < 0):
        raise ConfigurationError(f"{path} is outside its allowed range")


def _integer(value, path, minimum):
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise ConfigurationError(f"{path} must be an integer >= {minimum}")


def _boolean(value, path):
    if not isinstance(value, bool):
        raise ConfigurationError(f"{path} must be true or false")


def _array(value, shape, path):
    try:
        return finite_array(value, shape, path)
    except (ValueError, TypeError) as error:
        raise ConfigurationError(str(error)) from error


def _finite_tree(value, path="config"):
    if isinstance(value, Mapping):
        for key, item in value.items():
            if not isinstance(key, str):
                raise ConfigurationError(f"{path}: keys must be strings")
            _finite_tree(item, f"{path}.{key}")
    elif isinstance(value, (tuple, list)):
        for index, item in enumerate(value):
            _finite_tree(item, f"{path}[{index}]")
    elif isinstance(value, float) and not math.isfinite(value):
        raise ConfigurationError(f"{path}: NaN and infinity are not allowed")


def load_config(path: str | Path = DEFAULT_CONFIG, overrides=()) -> dict:
    """Load a YAML experiment (resolving ``extends``), apply ``key.path=value`` overrides, validate.

    A missing or null ``logging.run_name`` becomes the YAML file name (``helix`` for helix.yaml).
    """
    return resolve_config(load_yaml_tree(path), overrides, run_name=Path(path).stem)


def _resolve_controller(section, defaults) -> dict:
    """Select the matching gains after YAML, CLI and grid overrides are known."""
    kind = normalize_controller(section)["kind"]
    _keys(defaults, {*CASCADED_KINDS, "geometric"}, set(), "controller_defaults")
    attitude = defaults.get("geometric", {})
    inner_keys = {"attitude_kp", "angular_rate_kd"}
    _keys(attitude, inner_keys, set(), "controller_defaults.geometric")
    # Check inactive profiles too, so a typo cannot hide until a later sweep.
    for method, params in defaults.items():
        if method == "geometric":
            continue
        path = f"controller_defaults.{method}"
        if not isinstance(params, Mapping) or (inner_keys | {"kind"}) & params.keys():
            raise ConfigurationError(f"{path} must contain only position or prediction parameters")
        CONTROLLERS.parse({"kind": CASCADED_KINDS[method], **attitude, **params}, path)
    if section["architecture"] == "cascaded":
        gains = {**attitude, **defaults.get(section["position"], {})}
    else:
        gains = defaults.get(section["algorithm"], {})
    return {**gains, **section, "kind": kind}


def resolve_config(tree: dict, overrides=(), *, run_name: str) -> dict:
    """Build one independent run from a reusable YAML tree, without re-reading files for each grid point."""
    config = deepcopy(tree)
    # Older schema-2 files predate the additive CoM error.
    if isinstance(config.get("model_mismatch"), dict):
        config["model_mismatch"].setdefault("com_offset_b_m", [0.0, 0.0, 0.0])
    for assignment in overrides:
        apply_override(config, assignment)
    if "controller" in config:
        config["controller"] = _resolve_controller(config["controller"], config.pop("controller_defaults", {}))
    config.setdefault("recording", deepcopy(DEFAULT_RECORDING))
    config.setdefault("sensors", deepcopy(DEFAULT_SENSORS))
    config.setdefault("estimation", deepcopy(DEFAULT_ESTIMATION))
    if isinstance(config.get("logging"), dict) and config["logging"].get("run_name") is None:
        config["logging"]["run_name"] = run_name
    # Resolve after every override, including each independent batch grid point.
    sim = config.get("simulation")
    vehicle = config.get("vehicle")
    launch = vehicle.get("launch") if isinstance(vehicle, dict) else None
    spin = launch.get("spin_up_s") if isinstance(launch, dict) else None
    effects = config.get("effects")
    wind = effects.get("wind") if isinstance(effects, dict) else None
    if isinstance(wind, dict) and "start_time_s" in wind and wind["start_time_s"] is None:
        wind["start_time_s"] = spin
    if isinstance(sim, dict) and "duration_s" in sim and sim["duration_s"] is None:
        _, params = TRAJECTORIES.parse(config.get("trajectory"), "trajectory")
        if not isinstance(params, FlightParams):
            raise ConfigurationError("simulation.duration_s: null requires a flight trajectory")
        _number(sim.get("dt"), "simulation.dt", positive=True)
        _number(spin, "vehicle.launch.spin_up_s", nonnegative=True)
        completion = config.get("completion")
        hold = 0.0 if completion is None else parse_params(CompletionParams, completion, "completion").max_hold_time_s
        # Allow for the sampled transition into hold and the final completion observation.
        sim["duration_s"] = spin + params.motion_duration_s + hold + 2 * sim["dt"]
    # Validate raw values too, so a disabled switch cannot hide a bad experiment parameter.
    validate_config(config)
    if config["estimation"]["mode"] == "truth":
        config["estimation"]["kind"] = None
    if "uncertainty" in config:
        apply_switches(config)
        validate_config(config)
    return config


def validate_config(config: dict) -> None:
    _keys(config, _SECTIONS | {"recording", "sensors", "estimation", "uncertainty", "seeds"}, _SECTIONS, "config")
    if type(config["schema_version"]) is not int or config["schema_version"] != SCHEMA_VERSION:
        raise ConfigurationError(
            f"Only schema_version: {SCHEMA_VERSION} is supported; see docs/configuration.md for the layout"
        )
    _finite_tree(config)
    if "uncertainty" in config:
        validate_switches(config["uncertainty"])
    seeds = config.get("seeds", {})
    _keys(seeds, {"actuator", "sensors", "environment"}, set(), "seeds")
    for name, seed in seeds.items():
        if seed is not None:
            _integer(seed, f"seeds.{name}", 0)
    _validate_simulation(config["simulation"])
    _validate_recording(config.get("recording", DEFAULT_RECORDING), config["simulation"]["dt"])
    sensors = config.get("sensors", DEFAULT_SENSORS)
    _validate_sensors(sensors, config["simulation"])
    _validate_estimation(config.get("estimation", DEFAULT_ESTIMATION), sensors, config["simulation"]["dt"])
    _validate_scene(config["scene"])
    _validate_vehicle(config["vehicle"], config["scene"])
    FlightLimits.from_config(config["limits"])
    CONTROLLERS.parse(normalize_controller(config["controller"]), "controller")
    _validate_allocation(config["allocation"])
    _, trajectory = TRAJECTORIES.parse(config["trajectory"], "trajectory")
    if (
        isinstance(trajectory, FlightParams)
        and trajectory.entry_dwell_s + config["simulation"]["dt"] > trajectory.start_hover_s
    ):
        raise ConfigurationError("start_hover_s must allow entry_dwell_s plus one physics step")
    if config["completion"] is not None:
        parse_params(CompletionParams, config["completion"], "completion")
    _validate_logging(config["logging"])
    _validate_mismatch(config["model_mismatch"])
    from isaac_drone.d_simulation.environment import build_effects

    build_effects(config["effects"])


def _validate_simulation(sim):
    fields = {
        "dt",
        "control_decimation",
        "render_interval",
        "device",
        "gravity",
        "seed",
        "duration_s",
        "native_overrides",
    }
    _keys(sim, fields, fields, "simulation")
    _number(sim["dt"], "simulation.dt", positive=True)
    _number(sim["duration_s"], "simulation.duration_s", positive=True)
    for field in ("control_decimation", "render_interval"):
        _integer(sim[field], f"simulation.{field}", 1)
    _integer(sim["seed"], "simulation.seed", 0)
    gravity = _array(sim["gravity"], (3,), "simulation.gravity")
    if not np.allclose(gravity[:2], 0) or gravity[2] >= 0:
        raise ConfigurationError("This Z-up controller requires gravity along world -Z")
    if not isinstance(sim["device"], str) or not sim["device"]:
        raise ConfigurationError("simulation.device must be a nonempty string")
    if not isinstance(sim["native_overrides"], dict):
        raise ConfigurationError("simulation.native_overrides must be a mapping")
    if {"dt", "gravity", "device", "render_interval", "use_newton_actuators"} & sim["native_overrides"].keys():
        raise ConfigurationError("native overrides cannot shadow timing/gravity/device or native actuator execution")


def _validate_recording(recording, dt):
    fields = {"enabled", "fps", "width", "height", "cameras"}
    _keys(recording, fields, fields, "recording")
    _boolean(recording["enabled"], "recording.enabled")
    for field in ("fps", "width", "height"):
        _integer(recording[field], f"recording.{field}", 1)
    for field in ("width", "height"):
        if recording[field] % 2:
            raise ConfigurationError(f"recording.{field} must be even for H.264 video")
    if recording["enabled"] and recording["fps"] > 1.0 / dt:
        raise ConfigurationError("recording.fps cannot exceed the simulation physics frequency (1 / simulation.dt)")
    cameras = recording["cameras"]
    if (
        not isinstance(cameras, list)
        or not cameras
        or any(not isinstance(name, str) or name not in {"overview", "follow", "top"} for name in cameras)
        or len(cameras) != len(set(cameras))
    ):
        raise ConfigurationError("recording.cameras must be a nonempty list of unique overview/follow/top names")


def _validate_sensors(sensors, simulation):
    """Build every sensor model (enabled or not), so a typo in a disabled sensor is still an error.

    Sample rates and delays are checked against the physics step only for sensors that will run.
    """
    from isaac_drone.e_sensing.sensors.suite import validate_sensors_section

    try:
        validate_sensors_section(sensors, simulation["dt"], simulation["gravity"])
    except (ValueError, TypeError, KeyError) as error:
        raise ConfigurationError(f"sensors: {error}") from error


def _validate_estimation(estimation, sensors, dt):
    if not isinstance(estimation, Mapping):
        raise ConfigurationError("estimation must be a mapping")
    _keys(
        estimation,
        {"mode", "kind", "params"} if estimation.get("kind") == "eskf" else {"mode", "kind"},
        {"mode", "kind"},
        "estimation",
    )
    if estimation["mode"] not in ESTIMATION_MODES:
        raise ConfigurationError(f"estimation.mode must be one of {list(ESTIMATION_MODES)}")
    if estimation["mode"] == "truth":
        # Legacy truth configs named an unused passthrough. Never instantiate it.
        if estimation["kind"] not in (None, "passthrough"):
            raise ConfigurationError("estimation.kind must be null for truth feedback")
        return
    from isaac_drone.e_sensing.sensors import SENSOR_ORDER

    if not sensors["enabled"] or not any(sensors[name]["enabled"] for name in SENSOR_ORDER):
        raise ConfigurationError("estimation.mode=closed_loop requires enabled sensors")
    estimator_factory(estimation["kind"])
    if estimation["kind"] == "eskf":
        validate_eskf(estimation, sensors, dt)


def _validate_vehicle(vehicle, scene):
    fields = {
        "name",
        "asset_path",
        "prim_path",
        "geometry_tolerance_m",
        "allocation_matrix",
        "rotor_directions",
        "rotor_direction_source",
        "rotor_inertia_kg_m2",
        "thrusters",
        "initial_state",
        "launch",
        "native_overrides",
        "usd_overrides",
    }
    _keys(vehicle, fields, fields, "vehicle")
    if vehicle["name"] != "arl_robot_1":
        raise ConfigurationError("This configuration supports ARL-Robot-1 only")
    for key in ("asset_path", "prim_path"):
        if not isinstance(vehicle[key], str) or not vehicle[key]:
            raise ConfigurationError(f"vehicle.{key} must be a nonempty string")
    if not vehicle["prim_path"].startswith("/World/") or any(c in vehicle["prim_path"] for c in "{}*[]"):
        raise ConfigurationError("vehicle.prim_path must name one concrete prim below /World")
    _number(vehicle["geometry_tolerance_m"], "vehicle.geometry_tolerance_m", positive=True)
    _array(vehicle["allocation_matrix"], (6, 4), "vehicle.allocation_matrix")
    directions = _array(vehicle["rotor_directions"], (4,), "vehicle.rotor_directions")
    if not np.isin(directions, (-1, 1)).all():
        raise ConfigurationError("rotor_directions must be four -1/+1 signs")
    if vehicle["rotor_direction_source"] not in ("simulation_diagonal_pairs", "measured", "unverified_upstream"):
        raise ConfigurationError("rotor_direction_source must document the rotation-direction provenance")
    if vehicle["rotor_inertia_kg_m2"] is not None:
        _number(vehicle["rotor_inertia_kg_m2"], "vehicle.rotor_inertia_kg_m2", nonnegative=True)
    if not isinstance(vehicle["native_overrides"], dict):
        raise ConfigurationError("vehicle.native_overrides must be a mapping")
    reserved = {"init_state", "actuators", "allocation_matrix", "rotor_directions", "prim_path", "class_type"}
    if reserved & vehicle["native_overrides"].keys():
        raise ConfigurationError("vehicle.native_overrides shadows an authoritative vehicle field")
    spawn = vehicle["native_overrides"].get("spawn", {})
    if not isinstance(spawn, dict) or {"usd_path", "func"} & spawn.keys():
        raise ConfigurationError("spawn overrides cannot shadow usd_path/func")
    if not isinstance(vehicle["usd_overrides"], list):
        raise ConfigurationError("vehicle.usd_overrides must be a list")
    for override in vehicle["usd_overrides"]:
        _keys(override, {"prim_path", "attribute", "value"}, {"prim_path", "attribute", "value"}, "usd_overrides[]")
    _validate_thrusters(vehicle["thrusters"])
    initial = vehicle["initial_state"]
    fields = {"pos", "quaternion_wxyz", "lin_vel", "ang_vel", "rps"}
    _keys(initial, fields, fields, "vehicle.initial_state")
    for field in ("pos", "lin_vel", "ang_vel"):
        _array(initial[field], (3,), f"vehicle.initial_state.{field}")
    quat = _array(initial["quaternion_wxyz"], (4,), "initial quaternion")
    if not np.isclose(np.linalg.norm(quat), 1.0, atol=1e-8):
        raise ConfigurationError("initial quaternion_wxyz must be normalized")
    _keys(initial["rps"], ROTOR_ORDER, ROTOR_ORDER, "vehicle.initial_state.rps")
    for name, rps in initial["rps"].items():
        _number(rps, f"initial_state.rps.{name}", nonnegative=True)
    launch = vehicle["launch"]
    fields = {"from_ground", "ground_z_m", "clearance_m", "spin_up_s"}
    _keys(launch, fields, fields, "vehicle.launch")
    _boolean(launch["from_ground"], "vehicle.launch.from_ground")
    _number(launch["ground_z_m"], "vehicle.launch.ground_z_m")
    _number(launch["clearance_m"], "vehicle.launch.clearance_m", nonnegative=True)
    _number(launch["spin_up_s"], "vehicle.launch.spin_up_s", nonnegative=True)
    if launch["from_ground"]:
        if not scene["ground"]["enabled"]:
            raise ConfigurationError("Ground launch requires the configured physical ground plane")
        if any(initial["rps"].values()) or np.any(initial["lin_vel"]) or np.any(initial["ang_vel"]):
            raise ConfigurationError("Ground launch requires initially stopped motors and zero initial velocities")
        if launch["spin_up_s"] <= 0:
            raise ConfigurationError("Ground launch requires a positive vehicle.launch.spin_up_s for motor spin-up")


def _validate_thrusters(thrusters):
    fields = {
        "thruster_names_expr",
        "thrust_range",
        "thrust_const_range",
        "torque_to_thrust_ratio",
    }
    _keys(thrusters, fields, fields, "vehicle.thrusters")
    if thrusters["thruster_names_expr"] != ROTOR_ORDER:
        raise ConfigurationError("ARL action order must be back_left, back_right, front_left, front_right")
    for field in ("thrust_range", "thrust_const_range"):
        bounds = _array(thrusters[field], (2,), f"vehicle.thrusters.{field}")
        if bounds[1] < bounds[0] or bounds[0] < 0 or (field != "thrust_range" and bounds[0] == 0):
            raise ConfigurationError(f"{field} must have ordered positive endpoints (minimum thrust may be zero)")
    if thrusters["thrust_range"][1] <= 0:
        raise ConfigurationError("maximum thrust must be positive")
    _number(thrusters["torque_to_thrust_ratio"], "torque_to_thrust_ratio", nonnegative=True)


def _validate_allocation(alloc):
    _keys(alloc, {"weights", "regularization"}, {"weights", "regularization"}, "allocation")
    if np.any(_array(alloc["weights"], (6,), "allocation.weights") <= 0):
        raise ConfigurationError("allocation.weights must be positive")
    _number(alloc["regularization"], "allocation.regularization", nonnegative=True)


def _validate_mismatch(mismatch):
    fields = {"mass_ratio", "inertia_ratio", "thrust_coefficient_ratio", "reaction_torque_ratio"}
    _keys(mismatch, fields | {"com_offset_b_m"}, fields, "model_mismatch")
    if "com_offset_b_m" in mismatch:
        offset = mismatch["com_offset_b_m"]
        _array(offset, (3,), "model_mismatch.com_offset_b_m")
        for i, value in enumerate(offset):
            _number(value, f"model_mismatch.com_offset_b_m[{i}]")
    for field in ("mass_ratio", "thrust_coefficient_ratio", "reaction_torque_ratio"):
        _number(mismatch[field], f"model_mismatch.{field}", positive=True)
    if np.any(_array(mismatch["inertia_ratio"], (3,), "model_mismatch.inertia_ratio") <= 0):
        raise ConfigurationError("model_mismatch.inertia_ratio must be positive")


def _validate_scene(scene):
    _keys(scene, {"ground", "light"}, {"ground", "light"}, "scene")
    for field in ("ground", "light"):
        allowed = (
            {"enabled", "prim_path", "native_overrides"} if field == "ground" else {"enabled", "prim_path", "intensity"}
        )
        _keys(scene[field], allowed, allowed, f"scene.{field}")
        _boolean(scene[field]["enabled"], f"scene.{field}.enabled")
        if not isinstance(scene[field]["prim_path"], str) or not scene[field]["prim_path"].startswith("/World/"):
            raise ConfigurationError(f"scene.{field}.prim_path must be below /World")
    if not isinstance(scene["ground"]["native_overrides"], dict):
        raise ConfigurationError("scene.ground.native_overrides must be a mapping")
    _number(scene["light"]["intensity"], "scene.light.intensity", nonnegative=True)


def _validate_logging(log):
    fields = {"directory", "every_n_steps", "flush_every_n_records"}
    _keys(log, fields | {"run_name"}, fields, "logging")
    if not isinstance(log["directory"], str) or not log["directory"]:
        raise ConfigurationError("logging.directory must be nonempty")
    name = log.get("run_name")
    if name is not None and (not isinstance(name, str) or not name.strip()):
        raise ConfigurationError("logging.run_name must be a nonempty string or null")
    for field in ("every_n_steps", "flush_every_n_records"):
        _integer(log[field], f"logging.{field}", 1)


def resolve_asset(config: dict, repo_root: Path = REPO_ROOT) -> Path:
    """Require a local USD; never silently select a different network asset."""
    path = Path(config["vehicle"]["asset_path"]).expanduser()
    if not path.is_absolute():
        path = repo_root / path
    path = path.resolve()
    if not path.is_file():
        raise ConfigurationError(f"Local ARL USD missing: {path}; run scripts/download_assets.sh explicitly")
    with path.open("rb") as stream:
        if stream.read(80).startswith(b"version https://git-lfs.github.com/spec/v1"):
            raise ConfigurationError(f"{path} is a Git LFS pointer; run git lfs pull")
    return path


def assert_flight_ready(config: dict, matrix: np.ndarray) -> None:
    """Require explicit direction provenance and four independent control channels."""
    if config["vehicle"]["rotor_direction_source"] == "unverified_upstream":
        raise ConfigurationError("Specify measured or explicitly chosen simulation rotor directions before flight")
    allocation = _array(matrix, (6, 4), "runtime allocation matrix")
    if not np.allclose(allocation[:3], np.tile([[0.0], [0.0], [1.0]], (1, 4)), atol=1e-7, rtol=0):
        raise ConfigurationError(
            "The upright controllers require all thrust axes parallel to body +Z; "
            "tilted rotors need a different controller"
        )
    if np.linalg.matrix_rank(allocation[[2, 3, 4, 5]]) != 4:
        raise ConfigurationError("Actual rotor geometry/directions have rank < 4 for collective/roll/pitch/yaw")
