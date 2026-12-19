"""Validate the coupled wind/airframe model, including inactive configuration fields."""

from collections.abc import Mapping

import numpy as np

from ._math import dissipative_matrix, finite_scalar
from ._math import numeric_array as finite_array
from .drag import BodyDrag
from .pipeline import EffectsPipeline
from .wind import GUST_SHAPES, Gust, UniformGustWind


def _section(value, name: str) -> Mapping:
    if not isinstance(value, Mapping):
        raise ValueError(f"{name} must be a mapping")
    return value


def _keys(config: Mapping, allowed: set[str], name: str) -> None:
    unknown = set(config) - allowed
    if unknown:
        raise ValueError(f"{name} has unsupported keys: {', '.join(sorted(map(str, unknown)))}")


def _enabled(config: Mapping, name: str) -> bool:
    if "enabled" not in config or type(config["enabled"]) is not bool:
        raise ValueError(f"{name}.enabled must be an explicit boolean")
    return config["enabled"]


def _required(config: Mapping, key: str, name: str):
    if key not in config or config[key] is None:
        raise ValueError(f"enabled {name} requires explicit {key}; it has not been identified")
    return config[key]


def _optional_array(config: Mapping, key: str, shape: tuple[int, ...]) -> None:
    if config.get(key) is not None:
        finite_array(config[key], shape, key)


def _optional_time(config: Mapping, key: str, *, positive=False) -> None:
    if config.get(key) is not None:
        value = finite_scalar(config[key], key)
        if value < 0 or (positive and value == 0):
            raise ValueError(f"{key} must be {'positive' if positive else 'nonnegative'}")


_WIND_KEYS = {
    "enabled",
    "model",
    "velocity_w_m_s",
    "spatial_gradient_per_s",
    "reference_position_w_m",
    "start_time_s",
    "end_time_s",
    "gusts",
    "turbulence",
}
_GUST_KEYS = {"start_time_s", "duration_s", "delta_velocity_w_m_s", "shape"}
_TURBULENCE_KEYS = {"enabled", "mode", "direction_w", "time_constant_s", "stationary_std_w_m_s"}
_TURBULENCE_MODES = ("axes", "direction")


def _turbulence_mode(turbulence: Mapping) -> str:
    """``axes`` (one OU per world axis, the default) or ``direction`` (one OU along direction_w)."""
    mode = turbulence.get("mode") or "axes"
    if mode not in _TURBULENCE_MODES:
        raise ValueError("turbulence.mode must be axes or direction")
    return mode


def _validate_optional_wind(config: Mapping) -> None:
    # Even disabled settings remain structurally checked, while None retains its
    # meaning of unidentified. This catches dormant typos before later enabling.
    if config.get("model") is not None and config["model"] != "uniform_gusts":
        raise ValueError("unsupported wind model")
    for key in ("velocity_w_m_s", "reference_position_w_m"):
        _optional_array(config, key, (3,))
    _optional_array(config, "spatial_gradient_per_s", (3, 3))
    for key in ("start_time_s", "end_time_s"):
        _optional_time(config, key)
    if (
        config.get("start_time_s") is not None
        and config.get("end_time_s") is not None
        and config["end_time_s"] <= config["start_time_s"]
    ):
        raise ValueError("wind.end_time_s must exceed start_time_s")
    if config.get("gusts") is not None:
        if not isinstance(config["gusts"], (list, tuple)):
            raise ValueError("wind.gusts must be a list")
        for item in config["gusts"]:
            item = _section(item, "gust")
            _keys(item, _GUST_KEYS, "gust")
            if item.get("shape") is not None and item["shape"] not in GUST_SHAPES:
                raise ValueError(f"gust shape must be one of {', '.join(GUST_SHAPES)}")
            _optional_time(item, "start_time_s")
            _optional_time(item, "duration_s", positive=True)
            _optional_array(item, "delta_velocity_w_m_s", (3,))
    if config.get("turbulence") is not None:
        turbulence = _section(config["turbulence"], "turbulence")
        _keys(turbulence, _TURBULENCE_KEYS, "turbulence")
        _enabled(turbulence, "turbulence")
        mode = _turbulence_mode(turbulence)
        for key in ("time_constant_s", "stationary_std_w_m_s"):
            if turbulence.get(key) is None:
                continue
            if mode == "axes":
                values = finite_array(turbulence[key], (3,), key)
            else:
                values = np.array(
                    [finite_scalar(turbulence[key], f"turbulence.{key} (one number with mode: direction)")]
                )
            if np.any(values < 0) or (key == "time_constant_s" and np.any(values == 0)):
                raise ValueError(f"turbulence.{key} is outside its allowed range")
        if turbulence.get("direction_w") is not None:
            if mode != "direction":
                raise ValueError("turbulence.direction_w is only used with mode: direction")
            if not np.any(finite_array(turbulence["direction_w"], (3,), "direction_w")):
                raise ValueError("turbulence.direction_w must be a nonzero vector")


def build_effects(config: Mapping) -> EffectsPipeline:
    """Build from the YAML effects section; missing enabled parameters fail closed."""
    config = _section(config, "effects")
    _keys(config, {"wind", "aerodynamic"}, "effects")
    wind_config = _section(_required(config, "wind", "effects"), "wind")
    aero_config = _section(_required(config, "aerodynamic", "effects"), "aerodynamic")
    _keys(wind_config, _WIND_KEYS, "wind")
    _keys(
        aero_config,
        {
            "linear_drag_b_kg_s",
            "quadratic_drag_b_kg_m",
            "angular_linear_drag_b_nm_s",
            "center_of_pressure_b_m",
        },
        "aerodynamic",
    )
    _validate_optional_wind(wind_config)
    for key in ("linear_drag_b_kg_s", "angular_linear_drag_b_nm_s"):
        if aero_config.get(key) is not None:
            dissipative_matrix(aero_config[key], key)
    for key in ("quadratic_drag_b_kg_m", "center_of_pressure_b_m"):
        _optional_array(aero_config, key, (3,))
    if aero_config.get("quadratic_drag_b_kg_m") is not None and np.any(
        np.asarray(aero_config["quadratic_drag_b_kg_m"]) < 0
    ):
        raise ValueError("quadratic_drag_b_kg_m must be nonnegative")
    wind = None
    if _enabled(wind_config, "wind"):
        if _required(wind_config, "model", "wind") != "uniform_gusts":
            raise ValueError("unsupported wind model; inject a WindField plugin for other models")
        gust_configs = _required(wind_config, "gusts", "wind")
        if not isinstance(gust_configs, (list, tuple)):
            raise ValueError("wind.gusts must be a list")
        gusts = []
        for item in gust_configs:
            item = _section(item, "gust")
            _keys(item, _GUST_KEYS, "gust")
            shape = item.get("shape") or "one_minus_cosine"
            if shape == "step":
                if "duration_s" not in item:
                    raise ValueError("a step gust requires explicit duration_s (None means until the end of the run)")
                duration = item["duration_s"]
            else:
                duration = _required(item, "duration_s", "gust")
            gusts.append(
                Gust(
                    _required(item, "start_time_s", "gust"),
                    duration,
                    _required(item, "delta_velocity_w_m_s", "gust"),
                    shape,
                )
            )
        turbulence = _section(_required(wind_config, "turbulence", "wind"), "turbulence")
        _keys(turbulence, _TURBULENCE_KEYS, "turbulence")
        tau = std = direction = None
        if _enabled(turbulence, "turbulence"):
            tau = _required(turbulence, "time_constant_s", "turbulence")
            std = _required(turbulence, "stationary_std_w_m_s", "turbulence")
            if _turbulence_mode(turbulence) == "direction":
                direction = _required(turbulence, "direction_w", "turbulence")
        wind = UniformGustWind(
            _required(wind_config, "velocity_w_m_s", "wind"),
            gusts=gusts,
            spatial_gradient_per_s=wind_config.get("spatial_gradient_per_s"),
            reference_position_w_m=wind_config.get("reference_position_w_m"),
            turbulence_time_constant_s=tau,
            turbulence_std_w_m_s=std,
            turbulence_direction_w=direction,
            start_time_s=wind_config.get("start_time_s") or 0.0,
            end_time_s=wind_config.get("end_time_s"),
        )
    if wind is None:
        return EffectsPipeline()
    keys = ("linear_drag_b_kg_s", "quadratic_drag_b_kg_m", "angular_linear_drag_b_nm_s", "center_of_pressure_b_m")
    drag = BodyDrag(**{key: _required(aero_config, key, "aerodynamic") for key in keys})
    return EffectsPipeline(wind, drag)
