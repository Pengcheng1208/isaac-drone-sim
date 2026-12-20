"""Sensor estimation interface. Truth feedback reads the simulator directly."""

from __future__ import annotations

from collections.abc import Mapping

from isaac_drone.a_infrastructure.common.validation import ConfigurationError

from .base import ESTIMATION_MODES, Estimator
from .errors import attitude_errors, control_errors, estimation_errors
from .eskf import ESKF, validate_eskf

DEFAULT_ESTIMATION = {"mode": "truth", "kind": None}
ESTIMATORS = {"eskf": ESKF}


def estimator_factory(kind):
    if isinstance(kind, str) and kind in ESTIMATORS:
        return ESTIMATORS[kind]
    if kind is None:
        raise ConfigurationError(
            "estimation.kind=null is not implemented for closed_loop. Select estimation.kind=eskf."
        )
    if kind == "passthrough":
        raise ConfigurationError(
            "estimation.kind=passthrough is test-only. Use estimation.mode=truth for simulation truth."
        )
    raise ConfigurationError(
        f"estimation.kind {kind!r} is not implemented. Select a registered closed_loop estimator, "
        "or use estimation.mode=truth."
    )


def build_state_provider(section: Mapping, backend, *, config=None):
    """Only an active feedback filter can be built through this interface."""
    if section.get("mode") != "closed_loop":
        raise ConfigurationError("Building an estimator requires estimation.mode=closed_loop")
    factory = estimator_factory(section["kind"])
    if factory is ESKF:
        if config is None:
            raise ConfigurationError("ESKF needs simulation, sensors and initial_state from the run configuration")
        return ESKF(section, config["sensors"], config["simulation"], config["vehicle"]["initial_state"])
    return factory(backend)


__all__ = [
    "DEFAULT_ESTIMATION",
    "ESKF",
    "ESTIMATION_MODES",
    "ESTIMATORS",
    "Estimator",
    "attitude_errors",
    "build_state_provider",
    "control_errors",
    "estimation_errors",
    "estimator_factory",
    "validate_eskf",
]
