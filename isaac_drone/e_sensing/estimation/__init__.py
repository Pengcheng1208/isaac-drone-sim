"""Sensor estimation interface. Truth feedback reads the simulator directly."""

from __future__ import annotations

from collections.abc import Mapping

from isaac_drone.a_infrastructure.common.validation import ConfigurationError

from .base import ESTIMATION_MODES, Estimator
from .errors import attitude_errors, control_errors, estimation_errors

DEFAULT_ESTIMATION = {"mode": "truth", "kind": None}
ESTIMATORS = {}


def estimator_factory(kind):
    if isinstance(kind, str) and kind in ESTIMATORS:
        return ESTIMATORS[kind]
    if kind is None:
        raise ConfigurationError("Sensor fusion is not implemented. For direct feedback use estimation.mode=truth.")
    if kind == "passthrough":
        raise ConfigurationError(
            "estimation.kind=passthrough is test-only. Use estimation.mode=truth for simulation truth."
        )
    raise ConfigurationError(
        f"estimation.kind {kind!r} is not implemented. Select a sensor estimator for shadow or closed_loop, "
        "or use estimation.mode=truth."
    )


def build_state_provider(section: Mapping, backend):
    return estimator_factory(section["kind"])(backend)


__all__ = [
    "DEFAULT_ESTIMATION",
    "ESTIMATION_MODES",
    "ESTIMATORS",
    "Estimator",
    "attitude_errors",
    "build_state_provider",
    "control_errors",
    "estimation_errors",
    "estimator_factory",
]
