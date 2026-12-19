"""Experiment configuration: strict YAML with ``extends`` composition and dotted overrides.

Importing this package imports no simulator. See docs/configuration.md.
"""

from isaac_drone.a_infrastructure.common.validation import ConfigurationError
from isaac_drone.b_experiments.uncertainty import seed_for

from .loader import apply_override, load_yaml_tree, merge
from .schema import (
    CONFIG_DIR,
    DEFAULT_CONFIG,
    DEFAULT_ESTIMATION,
    DEFAULT_RECORDING,
    DEFAULT_SENSORS,
    EXPERIMENT_CONFIG,
    HELIX_CONFIG,
    REPO_ROOT,
    SCHEMA_VERSION,
    assert_flight_ready,
    load_config,
    resolve_asset,
    resolve_config,
    validate_config,
)

__all__ = [
    "CONFIG_DIR",
    "DEFAULT_CONFIG",
    "DEFAULT_ESTIMATION",
    "DEFAULT_RECORDING",
    "DEFAULT_SENSORS",
    "EXPERIMENT_CONFIG",
    "HELIX_CONFIG",
    "REPO_ROOT",
    "SCHEMA_VERSION",
    "ConfigurationError",
    "apply_override",
    "assert_flight_ready",
    "load_config",
    "load_yaml_tree",
    "merge",
    "resolve_asset",
    "resolve_config",
    "seed_for",
    "validate_config",
]
