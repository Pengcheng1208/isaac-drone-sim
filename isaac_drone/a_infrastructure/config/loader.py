"""Strict YAML loading with ``extends`` composition and dotted command-line overrides.

* Duplicate keys, non-string keys and YAML errors are rejected.
* ``extends`` loads a path or a list of paths relative to the current file, left to right. Child
  mappings merge recursively into the parent; lists and scalars replace. A
  child mapping whose ``kind`` differs from the parent's replaces it entirely,
  so switching ``trajectory``/``controller`` kinds never inherits stale params.
* ``KEY.PATH=VALUE`` overrides parse VALUE as YAML (``[1, 2, 3]``, ``null``,
  ``true``, ``{kind: hold}``) and replace the addressed value.
"""

from __future__ import annotations

from collections.abc import Mapping
from copy import deepcopy
from pathlib import Path

import yaml

from isaac_drone.a_infrastructure import REPO_ROOT
from isaac_drone.a_infrastructure.common.validation import ConfigurationError

CONFIG_DIR = REPO_ROOT / "configs"

# Recognize only the original in-repository paths. User files always take priority.
_LEGACY_PATHS = {
    "arl_robot_1.yaml": "03_tasks/arl_robot_1.yaml",
    "controllers/cascaded.yaml": "02_modules/controllers/cascaded.yaml",
    "controllers/geometric.yaml": "01_base/controllers/geometric.yaml",
    "controllers/helix.yaml": "02_modules/controllers/helix.yaml",
    "drone/arl_robot_1.yaml": "01_base/drone/arl_robot_1.yaml",
    "environment/effects.yaml": "02_modules/environment/effects.yaml",
    "experiments/batch.yaml": "04_experiments/batch.yaml",
    "experiments/default.yaml": "04_experiments/default.yaml",
    "experiments/helix.yaml": "04_experiments/helix.yaml",
    "helix.yaml": "03_tasks/helix.yaml",
    "helix_moderate.yaml": "03_tasks/helix_moderate.yaml",
    "helix_rotor_wind.yaml": "03_tasks/helix_rotor_wind.yaml",
    "sensors/pixhawk.yaml": "02_modules/sensors/pixhawk.yaml",
    "simulation.yaml": "01_base/simulation.yaml",
    "trajectories/helix.yaml": "02_modules/trajectories/helix.yaml",
    "trajectories/hold.yaml": "02_modules/trajectories/hold.yaml",
    "uncertainty/switches.yaml": "02_modules/uncertainty/switches.yaml",
}


def resolve_config_path(path: str | Path) -> Path:
    """Resolve old CLI, batch and extends paths without redirecting external profiles."""
    path = Path(path).expanduser().resolve()
    if path.is_relative_to(CONFIG_DIR) and not path.exists():
        target = _LEGACY_PATHS.get(path.relative_to(CONFIG_DIR).as_posix())
        if target:
            return CONFIG_DIR / target
    return path


class _UniqueLoader(yaml.SafeLoader):
    pass


def _unique_mapping(loader, node, deep=False):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if not isinstance(key, str):
            raise ConfigurationError("YAML keys must be strings")
        if key in result:
            raise ConfigurationError(f"Duplicate YAML key: {key}")
        result[key] = loader.construct_object(value_node, deep=deep)
    return result


_UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def parse_yaml(text: str, source: str = "<string>"):
    try:
        return yaml.load(text, Loader=_UniqueLoader)
    except yaml.YAMLError as error:
        raise ConfigurationError(f"{source}: {error}") from error


def merge(base, child):
    """Recursive merge of ``child`` onto ``base`` (see module docstring); inputs are not modified."""
    if not isinstance(base, Mapping) or not isinstance(child, Mapping):
        return deepcopy(child)
    if "kind" in child and "kind" in base and child["kind"] != base["kind"]:
        return deepcopy(child)
    result = deepcopy(dict(base))
    for key, value in child.items():
        result[key] = merge(result[key], value) if key in result else deepcopy(value)
    return result


def load_yaml_tree(path, _chain=()) -> dict:
    """Load one file and its ``extends`` ancestors into a single mapping."""
    path = resolve_config_path(path)
    if path in _chain:
        raise ConfigurationError(f"Circular extends: {' -> '.join(str(item) for item in (*_chain, path))}")
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as error:
        raise ConfigurationError(f"Cannot read configuration {path}: {error}") from error
    data = parse_yaml(text, str(path))
    if not isinstance(data, Mapping):
        raise ConfigurationError(f"{path} must contain a YAML mapping")
    data = dict(data)
    parent = data.pop("extends", None)
    if parent is None:
        return data
    paths = parent if isinstance(parent, list) else [parent]
    if not paths or any(not isinstance(item, str) or not item.strip() for item in paths):
        raise ConfigurationError(f"{path}: extends must be a file path or a nonempty list of paths")
    result = {}
    for item in paths:
        result = merge(result, load_yaml_tree(path.parent / item, (*_chain, path)))
    return merge(result, data)


def apply_override(config: dict, assignment: str) -> None:
    """Apply one ``a.b.c=value`` override in place."""
    if "=" not in assignment:
        raise ConfigurationError(f"Override {assignment!r} must look like key.path=value")
    key, text = assignment.split("=", 1)
    parts = key.strip().split(".")
    if not all(parts):
        raise ConfigurationError(f"Override key {key!r} is not a dotted path")
    value = parse_yaml(text, f"--set {key}") if text.strip() else None
    target = config
    for index, part in enumerate(parts[:-1]):
        if not isinstance(target, dict) or part not in target:
            raise ConfigurationError(f"Override {key!r}: {'.'.join(parts[: index + 1])} does not exist")
        target = target[part]
    if not isinstance(target, dict):
        raise ConfigurationError(f"Override {key!r}: {'.'.join(parts[:-1])} is not a mapping")
    target[parts[-1]] = value
