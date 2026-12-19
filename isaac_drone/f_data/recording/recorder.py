"""Strict JSONL telemetry, flat engineering CSV, and inspectable field semantics.

Serialization and the entire basic-record validation complete before either
stream is written. Missing fields are left blank in CSV; zero is never used as a
replacement for unavailable measurements. CSV rows are produced only by records
with a non-None ``basic`` mapping, preserving existing JSON-only records/events.
"""

from __future__ import annotations

import csv
import hashlib
import json
import math
from collections.abc import Mapping
from contextlib import ExitStack
from dataclasses import asdict, is_dataclass
from io import StringIO
from numbers import Real
from pathlib import Path

import numpy as np

from .naming import create_unique_directory, run_directory_name
from .signals import BASIC_CSV_COLUMNS, BASIC_FIELDS, BASIC_NAMES, telemetry_schema


def json_value(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, Path):
        return str(value)
    if is_dataclass(value) and not isinstance(value, type):
        return asdict(value)
    raise TypeError(f"Cannot serialize {type(value).__name__}")


def dump_json(value):
    return json.dumps(value, default=json_value, ensure_ascii=False, allow_nan=False)


def asset_hashes(asset_path):
    """Hash all local USD layers beside this asset, not just its small root layer."""
    root = Path(asset_path).parent
    return {
        str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(root.rglob("*.usd"))
    }


def _csv_line(values):
    buffer = StringIO(newline="")
    csv.writer(buffer, lineterminator="\n").writerow(values)
    return buffer.getvalue()


def _numeric_cell(value, field_name):
    if value is None:
        return ""
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, Real):
        raise ValueError(f"basic.{field_name} must contain real numbers or None, not strings/booleans")
    try:
        result = float(value)
    except (ValueError, TypeError, OverflowError) as error:
        raise ValueError(f"basic.{field_name} must be finite") from error
    if not math.isfinite(result):
        raise ValueError(f"basic.{field_name} must be finite")
    return result


def _basic_csv_row(basic):
    if not isinstance(basic, Mapping):
        raise ValueError("record.basic must be a mapping or None")
    unknown = set(basic) - BASIC_NAMES
    if unknown:
        raise ValueError("record.basic has unsupported fields: " + ", ".join(sorted(map(str, unknown))))
    row = []
    for field in BASIC_FIELDS:
        value = basic.get(field.name)
        if value is None:
            row.extend("" for _ in field.columns)
        elif field.dtype == "string":
            if not isinstance(value, str):
                raise ValueError(f"basic.{field.name} must be a string or None")
            row.append(value)
        elif field.components:
            if isinstance(value, np.ndarray):
                if value.shape != (len(field.components),):
                    raise ValueError(f"basic.{field.name} must have shape ({len(field.components)},)")
                components = value.tolist()
            elif isinstance(value, (list, tuple)):
                components = value
            else:
                raise ValueError(f"basic.{field.name} must be a vector or None")
            if len(components) != len(field.components):
                raise ValueError(f"basic.{field.name} must have length {len(field.components)}")
            row.extend(_numeric_cell(component, field.name) for component in components)
        else:
            row.append(_numeric_cell(value, field.name))
    return _csv_line(row)


class RunRecorder:
    """Create ``directory/<name>`` and stream one run's records into it.

    ``name`` defaults to ``run_directory_name(config, metadata)`` (start time,
    experiment, backend, video marker). A taken name gets ``_2``, ``_3``, ...
    """

    def __init__(self, directory, config, metadata, *, name=None, exact=False):
        # Validate serializability/config before creating a partially initialized
        # run directory. JSON disallows NaN/infinity everywhere, including metadata.
        config_json = dump_json(config) + "\n"
        metadata_json = dump_json(metadata) + "\n"
        schema_json = dump_json(telemetry_schema()) + "\n"
        interval = config["logging"]["flush_every_n_records"]
        if isinstance(interval, (bool, np.bool_)) or not isinstance(interval, (int, np.integer)) or interval < 1:
            raise ValueError("flush_every_n_records must be a positive integer")
        if exact:
            self.path = Path(directory) / name
            self.path.mkdir(parents=True, exist_ok=False)
        else:
            self.path = create_unique_directory(directory, name or run_directory_name(config, metadata))
        (self.path / "config.json").write_text(config_json, encoding="utf-8")
        (self.path / "metadata.json").write_text(metadata_json, encoding="utf-8")
        (self.path / "telemetry_schema.json").write_text(schema_json, encoding="utf-8")
        self._streams = ExitStack()
        try:
            self._stream = self._streams.enter_context(
                (self.path / "telemetry.jsonl").open("w", encoding="utf-8", newline="")
            )
            self._csv_stream = self._streams.enter_context(
                (self.path / "basic.csv").open("w", encoding="utf-8", newline="")
            )
            self._csv_stream.write(_csv_line(BASIC_CSV_COLUMNS))
            self._csv_stream.flush()
        except BaseException:
            self._streams.close()
            raise
        self._cruise_stream = None
        self._flush_interval = int(interval)
        self._count = 0
        self._closed = False
        self._failed = False

    def write(self, record, *, include_csv=True):
        if self._closed:
            raise ValueError("Cannot write to a closed RunRecorder")
        if self._failed:
            raise RuntimeError("Recorder had an I/O failure; close it before recording a new run")
        # Finish both conversions first. A malformed basic field must not leave
        # a JSONL record without its matching CSV row, nor the reverse.
        json_line = dump_json(record) + "\n"
        basic = record.get("basic") if isinstance(record, Mapping) else None
        cruise = isinstance(basic, Mapping) and basic.get("trajectory_phase") == "cruise"
        csv_line = _basic_csv_row(basic) if basic is not None and (cruise or include_csv) else None
        try:
            self._stream.write(json_line)
            if include_csv and csv_line is not None:
                self._csv_stream.write(csv_line)
            if cruise:
                if self._cruise_stream is None:
                    self._cruise_stream = self._streams.enter_context(
                        (self.path / "cruise.csv").open("x", encoding="utf-8", newline="")
                    )
                    self._cruise_stream.write(_csv_line(BASIC_CSV_COLUMNS))
                self._cruise_stream.write(csv_line)
            self._count += 1
            if self._count % self._flush_interval == 0:
                self.flush()
        except (OSError, ValueError):
            # Cross-file writes cannot be atomic on an arbitrary filesystem.
            # Stop after an I/O failure rather than knowingly continue divergent logs.
            self._failed = True
            raise

    def flush(self):
        """Flush all streams so callers can inspect a live run consistently."""
        if self._closed:
            raise ValueError("Cannot flush a closed RunRecorder")
        try:
            self._stream.flush()
            self._csv_stream.flush()
            if self._cruise_stream is not None:
                self._cruise_stream.flush()
        except (OSError, ValueError):
            self._failed = True
            raise

    def close(self):
        """Flush/close both streams; safe to call repeatedly and from a context."""
        if not self._closed:
            self._closed = True
            self._streams.close()

    def __enter__(self):
        if self._closed:
            raise ValueError("Cannot enter a closed RunRecorder")
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
