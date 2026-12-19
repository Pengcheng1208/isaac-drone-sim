"""Export recorded signals for analysis without a simulator or a second flight.

One row per physics step. Keep source clocks, never interpolate a sensor or
invent a control update. Non-numeric fields remain in the original JSONL.
"""

from __future__ import annotations

import json
from itertools import islice
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np


def _signals(record, prefix=""):
    for key, value in record.items():
        path = prefix + key
        if isinstance(value, dict):
            yield from _signals(value, path + "/")
        elif isinstance(value, (int, float)):
            yield path, value
        elif isinstance(value, list) and value:
            # Native actuator metadata can also contain lists of dicts or names.
            try:
                array = np.asarray(value)
            except ValueError:
                continue
            if array.dtype.kind in "biuf" and array.size:
                yield path, array


def _write_steps(stream, file, size=256):
    datasets = {}
    count = 0
    phase_rows = {key: [] for key in ("accelerate", "cruise", "decelerate")}
    rows = (json.loads(line) for line in stream)
    while batch := list(islice(rows, size)):
        columns = {}
        steps = 0
        for record in batch:
            if "event" in record:
                file.attrs["end_event"] = json.dumps(record, ensure_ascii=False)
                continue
            if "step" not in record:
                continue
            phase = record.get("trajectory_phase")
            if phase in phase_rows:
                phase_rows[phase].append(count + steps)
            for key, value in _signals(record):
                if key not in columns:
                    columns[key] = np.full((len(batch), *np.shape(value)), np.nan)
                if columns[key].shape[1:] != np.shape(value):
                    raise ValueError(f"Shape changed for {key} at step {record['step']}")
                columns[key][steps] = value
            steps += 1
        for key, data in columns.items():
            shape = data.shape[1:]
            if key not in datasets:
                datasets[key] = file.create_dataset(
                    key,
                    shape=(count, *shape),
                    maxshape=(None, *shape),
                    dtype="f8",
                    compression="gzip",
                    shuffle=True,
                    fillvalue=np.nan,
                )
            dataset = datasets[key]
            if dataset.shape[1:] != shape:
                raise ValueError(f"Inconsistent shape for {key}")
            dataset.resize(count + steps, axis=0)
            dataset[count:] = data[:steps]
        count += steps
    if not count:
        raise ValueError("No physics steps to export")
    for dataset in datasets.values():
        dataset.resize(count, axis=0)
    file.attrs["physics_rows"] = count
    for name, indices in phase_rows.items():
        if indices:
            file[f"{name}_rows"] = np.asarray(indices, dtype=np.int64)


def export_run(run_dir, output=None) -> Path:
    """Write a new compressed numeric time series. Never replace a previous export."""
    import h5py

    run = Path(run_dir)
    target = Path(output) if output else run / "signals.h5"
    if target.exists():
        raise FileExistsError(target)
    target.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=target.parent) as temporary:
        path = Path(temporary) / "signals.h5"
        with (run / "telemetry.jsonl").open(encoding="utf-8") as stream, h5py.File(path, "w") as file:
            for name in ("metadata", "config", "telemetry_schema", "metrics"):
                source = run / f"{name}.json"
                if source.is_file():
                    file[f"info/{name}"] = source.read_text(encoding="utf-8")
            _write_steps(stream, file)
            if "control_updated" in file:
                file["control_rows"] = np.flatnonzero(file["control_updated"][:] == 1)
        target.hardlink_to(path)
    return target
