"""Run one isolated Isaac Sim process per validated experiment, sequentially by default."""

from __future__ import annotations

import csv
import hashlib
import itertools
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from io import StringIO
from pathlib import Path

import yaml

from isaac_drone.a_infrastructure.config import REPO_ROOT, ConfigurationError, load_yaml_tree, resolve_config
from isaac_drone.a_infrastructure.config.loader import parse_yaml, resolve_config_path
from isaac_drone.f_data.evaluation.catalog import final_event
from isaac_drone.f_data.evaluation.metrics import compute_metrics, flatten
from isaac_drone.f_data.recording.naming import available_path, stamp


def add_batch_arguments(parser):
    parser.add_argument("--grid", action="append", default=[], metavar="KEY.PATH=[A,B]", help="Repeat for each axis")
    parser.add_argument("--workers", type=int, default=1, help="Concurrent Isaac Sim processes (default: 1)")
    parser.add_argument("--device", help="Override simulation.device, e.g. cuda:0")
    parser.add_argument("--rank", default="position_error_rms_m", help="Metric to sort by, ascending")
    parser.add_argument("--output", type=Path, help="Batch directory (required with --resume)")
    parser.add_argument("--figures", action="store_true", help="Opt in to PNGs for each flight")
    parser.add_argument("--dry-run", action="store_true", help="Check all combinations without starting Isaac Sim")
    parser.add_argument("--resume", action="store_true", help="Skip completed successful runs in the same batch")


def run_batch_cli(args) -> int:
    path = resolve_config_path(args.config)
    spec = parse_yaml(path.read_text(encoding="utf-8"), str(path))
    axes = []
    if isinstance(spec, dict) and ("variables" in spec or "base" in spec):
        if (
            set(spec) != {"base", "variables"}
            or not isinstance(spec["base"], str)
            or not isinstance(spec["variables"], dict)
        ):
            raise ConfigurationError("A batch YAML requires a base file and a variables mapping")
        axes = _overrides(spec["variables"])
        path = path.parent / spec["base"]
    grid = parse_grid([*axes, *args.grid])
    overrides = list(args.overrides)
    if args.duration is not None:
        overrides.append(f"simulation.duration_s={args.duration}")
    if args.device:
        overrides.extend(_overrides({"simulation.device": args.device}))
    report = run_sweep(
        path,
        grid,
        base_overrides=overrides,
        output_dir=args.output,
        workers=args.workers,
        rank=args.rank,
        figures=args.figures,
        dry_run=args.dry_run,
        resume=args.resume,
    )
    if args.dry_run:
        return 0
    if len(report["rows"]) <= 20:
        print(report["table"])
    print(f"Summary: {report['output_dir'] / 'summary.csv'}")
    return 0 if all(row["success"] for row in report["rows"]) else 2


def parse_grid(items) -> list[tuple[str, list]]:
    """``["a.b=[1, 2]", ...]`` -> ``[("a.b", [1, 2]), ...]``; each axis needs a nonempty YAML list."""
    grid = []
    for item in items:
        if "=" not in item:
            raise ConfigurationError(f"Grid axis {item!r} must look like key.path=[value, ...]")
        key, text = item.split("=", 1)
        values = parse_yaml(text, f"--grid {key}")
        if not isinstance(values, list) or not values:
            raise ConfigurationError(f"Grid axis {key!r} needs a nonempty YAML list of values")
        grid.append((key.strip(), values))
    if len({key for key, _ in grid}) != len(grid):
        raise ConfigurationError("Each grid key may appear only once")
    return grid


def grid_points(grid) -> list[dict]:
    """Every combination as {key: value}."""
    keys = [key for key, _ in grid]
    return [dict(zip(keys, values)) for values in itertools.product(*(values for _, values in grid))]


def _overrides(point: dict) -> list[str]:
    # Keep scientific notation numeric when PyYAML reads the --set assignments.
    assignments = []
    for key, value in point.items():
        text = yaml.safe_dump(value, default_flow_style=True).removesuffix("...\n").strip()
        assignments.append(f"{key}={text}")
    return assignments


def _plan(tree, run_name, grid, base, points):
    """Validate before launching. Include the effective configuration, even for inherited values, in resume checks."""
    table = StringIO()
    writer = csv.writer(table, lineterminator="\n")
    writer.writerow(["index", *(k for k, _ in grid), "config_sha256"])
    for index, point in enumerate(points):
        config = resolve_config(tree, [*base, *_overrides(point)], run_name=run_name)
        digest = hashlib.sha256(json.dumps(config, sort_keys=True, allow_nan=False).encode())
        writer.writerow([index, *(json.dumps(value) for value in point.values()), digest.hexdigest()])
    return table.getvalue()


def _read_result(directory):
    path = directory / "metrics.json"
    metrics = json.loads(path.read_text(encoding="utf-8")) if path.exists() else compute_metrics(directory)
    return flatten(metrics)


def _successful(directory):
    """Missing telemetry, an interrupted write or failed completion all require a fresh attempt."""
    try:
        if not final_event(directory).get("success"):
            return None
        summary = _read_result(directory)
        if summary["success"] and summary["end_event"] == "finished":
            return summary
    except (OSError, ValueError, TypeError, KeyError):
        return None
    return None


def _run_point(index, point, path, base, destination, figures):
    row = {"index": index, "error": None, **{f"param:{key}": json.dumps(value) for key, value in point.items()}}
    # Retain interrupted and failed attempts. Never append to an existing flight.
    directory = destination
    attempt = 1
    while directory.exists():
        previous = _successful(directory)
        if previous:
            return {**row, **previous, "run_dir": str(directory), "status": "resumed"}
        attempt += 1
        directory = destination.with_name(f"{destination.name}_{attempt}")

    command = [
        sys.executable,
        "-m",
        "isaac_drone",
        "run",
        "--config",
        str(path),
        "--visualizer",
        "none",
        "--livestream",
        "0",
        "--run-dir",
        str(directory),
    ]
    for assignment in [*base, *_overrides(point)]:
        command.extend(["--set", assignment])
    if figures:
        command.append("--figures")
    row["run_dir"] = str(directory)
    try:
        code = subprocess.run(command, check=False).returncode
        # Exit 2 is also used for a completed flight that missed its mission criterion.
        if code not in (0, 2) or final_event(directory).get("event") != "finished":
            raise RuntimeError(f"Isaac run exited with code {code}. No completed flight recorded.")
        row.update(_read_result(directory))
        if (code and row.get("success")) or row.get("end_event") != "finished":
            raise RuntimeError(f"Isaac run did not finish cleanly (exit {code})")
        row["status"] = "ok" if row["success"] else "failed"
    except (OSError, RuntimeError, ValueError, KeyError, TypeError) as error:
        row.update(error=f"{type(error).__name__}: {error}", success=False, status="error")
    return row


def _sort_key(rank):
    def key(row):
        value = row.get(rank)
        return (row.get("error") is not None, not row.get("success"), value is None, value if value is not None else 0)

    return key


def run_sweep(
    config_path,
    grid,
    *,
    base_overrides=(),
    output_dir=None,
    workers=1,
    rank="position_error_rms_m",
    figures=False,
    log=print,
    runs_root=None,
    dry_run=False,
    resume=False,
) -> dict:
    if not grid:
        raise ConfigurationError("Specify at least one --grid axis or use a batch YAML with variables")
    if workers is not None and workers < 1:
        raise ConfigurationError("--workers must be a positive integer")
    if resume and output_dir is None:
        raise ConfigurationError("--resume requires --output pointing to an existing batch")
    path = resolve_config_path(config_path)
    points = grid_points(grid)
    tree = load_yaml_tree(path)
    manifest = _plan(tree, path.stem, grid, base_overrides, points)
    if output_dir is None:
        output_dir = available_path(runs_root or REPO_ROOT / "runs", f"sweep_{stamp()}")
    output = Path(output_dir).expanduser().resolve()
    manifest_path = output / "manifest.csv"
    # A running batch should not change if someone edits the source YAML between launches.
    snapshot = output / "base" / path.name
    if resume:
        if not manifest_path.is_file() or manifest_path.read_text(encoding="utf-8") != manifest:
            raise ConfigurationError("Batch plan or effective configuration changed. Use a new --output directory.")
        if load_yaml_tree(snapshot) != tree:
            raise ConfigurationError("The saved base configuration does not match the requested batch.")
    elif output.exists():
        raise ConfigurationError(f"Batch already exists: {output}. Use --resume or a new --output directory.")
    log(f"Validated {len(points)} Isaac Lab runs of {path} -> {output}")
    if dry_run:
        for point in points[:5]:
            log("  " + ", ".join(_overrides(point)))
        return {"output_dir": output, "points": points}

    if not resume:
        output.mkdir(parents=True)
        snapshot.parent.mkdir()
        snapshot.write_text(yaml.safe_dump(tree, sort_keys=False), encoding="utf-8")
        manifest_path.write_text(manifest, encoding="utf-8")
    points_dir = output / "points"
    points_dir.mkdir(exist_ok=True)
    digits = max(2, len(str(len(points) - 1)))

    def fly(index):
        destination = points_dir / f"{index:0{digits}d}"
        return _run_point(index, points[index], snapshot, base_overrides, destination, figures)

    rows = []
    with ThreadPoolExecutor(max_workers=workers or 1) as pool:
        # Keep serial flights on the main thread for immediate Ctrl+C handling.
        dispatch = pool.map if workers and workers > 1 else map
        for row in dispatch(fly, range(len(points))):
            log(f"  [{row['index'] + 1}/{len(points)}] {row['status']}: {row['error'] or row['run_dir']}")
            rows.append(row)
    rows.sort(key=_sort_key(rank))
    table = _write_summary(rows, output, path, base_overrides, grid, rank)
    return {"output_dir": output, "rows": rows, "table": table}


def _write_summary(rows, output, config_path, base_overrides, grid, rank):
    columns = list(dict.fromkeys(key for row in rows for key in row))
    with (output / "summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)
    (output / "summary.json").write_text(
        json.dumps(
            {
                "config": str(config_path),
                "base_overrides": list(base_overrides),
                "grid": [[key, values] for key, values in grid],
                "rank": rank,
                "rows": rows,
            },
            indent=2,
            allow_nan=False,
        )
        + "\n",
        encoding="utf-8",
    )
    shown = [key for key in columns if key.startswith("param:")] + [
        "success",
        rank,
        "position_error_max_m",
        "completion_time_s",
        "error",
    ]
    lines = ["| " + " | ".join(key.removeprefix("param:") for key in shown) + " |", "|" + "---|" * len(shown)]
    for row in rows:
        cells = []
        for key in shown:
            value = row.get(key)
            cells.append("-" if value is None else f"{value:.4g}" if isinstance(value, float) else str(value))
        lines.append("| " + " | ".join(cells) + " |")
    table = "\n".join(lines)
    (output / "summary.md").write_text(f"# Sweep of {config_path} (ranked by {rank})\n\n{table}\n", encoding="utf-8")
    return table
