"""Command line entry point: ``python -m isaac_drone <command>``.

Commands that need Isaac Sim (``inspect``, ``run --backend isaaclab``) import
it only after all project arguments are validated; the rest run in plain
Python with NumPy/PyYAML (plus matplotlib for figures).
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

from isaac_drone.a_infrastructure.config import EXPERIMENT_CONFIG, load_config, resolve_asset, validate_config

CAMERAS = ("overview", "follow", "top")


def _config_arguments(parser):
    parser.add_argument("--config", type=Path, default=EXPERIMENT_CONFIG, help="Experiment YAML (default: %(default)s)")
    parser.add_argument(
        "--set",
        dest="overrides",
        action="append",
        default=[],
        metavar="KEY.PATH=VALUE",
        help="Override one config value (YAML syntax), e.g. --set controller.position_kp=[10,10,6]; repeatable",
    )
    parser.add_argument("--duration", type=float, help="Override simulation.duration_s [s]")


def _recording_arguments(parser):
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--record-video",
        dest="record_video",
        action="store_true",
        default=None,
        help="Record selected cameras and a synchronized composite MP4 in the run directory",
    )
    group.add_argument(
        "--no-record-video",
        dest="record_video",
        action="store_false",
        help="Disable video recording even when enabled in YAML",
    )
    parser.add_argument("--video-fps", type=int, help="Video frames per simulated second (up to physics frequency)")
    parser.add_argument("--video-width", type=int, help="Each camera's width in pixels (positive even integer)")
    parser.add_argument("--video-height", type=int, help="Each camera's height in pixels (positive even integer)")
    parser.add_argument(
        "--video-cameras",
        nargs="+",
        choices=CAMERAS,
        help="Cameras to record, in composite layout order (default: overview follow top)",
    )


def build_parser():
    parser = argparse.ArgumentParser(prog="python -m isaac_drone", description=__doc__.splitlines()[0])
    commands = parser.add_subparsers(dest="command", required=True, metavar="COMMAND")
    subparsers = {}

    validate = commands.add_parser("validate", help="Check a configuration and the local asset (no simulator)")
    _config_arguments(validate)
    _recording_arguments(validate)
    subparsers["validate"] = validate

    run = commands.add_parser(
        "run",
        help="Fly one mission and record a run directory",
        description="Fly one mission. Isaac Lab AppLauncher options are accepted with "
        "--backend isaaclab (e.g. --visualizer none, --livestream 1).",
    )
    run.add_argument(
        "--backend",
        choices=("isaaclab",),
        default="isaaclab",
        help="Isaac Lab / PhysX (default)",
    )
    _config_arguments(run)
    run.add_argument("--run-dir", type=Path, help="Exact new output directory (refuses existing paths)")
    plots = run.add_mutually_exclusive_group()
    plots.add_argument("--figures", action="store_true", help="Generate PNG figures after this run")
    plots.add_argument("--no-figures", action="store_false", dest="figures", help=argparse.SUPPRESS)
    run.set_defaults(figures=False)
    run.add_argument(
        "--wait-for-start",
        action="store_true",
        help="isaaclab: after loading the scene keep the UI/stream live and start on Enter",
    )
    run.add_argument(
        "--playback-speed",
        type=float,
        default=1.0,
        help="isaaclab displayed runs: simulated seconds per wall-clock second (0 = unpaced)",
    )
    run.add_argument(
        "--no-path-overlay",
        action="store_true",
        help="isaaclab: do not draw the reference path, flown path and setpoint",
    )
    _recording_arguments(run)
    subparsers["run"] = run

    inspect = commands.add_parser("inspect", help="Isaac Sim: load PhysX mass/geometry, print diagnostics, exit")
    _config_arguments(inspect)
    subparsers["inspect"] = inspect

    audit = commands.add_parser("audit-usd", help="Offline authored-USD audit (needs usd-core, no simulator)")
    _config_arguments(audit)
    audit.add_argument("--asset", type=Path, help="Inspect this USD instead of vehicle.asset_path")

    from isaac_drone.b_experiments.batch import add_batch_arguments

    sweep = commands.add_parser("sweep", help="Run an Isaac Sim batch or preview its experiment matrix")
    _config_arguments(sweep)
    add_batch_arguments(sweep)

    export = commands.add_parser("export", help="Export a recorded run to compressed HDF5")
    export.add_argument("run_dir", type=Path)
    export.add_argument("--output", type=Path, help="New file (default: <run>/signals.h5)")

    compare = commands.add_parser("compare", help="Metrics table and overlaid figures for several runs")
    compare.add_argument("run_dirs", nargs="+", type=Path, help="Run directories to compare")
    compare.add_argument("--labels", nargs="+", help="One label per run (default: directory names)")
    compare.add_argument("--phase", help="Compare one mission or path phase (e.g. cruise) instead of the whole run")
    compare.add_argument("--output", type=Path, help="Output directory (default: runs/compare_<MMDD-HHMM>)")
    compare.add_argument("--no-figures", action="store_true", help="Only write the table")

    runs = commands.add_parser(
        "runs",
        help="Table of recorded runs: start time, config, backend, video, physics settings, result",
        description="One line per run directory under runs/ (start times in America/New_York). "
        "Old runs are described from the files they already contain.",
    )
    runs.add_argument("--runs-dir", type=Path, help="Where the runs are (default: runs/)")
    runs.add_argument("--video", action="store_true", help="Only runs that recorded video")
    runs.add_argument(
        "--config", dest="config_name", help="Only runs of this config, e.g. helix or configs/03_tasks/helix.yaml"
    )
    runs.add_argument("--last", type=int, metavar="N", help="Only the N most recent runs")
    runs.add_argument("--write-cards", action="store_true", help="Also (re)write README.md in every listed run")

    for name, text in (("plot", "Write PNG figures for a run"), ("summarize", "Per-phase table for a run")):
        command = commands.add_parser(name, help=text)
        command.add_argument("run_dir", nargs="?", type=Path, help="Run directory (default: newest under runs/)")
        command.add_argument("--runs-dir", type=Path, help="Where to look for the newest run (default: runs/)")
        if name == "plot":
            command.add_argument("--output", type=Path, help="Output directory (default: <run>/plots)")
    return parser, subparsers


def configure(args) -> dict:
    """Load the experiment config and apply command-line overrides, then validate again."""
    config = load_config(args.config, overrides=args.overrides)
    if args.duration is not None:
        config["simulation"]["duration_s"] = args.duration
    if getattr(args, "record_video", None) is not None:
        config["recording"]["enabled"] = args.record_video
    for name in ("fps", "width", "height", "cameras"):
        value = getattr(args, "video_" + name, None)
        if value is not None:
            config["recording"][name] = value
    validate_config(config)
    return config


def _default_runs_dir(args) -> Path:
    from isaac_drone.a_infrastructure import REPO_ROOT

    return getattr(args, "runs_dir", None) or REPO_ROOT / "runs"


def _validate_report(config, asset_path) -> dict:
    from isaac_drone.c_flight_control.l1_trajectory import TRAJECTORIES, FlightParams
    from isaac_drone.f_data.recording.recorder import asset_hashes

    simulation = config["simulation"]
    timing = {}
    kind, params = TRAJECTORIES.parse(config["trajectory"], "trajectory")
    if isinstance(params, FlightParams):
        takeoff, path = params.time_laws()
        timing = {
            **({"turns": params.turns, "yaw_mode": params.yaw_mode} if hasattr(params, "turns") else {}),
            "path_length_m": params.length_m,
            "cruise_speed_m_s": params.cruise_speed_m_s,
            "max_tangential_acceleration_m_s2": params.max_tangential_acceleration_m_s2,
            "takeoff_s": takeoff.duration_s,
            "start_hover_s": params.start_hover_s,
            "entry_dwell_s": params.entry_dwell_s,
            kind: path.describe(),
            "simulation_duration_s": simulation["duration_s"],
        }
    return {
        "configuration": "valid",
        "asset_path": asset_path,
        "rotor_direction_source": config["vehicle"]["rotor_direction_source"],
        "rotor_directions": config["vehicle"]["rotor_directions"],
        "physics_dt_s": simulation["dt"],
        "control_dt_s": simulation["dt"] * simulation["control_decimation"],
        "asset_layer_sha256": asset_hashes(asset_path),
        "runtime_geometry_check": "requires `inspect` in Isaac Lab",
        "trajectory": config["trajectory"]["kind"],
        **({"reference_timing": timing} if timing else {}),
        "recording": config["recording"],
    }


def main(argv=None) -> int:
    parser, subparsers = build_parser()
    args, unknown = parser.parse_known_args(argv)
    command = args.command

    if command in ("plot", "summarize"):
        if unknown:
            parser.error("unrecognized arguments: " + " ".join(unknown))
        if command == "plot":
            from isaac_drone.f_data.evaluation.plots import latest_run, plot_run

            for path in plot_run(args.run_dir or latest_run(_default_runs_dir(args)), args.output):
                print(path)
        else:
            from isaac_drone.f_data.evaluation.summary import latest_telemetry, summarize_run

            print(summarize_run(args.run_dir or latest_telemetry(_default_runs_dir(args))))
        return 0

    if command == "runs":
        if unknown:
            parser.error("unrecognized arguments: " + " ".join(unknown))
        if args.last is not None and args.last < 1:
            parser.error("--last must be a positive integer")
        from isaac_drone.f_data.evaluation.catalog import format_table, list_runs, write_run_card

        rows = list_runs(_default_runs_dir(args))
        if args.video:
            rows = [row for row in rows if row["video"] != "-"]
        if args.config_name:
            rows = [row for row in rows if row["config"] == Path(args.config_name).stem]
        if args.last:
            rows = rows[-args.last :]
        if args.write_cards:
            for row in rows:
                write_run_card(row["path"])
        print(format_table(rows) if rows else "No matching runs")
        return 0

    if command == "compare":
        if unknown:
            parser.error("unrecognized arguments: " + " ".join(unknown))
        from isaac_drone.f_data.evaluation.compare import compare_runs
        from isaac_drone.f_data.recording.naming import available_path, stamp

        output = args.output or available_path(_default_runs_dir(args), f"compare_{stamp()}")
        report = compare_runs(args.run_dirs, output, labels=args.labels, phase=args.phase, figures=not args.no_figures)
        print(report["table"])
        print(f"\nWritten: {', '.join(str(path) for path in report['files'])}")
        return 0

    if command == "sweep":
        if unknown:
            parser.error("unrecognized arguments: " + " ".join(unknown))
        from isaac_drone.b_experiments.batch import run_batch_cli

        return run_batch_cli(args)

    if command == "export":
        if unknown:
            parser.error("unrecognized arguments: " + " ".join(unknown))
        from isaac_drone.f_data.datasets.export import export_run

        print(export_run(args.run_dir, args.output))
        return 0

    config = configure(args)
    if command == "audit-usd":
        if unknown:
            parser.error("unrecognized arguments: " + " ".join(unknown))
        import json

        from isaac_drone.a_infrastructure import REPO_ROOT
        from isaac_drone.d_simulation.usd_audit import inspect as audit

        path = args.asset or Path(config["vehicle"]["asset_path"])
        try:
            report = audit(config, path if path.is_absolute() else REPO_ROOT / path)
        except ImportError as error:
            print(f"Optional OpenUSD Python bindings are required (usd-core): {error}", file=sys.stderr)
            return 2
        print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
        return 0

    asset_path = resolve_asset(config)
    if command == "validate":
        if unknown:
            parser.error("validate does not accept simulator arguments: " + " ".join(unknown))
        from isaac_drone.f_data.recording.recorder import dump_json

        print(dump_json(_validate_report(config, asset_path)))
        return 0

    if command == "run":
        if not math.isfinite(args.playback_speed) or args.playback_speed < 0:
            parser.error("--playback-speed must be finite and nonnegative")
        if args.run_dir is not None:
            args.run_dir = args.run_dir.expanduser().absolute()
            if args.run_dir.exists():
                parser.error(f"--run-dir already exists: {args.run_dir}")

    # Isaac Lab: inspect, or run --backend isaaclab.
    try:
        from isaaclab.app import AppLauncher
    except ImportError as error:
        raise RuntimeError(
            "Use the installed Isaac Lab / Isaac Sim Python environment for this command; "
            "plain Python supports validate, plot, export and summarize"
        ) from error
    AppLauncher.add_app_launcher_args(subparsers[command])
    subparsers[command].set_defaults(device=config["simulation"]["device"])
    run_dir = getattr(args, "run_dir", None)
    args = parser.parse_args(argv)
    args.run_dir = run_dir
    config["simulation"]["device"] = args.device
    from isaac_drone.d_simulation.isaaclab.app import launch

    return launch(args, config, asset_path, inspect_only=command == "inspect")
