"""FSD Workbench command-line interface (`python3 -m fsdw`)."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import yaml

from fsdw.audit import ingest_car_run
from fsdw.bench import run_benchmark_suite
from fsdw.metrics import evaluate_mcap_run
from fsdw.plugins import load_controller_plugin, load_ecu_link
from fsdw.runner import REPO_ROOT, run_simulation
from fsdw.sysid import open_loop_dynamics_check
from fsdw.web import create_server


# Optional feature modules that contribute their own subcommands.
# Each module exposes `register_cli(subparsers)`; registered sub-parsers set
# `func=<callable(args) -> int>` via `set_defaults`, which `main` dispatches to.
_PLUGIN_MODULES = (
    "fsdw.trackgen",
    "fsdw.simreal",
    "fsdw.platform.cli",
    "fsdw.rl",
    "fsdw.carla_bridge",
    "fsdw.drive",
)


def _register_plugins(sub: argparse._SubParsersAction) -> None:  # type: ignore[type-arg]
    import importlib

    for mod_name in _PLUGIN_MODULES:
        try:
            mod = importlib.import_module(mod_name)
        except ImportError:
            continue
        register = getattr(mod, "register_cli", None)
        if register is not None:
            register(sub)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="fsdw", description="FSD Workbench CLI")
    sub = parser.add_subparsers(dest="cmd", required=True)
    _register_plugins(sub)

    p_run = sub.add_parser("run", help="Execute a headless step-synced simulation run")
    p_run.add_argument(
        "--track",
        type=Path,
        default=REPO_ROOT / "spec/examples/track_acceleration.yaml",
        help="Path to track YAML",
    )
    p_run.add_argument(
        "--rules",
        type=Path,
        default=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        help="Path to competition rules YAML",
    )
    p_run.add_argument(
        "--profile",
        type=Path,
        default=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        help="Path to vehicle profile YAML",
    )
    p_run.add_argument("--out", type=Path, default=REPO_ROOT / "runs", help="Output runs directory")
    p_run.add_argument("--seed", type=int, default=7, help="Deterministic RNG seed")
    p_run.add_argument("--target-speed", type=float, default=18.0, help="Auto-follow target speed (m/s)")
    p_run.add_argument("--max-lat-accel", type=float, default=8.5, help="Auto-follow lateral accel cap (m/s^2)")
    p_run.add_argument("--max-time", type=float, default=60.0, help="Maximum simulation time (s)")
    p_run.add_argument("--dynamics", type=str, default=None, help="Override dynamics backend")
    p_run.add_argument("--venue", default="hockenheim_fsg", choices=["hockenheim_fsg", "clean"], help="Race venue environment (default: hockenheim_fsg)")
    p_run.add_argument("--difficulty", default="easy", choices=["easy", "hard"], help="Environment clutter level (default: easy)")
    p_run.add_argument("--run-id", type=str, default=None, help="Explicit run ID")
    p_run.add_argument("--record-lidar", action="store_true", help="Record 3D LiDAR, perception cones, and planned path")
    p_run.add_argument(
        "--recording-profile",
        choices=["ci_minimal", "debug_compressed", "dataset_full"],
        default=None,
        help="Override vehicle profile recording_profile",
    )
    p_run.add_argument(
        "--live-rerun",
        nargs="?",
        const="rerun+http://127.0.0.1:9876/proxy",
        default=None,
        help="Stream live 3D telemetry to Rerun gRPC proxy (default: rerun+http://127.0.0.1:9876/proxy)",
    )
    p_run.add_argument(
        "--live-pace",
        type=float,
        default=0.0,
        help="Optional per-step sleep (s) when --live-rerun is enabled (e.g. 0.03 for real-time viewing)",
    )
    p_run.add_argument(
        "--controller",
        type=str,
        default=None,
        help="External team controller/RL plugin spec: pkg.module:factory[?k=v]",
    )
    p_run.add_argument(
        "--controller-arg",
        action="append",
        default=[],
        help="Extra key=value argument passed to --controller factory (repeatable)",
    )
    p_run.add_argument("--stack-name", type=str, default=None, help="Override stack name recorded in metadata")
    p_run.add_argument(
        "--ecu",
        type=str,
        default=None,
        help="Team ECU link spec: tcp://host:port OR pkg.module:factory[?k=v]",
    )
    p_run.add_argument(
        "--ecu-arg",
        action="append",
        default=[],
        help="Extra key=value argument passed to --ecu plugin (repeatable)",
    )

    p_bench = sub.add_parser("bench", help="Run the multi-discipline FSG headless benchmark suite")
    p_bench.add_argument(
        "--rules",
        type=Path,
        default=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        help="Path to competition rules YAML",
    )
    p_bench.add_argument(
        "--profile",
        type=Path,
        default=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        help="Path to vehicle profile YAML",
    )
    p_bench.add_argument("--out", type=Path, default=REPO_ROOT / "runs", help="Output directory")
    p_bench.add_argument("--seed", type=int, default=7, help="Deterministic RNG seed")
    p_bench.add_argument("--dynamics", type=str, default=None, help="Override dynamics backend")
    p_bench.add_argument("--suite-id", type=str, default=None, help="Explicit suite ID")
    p_bench.add_argument("--record-lidar", action="store_true", help="Record 3D LiDAR & perception cones in benchmark runs")
    p_bench.add_argument(
        "--controller",
        type=str,
        default=None,
        help="External team controller/RL plugin spec: pkg.module:factory[?k=v]",
    )
    p_bench.add_argument(
        "--controller-arg",
        action="append",
        default=[],
        help="Extra key=value argument passed to --controller factory (repeatable)",
    )
    p_bench.add_argument("--stack-name", type=str, default=None, help="Override stack name recorded in metadata")
    p_bench.add_argument(
        "--ecu",
        type=str,
        default=None,
        help="Team ECU link spec: tcp://host:port OR pkg.module:factory[?k=v]",
    )
    p_bench.add_argument(
        "--ecu-arg",
        action="append",
        default=[],
        help="Extra key=value argument passed to --ecu plugin (repeatable)",
    )

    p_eval = sub.add_parser("eval", help="Evaluate an existing recorded MCAP run")
    p_eval.add_argument("mcap", type=Path, help="Path to run.mcap or run directory")
    p_eval.add_argument("--track", type=Path, default=None, help="Optional track YAML for centerline metrics")

    p_upload = sub.add_parser("upload", help="Ingest a car or sim MCAP recording with pre-ingest audit")
    p_upload.add_argument("mcap", type=Path, help="Path to recorded .mcap file")
    p_upload.add_argument(
        "--profile",
        type=Path,
        default=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        help="Vehicle profile YAML",
    )
    p_upload.add_argument("--out", type=Path, default=REPO_ROOT / "runs", help="Destination runs directory")
    p_upload.add_argument("--track", type=str, default="test-day-track", help="Track identifier")
    p_upload.add_argument("--discipline", type=str, default="autocross", help="Discipline name")
    p_upload.add_argument("--stack-sha", type=str, default="0000000", help="Stack git SHA")
    p_upload.add_argument("--source", choices=["vehicle", "sim"], default="vehicle")
    p_upload.add_argument("--run-id", type=str, default=None)

    p_replay = sub.add_parser("replay", help="Run open-loop dynamics check against a logged MCAP")
    p_replay.add_argument("mcap", type=Path, help="Path to run.mcap or run directory")
    p_replay.add_argument(
        "--profile",
        type=Path,
        default=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        help="Vehicle profile YAML",
    )
    p_replay.add_argument("--dynamics", type=str, default=None, help="Dynamics backend override")

    p_ui = sub.add_parser("ui", help="Start lightweight local Web UI & self-hosted Rerun viewer over runs/")
    p_ui.add_argument("--runs", type=Path, default=REPO_ROOT / "runs", help="Runs directory")
    p_ui.add_argument("--host", type=str, default="127.0.0.1")
    p_ui.add_argument("--port", type=int, default=8080)
    p_ui.add_argument("--rerun-port", type=int, default=9090, help="Self-hosted Rerun web viewer port (0 to disable)")
    p_ui.add_argument("--rerun-grpc-port", type=int, default=9876, help="Rerun live gRPC proxy port")
    p_ui.add_argument("--store", choices=["fs", "platform"], default="fs", help="Run store backend")

    p_view = sub.add_parser("view", help="Export a run directory to Rerun .rrd")
    p_view.add_argument("run_dir", type=Path, help="Path to run directory containing run.mcap")
    p_view.add_argument("--out", type=Path, default=None, help="Output .rrd path")

    args = parser.parse_args(argv)

    plugin_func = getattr(args, "func", None)
    if plugin_func is not None:
        return int(plugin_func(args) or 0)

    if args.cmd == "run":
        ctrl = None
        stack_name = args.stack_name
        if args.controller:
            ctrl, plugin_stack = load_controller_plugin(args.controller, extra_args=args.controller_arg)
            stack_name = stack_name or plugin_stack
        ecu_link = None
        ecu_dbc = None
        if args.ecu:
            ecu_link, ecu_dbc = load_ecu_link(
                args.ecu,
                extra_args=args.ecu_arg,
                default_dbc_path=REPO_ROOT / "spec/examples/can/fsg_reference.dbc",
            )
        try:
            res = run_simulation(
                track_path=args.track.resolve(),
                rules_path=args.rules.resolve(),
                profile_path=args.profile.resolve(),
                output_dir=args.out.resolve(),
                seed=args.seed,
                target_speed=args.target_speed,
                max_lat_accel=args.max_lat_accel,
                max_sim_time_s=args.max_time,
                run_id=args.run_id,
                dynamics_backend=args.dynamics,
                recording_profile=args.recording_profile,
                record_lidar=args.record_lidar,
                live_rerun=args.live_rerun,
                live_pace_s=args.live_pace,
                stack_name=stack_name,
                controller=ctrl,
                ecu_link=ecu_link,
                ecu_dbc=ecu_dbc,
                venue=args.venue,
                difficulty=args.difficulty,
            )
        finally:
            if ecu_link is not None:
                ecu_link.close()
        s = res["summary"]
        print(f"Run ID:         {res['metadata_obj']['run_id']}")
        print(f"Status:         {s['status']} (AS: {s['as_state']}, Clean stop: {s['stopped_cleanly']})")
        print(
            f"Elapsed:        {s['elapsed_time']:.3f} s  |  Penalties: {s['penalty_time']:.3f} s  |  Corrected: {s['corrected_time']:.3f} s"
        )
        print(f"Cones Hit:      {s['cones_hit']}  |  Off-Course: {s['off_course_count']}  |  Score: {s['score']:.2f} pts")
        print(f"Artifacts:      {res['mcap']}")
        print(f"                {res['metadata']}")
        print(f"                {res['metrics_path']}")
        print(f"                {res['report']}")
        return 0

    if args.cmd == "bench":
        ctrl = None
        stack_name = args.stack_name
        if args.controller:
            ctrl, plugin_stack = load_controller_plugin(args.controller, extra_args=args.controller_arg)
            stack_name = stack_name or plugin_stack
        ecu_link = None
        ecu_dbc = None
        if args.ecu:
            ecu_link, ecu_dbc = load_ecu_link(
                args.ecu,
                extra_args=args.ecu_arg,
                default_dbc_path=REPO_ROOT / "spec/examples/can/fsg_reference.dbc",
            )
        try:
            report = run_benchmark_suite(
                rules_path=args.rules.resolve(),
                profile_path=args.profile.resolve(),
                output_dir=args.out.resolve(),
                seed=args.seed,
                dynamics_backend=args.dynamics,
                suite_id=args.suite_id,
                stack_name=stack_name,
                controller=ctrl,
                record_lidar=args.record_lidar,
                ecu_link=ecu_link,
                ecu_dbc=ecu_dbc,
                venue=args.venue,
                difficulty=args.difficulty,
            )
        finally:
            if ecu_link is not None:
                ecu_link.close()
        print(f"Benchmark Suite: {report['suite_id']} ({report['dynamics_backend']}, {report['rules']}, seed={report['seed']})")
        for d in report["disciplines"]:
            s = d["summary"]
            cl = d["metrics"]["planning_control"]["centerline_rmse_m"]
            cl_s = f"{cl:.3f}m" if cl is not None else "n/a"
            print(
                f"  {d['discipline']:<13} {s['status']:<9} {s['corrected_time']:7.3f} s  "
                f"DOO={s['cones_hit']:<2} OC={s['off_course_count']:<2} CL_RMSE={cl_s:<7} Score={s['score']:6.2f}"
            )
        print(f"Total Score:     {report['total_score']:.2f} pts")
        print(f"Report:          {report['report_html']}")
        return 0

    if args.cmd == "eval":
        target = args.mcap.resolve()
        mcap_path = target / "run.mcap" if target.is_dir() else target
        cl = None
        closed = False
        if args.track is not None:
            tr = yaml.safe_load(args.track.resolve().read_text(encoding="utf-8"))
            cl = [(float(p["x"]), float(p["y"])) for p in tr.get("centerline", [])]
            closed = bool(tr.get("closed_loop", False))
        metrics = evaluate_mcap_run(mcap_path, centerline=cl, closed_loop=closed)
        print(json.dumps(metrics, indent=2))
        return 0

    if args.cmd == "upload":
        res = ingest_car_run(
            mcap_path=args.mcap.resolve(),
            profile_path=args.profile.resolve(),
            output_dir=args.out.resolve(),
            track_name=args.track,
            discipline=args.discipline,
            stack_sha=args.stack_sha,
            source=args.source,
            run_id=args.run_id,
        )
        print(json.dumps({"run_id": res["run_id"], "audit": res["audit"], "run_dir": res["run_dir"]}, indent=2))
        return 0 if res["audit"]["passed"] else 2

    if args.cmd == "replay":
        target = args.mcap.resolve()
        mcap_path = target / "run.mcap" if target.is_dir() else target
        res = open_loop_dynamics_check(
            mcap_path=mcap_path,
            profile_path=args.profile.resolve(),
            dynamics_backend=args.dynamics,
        )
        print(json.dumps(res, indent=2))
        return 0

    if args.cmd == "view":
        from fsdw.rerun_viewer import export_run_to_rrd

        rrd_path = export_run_to_rrd(args.run_dir.resolve(), args.out)
        print(f"Exported Rerun recording: {rrd_path}")
        return 0

    if args.cmd == "ui":
        from fsdw.platform.store import create_store

        store_obj = create_store(args.store, runs_dir=args.runs.resolve())
        if args.store == "platform" and hasattr(store_obj, "init"):
            store_obj.init()  # type: ignore[attr-defined]

        rerun_proc = None
        active_rerun_port = None
        if args.rerun_port > 0:
            try:
                from fsdw.rerun_viewer import start_rerun_web_viewer

                rerun_proc = start_rerun_web_viewer(
                    bind=args.host, port=args.rerun_port, grpc_port=args.rerun_grpc_port
                )
                if rerun_proc is not None:
                    active_rerun_port = args.rerun_port
                    print(
                        f"Rerun Web Viewer listening on http://{args.host}:{args.rerun_port} "
                        f"(gRPC proxy :{args.rerun_grpc_port})",
                        flush=True,
                    )
            except Exception:
                pass
        srv = create_server(
            args.runs.resolve(),
            host=args.host,
            port=args.port,
            rerun_port=active_rerun_port,
            rerun_grpc_port=args.rerun_grpc_port,
            store=store_obj,
        )
        print(
            f"FSD Workbench UI listening on http://{args.host}:{args.port} "
            f"(store={args.store}, runs={args.runs.resolve()})",
            flush=True,
        )
        try:
            srv.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            srv.server_close()
            if rerun_proc is not None:
                rerun_proc.terminate()
        return 0

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
