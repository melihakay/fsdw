"""FS Workbench command-line interface (`python3 -m fsw`)."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import yaml

from fsw.bench import run_benchmark_suite
from fsw.metrics import evaluate_mcap_run
from fsw.runner import REPO_ROOT, run_simulation


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="fsw", description="FS Workbench CLI")
    sub = parser.add_subparsers(dest="cmd", required=True)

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
    p_run.add_argument("--run-id", type=str, default=None, help="Explicit run ID")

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

    p_eval = sub.add_parser("eval", help="Evaluate an existing recorded MCAP run")
    p_eval.add_argument("mcap", type=Path, help="Path to run.mcap or run directory")
    p_eval.add_argument("--track", type=Path, default=None, help="Optional track YAML for centerline metrics")

    args = parser.parse_args(argv)

    if args.cmd == "run":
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
        )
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
        report = run_benchmark_suite(
            rules_path=args.rules.resolve(),
            profile_path=args.profile.resolve(),
            output_dir=args.out.resolve(),
            seed=args.seed,
            dynamics_backend=args.dynamics,
            suite_id=args.suite_id,
        )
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

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
