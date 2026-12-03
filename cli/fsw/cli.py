"""FS Workbench command-line interface (`python3 -m fsw`)."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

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
    p_run.add_argument("--run-id", type=str, default=None, help="Explicit run ID")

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
        )
        s = res["summary"]
        print(f"Run ID:         {res['metadata_obj']['run_id']}")
        print(f"Status:         {s['status']} (AS: {s['as_state']}, Clean stop: {s['stopped_cleanly']})")
        print(f"Elapsed:        {s['elapsed_time']:.3f} s  |  Penalties: {s['penalty_time']:.3f} s  |  Corrected: {s['corrected_time']:.3f} s")
        print(f"Cones Hit:      {s['cones_hit']}  |  Off-Course: {s['off_course_count']}  |  Score: {s['score']:.2f} pts")
        print(f"Artifacts:      {res['mcap']}")
        print(f"                {res['metadata']}")
        print(f"                {res['report']}")
        return 0

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
