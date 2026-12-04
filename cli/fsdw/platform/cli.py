"""CLI plugin for Phase 3 platform operations (`fsdw platform init|sync|submit|worker`)."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from fsdw.platform.store import PlatformStore
from fsdw.platform.worker import run_worker_loop
from fsdw.runner import REPO_ROOT


def _cmd_init(_args: argparse.Namespace) -> int:
    store = PlatformStore()
    store.init()
    print(f"Platform initialized (db={store.dsn}, s3={store.s3_endpoint}/{store.s3_bucket})")
    return 0


def _cmd_sync(args: argparse.Namespace) -> int:
    store = PlatformStore()
    store.init()
    counts = store.sync_runs_dir(args.runs.resolve())
    print(json.dumps(counts, indent=2))
    return 0


def _cmd_submit(args: argparse.Namespace) -> int:
    store = PlatformStore()
    payload = json.loads(args.payload_json) if args.payload_json else {}
    if args.track:
        payload["track"] = args.track
    if args.dynamics:
        payload["dynamics"] = args.dynamics
    if args.seed is not None:
        payload["seed"] = args.seed
    if args.max_time is not None:
        payload["max_time"] = args.max_time
    if args.record_lidar:
        payload["record_lidar"] = True
    job = store.submit_job(args.kind, payload)
    print(json.dumps(job, indent=2))
    return 0


def _cmd_worker(args: argparse.Namespace) -> int:
    store = PlatformStore()
    store.init()
    n = run_worker_loop(
        store,
        work_dir=args.work_dir.resolve(),
        poll_interval_s=args.poll,
        once=args.once,
    )
    print(f"Worker finished (processed={n})")
    return 0


def register_cli(subparsers: argparse._SubParsersAction) -> None:  # type: ignore[type-arg]
    p_plat = subparsers.add_parser("platform", help="Self-hosted Phase 3 Postgres/S3 platform commands")
    sub = p_plat.add_subparsers(dest="platform_cmd", required=True)

    p_init = sub.add_parser("init", help="Initialize Postgres schema and S3 bucket")
    p_init.set_defaults(func=_cmd_init)

    p_sync = sub.add_parser("sync", help="Sync local runs/, benchmarks, and simreal reports to Postgres + S3")
    p_sync.add_argument("--runs", type=Path, default=REPO_ROOT / "runs")
    p_sync.set_defaults(func=_cmd_sync)

    p_sub = sub.add_parser("submit", help="Enqueue a simulation, benchmark, simreal, or replay job")
    p_sub.add_argument("--kind", choices=["sim_run", "benchmark", "simreal", "replay"], required=True)
    p_sub.add_argument("--track", type=str, default=None)
    p_sub.add_argument("--dynamics", type=str, default=None)
    p_sub.add_argument("--seed", type=int, default=7)
    p_sub.add_argument("--max-time", type=float, default=None)
    p_sub.add_argument("--record-lidar", action="store_true")
    p_sub.add_argument("--payload-json", type=str, default=None, help="Optional extra JSON payload")
    p_sub.set_defaults(func=_cmd_submit)

    p_wrk = sub.add_parser("worker", help="Run the background Postgres job worker")
    p_wrk.add_argument("--work-dir", type=Path, default=Path("/tmp/fsdw-worker"))
    p_wrk.add_argument("--poll", type=float, default=2.0)
    p_wrk.add_argument("--once", action="store_true", help="Process at most one job and exit")
    p_wrk.set_defaults(func=_cmd_worker)
