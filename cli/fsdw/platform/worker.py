"""Postgres-backed background simulation & benchmark job worker (`fsdw platform worker`)."""

from __future__ import annotations

import time
import traceback
from pathlib import Path
from typing import Any

from fsdw.bench import run_benchmark_suite
from fsdw.platform.store import PlatformStore
from fsdw.runner import REPO_ROOT, run_simulation
from fsdw.simreal import run_sim_vs_real
from fsdw.sysid import open_loop_dynamics_check


def _resolve_repo_path(p: str | None, default: Path) -> Path:
    if not p:
        return default.resolve()
    cand = Path(p)
    if cand.is_absolute():
        return cand
    return (REPO_ROOT / cand).resolve()


def execute_job(store: PlatformStore, job: dict[str, Any], work_dir: Path) -> dict[str, Any]:
    kind = str(job["kind"])
    payload = job.get("payload") or {}
    job_dir = (work_dir / str(job["job_id"])).resolve()
    job_dir.mkdir(parents=True, exist_ok=True)

    rules_p = _resolve_repo_path(payload.get("rules"), REPO_ROOT / "spec/examples/rules_fsg_2026.yaml")
    profile_p = _resolve_repo_path(payload.get("profile"), REPO_ROOT / "spec/examples/vehicle_profile.yaml")

    if kind == "sim_run":
        track_p = _resolve_repo_path(payload.get("track"), REPO_ROOT / "spec/examples/track_acceleration.yaml")
        res = run_simulation(
            track_path=track_p,
            rules_path=rules_p,
            profile_path=profile_p,
            output_dir=job_dir,
            seed=int(payload.get("seed", 7)),
            target_speed=float(payload.get("target_speed", 16.0)),
            max_sim_time_s=float(payload.get("max_time", 60.0)),
            dynamics_backend=payload.get("dynamics"),
            run_id=payload.get("run_id"),
            record_lidar=bool(payload.get("record_lidar", False)),
        )
        run_id = store.upsert_run_from_dir(Path(res["run_dir"]))
        return {"run_id": run_id, "summary": res["summary"]}

    if kind == "benchmark":
        suite = run_benchmark_suite(
            rules_path=rules_p,
            profile_path=profile_p,
            output_dir=job_dir,
            seed=int(payload.get("seed", 7)),
            dynamics_backend=payload.get("dynamics"),
            suite_id=payload.get("suite_id"),
            record_lidar=bool(payload.get("record_lidar", False)),
        )
        store.sync_runs_dir(job_dir)
        return {
            "suite_id": suite["suite_id"],
            "total_score": suite["total_score"],
            "disciplines": [d["discipline"] for d in suite["disciplines"]],
        }

    if kind == "simreal":
        vrun = _resolve_repo_path(payload.get("vehicle_run"), job_dir)
        track_p = _resolve_repo_path(payload.get("track"), REPO_ROOT / "spec/examples/track_trackdrive.yaml") if payload.get("track") else None
        report = run_sim_vs_real(
            vehicle_run_dir=vrun,
            output_dir=job_dir,
            track_layout=track_p,
            rules_path=rules_p,
            profile_path=profile_p,
            dynamics_backend=payload.get("dynamics"),
            seed=int(payload.get("seed", 7)),
            max_sim_time_s=float(payload.get("max_time", 60.0)),
        )
        store.sync_runs_dir(job_dir)
        return {"report_id": job_dir.name, "vehicle_run_id": report["vehicle_run_id"], "twin_run_id": report["twin_run_id"]}

    if kind == "replay":
        mcap_p = _resolve_repo_path(payload.get("mcap"), job_dir)
        return open_loop_dynamics_check(
            mcap_path=mcap_p,
            profile_path=profile_p,
            dynamics_backend=payload.get("dynamics"),
        )

    raise ValueError(f"Unsupported job kind: '{kind}'")


def process_one_job(store: PlatformStore, work_dir: Path) -> dict[str, Any] | None:
    job = store.claim_next_job()
    if job is None:
        return None
    job_id = str(job["job_id"])
    try:
        result = execute_job(store, job, work_dir)
        store.complete_job(job_id, result)
        return {"job_id": job_id, "status": "completed", "result": result}
    except Exception:
        tb = traceback.format_exc()
        store.fail_job(job_id, tb)
        return {"job_id": job_id, "status": "failed", "error": tb}


def run_worker_loop(
    store: PlatformStore,
    work_dir: Path,
    *,
    poll_interval_s: float = 2.0,
    once: bool = False,
) -> int:
    work_dir = Path(work_dir).resolve()
    work_dir.mkdir(parents=True, exist_ok=True)
    processed = 0
    while True:
        res = process_one_job(store, work_dir)
        if res is not None:
            processed += 1
            print(f"[worker] job {res['job_id']} -> {res['status']}", flush=True)
            if once:
                return processed
        else:
            if once:
                return processed
            time.sleep(poll_interval_s)
