"""Dual-backend RunStore abstraction: zero-service FilesystemStore and Postgres+S3 PlatformStore."""

from __future__ import annotations

import datetime as dt
import hashlib
import json
import os
import tempfile
import uuid
from abc import ABC, abstractmethod
from pathlib import Path
from typing import Any

from fsdw.platform.db import connect_db, default_dsn, init_db


def _now_iso() -> str:
    return dt.datetime.now(dt.timezone.utc).isoformat().replace("+00:00", "Z")


def _parse_run_meta_file(meta_path: Path) -> dict[str, Any] | None:
    try:
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        rid = str(meta["run_id"])
    except Exception:
        return None
    run_dir = meta_path.parent
    metrics_path = run_dir / "metrics.json"
    try:
        metrics = json.loads(metrics_path.read_text(encoding="utf-8")) if metrics_path.exists() else {}
    except Exception:
        metrics = {}
    return {
        "run_id": rid,
        "run_dir": str(run_dir),
        "metadata": meta,
        "metrics": metrics,
        "has_report": (run_dir / "report.html").exists(),
        "has_mcap": (run_dir / "run.mcap").exists(),
    }


def _ensure_rrd_file(run_dir: Path, rrd_path: Path) -> Path:
    mcap_path = run_dir / "run.mcap"
    need_build = not rrd_path.exists()
    if not need_build and mcap_path.exists():
        if mcap_path.stat().st_mtime > rrd_path.stat().st_mtime:
            need_build = True
    if need_build:
        from fsdw.rerun_viewer import export_run_to_rrd

        rrd_path.parent.mkdir(parents=True, exist_ok=True)
        export_run_to_rrd(run_dir, rrd_path)
    return rrd_path


class RunStore(ABC):
    """Unified interface for Web UI, API, and CLI over local filesystem or Postgres+S3."""

    @abstractmethod
    def list_runs(
        self,
        *,
        source: str | None = None,
        track: str | None = None,
        discipline: str | None = None,
        stack: str | None = None,
        limit: int = 200,
    ) -> list[dict[str, Any]]:
        ...

    @abstractmethod
    def get_run(self, run_id: str) -> dict[str, Any] | None:
        ...

    @abstractmethod
    def get_artifact_bytes(self, run_id: str, kind: str) -> bytes | None:
        ...

    @abstractmethod
    def list_benchmarks(self) -> list[dict[str, Any]]:
        ...

    @abstractmethod
    def list_simreal(self) -> list[dict[str, Any]]:
        ...

    @abstractmethod
    def get_simreal(self, report_id: str) -> dict[str, Any] | None:
        ...

    @abstractmethod
    def list_jobs(self, limit: int = 50) -> list[dict[str, Any]]:
        ...

    @abstractmethod
    def submit_job(self, kind: str, payload: dict[str, Any]) -> dict[str, Any]:
        ...

    @abstractmethod
    def get_job(self, job_id: str) -> dict[str, Any] | None:
        ...


class FilesystemStore(RunStore):
    """Zero-dependency local store reading directly from a `runs/` directory."""

    def __init__(self, runs_dir: Path) -> None:
        self.runs_dir = Path(runs_dir).resolve()
        self._jobs_file = self.runs_dir / ".fsdw_jobs.json"

    def _scan_runs(self) -> dict[str, dict[str, Any]]:
        runs: dict[str, dict[str, Any]] = {}
        if not self.runs_dir.exists():
            return runs
        # Support both canonical `metadata.json` and legacy/alternate `run_metadata.json`
        candidates = list(self.runs_dir.rglob("metadata.json")) + list(
            self.runs_dir.rglob("run_metadata.json")
        )
        for meta_path in sorted(candidates, reverse=True):
            rec = _parse_run_meta_file(meta_path)
            if rec is not None and rec["run_id"] not in runs:
                runs[rec["run_id"]] = rec
        return runs

    def list_runs(
        self,
        *,
        source: str | None = None,
        track: str | None = None,
        discipline: str | None = None,
        stack: str | None = None,
        limit: int = 200,
    ) -> list[dict[str, Any]]:
        runs = self._scan_runs()
        out: list[dict[str, Any]] = []
        for r in runs.values():
            meta = r["metadata"]
            if source and meta.get("source") != source:
                continue
            scen = meta.get("scenario") or {}
            if track and scen.get("track") != track:
                continue
            if discipline and scen.get("discipline") != discipline:
                continue
            if stack:
                st = meta.get("stack") or {}
                if stack not in str(st.get("name", "")) and stack not in str(st.get("git_sha", "")):
                    continue
            out.append(r)
        out.sort(key=lambda r: str(r["metadata"].get("created_at", "")), reverse=True)
        return out[:limit]

    def get_run(self, run_id: str) -> dict[str, Any] | None:
        return self._scan_runs().get(run_id)

    def get_artifact_bytes(self, run_id: str, kind: str) -> bytes | None:
        rec = self.get_run(run_id)
        if rec is None or not rec.get("run_dir"):
            return None
        run_dir = Path(rec["run_dir"])
        if kind == "report":
            p = run_dir / "report.html"
            return p.read_bytes() if p.exists() else None
        if kind == "mcap":
            p = run_dir / "run.mcap"
            return p.read_bytes() if p.exists() else None
        if kind == "rrd":
            if not (run_dir / "run.mcap").exists():
                return None
            rrd_p = _ensure_rrd_file(run_dir, run_dir / "run.rrd")
            return rrd_p.read_bytes()
        return None

    def list_benchmarks(self) -> list[dict[str, Any]]:
        suites: list[dict[str, Any]] = []
        if not self.runs_dir.exists():
            return suites
        for p in sorted(self.runs_dir.rglob("bench_summary.json"), reverse=True):
            try:
                suites.append(json.loads(p.read_text(encoding="utf-8")))
            except Exception:
                continue
        suites.sort(key=lambda s: float(s.get("total_score", 0.0)), reverse=True)
        return suites

    def _scan_simreal(self) -> dict[str, dict[str, Any]]:
        reports: dict[str, dict[str, Any]] = {}
        if not self.runs_dir.exists():
            return reports
        for p in sorted(self.runs_dir.rglob("simreal.json"), reverse=True):
            try:
                data = json.loads(p.read_text(encoding="utf-8"))
            except Exception:
                continue
            rid = p.parent.name
            if rid in reports:
                rid = f"{rid}-{data.get('vehicle_run_id', 'cmp')}"
            rec = dict(data)
            rec["report_id"] = rid
            rec["_path"] = str(p)
            reports[rid] = rec
        return reports

    def list_simreal(self) -> list[dict[str, Any]]:
        items = list(self._scan_simreal().values())
        items.sort(key=lambda x: str(x.get("created_at", "")), reverse=True)
        return items

    def get_simreal(self, report_id: str) -> dict[str, Any] | None:
        return self._scan_simreal().get(report_id)

    def _read_jobs(self) -> list[dict[str, Any]]:
        if not self._jobs_file.exists():
            return []
        try:
            return json.loads(self._jobs_file.read_text(encoding="utf-8"))
        except Exception:
            return []

    def _write_jobs(self, jobs: list[dict[str, Any]]) -> None:
        self.runs_dir.mkdir(parents=True, exist_ok=True)
        self._jobs_file.write_text(json.dumps(jobs, indent=2), encoding="utf-8")

    def list_jobs(self, limit: int = 50) -> list[dict[str, Any]]:
        jobs = self._read_jobs()
        jobs.sort(key=lambda j: str(j.get("created_at", "")), reverse=True)
        return jobs[:limit]

    def submit_job(self, kind: str, payload: dict[str, Any]) -> dict[str, Any]:
        jobs = self._read_jobs()
        job = {
            "job_id": str(uuid.uuid4()),
            "kind": str(kind),
            "status": "queued",
            "payload": payload,
            "result": None,
            "error": None,
            "created_at": _now_iso(),
            "started_at": None,
            "finished_at": None,
        }
        jobs.append(job)
        self._write_jobs(jobs)
        return job

    def get_job(self, job_id: str) -> dict[str, Any] | None:
        for j in self._read_jobs():
            if j.get("job_id") == job_id:
                return j
        return None


class PlatformStore(RunStore):
    """Self-hosted Phase 3 store backed by Postgres 16 + SeaweedFS S3."""

    def __init__(
        self,
        dsn: str | None = None,
        s3_endpoint: str | None = None,
        s3_bucket: str | None = None,
        aws_access_key: str | None = None,
        aws_secret_key: str | None = None,
        cache_dir: Path | None = None,
    ) -> None:
        self.dsn = dsn or default_dsn()
        self.s3_endpoint = s3_endpoint or os.environ.get("FSDW_S3_ENDPOINT", "http://127.0.0.1:8333")
        self.s3_bucket = s3_bucket or os.environ.get("FSDW_S3_BUCKET", "fsdw-runs")
        self.aws_access_key = aws_access_key or os.environ.get("AWS_ACCESS_KEY_ID", "fsdw-access-key")
        self.aws_secret_key = aws_secret_key or os.environ.get("AWS_SECRET_ACCESS_KEY", "fsdw-secret-key")
        self.cache_dir = Path(cache_dir or Path(tempfile.gettempdir()) / "fsdw-platform-cache").resolve()
        self.cache_dir.mkdir(parents=True, exist_ok=True)
        self._s3_client: Any = None

    def _s3(self) -> Any:
        if self._s3_client is None:
            import boto3  # type: ignore[import-not-found]
            from botocore.config import Config  # type: ignore[import-not-found]

            self._s3_client = boto3.client(
                "s3",
                endpoint_url=self.s3_endpoint,
                aws_access_key_id=self.aws_access_key,
                aws_secret_access_key=self.aws_secret_key,
                region_name="us-east-1",
                config=Config(s3={"addressing_style": "path"}),
            )
        return self._s3_client

    def init(self) -> None:
        """Initialize Postgres tables and ensure the S3 bucket exists."""
        init_db(self.dsn)
        s3 = self._s3()
        try:
            s3.head_bucket(Bucket=self.s3_bucket)
        except Exception:
            try:
                s3.create_bucket(Bucket=self.s3_bucket)
            except Exception:
                # Bucket may already exist under concurrent init
                pass

    def _upload_file(self, run_id: str, kind: str, path: Path) -> tuple[str, str, int]:
        data = path.read_bytes()
        sha = hashlib.sha256(data).hexdigest()
        s3_key = f"sha256/{sha}/{path.name}"
        s3 = self._s3()
        s3.put_object(Bucket=self.s3_bucket, Key=s3_key, Body=data)
        return sha, s3_key, len(data)

    def upsert_run_from_dir(self, run_dir: Path) -> str:
        """Sync a single local run directory into Postgres and SeaweedFS S3."""
        meta_path = run_dir / "metadata.json"
        if not meta_path.exists():
            meta_path = run_dir / "run_metadata.json"
        rec = _parse_run_meta_file(meta_path)
        if rec is None:
            raise ValueError(f"No readable metadata.json in {run_dir}")

        meta = rec["metadata"]
        metrics = rec["metrics"]
        rid = rec["run_id"]
        scen = meta.get("scenario") or {}
        stack = meta.get("stack") or {}

        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    """
                    INSERT INTO runs (
                        run_id, source, track, discipline, stack_name, stack_sha,
                        created_at, metadata, metrics, run_dir, has_report, has_mcap
                    ) VALUES (
                        %s, %s, %s, %s, %s, %s,
                        COALESCE(%s::timestamptz, now()), %s::jsonb, %s::jsonb, %s, %s, %s
                    )
                    ON CONFLICT (run_id) DO UPDATE SET
                        source = EXCLUDED.source,
                        track = EXCLUDED.track,
                        discipline = EXCLUDED.discipline,
                        stack_name = EXCLUDED.stack_name,
                        stack_sha = EXCLUDED.stack_sha,
                        metadata = EXCLUDED.metadata,
                        metrics = EXCLUDED.metrics,
                        run_dir = EXCLUDED.run_dir,
                        has_report = EXCLUDED.has_report,
                        has_mcap = EXCLUDED.has_mcap
                    """,
                    (
                        rid,
                        str(meta.get("source", "sim")),
                        str(scen.get("track", "unknown")),
                        str(scen.get("discipline", "custom")),
                        str(stack.get("name", "fsdw-auto-follow")),
                        str(stack.get("git_sha", "0000000")),
                        meta.get("created_at"),
                        json.dumps(meta),
                        json.dumps(metrics),
                        str(run_dir.resolve()),
                        rec["has_report"],
                        rec["has_mcap"],
                    ),
                )

                for kind, fname in (("mcap", "run.mcap"), ("report", "report.html"), ("rrd", "run.rrd")):
                    fp = run_dir / fname
                    if fp.exists():
                        sha, s3_key, size_b = self._upload_file(rid, kind, fp)
                        cur.execute(
                            """
                            INSERT INTO artifacts (run_id, kind, sha256, s3_key, size_bytes)
                            VALUES (%s, %s, %s, %s, %s)
                            ON CONFLICT (run_id, kind) DO UPDATE SET
                                sha256 = EXCLUDED.sha256,
                                s3_key = EXCLUDED.s3_key,
                                size_bytes = EXCLUDED.size_bytes
                            """,
                            (rid, kind, sha, s3_key, size_b),
                        )
            conn.commit()
        return rid

    def upsert_benchmark(self, summary: dict[str, Any]) -> str:
        suite_id = str(summary["suite_id"])
        stack = summary.get("stack") or {}
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    """
                    INSERT INTO benchmarks (
                        suite_id, stack_name, stack_sha, dynamics_backend, rules, seed, total_score, summary
                    ) VALUES (%s, %s, %s, %s, %s, %s, %s, %s::jsonb)
                    ON CONFLICT (suite_id) DO UPDATE SET
                        stack_name = EXCLUDED.stack_name,
                        stack_sha = EXCLUDED.stack_sha,
                        dynamics_backend = EXCLUDED.dynamics_backend,
                        rules = EXCLUDED.rules,
                        seed = EXCLUDED.seed,
                        total_score = EXCLUDED.total_score,
                        summary = EXCLUDED.summary
                    """,
                    (
                        suite_id,
                        str(stack.get("name", "fsdw-auto-follow")),
                        str(stack.get("git_sha", "0000000")),
                        str(summary.get("dynamics_backend", "unknown")),
                        str(summary.get("rules", "FSG-2026")),
                        int(summary.get("seed", 7)),
                        float(summary.get("total_score", 0.0)),
                        json.dumps(summary),
                    ),
                )
            conn.commit()
        return suite_id

    def upsert_simreal(self, report_id: str, report: dict[str, Any]) -> str:
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    """
                    INSERT INTO simreal_reports (
                        report_id, vehicle_run_id, twin_run_id, twin_source, track, discipline, report
                    ) VALUES (%s, %s, %s, %s, %s, %s, %s::jsonb)
                    ON CONFLICT (report_id) DO UPDATE SET
                        vehicle_run_id = EXCLUDED.vehicle_run_id,
                        twin_run_id = EXCLUDED.twin_run_id,
                        twin_source = EXCLUDED.twin_source,
                        track = EXCLUDED.track,
                        discipline = EXCLUDED.discipline,
                        report = EXCLUDED.report
                    """,
                    (
                        report_id,
                        str(report.get("vehicle_run_id", "")),
                        report.get("twin_run_id"),
                        str(report.get("twin_source", "layout")),
                        str(report.get("track", "unknown")),
                        str(report.get("discipline", "autocross")),
                        json.dumps(report),
                    ),
                )
            conn.commit()
        return report_id

    def sync_runs_dir(self, runs_dir: Path) -> dict[str, int]:
        """Bulk-sync all local runs, benchmarks, and simreal reports into Postgres + S3."""
        fs = FilesystemStore(runs_dir)
        n_runs = 0
        for r in fs.list_runs(limit=10_000):
            if r.get("run_dir"):
                self.upsert_run_from_dir(Path(r["run_dir"]))
                n_runs += 1
        n_bench = 0
        for b in fs.list_benchmarks():
            if "suite_id" in b:
                self.upsert_benchmark(b)
                n_bench += 1
        n_sr = 0
        for sr in fs.list_simreal():
            rid = sr["report_id"]
            clean = {k: v for k, v in sr.items() if k not in ("report_id", "_path")}
            self.upsert_simreal(rid, clean)
            n_sr += 1
        return {"runs": n_runs, "benchmarks": n_bench, "simreal": n_sr}

    def list_runs(
        self,
        *,
        source: str | None = None,
        track: str | None = None,
        discipline: str | None = None,
        stack: str | None = None,
        limit: int = 200,
    ) -> list[dict[str, Any]]:
        clauses = []
        params: list[Any] = []
        if source:
            clauses.append("source = %s")
            params.append(source)
        if track:
            clauses.append("track = %s")
            params.append(track)
        if discipline:
            clauses.append("discipline = %s")
            params.append(discipline)
        if stack:
            clauses.append("(stack_name ILIKE %s OR stack_sha ILIKE %s)")
            params.extend([f"%{stack}%", f"%{stack}%"])
        where = f"WHERE {' AND '.join(clauses)}" if clauses else ""
        params.append(int(limit))
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    f"""
                    SELECT run_id, run_dir, metadata, metrics, has_report, has_mcap
                    FROM runs
                    {where}
                    ORDER BY created_at DESC
                    LIMIT %s
                    """,
                    params,
                )
                return [dict(row) for row in cur.fetchall()]

    def get_run(self, run_id: str) -> dict[str, Any] | None:
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    """
                    SELECT run_id, run_dir, metadata, metrics, has_report, has_mcap
                    FROM runs WHERE run_id = %s
                    """,
                    (run_id,),
                )
                row = cur.fetchone()
                return dict(row) if row else None

    def _get_s3_object(self, run_id: str, kind: str) -> bytes | None:
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    "SELECT s3_key FROM artifacts WHERE run_id = %s AND kind = %s",
                    (run_id, kind),
                )
                row = cur.fetchone()
        if not row:
            return None
        resp = self._s3().get_object(Bucket=self.s3_bucket, Key=row["s3_key"])
        return bytes(resp["Body"].read())

    def get_artifact_bytes(self, run_id: str, kind: str) -> bytes | None:
        # 1. Try direct S3 lookup first
        data = self._get_s3_object(run_id, kind)
        if data is not None:
            return data

        rec = self.get_run(run_id)
        if rec is None:
            return None

        # 2. Local run_dir fallback (useful when web shares volume with runs/)
        run_dir_str = rec.get("run_dir")
        if run_dir_str and Path(run_dir_str).exists():
            run_dir = Path(run_dir_str)
            if kind == "report" and (run_dir / "report.html").exists():
                return (run_dir / "report.html").read_bytes()
            if kind == "mcap" and (run_dir / "run.mcap").exists():
                return (run_dir / "run.mcap").read_bytes()
            if kind == "rrd" and (run_dir / "run.mcap").exists():
                rrd_p = _ensure_rrd_file(run_dir, run_dir / "run.rrd")
                return rrd_p.read_bytes()

        # 3. Lazy RRD build from S3 MCAP into cache_dir
        if kind == "rrd":
            mcap_bytes = self._get_s3_object(run_id, "mcap")
            if mcap_bytes is None:
                return None
            stage = self.cache_dir / run_id
            stage.mkdir(parents=True, exist_ok=True)
            (stage / "run.mcap").write_bytes(mcap_bytes)
            (stage / "metadata.json").write_text(json.dumps(rec["metadata"]), encoding="utf-8")
            rrd_p = _ensure_rrd_file(stage, stage / "run.rrd")
            return rrd_p.read_bytes()

        return None

    def list_benchmarks(self) -> list[dict[str, Any]]:
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute("SELECT summary FROM benchmarks ORDER BY total_score DESC, created_at DESC")
                return [dict(row["summary"]) for row in cur.fetchall()]

    def list_simreal(self) -> list[dict[str, Any]]:
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    "SELECT report_id, report FROM simreal_reports ORDER BY created_at DESC"
                )
                out = []
                for row in cur.fetchall():
                    item = dict(row["report"])
                    item["report_id"] = row["report_id"]
                    out.append(item)
                return out

    def get_simreal(self, report_id: str) -> dict[str, Any] | None:
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    "SELECT report_id, report FROM simreal_reports WHERE report_id = %s",
                    (report_id,),
                )
                row = cur.fetchone()
                if not row:
                    return None
                item = dict(row["report"])
                item["report_id"] = row["report_id"]
                return item

    def _serialize_job(self, row: dict[str, Any]) -> dict[str, Any]:
        return {
            "job_id": str(row["job_id"]),
            "kind": row["kind"],
            "status": row["status"],
            "payload": row["payload"] or {},
            "result": row["result"],
            "error": row["error"],
            "created_at": row["created_at"].isoformat() if row.get("created_at") else None,
            "started_at": row["started_at"].isoformat() if row.get("started_at") else None,
            "finished_at": row["finished_at"].isoformat() if row.get("finished_at") else None,
        }

    def list_jobs(self, limit: int = 50) -> list[dict[str, Any]]:
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    "SELECT * FROM jobs ORDER BY created_at DESC LIMIT %s",
                    (int(limit),),
                )
                return [self._serialize_job(dict(r)) for r in cur.fetchall()]

    def submit_job(self, kind: str, payload: dict[str, Any]) -> dict[str, Any]:
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    """
                    INSERT INTO jobs (kind, status, payload)
                    VALUES (%s, 'queued', %s::jsonb)
                    RETURNING *
                    """,
                    (str(kind), json.dumps(payload)),
                )
                row = dict(cur.fetchone())
            conn.commit()
        return self._serialize_job(row)

    def get_job(self, job_id: str) -> dict[str, Any] | None:
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute("SELECT * FROM jobs WHERE job_id = %s::uuid", (job_id,))
                row = cur.fetchone()
                return self._serialize_job(dict(row)) if row else None

    def claim_next_job(self) -> dict[str, Any] | None:
        """Atomically claim one queued job using Postgres FOR UPDATE SKIP LOCKED."""
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    """
                    SELECT job_id FROM jobs
                    WHERE status = 'queued'
                    ORDER BY created_at ASC
                    FOR UPDATE SKIP LOCKED
                    LIMIT 1
                    """
                )
                row = cur.fetchone()
                if not row:
                    return None
                cur.execute(
                    """
                    UPDATE jobs
                    SET status = 'running', started_at = now()
                    WHERE job_id = %s
                    RETURNING *
                    """,
                    (row["job_id"],),
                )
                claimed = dict(cur.fetchone())
            conn.commit()
        return self._serialize_job(claimed)

    def complete_job(self, job_id: str, result: dict[str, Any]) -> None:
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    """
                    UPDATE jobs
                    SET status = 'completed', result = %s::jsonb, finished_at = now()
                    WHERE job_id = %s::uuid
                    """,
                    (json.dumps(result), job_id),
                )
            conn.commit()

    def fail_job(self, job_id: str, error: str) -> None:
        with connect_db(self.dsn) as conn:
            with conn.cursor() as cur:
                cur.execute(
                    """
                    UPDATE jobs
                    SET status = 'failed', error = %s, finished_at = now()
                    WHERE job_id = %s::uuid
                    """,
                    (error[:4000], job_id),
                )
            conn.commit()


def create_store(kind: str = "fs", runs_dir: Path | None = None) -> RunStore:
    if kind == "platform":
        return PlatformStore()
    return FilesystemStore(runs_dir or Path("runs"))
