"""Postgres 16 schema and connection helpers for the FSD Workbench platform store."""

from __future__ import annotations

import os
from typing import Any

SCHEMA_SQL = """
CREATE EXTENSION IF NOT EXISTS pgcrypto;

CREATE TABLE IF NOT EXISTS runs (
    run_id TEXT PRIMARY KEY,
    source TEXT NOT NULL DEFAULT 'sim',
    track TEXT NOT NULL DEFAULT 'unknown',
    discipline TEXT NOT NULL DEFAULT 'custom',
    stack_name TEXT NOT NULL DEFAULT 'fsdw-auto-follow',
    stack_sha TEXT NOT NULL DEFAULT '0000000',
    created_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    metadata JSONB NOT NULL DEFAULT '{}'::jsonb,
    metrics JSONB NOT NULL DEFAULT '{}'::jsonb,
    run_dir TEXT,
    has_report BOOLEAN NOT NULL DEFAULT FALSE,
    has_mcap BOOLEAN NOT NULL DEFAULT FALSE
);

CREATE INDEX IF NOT EXISTS idx_runs_source ON runs (source);
CREATE INDEX IF NOT EXISTS idx_runs_track ON runs (track);
CREATE INDEX IF NOT EXISTS idx_runs_discipline ON runs (discipline);
CREATE INDEX IF NOT EXISTS idx_runs_created_at ON runs (created_at DESC);

CREATE TABLE IF NOT EXISTS artifacts (
    run_id TEXT NOT NULL REFERENCES runs(run_id) ON DELETE CASCADE,
    kind TEXT NOT NULL,
    sha256 TEXT NOT NULL,
    s3_key TEXT NOT NULL,
    size_bytes BIGINT NOT NULL DEFAULT 0,
    created_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    PRIMARY KEY (run_id, kind)
);

CREATE TABLE IF NOT EXISTS benchmarks (
    suite_id TEXT PRIMARY KEY,
    stack_name TEXT NOT NULL DEFAULT 'fsdw-auto-follow',
    stack_sha TEXT NOT NULL DEFAULT '0000000',
    dynamics_backend TEXT NOT NULL DEFAULT 'unknown',
    rules TEXT NOT NULL DEFAULT 'FSG-2026',
    seed INTEGER NOT NULL DEFAULT 7,
    total_score DOUBLE PRECISION NOT NULL DEFAULT 0.0,
    summary JSONB NOT NULL DEFAULT '{}'::jsonb,
    created_at TIMESTAMPTZ NOT NULL DEFAULT now()
);

CREATE INDEX IF NOT EXISTS idx_benchmarks_score ON benchmarks (total_score DESC);

CREATE TABLE IF NOT EXISTS simreal_reports (
    report_id TEXT PRIMARY KEY,
    vehicle_run_id TEXT NOT NULL,
    twin_run_id TEXT,
    twin_source TEXT NOT NULL DEFAULT 'layout',
    track TEXT NOT NULL DEFAULT 'unknown',
    discipline TEXT NOT NULL DEFAULT 'autocross',
    report JSONB NOT NULL DEFAULT '{}'::jsonb,
    created_at TIMESTAMPTZ NOT NULL DEFAULT now()
);

CREATE INDEX IF NOT EXISTS idx_simreal_created_at ON simreal_reports (created_at DESC);

CREATE TABLE IF NOT EXISTS jobs (
    job_id UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    kind TEXT NOT NULL,
    status TEXT NOT NULL DEFAULT 'queued',
    payload JSONB NOT NULL DEFAULT '{}'::jsonb,
    result JSONB,
    error TEXT,
    created_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    started_at TIMESTAMPTZ,
    finished_at TIMESTAMPTZ
);

CREATE INDEX IF NOT EXISTS idx_jobs_status_created ON jobs (status, created_at ASC);
"""


def default_dsn() -> str:
    return os.environ.get("FSDW_DB_DSN", "postgresql://fsdw:fsdw@127.0.0.1:5432/fsdw")


def connect_db(dsn: str | None = None) -> Any:
    """Open a psycopg connection to Postgres."""
    import psycopg  # type: ignore[import-not-found]
    from psycopg.rows import dict_row  # type: ignore[import-not-found]

    return psycopg.connect(dsn or default_dsn(), row_factory=dict_row)


def init_db(dsn: str | None = None) -> None:
    """Apply idempotent platform schema DDL."""
    with connect_db(dsn) as conn:
        with conn.cursor() as cur:
            cur.execute(SCHEMA_SQL)
        conn.commit()
