"""Tests for Phase 3 platform stores (FilesystemStore + live Postgres/SeaweedFS PlatformStore)
and upgraded Web UI views (including embedded Rerun 3D viewer on /runs/{id}/view).
"""

from __future__ import annotations

import json
import os
import threading
import urllib.request
from pathlib import Path

import pytest

from fsdw.bench import run_benchmark_suite
from fsdw.platform.store import FilesystemStore, PlatformStore
from fsdw.platform.worker import process_one_job
from fsdw.runner import REPO_ROOT, run_simulation
from fsdw.simreal import make_synthetic_vehicle_run, run_sim_vs_real
from fsdw.web import create_server


def _get_text(url: str) -> tuple[int, str]:
    with urllib.request.urlopen(url) as resp:
        return resp.status, resp.read().decode("utf-8")


def _get_json(url: str) -> tuple[int, object]:
    status, text = _get_text(url)
    return status, json.loads(text)


def test_filesystem_store_and_upgraded_web_views(tmp_path: Path) -> None:
    # Populate a run, a benchmark suite, and a SLAM-twin Sim-vs-Real comparison (with circular_flags)
    track_accel = REPO_ROOT / "spec/examples/track_acceleration.yaml"
    sim_res = run_simulation(
        track_path=track_accel,
        rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path,
        seed=7,
        run_id="r-ui-accel",
        dynamics_backend="single-track-mf",
    )
    assert Path(sim_res["mcap"]).exists()

    veh_dir = make_synthetic_vehicle_run(
        track_path=track_accel,
        output_dir=tmp_path / "sr-case",
        run_id="v-ui-car",
        seed=21,
        target_speed=12.0,
        max_sim_time_s=10.0,
        include_slam_map=True,
        dynamics_backend="single-track-mf",
    )
    run_sim_vs_real(
        vehicle_run_dir=veh_dir,
        output_dir=tmp_path / "sr-case",
        track_layout=None,  # triggers slam_map + circular_flags warning!
        dynamics_backend="single-track-mf",
        max_sim_time_s=10.0,
        target_speed=13.5,
    )

    run_benchmark_suite(
        rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path,
        seed=7,
        dynamics_backend="single-track-mf",
        suite_id="bench-ui-test",
    )

    store = FilesystemStore(tmp_path)
    assert len(store.list_runs()) >= 4
    assert len(store.list_benchmarks()) == 1
    assert len(store.list_simreal()) == 1

    srv = create_server(tmp_path, host="127.0.0.1", port=0, rerun_port=9090, rerun_grpc_port=9876, store=store)
    port = srv.server_address[1]
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    try:
        base = f"http://127.0.0.1:{port}"

        # 1. Home
        st, body = _get_text(f"{base}/")
        assert st == 200
        assert "/runs/r-ui-accel/view" in body
        assert "/live" in body
        assert "sr-case" in body

        # 2. Run Detail with click-to-load embedded Rerun 3D iframe + linked twin/Sim-vs-Real buttons
        st, detail = _get_text(f"{base}/runs/v-ui-car/view")
        assert st == 200
        assert 'id="load-vis-btn"' in detail
        assert 'id="rerun-frame"' in detail
        assert 'data-src="http://' in detail
        assert 'class="rerun-embed"\n              src=' not in detail
        assert "3D Vehicle (Follow)" in detail
        assert "3D World (Fixed)" in detail
        assert "run.rrd" in detail
        assert "Sim-vs-Real Report" in detail
        assert "v-ui-car-twin" in detail

        # 3. Live Rerun embedded gRPC page
        st, live_html = _get_text(f"{base}/live")
        assert st == 200
        assert "<iframe" in live_html
        assert ":9876/proxy" in live_html

        # 3b. Browsable Tracks gallery, detail, YAML download, and JSON API
        st, tr_html = _get_text(f"{base}/tracks")
        assert st == 200
        assert "fsg-trackdrive-s11" in tr_html
        assert "<svg" in tr_html
        st, tr_detail = _get_text(f"{base}/tracks/fsg-trackdrive-s11")
        assert st == 200
        assert "FSG VALID" in tr_detail
        st, tr_yaml = _get_text(f"{base}/tracks/fsg-trackdrive-s11/yaml")
        assert st == 200
        assert "fsg-trackdrive-s11" in tr_yaml
        st, tr_json = _get_json(f"{base}/api/tracks")
        assert st == 200
        assert any(t["name"] == "fsg-trackdrive-s11" for t in tr_json)  # type: ignore[union-attr]

        # 4. Version Comparison HTML (with inline SVG) + JSON API
        st, cmp_html = _get_text(f"{base}/compare")
        assert st == 200
        assert "<svg" in cmp_html
        assert "bench-ui-test" in cmp_html
        st, cmp_json = _get_json(f"{base}/api/compare")
        assert st == 200
        assert len(cmp_json["suites"]) == 1  # type: ignore[index]

        # 5. Benchmarks Leaderboard HTML
        st, b_html = _get_text(f"{base}/benchmarks/view")
        assert st == 200
        assert "bench-ui-test" in b_html

        # 6. Sim-vs-Real index + detail (must render circularity warning banner!) + JSON API
        st, sr_list = _get_text(f"{base}/simreal")
        assert st == 200
        assert "sr-case" in sr_list
        st, sr_detail = _get_text(f"{base}/simreal/sr-case")
        assert st == 200
        assert "Circularity Warning" in sr_detail
        assert "<svg" in sr_detail
        st, sr_json = _get_json(f"{base}/api/simreal/sr-case")
        assert st == 200
        assert sr_json["twin_source"] == "slam_map"  # type: ignore[index]
        assert len(sr_json["circular_flags"]) >= 1  # type: ignore[index]

        # 7. Jobs API (POST + GET)
        req = urllib.request.Request(
            f"{base}/api/jobs",
            data=json.dumps({"kind": "sim_run", "payload": {"seed": 7}}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req) as resp:
            assert resp.status == 202
            job = json.loads(resp.read().decode("utf-8"))
        assert job["status"] == "queued"
        st, jobs_list = _get_json(f"{base}/api/jobs")
        assert st == 200
        assert any(j["job_id"] == job["job_id"] for j in jobs_list)  # type: ignore[union-attr]
        st, job_one = _get_json(f"{base}/api/jobs/{job['job_id']}")
        assert st == 200
        assert job_one["kind"] == "sim_run"  # type: ignore[index]
    finally:
        srv.shutdown()
        srv.server_close()


@pytest.mark.skipif(
    not os.environ.get("FSDW_TEST_DB_DSN") or not os.environ.get("FSDW_TEST_S3_ENDPOINT"),
    reason="Live Postgres/SeaweedFS integration test requires FSDW_TEST_DB_DSN and FSDW_TEST_S3_ENDPOINT",
)
def test_live_platform_store_postgres_s3_and_worker(tmp_path: Path) -> None:
    pytest.importorskip("psycopg")
    pytest.importorskip("boto3")

    store = PlatformStore(
        dsn=os.environ["FSDW_TEST_DB_DSN"],
        s3_endpoint=os.environ["FSDW_TEST_S3_ENDPOINT"],
        s3_bucket=os.environ.get("FSDW_TEST_S3_BUCKET", "fsdw-test-runs"),
        cache_dir=tmp_path / "cache",
    )
    store.init()

    # Seed one local run and sync it into Postgres + SeaweedFS S3
    run_simulation(
        track_path=REPO_ROOT / "spec/examples/track_acceleration.yaml",
        rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path / "seed_runs",
        seed=7,
        run_id="r-pg-sync-1",
        dynamics_backend="single-track-mf",
    )
    counts = store.sync_runs_dir(tmp_path / "seed_runs")
    assert counts["runs"] >= 1

    rec = store.get_run("r-pg-sync-1")
    assert rec is not None
    mcap_bytes = store.get_artifact_bytes("r-pg-sync-1", "mcap")
    assert mcap_bytes is not None and len(mcap_bytes) > 100

    # Submit a sim_run job and process it via the FOR UPDATE SKIP LOCKED worker
    job = store.submit_job(
        "sim_run",
        {
            "track": "spec/examples/track_acceleration.yaml",
            "dynamics": "single-track-mf",
            "seed": 13,
            "run_id": "r-pg-worker-1",
        },
    )
    outcome = process_one_job(store, tmp_path / "worker_out")
    assert outcome is not None
    assert outcome["status"] == "completed", outcome.get("error")
    done_job = store.get_job(job["job_id"])
    assert done_job is not None and done_job["status"] == "completed"
    assert store.get_run("r-pg-worker-1") is not None

    # Serve directly from PlatformStore
    srv = create_server(tmp_path, host="127.0.0.1", port=0, rerun_port=9090, store=store)
    port = srv.server_address[1]
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    try:
        st, detail = _get_text(f"http://127.0.0.1:{port}/runs/r-pg-worker-1/view")
        assert st == 200
        assert 'id="rerun-frame"' in detail
    finally:
        srv.shutdown()
        srv.server_close()
