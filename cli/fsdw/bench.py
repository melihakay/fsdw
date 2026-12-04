"""Multi-discipline benchmark suite runner (`fsdw bench`)."""

from __future__ import annotations

import datetime as dt
import html
import json
from pathlib import Path
from typing import Any, Callable

from fsdw.runner import REPO_ROOT, run_simulation

DEFAULT_SUITE: list[dict[str, Any]] = [
    {
        "name": "acceleration",
        "track": "spec/examples/track_acceleration.yaml",
        "target_speed": 22.0,
        "max_lat_accel": 8.0,
        "max_sim_time_s": 30.0,
    },
    {
        "name": "skidpad",
        "track": "spec/examples/track_skidpad.yaml",
        "target_speed": 11.0,
        "max_lat_accel": 7.0,
        "max_sim_time_s": 60.0,
    },
    {
        "name": "trackdrive",
        "track": "spec/examples/track_trackdrive.yaml",
        "target_speed": 13.0,
        "max_lat_accel": 7.5,
        "max_sim_time_s": 300.0,
    },
]


def _render_bench_html(out_path: Path, suite_report: dict[str, Any]) -> None:
    rows = []
    for entry in suite_report["disciplines"]:
        s = entry["summary"]
        m = entry["metrics"]
        cl_rmse = m["planning_control"].get("centerline_rmse_m")
        cl_str = f"{cl_rmse:.3f} m" if cl_rmse is not None else "n/a"
        lap_info = m["laps"]
        exp = lap_info.get("exploration_lap")
        race_best = lap_info.get("racing_laps", {}).get("best_time_s")
        split_str = (
            f"L1: {exp['lap_time_s']:.2f}s / Best: {race_best:.2f}s"
            if exp and race_best is not None
            else f"{s['current_lap']}/{s['total_laps']} laps"
        )
        rows.append(
            f"<tr><td>{html.escape(entry['discipline'])}</td>"
            f"<td>{html.escape(s['status'])}</td>"
            f"<td>{s['elapsed_time']:.3f} s</td>"
            f"<td>{s['penalty_time']:.3f} s</td>"
            f"<td>{s['corrected_time']:.3f} s</td>"
            f"<td>{s['cones_hit']} / {s['off_course_count']}</td>"
            f"<td>{cl_str}</td>"
            f"<td>{html.escape(split_str)}</td>"
            f"<td><strong>{s['score']:.2f}</strong></td></tr>"
        )

    doc = f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<title>FSD Workbench Benchmark Suite — {html.escape(suite_report['suite_id'])}</title>
<style>
  body {{ font-family: system-ui, sans-serif; margin: 24px; background: #0f172a; color: #e2e8f0; }}
  .panel {{ background: #1e293b; border-radius: 8px; padding: 16px; border: 1px solid #334155; margin-top: 16px; }}
  table {{ width: 100%; border-collapse: collapse; margin-top: 8px; font-size: 14px; }}
  th, td {{ text-align: left; padding: 10px 8px; border-bottom: 1px solid #334155; }}
  th {{ color: #94a3b8; }}
  code {{ background: #334155; padding: 2px 6px; border-radius: 4px; }}
</style>
</head>
<body>
  <h1>FSD Workbench Benchmark Suite — {html.escape(suite_report['suite_id'])}</h1>
  <p>Dynamics: <code>{html.escape(suite_report['dynamics_backend'])}</code> ·
     Rules: <code>{html.escape(suite_report['rules'])}</code> ·
     Seed: <code>{suite_report['seed']}</code> ·
     Total Score: <strong>{suite_report['total_score']:.2f} pts</strong></p>
  <div class="panel">
    <table>
      <thead>
        <tr>
          <th>Discipline</th><th>Status</th><th>Raw Time</th><th>Penalties</th>
          <th>Corrected</th><th>DOO / OC</th><th>Centerline RMSE</th><th>Lap Split</th><th>Score</th>
        </tr>
      </thead>
      <tbody>{''.join(rows)}</tbody>
    </table>
  </div>
</body>
</html>
"""
    out_path.write_text(doc, encoding="utf-8")


def run_benchmark_suite(
    rules_path: Path,
    profile_path: Path,
    output_dir: Path,
    seed: int = 7,
    dynamics_backend: str | None = None,
    suite_id: str | None = None,
    stack_name: str | None = None,
    controller: Callable[[Any, Any], tuple[float, float]] | None = None,
    record_lidar: bool = False,
    ecu_link: Any | None = None,
    ecu_dbc: Any | None = None,
) -> dict[str, Any]:
    now_utc = dt.datetime.now(dt.timezone.utc)
    if suite_id is None:
        suite_id = f"bench-{now_utc.strftime('%Y-%m-%d-%H%M%S')}"
    suite_dir = output_dir / suite_id
    suite_dir.mkdir(parents=True, exist_ok=True)

    results: list[dict[str, Any]] = []
    total_score = 0.0
    backend_used = ""
    rules_label = ""
    stack_info: dict[str, str] = {"name": stack_name or "fsdw-auto-follow", "git_sha": "0000000"}

    for item in DEFAULT_SUITE:
        track_p = (REPO_ROOT / item["track"]).resolve()
        suffix = f"-{stack_name}" if stack_name else ""
        run_id = f"r-{now_utc.strftime('%Y-%m-%d')}-{item['name']}{suffix}"
        res = run_simulation(
            track_path=track_p,
            rules_path=rules_path,
            profile_path=profile_path,
            output_dir=suite_dir,
            seed=seed,
            target_speed=float(item["target_speed"]),
            max_lat_accel=float(item["max_lat_accel"]),
            max_sim_time_s=float(item["max_sim_time_s"]),
            run_id=run_id,
            dynamics_backend=dynamics_backend,
            record_lidar=record_lidar,
            stack_name=stack_name,
            controller=controller,
            ecu_link=ecu_link,
            ecu_dbc=ecu_dbc,
        )
        backend_used = res["metadata_obj"]["simulator"]["dynamics"]
        rules_label = res["metadata_obj"]["scenario"]["rules"]
        stack_info = dict(res["metadata_obj"]["stack"])
        total_score += float(res["summary"]["score"])
        results.append(
            {
                "discipline": item["name"],
                "run_id": run_id,
                "run_dir": res["run_dir"],
                "summary": res["summary"],
                "metrics": res["metrics"],
            }
        )

    suite_report = {
        "suite_id": suite_id,
        "created_at": now_utc.strftime("%Y-%m-%dT%H:%M:%SZ"),
        "seed": int(seed),
        "stack": stack_info,
        "dynamics_backend": backend_used,
        "rules": rules_label,
        "total_score": total_score,
        "disciplines": results,
    }
    json_path = suite_dir / "bench_summary.json"
    html_path = suite_dir / "bench_report.html"
    json_path.write_text(json.dumps(suite_report, indent=2) + "\n", encoding="utf-8")
    _render_bench_html(html_path, suite_report)
    suite_report["summary_json"] = str(json_path)
    suite_report["report_html"] = str(html_path)
    return suite_report
