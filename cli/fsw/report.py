"""Static self-contained HTML run report generator (Phase 1, zero server/CDN deps)."""

from __future__ import annotations

import html
from pathlib import Path
from typing import Any


def _cone_fill(color: str) -> str:
    return {
        "blue": "#2563eb",
        "yellow": "#eab308",
        "orange_small": "#f97316",
        "orange_large": "#dc2626",
    }.get(color, "#9ca3af")


def render_html_report(
    out_path: Path,
    metadata: dict[str, Any],
    summary: dict[str, Any],
    cones: list[dict[str, Any]],
    trajectory: list[tuple[float, float, float]],
    laps: list[dict[str, Any]],
    events: list[dict[str, Any]],
    metrics: dict[str, Any] | None = None,
) -> None:
    xs = [c["x"] for c in cones] + [p[0] for p in trajectory]
    ys = [c["y"] for c in cones] + [p[1] for p in trajectory]
    if not xs:
        xs, ys = [0.0, 10.0], [0.0, 10.0]

    min_x, max_x = min(xs) - 3.0, max(xs) + 3.0
    min_y, max_y = min(ys) - 3.0, max(ys) + 3.0
    width = max(1e-3, max_x - min_x)
    height = max(1e-3, max_y - min_y)

    svg_w, svg_h = 900.0, 420.0
    scale = min((svg_w - 40.0) / width, (svg_h - 40.0) / height)
    ox = 20.0 + ((svg_w - 40.0) - width * scale) * 0.5
    oy = 20.0 + ((svg_h - 40.0) - height * scale) * 0.5

    def to_svg(x: float, y: float) -> tuple[float, float]:
        sx = ox + (x - min_x) * scale
        sy = svg_h - (oy + (y - min_y) * scale)
        return sx, sy

    poly_pts = " ".join(f"{to_svg(x, y)[0]:.1f},{to_svg(x, y)[1]:.1f}" for x, y, _ in trajectory)

    cone_svg_parts = []
    for c in cones:
        cx, cy = to_svg(c["x"], c["y"])
        r = 5.0 if c["color"] == "orange_large" else 3.5
        fill = _cone_fill(c["color"])
        if c.get("knocked_over"):
            cone_svg_parts.append(
                f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r + 2:.1f}" fill="none" stroke="#ef4444" stroke-width="2"/>'
            )
        cone_svg_parts.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r:.1f}" fill="{fill}"/>')

    lap_rows = "\n".join(
        f"<tr><td>{lap['lap_number']}</td><td>{lap['lap_time']:.3f} s</td>"
        f"<td>{lap['cones_hit']}</td><td>{lap['off_course_count']}</td>"
        f"<td>{lap['penalty_time']:.3f} s</td><td>{'Yes' if lap['valid'] else 'No (unranked)'}</td></tr>"
        for lap in laps
    ) or "<tr><td colspan='6'>No completed laps</td></tr>"

    event_rows = "\n".join(
        f"<tr><td>{ev['time']:.3f} s</td><td>{html.escape(str(ev['type']))}</td>"
        f"<td>{ev['cone_id'] if ev['cone_id'] >= 0 else '-'}</td>"
        f"<td>{ev['penalty_seconds']:.2f} s</td><td>{html.escape(str(ev['details']))}</td></tr>"
        for ev in events
    ) or "<tr><td colspan='5'>No events</td></tr>"

    peak_speed = max((p[2] for p in trajectory), default=0.0)
    run_id = html.escape(metadata["run_id"])
    track_name = html.escape(metadata["scenario"]["track"])
    discipline = html.escape(metadata["scenario"]["discipline"])
    mcap_name = html.escape(Path(metadata["artifacts"]["mcap"]).name)

    metrics_panel = ""
    if metrics:
        pc = metrics.get("planning_control", {})
        est = metrics.get("estimation", {})
        lap_split = metrics.get("laps", {})
        cl_rmse = pc.get("centerline_rmse_m")
        cl_max = pc.get("centerline_max_m")
        cl_rmse_s = f"{cl_rmse:.3f} m" if cl_rmse is not None else "n/a"
        cl_max_s = f"{cl_max:.3f} m" if cl_max is not None else "n/a"
        exp = lap_split.get("exploration_lap")
        rl = lap_split.get("racing_laps", {})
        exp_s = f"{exp['lap_time_s']:.3f} s" if exp else "n/a"
        race_mean_s = f"{rl['mean_time_s']:.3f} s" if rl.get("mean_time_s") is not None else "n/a"
        nees_s = f"{est['nees_mean']:.2f}" if est.get("nees_mean") is not None else "unavailable"
        metrics_panel = f"""
  <div class="panel">
    <h2>Module Metrics</h2>
    <div class="grid">
      <div class="card"><div class="label">Centerline RMSE</div><div class="val">{cl_rmse_s}</div></div>
      <div class="card"><div class="label">Centerline Max Dev</div><div class="val">{cl_max_s}</div></div>
      <div class="card"><div class="label">Lap 1 (Exploration)</div><div class="val">{exp_s}</div></div>
      <div class="card"><div class="label">Racing Laps Mean</div><div class="val">{race_mean_s}</div></div>
      <div class="card"><div class="label">Filter NEES</div><div class="val">{nees_s}</div></div>
    </div>
  </div>"""

    doc = f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<title>FS Workbench Run Report — {run_id}</title>
<style>
  body {{ font-family: system-ui, -apple-system, sans-serif; margin: 24px; background: #0f172a; color: #e2e8f0; }}
  h1, h2 {{ margin: 0 0 12px 0; }}
  .grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(170px, 1fr)); gap: 12px; margin: 16px 0; }}
  .card {{ background: #1e293b; border-radius: 8px; padding: 12px 16px; border: 1px solid #334155; }}
  .label {{ font-size: 12px; color: #94a3b8; text-transform: uppercase; }}
  .val {{ font-size: 22px; font-weight: 700; margin-top: 4px; }}
  .panel {{ background: #1e293b; border-radius: 8px; padding: 16px; border: 1px solid #334155; margin-top: 16px; }}
  table {{ width: 100%; border-collapse: collapse; margin-top: 8px; font-size: 14px; }}
  th, td {{ text-align: left; padding: 8px; border-bottom: 1px solid #334155; }}
  th {{ color: #94a3b8; }}
  svg {{ width: 100%; height: auto; background: #0b1120; border-radius: 6px; }}
  code {{ background: #334155; padding: 2px 6px; border-radius: 4px; }}
</style>
</head>
<body>
  <h1>FS Workbench Run Report — {run_id}</h1>
  <p>Track: <code>{track_name}</code> · Discipline: <code>{discipline}</code> ·
     Mode: <code>{html.escape(metadata['drive_mode'])}</code> / <code>{html.escape(metadata['clock'])}</code> ·
     Seed: <code>{metadata['scenario']['seed']}</code> ·
     MCAP: <code>{mcap_name}</code> (open in Lichtblick)</p>

  <div class="grid">
    <div class="card"><div class="label">Status</div><div class="val">{html.escape(summary['status'])}</div></div>
    <div class="card"><div class="label">Elapsed Time</div><div class="val">{summary['elapsed_time']:.3f} s</div></div>
    <div class="card"><div class="label">Corrected Time</div><div class="val">{summary['corrected_time']:.3f} s</div></div>
    <div class="card"><div class="label">Discipline Score</div><div class="val">{summary['score']:.2f} pts</div></div>
    <div class="card"><div class="label">Cones Hit (DOO)</div><div class="val">{summary['cones_hit']}</div></div>
    <div class="card"><div class="label">Off-Course (OC)</div><div class="val">{summary['off_course_count']}</div></div>
    <div class="card"><div class="label">Peak Speed</div><div class="val">{peak_speed:.2f} m/s</div></div>
    <div class="card"><div class="label">Clean Stop</div><div class="val">{'Yes' if summary['stopped_cleanly'] else 'No'}</div></div>
  </div>

  <div class="panel">
    <h2>Trajectory &amp; Cones</h2>
    <svg viewBox="0 0 {svg_w:.0f} {svg_h:.0f}">
      <polyline points="{poly_pts}" fill="none" stroke="#38bdf8" stroke-width="2.5"/>
      {''.join(cone_svg_parts)}
    </svg>
  </div>
  {metrics_panel}

  <div class="panel">
    <h2>Laps</h2>
    <table>
      <thead><tr><th>Lap</th><th>Time</th><th>Cones Hit</th><th>Off-Course</th><th>Penalties</th><th>Valid</th></tr></thead>
      <tbody>{lap_rows}</tbody>
    </table>
  </div>

  <div class="panel">
    <h2>Race Events</h2>
    <table>
      <thead><tr><th>Sim Time</th><th>Event</th><th>Cone ID</th><th>Penalty</th><th>Details</th></tr></thead>
      <tbody>{event_rows}</tbody>
    </table>
  </div>
</body>
</html>
"""
    out_path.write_text(doc, encoding="utf-8")
