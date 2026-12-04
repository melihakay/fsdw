"""FSD Workbench Web UI and REST API (`fsdw ui`).

Works in two modes:
  - `--store fs` (default): zero-service local mode over `./runs` (`FilesystemStore`)
  - `--store platform`: self-hosted Phase 3 mode over Postgres 16 + SeaweedFS S3 (`PlatformStore`)

Views & endpoints:
  - GET  /                    Dashboard (Vehicle vs Sim runs, Benchmarks, Sim-vs-Real, Live Rerun)
  - GET  /runs/{id}/view      Run Detail page with embedded Rerun 3D Web Viewer iframe
  - GET  /live                Embedded Live Rerun gRPC streaming viewer
  - GET  /compare             Stack Version Comparison with inline SVG charts
  - GET  /benchmarks/view     Benchmark Suite Leaderboard
  - GET  /simreal             Sim-vs-Real comparison index
  - GET  /simreal/{id}        Sim-vs-Real detail with circularity warning & shift SVG chart
  - GET  /runs                JSON list/filter runs (?source=&track=&discipline=&stack=)
  - GET  /runs/{id}           JSON metadata + metrics
  - GET  /runs/{id}/report    Static HTML report
  - GET  /runs/{id}/run.rrd   Lazy-cached Rerun 3D recording (CORS + HTTP 206 Range; alias: /rrd)
  - GET  /runs/{id}/run.mcap  Canonical zstd MCAP stream (CORS + HTTP 206 Range; alias: /mcap)
  - GET  /benchmarks          JSON benchmark suites
  - GET  /api/compare         JSON version comparison payload
  - GET  /api/simreal         JSON list of Sim-vs-Real reports
  - GET  /api/simreal/{id}    JSON single Sim-vs-Real report
  - GET  /api/jobs            JSON list of background jobs
  - POST /api/jobs            Enqueue a job (sim_run, benchmark, simreal, replay)
  - GET  /api/jobs/{id}       JSON single job status
"""

from __future__ import annotations

import html
import json
import math
import urllib.parse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import yaml

from fsdw.platform.store import FilesystemStore, RunStore, create_store
from fsdw.trackgen import validate_track

REPO_ROOT = Path(__file__).resolve().parents[2]


# Backward-compatible helpers kept for direct callers/tests
def discover_runs(runs_dir: Path) -> dict[str, dict[str, Any]]:
    store = FilesystemStore(runs_dir)
    return {r["run_id"]: r for r in store.list_runs(limit=10_000)}


def discover_benchmarks(runs_dir: Path) -> list[dict[str, Any]]:
    return FilesystemStore(runs_dir).list_benchmarks()


def _track_basic_stats(raw: dict[str, Any]) -> dict[str, Any]:
    cl = raw.get("centerline") or []
    closed = bool(raw.get("closed_loop", False))
    length_m = 0.0
    if len(cl) >= 2:
        pts = [(float(p["x"]), float(p["y"])) for p in cl]
        n = len(pts)
        for i in range(n if closed else n - 1):
            p0, p1 = pts[i], pts[(i + 1) % n]
            length_m += math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    counts: dict[str, int] = {"blue": 0, "yellow": 0, "orange_small": 0, "orange_large": 0}
    for c in raw.get("cones") or []:
        col = str(c.get("color", ""))
        if col in counts:
            counts[col] += 1
    return {
        "length_m": round(length_m, 2),
        "min_radius_m": None,
        "max_straight_m": None,
        "min_width_m": None,
        "max_cone_spacing_m": None,
        "cone_counts": counts,
    }


def discover_tracks(tracks_dirs: list[Path] | None = None) -> dict[str, dict[str, Any]]:
    """Discover canonical & procedural track YAMLs from `tracks/` and `spec/examples/`."""
    dirs = tracks_dirs if tracks_dirs is not None else [REPO_ROOT / "tracks", REPO_ROOT / "spec/examples"]
    found: dict[str, dict[str, Any]] = {}
    for d in dirs:
        if not d.exists():
            continue
        pattern = "track_*.yaml" if d.name == "examples" else "*.yaml"
        for p in sorted(d.glob(pattern)):
            try:
                raw = yaml.safe_load(p.read_text(encoding="utf-8"))
                if not isinstance(raw, dict) or "cones" not in raw or "name" not in raw:
                    continue
            except Exception:
                continue
            name = str(raw["name"])
            if name in found:
                continue
            disc = str(raw.get("discipline", "custom"))
            closed = bool(raw.get("closed_loop", False))
            if closed and disc in ("trackdrive", "autocross", "custom"):
                val = validate_track(raw)
                stats = val["stats"]
            else:
                stats = _track_basic_stats(raw)
                val = {"valid": True, "errors": [], "warnings": [], "stats": stats}
            found[name] = {
                "name": name,
                "discipline": disc,
                "source": str(raw.get("source", "designed")),
                "closed_loop": closed,
                "path": str(p.resolve()),
                "rel_path": str(p.resolve().relative_to(REPO_ROOT)) if p.resolve().is_relative_to(REPO_ROOT) else p.name,
                "cone_count": len(raw.get("cones") or []),
                "stats": stats,
                "validation": val,
                "raw": raw,
            }
    return found


def _render_track_svg(raw: dict[str, Any], *, width: int = 440, height: int = 260) -> str:
    """Render a crisp dark-theme top-down SVG map of cones, centerline, timing line, and start arrow."""
    cones = raw.get("cones") or []
    cl = raw.get("centerline") or []
    sp = raw.get("start_pose") or {}
    tls = raw.get("timing_lines") or []

    xs = [float(c["x"]) for c in cones] + [float(p["x"]) for p in cl]
    ys = [float(c["y"]) for c in cones] + [float(p["y"]) for p in cl]
    if not xs:
        xs, ys = [-10.0, 10.0], [-10.0, 10.0]

    min_x, max_x = min(xs) - 3.5, max(xs) + 3.5
    min_y, max_y = min(ys) - 3.5, max(ys) + 3.5
    span_x = max(1e-3, max_x - min_x)
    span_y = max(1e-3, max_y - min_y)
    pad = 16.0
    scale = min((width - 2 * pad) / span_x, (height - 2 * pad) / span_y)
    ox = pad + ((width - 2 * pad) - span_x * scale) * 0.5
    oy = pad + ((height - 2 * pad) - span_y * scale) * 0.5

    def to_px(x: float, y: float) -> tuple[float, float]:
        # Flip Y so +Y (north/left) points up on screen
        return ox + (x - min_x) * scale, height - (oy + (y - min_y) * scale)

    parts = [
        f'<svg viewBox="0 0 {width} {height}" width="100%" style="display:block;background:#020617;border-radius:8px;border:1px solid #1e293b;">'
    ]

    # Centerline
    if len(cl) >= 2:
        pts_str = " ".join(f"{to_px(float(p['x']), float(p['y']))[0]:.1f},{to_px(float(p['x']), float(p['y']))[1]:.1f}" for p in cl)
        if raw.get("closed_loop"):
            p0x, p0y = to_px(float(cl[0]["x"]), float(cl[0]["y"]))
            pts_str += f" {p0x:.1f},{p0y:.1f}"
        parts.append(
            f'<polyline points="{pts_str}" fill="none" stroke="#475569" stroke-width="1.8" stroke-dasharray="4,3"/>'
        )

    # Timing lines
    for tl in tls:
        x1, y1 = to_px(float(tl["p1"]["x"]), float(tl["p1"]["y"]))
        x2, y2 = to_px(float(tl["p2"]["x"]), float(tl["p2"]["y"]))
        parts.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#f97316" stroke-width="2.5"/>')

    # Cones
    cone_colors = {
        "blue": ("#3b82f6", 2.8),
        "yellow": ("#facc15", 2.8),
        "orange_small": ("#fb923c", 3.0),
        "orange_large": ("#ef4444", 3.8),
    }
    for c in cones:
        px, py = to_px(float(c["x"]), float(c["y"]))
        fill, r = cone_colors.get(str(c.get("color", "")), ("#94a3b8", 2.5))
        parts.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="{r}" fill="{fill}"/>')

    # Start pose arrow
    if "x" in sp and "y" in sp:
        sx, sy = float(sp["x"]), float(sp["y"])
        yaw = float(sp.get("yaw", 0.0))
        tip = to_px(sx + 3.2 * math.cos(yaw), sy + 3.2 * math.sin(yaw))
        left = to_px(sx - 1.2 * math.cos(yaw) - 1.2 * math.sin(yaw), sy - 1.2 * math.sin(yaw) + 1.2 * math.cos(yaw))
        right = to_px(sx - 1.2 * math.cos(yaw) + 1.2 * math.sin(yaw), sy - 1.2 * math.sin(yaw) - 1.2 * math.cos(yaw))
        parts.append(
            f'<polygon points="{tip[0]:.1f},{tip[1]:.1f} {left[0]:.1f},{left[1]:.1f} {right[0]:.1f},{right[1]:.1f}" '
            f'fill="#22c55e" stroke="#052e16" stroke-width="1"/>'
        )

    parts.append("</svg>")
    return "".join(parts)


# ---------------------------------------------------------------------------
# Shared HTML layout & styling (zero external CDN dependencies, tablet-friendly)
# ---------------------------------------------------------------------------

_BASE_CSS = """
  * { box-sizing: border-box; }
  body { font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif; margin: 0; background: #0b1220; color: #e2e8f0; }
  .topbar { display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 12px;
            padding: 12px 24px; background: #0f172a; border-bottom: 1px solid #1e293b; position: sticky; top: 0; z-index: 20; }
  .brand { font-weight: 800; font-size: 16px; color: #f8fafc; letter-spacing: 0.02em; text-decoration: none; }
  .brand span { color: #38bdf8; }
  .nav { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
  .nav a { color: #cbd5e1; text-decoration: none; padding: 6px 11px; border-radius: 6px; font-size: 13px; font-weight: 600; }
  .nav a:hover { background: #1e293b; color: #f8fafc; }
  .nav a.active { background: #0284c7; color: #ffffff; }
  .nav a.live-pill { background: #14532d; color: #86efac; border: 1px solid #166534; }
  .nav a.live-pill:hover { background: #166534; }
  .container { max-width: 1440px; margin: 0 auto; padding: 20px 24px 48px; }
  h1 { margin: 0 0 8px; font-size: 24px; color: #f8fafc; }
  h2 { margin: 0 0 10px; font-size: 17px; color: #f1f5f9; }
  h3 { margin: 0 0 8px; font-size: 15px; color: #cbd5e1; }
  .sub { color: #94a3b8; font-size: 13px; margin: 0 0 16px; }
  .cols { display: grid; grid-template-columns: repeat(auto-fit, minmax(460px, 1fr)); gap: 16px; }
  .kpis { display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 12px; margin: 14px 0; }
  .kpi { background: #111c33; border: 1px solid #1e293b; border-radius: 8px; padding: 12px 14px; }
  .kpi .lbl { font-size: 11px; text-transform: uppercase; letter-spacing: 0.05em; color: #94a3b8; }
  .kpi .val { font-size: 20px; font-weight: 700; color: #f8fafc; margin-top: 4px; }
  .panel { background: #111c33; border-radius: 10px; padding: 16px 18px; border: 1px solid #1e293b; margin-top: 16px; }
  .table-wrap { overflow-x: auto; }
  table { width: 100%; border-collapse: collapse; font-size: 13px; margin-top: 6px; }
  th, td { text-align: left; padding: 9px 8px; border-bottom: 1px solid #1e293b; white-space: nowrap; }
  th { color: #94a3b8; font-weight: 600; font-size: 12px; text-transform: uppercase; letter-spacing: 0.03em; }
  tr:hover td { background: rgba(56, 189, 248, 0.05); }
  a { color: #38bdf8; text-decoration: none; }
  a:hover { text-decoration: underline; }
  .badge { display: inline-block; padding: 2px 7px; border-radius: 4px; font-size: 11px; font-weight: 700; }
  .badge.ok { background: #14532d; color: #86efac; }
  .badge.sim { background: #1e3a5f; color: #7dd3fc; }
  .badge.veh { background: #4c1d95; color: #ddd6fe; }
  .badge.warn { background: #78350f; color: #fde68a; }
  .badge.err { background: #7f1d1d; color: #fca5a5; }
  .btn { display: inline-block; padding: 7px 12px; border-radius: 6px; font-size: 13px; font-weight: 600;
         background: #1e293b; color: #e2e8f0; border: 1px solid #334155; cursor: pointer; text-decoration: none; }
  .btn:hover { background: #334155; text-decoration: none; }
  .btn.primary { background: #0284c7; border-color: #0284c7; color: #fff; }
  .btn.primary:hover { background: #0369a1; }
  .actions { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; margin: 12px 0; }
  .banner-warn { background: #451a03; border: 1px solid #d97706; color: #fde68a; padding: 12px 14px; border-radius: 8px; margin: 14px 0; font-size: 13px; }
  .viewer-shell { position: relative; border-radius: 10px; overflow: hidden; border: 1px solid #334155; background: #020617; }
  .viewer-bar { display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 8px;
                padding: 8px 12px; background: #0f172a; border-bottom: 1px solid #1e293b; font-size: 12px; color: #94a3b8; }
  iframe.rerun-embed { width: 100%; height: 68vh; min-height: 520px; border: 0; display: block; background: #020617; }
  .track-grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(340px, 1fr)); gap: 16px; margin-top: 16px; }
  .track-card { background: #111c33; border: 1px solid #1e293b; border-radius: 10px; padding: 14px; display: flex; flex-direction: column; gap: 10px; transition: border-color 0.15s; }
  .track-card:hover { border-color: #38bdf8; }
  .track-meta { display: flex; flex-wrap: wrap; gap: 8px; font-size: 12px; color: #94a3b8; }
  code { background: #1e293b; padding: 2px 6px; border-radius: 4px; font-size: 12px; }
  pre { background: #020617; border: 1px solid #1e293b; border-radius: 8px; padding: 12px; overflow-x: auto; font-size: 12px; color: #cbd5e1; }
  details summary { cursor: pointer; color: #94a3b8; font-weight: 600; font-size: 13px; }
"""


def _page_shell(title: str, active_nav: str, body_html: str) -> str:
    nav_items = [
        ("/", "home", "Home"),
        ("/tracks", "tracks", "Tracks"),
        ("/compare", "compare", "Compare"),
        ("/benchmarks/view", "benchmarks", "Benchmarks"),
        ("/simreal", "simreal", "Sim vs Real"),
    ]
    nav_links = []
    for href, key, label in nav_items:
        cls = "active" if key == active_nav else ""
        nav_links.append(f'<a href="{href}" class="{cls}">{label}</a>')
    live_cls = "active" if active_nav == "live" else "live-pill"
    nav_links.append(f'<a href="/live" class="{live_cls}">● Live Rerun</a>')

    return f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1"/>
<title>{html.escape(title)} — FSD Workbench</title>
<style>{_BASE_CSS}</style>
</head>
<body>
  <header class="topbar">
    <a class="brand" href="/">FS <span>Workbench</span></a>
    <nav class="nav">{''.join(nav_links)}</nav>
  </header>
  <main class="container">
    {body_html}
  </main>
</body>
</html>
"""


def _rerun_viewer_url(host_url: str, data_url: str, rerun_port: int | None) -> str:
    parsed = urllib.parse.urlparse(host_url)
    hostname = parsed.hostname or "127.0.0.1"
    encoded = urllib.parse.quote(data_url, safe="")
    if rerun_port:
        return f"http://{hostname}:{rerun_port}/?url={encoded}"
    return f"https://app.rerun.io/version/latest/?url={encoded}"


def _audit_badge(meta: dict[str, Any]) -> str:
    audit = meta.get("audit")
    if audit is None:
        return '<span class="badge sim">SIM</span>'
    if audit.get("passed"):
        return '<span class="badge ok">AUDIT PASS</span>'
    return '<span class="badge err">FLAGGED</span>'


def _fmt_num(val: Any, suffix: str = "", digits: int = 3) -> str:
    if isinstance(val, (int, float)):
        return f"{val:.{digits}f}{suffix}"
    return "—"


# ---------------------------------------------------------------------------
# Compare data builder + inline SVG charts
# ---------------------------------------------------------------------------


def build_compare_payload(runs: list[dict[str, Any]], suites: list[dict[str, Any]]) -> dict[str, Any]:
    """Group benchmark suites and individual runs by stack version for comparison."""
    versions: list[dict[str, Any]] = []
    for s in suites:
        st = s.get("stack") or {}
        label = f"{st.get('name', 'fsdw-auto-follow')}@{st.get('git_sha', 'local')}"
        disc_map: dict[str, dict[str, Any]] = {}
        for d in s.get("disciplines", []):
            sm = d.get("summary") or {}
            pc = (d.get("metrics") or {}).get("planning_control") or {}
            disc_map[str(d.get("discipline"))] = {
                "run_id": d.get("run_id"),
                "status": sm.get("status"),
                "corrected_time_s": sm.get("corrected_time"),
                "score": sm.get("score"),
                "cones_hit": sm.get("cones_hit"),
                "off_course": sm.get("off_course_count"),
                "centerline_rmse_m": pc.get("centerline_rmse_m"),
            }
        versions.append(
            {
                "suite_id": s.get("suite_id"),
                "stack": label,
                "dynamics_backend": s.get("dynamics_backend"),
                "rules": s.get("rules"),
                "seed": s.get("seed"),
                "total_score": float(s.get("total_score", 0.0)),
                "disciplines": disc_map,
            }
        )

    # Also summarize standalone runs grouped by (stack, discipline)
    run_groups: dict[str, dict[str, Any]] = {}
    for r in runs:
        meta = r["metadata"]
        st = meta.get("stack") or {}
        scen = meta.get("scenario") or {}
        key = f"{st.get('name', 'unknown')}@{st.get('git_sha', '0000000')}::{scen.get('discipline', 'custom')}"
        m_stack = (r.get("metrics") or {}).get("stack") or {}
        pc = (r.get("metrics") or {}).get("planning_control") or {}
        g = run_groups.setdefault(
            key,
            {
                "stack": f"{st.get('name', 'unknown')}@{st.get('git_sha', '0000000')}",
                "discipline": scen.get("discipline", "custom"),
                "count": 0,
                "best_elapsed_s": None,
                "mean_cl_rmse_m": None,
                "_cl_vals": [],
            },
        )
        g["count"] += 1
        el = m_stack.get("elapsed_time_s")
        if isinstance(el, (int, float)) and el > 0:
            if g["best_elapsed_s"] is None or el < g["best_elapsed_s"]:
                g["best_elapsed_s"] = round(float(el), 3)
        cl = pc.get("centerline_rmse_m")
        if isinstance(cl, (int, float)):
            g["_cl_vals"].append(float(cl))

    summary_groups = []
    for g in run_groups.values():
        vals = g.pop("_cl_vals")
        if vals:
            g["mean_cl_rmse_m"] = round(sum(vals) / len(vals), 4)
        summary_groups.append(g)

    return {"suites": versions, "run_groups": summary_groups}


def _svg_horizontal_bars(
    items: list[tuple[str, float, str]],
    *,
    max_val: float | None = None,
    unit: str = "",
    bar_color: str = "#38bdf8",
) -> str:
    if not items:
        return '<p class="sub">No data points yet.</p>'
    peak = max_val if max_val and max_val > 0 else max((v for _, v, _ in items), default=1.0)
    peak = max(peak, 1e-6)
    row_h = 34
    svg_w = 760
    label_w = 240
    bar_max_w = 420
    svg_h = 16 + len(items) * row_h
    parts = [f'<svg viewBox="0 0 {svg_w} {svg_h}" width="100%" style="max-width:{svg_w}px;display:block">']
    for i, (label, val, extra) in enumerate(items):
        y = 10 + i * row_h
        w = max(2.0, min(bar_max_w, (val / peak) * bar_max_w))
        parts.append(
            f'<text x="{label_w - 10}" y="{y + 16}" text-anchor="end" fill="#cbd5e1" font-size="12" font-family="system-ui">'
            f"{html.escape(label[:34])}</text>"
        )
        parts.append(
            f'<rect x="{label_w}" y="{y + 4}" width="{bar_max_w}" height="18" rx="4" fill="#1e293b"/>'
        )
        parts.append(
            f'<rect x="{label_w}" y="{y + 4}" width="{w:.1f}" height="18" rx="4" fill="{bar_color}"/>'
        )
        parts.append(
            f'<text x="{label_w + w + 8:.1f}" y="{y + 17}" fill="#f8fafc" font-size="12" font-weight="600" font-family="system-ui">'
            f"{val:.2f}{html.escape(unit)} {html.escape(extra)}</text>"
        )
    parts.append("</svg>")
    return "".join(parts)


# ---------------------------------------------------------------------------
# View renderers
# ---------------------------------------------------------------------------


def _render_home(
    runs: list[dict[str, Any]],
    suites: list[dict[str, Any]],
    simreals: list[dict[str, Any]],
    host_url: str,
    rerun_port: int | None,
) -> str:
    def _row(r: dict[str, Any]) -> str:
        meta = r["metadata"]
        m = (r.get("metrics") or {}).get("stack") or {}
        rid_raw = r["run_id"]
        rid = html.escape(rid_raw)
        rid_q = urllib.parse.quote(rid_raw, safe="")
        scen = meta.get("scenario") or {}
        stack = meta.get("stack") or {}
        track_raw_name = str(scen.get("track", "-"))
        track = html.escape(track_raw_name)
        track_cell = (
            f'<a href="/tracks/{urllib.parse.quote(track_raw_name, safe="")}">{track}</a>'
            if track_raw_name != "-"
            else "-"
        )
        disc = html.escape(str(scen.get("discipline", "-")))
        stack_s = html.escape(f"{stack.get('name', '-')}@{stack.get('git_sha', '-')}")
        time_s = _fmt_num(m.get("elapsed_time_s"), " s")
        badge = _audit_badge(meta)
        rrd_url = f"{host_url}/runs/{rid_q}/run.rrd"
        rerun_ext = _rerun_viewer_url(host_url, rrd_url, rerun_port)
        view_link = f'<a href="/runs/{rid_q}/view"><strong><code>{rid}</code></strong></a>'
        report_link = f'<a href="/runs/{rid_q}/report">Report</a>' if r.get("has_report") else "-"
        rerun_link = f'<a href="{rerun_ext}" target="_blank">Rerun 3D</a>' if r.get("has_mcap") else "-"
        mcap_link = f'<a href="/runs/{rid_q}/run.mcap">MCAP</a>' if r.get("has_mcap") else "-"
        return (
            f"<tr><td>{view_link}</td><td>{track_cell}</td><td>{disc}</td><td><code>{stack_s}</code></td>"
            f"<td>{time_s}</td><td>{badge}</td><td>{report_link} · {rerun_link} · {mcap_link}</td></tr>"
        )

    veh_rows = [_row(r) for r in runs if r["metadata"].get("source") == "vehicle"]
    sim_rows = [_row(r) for r in runs if r["metadata"].get("source") != "vehicle"]

    suite_rows = []
    for s in suites[:10]:
        st = s.get("stack") or {}
        suite_rows.append(
            f"<tr><td><a href=\"/benchmarks/view\"><code>{html.escape(str(s.get('suite_id', '-')))}</code></a></td>"
            f"<td><code>{html.escape(str(st.get('name', 'fsdw-auto-follow')))}@{html.escape(str(st.get('git_sha', '-')))}</code></td>"
            f"<td>{html.escape(str(s.get('dynamics_backend', '-')))}</td>"
            f"<td>{html.escape(str(s.get('rules', '-')))}</td>"
            f"<td>{s.get('seed', '-')}</td>"
            f"<td><strong>{float(s.get('total_score', 0.0)):.2f} pts</strong></td></tr>"
        )

    sr_rows = []
    for sr in simreals[:8]:
        rep_id = str(sr.get("report_id", ""))
        rep_q = urllib.parse.quote(rep_id, safe="")
        tr = sr.get("trajectory") or {}
        warn_badge = (
            '<span class="badge warn">CIRCULAR</span>'
            if sr.get("circular_flags")
            else '<span class="badge ok">LAYOUT</span>'
        )
        sr_rows.append(
            f'<tr><td><a href="/simreal/{rep_q}"><code>{html.escape(rep_id)}</code></a></td>'
            f"<td><code>{html.escape(str(sr.get('vehicle_run_id', '-')))}</code></td>"
            f"<td><code>{html.escape(str(sr.get('twin_run_id', '-')))}</code></td>"
            f"<td>{warn_badge}</td>"
            f"<td>{_fmt_num(tr.get('mean_lateral_deviation_m'), ' m')}</td>"
            f"<td>{_fmt_num(tr.get('speed_profile_rmse_m_s'), ' m/s')}</td></tr>"
        )

    body = f"""
    <h1>FSD Workbench — Runs &amp; Benchmarks</h1>
    <p class="sub">Click any <strong>Run ID</strong> to open full telemetry, metrics, and the embedded Rerun 3D viewer.
       REST API: <a href="/runs">/runs</a> · <a href="/benchmarks">/benchmarks</a> · <a href="/api/compare">/api/compare</a> · <a href="/api/simreal">/api/simreal</a> · <a href="/api/jobs">/api/jobs</a></p>

    <div class="kpis">
      <div class="kpi"><div class="lbl">Total Runs</div><div class="val">{len(runs)}</div></div>
      <div class="kpi"><div class="lbl">Vehicle Runs</div><div class="val">{len(veh_rows)}</div></div>
      <div class="kpi"><div class="lbl">Simulation Runs</div><div class="val">{len(sim_rows)}</div></div>
      <div class="kpi"><div class="lbl">Benchmark Suites</div><div class="val">{len(suites)}</div></div>
      <div class="kpi"><div class="lbl">Sim-vs-Real</div><div class="val">{len(simreals)}</div></div>
    </div>

    <div class="cols">
      <div class="panel">
        <h2>Vehicle Runs ({len(veh_rows)})</h2>
        <div class="table-wrap"><table>
          <thead><tr><th>Run ID</th><th>Track</th><th>Discipline</th><th>Stack</th><th>Time</th><th>Audit</th><th>Quick Links</th></tr></thead>
          <tbody>{''.join(veh_rows) or '<tr><td colspan="7">No uploaded vehicle runs yet (use <code>fsdw upload</code> or <code>fsdw simreal demo</code>)</td></tr>'}</tbody>
        </table></div>
      </div>
      <div class="panel">
        <h2>Simulation Runs ({len(sim_rows)})</h2>
        <div class="table-wrap"><table>
          <thead><tr><th>Run ID</th><th>Track</th><th>Discipline</th><th>Stack</th><th>Time</th><th>Status</th><th>Quick Links</th></tr></thead>
          <tbody>{''.join(sim_rows) or '<tr><td colspan="7">No simulation runs yet (use <code>fsdw run</code> or <code>fsdw bench</code>)</td></tr>'}</tbody>
        </table></div>
      </div>
    </div>

    <div class="cols">
      <div class="panel">
        <h2>Benchmark Suites ({len(suites)})</h2>
        <div class="table-wrap"><table>
          <thead><tr><th>Suite ID</th><th>Stack</th><th>Dynamics</th><th>Rules</th><th>Seed</th><th>Total Score</th></tr></thead>
          <tbody>{''.join(suite_rows) or '<tr><td colspan="6">No benchmark suites yet (use <code>fsdw bench</code>)</td></tr>'}</tbody>
        </table></div>
      </div>
      <div class="panel">
        <h2>Sim-vs-Real Comparisons ({len(simreals)})</h2>
        <div class="table-wrap"><table>
          <thead><tr><th>Report</th><th>Vehicle Run</th><th>Twin Run</th><th>Source</th><th>Mean Lat Dev</th><th>Speed RMSE</th></tr></thead>
          <tbody>{''.join(sr_rows) or '<tr><td colspan="6">No Sim-vs-Real reports yet (use <code>fsdw simreal demo</code>)</td></tr>'}</tbody>
        </table></div>
      </div>
    </div>
    """
    return _page_shell("Dashboard", "home", body)


def _render_run_detail(
    run: dict[str, Any],
    simreals: list[dict[str, Any]],
    host_url: str,
    rerun_port: int | None,
) -> str:
    rid_raw = run["run_id"]
    rid = html.escape(rid_raw)
    rid_q = urllib.parse.quote(rid_raw, safe="")
    meta = run["metadata"]
    metrics = run.get("metrics") or {}
    m_stack = metrics.get("stack") or {}
    m_pc = metrics.get("planning_control") or {}
    m_est = metrics.get("estimation") or {}
    m_laps = metrics.get("laps") or {}
    scen = meta.get("scenario") or {}
    stack = meta.get("stack") or {}
    sim_info = meta.get("simulator") or {}

    source = str(meta.get("source", "sim"))
    src_badge = '<span class="badge veh">VEHICLE</span>' if source == "vehicle" else '<span class="badge sim">SIM</span>'

    # Find linked Sim-vs-Real report & twin/vehicle counterpart
    linked_btns = []
    for sr in simreals:
        rep_id = str(sr.get("report_id", ""))
        rep_q = urllib.parse.quote(rep_id, safe="")
        if sr.get("vehicle_run_id") == rid_raw:
            linked_btns.append(f'<a class="btn" href="/simreal/{rep_q}">Sim-vs-Real Report</a>')
            if sr.get("twin_run_id"):
                tid = str(sr["twin_run_id"])
                linked_btns.append(
                    f'<a class="btn" href="/runs/{urllib.parse.quote(tid, safe="")}/view">Twin Sim: {html.escape(tid)}</a>'
                )
        elif sr.get("twin_run_id") == rid_raw:
            linked_btns.append(f'<a class="btn" href="/simreal/{rep_q}">Sim-vs-Real Report</a>')
            if sr.get("vehicle_run_id"):
                vid = str(sr["vehicle_run_id"])
                linked_btns.append(
                    f'<a class="btn" href="/runs/{urllib.parse.quote(vid, safe="")}/view">Vehicle Run: {html.escape(vid)}</a>'
                )

    rrd_data_url = f"{host_url}/runs/{rid_q}/run.rrd"
    rerun_iframe_src = _rerun_viewer_url(host_url, rrd_data_url, rerun_port)

    audit_html = ""
    audit = meta.get("audit")
    if isinstance(audit, dict) and (audit.get("errors") or audit.get("warnings")):
        items = [f"<li><strong>ERROR:</strong> {html.escape(str(e))}</li>" for e in audit.get("errors", [])]
        items += [f"<li><strong>WARN:</strong> {html.escape(str(w))}</li>" for w in audit.get("warnings", [])]
        audit_html = f'<div class="banner-warn"><strong>Pre-Ingest Audit Notes</strong><ul>{"".join(items)}</ul></div>'

    if run.get("has_mcap"):
        rerun_port_js = str(rerun_port) if rerun_port else "null"
        viewer_block = f"""
        <div class="panel" style="padding:0; overflow:hidden;">
          <div class="viewer-shell" style="border:0;">
            <div class="viewer-bar">
              <span><strong>3D Visualization (Rerun)</strong> — click to lazy-load <code>/runs/{rid}/run.rrd</code> (includes <em>3D Vehicle (Follow)</em> &amp; <em>3D World (Fixed)</em> tabs)</span>
              <div style="display:flex;gap:8px;align-items:center;">
                <button class="btn primary" id="load-vis-btn" type="button" onclick="loadRerunViewer()">Load Visualization</button>
                <button class="btn" id="rerun-fs-btn" type="button" style="display:none;" onclick="toggleRerunFullscreen()">Fullscreen</button>
                <a class="btn" id="rerun-newtab" href="{html.escape(rerun_iframe_src)}" target="_blank">Open in New Tab ↗</a>
              </div>
            </div>
            <div id="rerun-placeholder" style="padding:48px 24px; text-align:center; background:#020617;">
              <p style="margin:0 0 8px; font-size:15px; color:#e2e8f0; font-weight:600;">3D Rerun Viewer is paused until requested</p>
              <p style="margin:0 0 18px; font-size:13px; color:#94a3b8;">Click below to lazily export/stream <code>run.rrd</code> with switchable <strong>3D Vehicle (Follow)</strong> and <strong>3D World (Fixed)</strong> views, LiDAR, cones, and telemetry.</p>
              <button class="btn primary" type="button" onclick="loadRerunViewer()">▶ Load Visualization</button>
            </div>
            <iframe
              id="rerun-frame"
              class="rerun-embed"
              data-src="{html.escape(rerun_iframe_src)}"
              style="display:none;"
              allow="fullscreen"
              allowfullscreen
              title="Rerun 3D Viewer for {rid}">
            </iframe>
          </div>
        </div>
        <script>
        function _computeRerunUrl() {{
          var rerunPort = {rerun_port_js};
          var rrdUrl = window.location.origin + "/runs/{rid_q}/run.rrd";
          var base = rerunPort ? ("http://" + window.location.hostname + ":" + rerunPort + "/") : "https://app.rerun.io/version/latest/";
          return base + "?url=" + encodeURIComponent(rrdUrl);
        }}
        (function() {{
          var target = _computeRerunUrl();
          var frame = document.getElementById("rerun-frame");
          var link = document.getElementById("rerun-newtab");
          if (frame) frame.setAttribute("data-src", target);
          if (link) link.href = target;
        }})();
        function loadRerunViewer() {{
          var frame = document.getElementById("rerun-frame");
          var ph = document.getElementById("rerun-placeholder");
          var btn = document.getElementById("load-vis-btn");
          var fsBtn = document.getElementById("rerun-fs-btn");
          if (!frame) return;
          var target = frame.getAttribute("data-src") || _computeRerunUrl();
          if (frame.getAttribute("src") !== target) {{
            frame.setAttribute("src", target);
          }}
          frame.style.display = "block";
          if (ph) ph.style.display = "none";
          if (btn) {{ btn.textContent = "Reload Visualization"; btn.classList.remove("primary"); }}
          if (fsBtn) fsBtn.style.display = "inline-block";
        }}
        function toggleRerunFullscreen() {{
          var el = document.getElementById("rerun-frame");
          if (!el) return;
          if (el.requestFullscreen) el.requestFullscreen();
          else if (el.webkitRequestFullscreen) el.webkitRequestFullscreen();
        }}
        </script>
        """
    else:
        viewer_block = '<div class="panel"><p class="sub">No MCAP recording available for this run, so Rerun 3D playback is unavailable.</p></div>'

    lap_rows = []
    if isinstance(m_laps, dict):
        exp = m_laps.get("exploration_lap")
        if isinstance(exp, dict):
            lap_rows.append(
                f"<tr><td>Exploration (Lap 1)</td><td>{_fmt_num(exp.get('lap_time_s'), ' s')}</td>"
                f"<td>{exp.get('cones_hit', 0)}</td><td>{exp.get('off_course_count', 0)}</td>"
                f"<td>{_fmt_num(exp.get('penalty_time_s'), ' s')}</td></tr>"
            )
        rl = m_laps.get("racing_laps")
        if isinstance(rl, dict) and rl.get("count", 0) > 0:
            lap_rows.append(
                f"<tr><td>Racing Laps ({rl['count']})</td>"
                f"<td>best {_fmt_num(rl.get('best_time_s'), ' s')} / mean {_fmt_num(rl.get('mean_time_s'), ' s')}</td>"
                f"<td>—</td><td>—</td><td>{_fmt_num(rl.get('total_penalties_s'), ' s')}</td></tr>"
            )

    elapsed = m_stack.get("elapsed_time_s")
    pen = m_stack.get("penalty_time_s", 0.0)
    corrected = (elapsed + pen) if isinstance(elapsed, (int, float)) and isinstance(pen, (int, float)) else None

    body = f"""
    <p class="sub"><a href="/">← Back to Dashboard</a></p>
    <h1>{rid} {src_badge} {_audit_badge(meta)}</h1>
    <p class="sub">
      Track: <strong>{html.escape(str(scen.get('track', '-')))}</strong> ·
      Discipline: <strong>{html.escape(str(scen.get('discipline', '-')))}</strong> ·
      Stack: <code>{html.escape(str(stack.get('name', '-')))}@{html.escape(str(stack.get('git_sha', '-')))}</code> ·
      Dynamics: <code>{html.escape(str(sim_info.get('dynamics', '-')))}</code> ·
      Created: {html.escape(str(meta.get('created_at', '-')))}
    </p>

    <div class="actions">
      {'<a class="btn primary" href="/runs/' + rid_q + '/run.mcap">Download run.mcap</a>' if run.get('has_mcap') else ''}
      {'<a class="btn" href="/runs/' + rid_q + '/run.rrd">Download run.rrd</a>' if run.get('has_mcap') else ''}
      {'<a class="btn" href="/runs/' + rid_q + '/report" target="_blank">Static Report</a>' if run.get('has_report') else ''}
      <a class="btn" href="/runs/{rid_q}" target="_blank">JSON API</a>
      {''.join(linked_btns)}
    </div>

    {audit_html}

    <div class="kpis">
      <div class="kpi"><div class="lbl">Race Status</div><div class="val">{html.escape(str(m_stack.get('status', '—')))}</div></div>
      <div class="kpi"><div class="lbl">Elapsed Time</div><div class="val">{_fmt_num(elapsed, ' s')}</div></div>
      <div class="kpi"><div class="lbl">Corrected Time</div><div class="val">{_fmt_num(corrected, ' s')}</div></div>
      <div class="kpi"><div class="lbl">Cones Hit / OC</div><div class="val">{m_stack.get('cones_hit', 0)} / {m_stack.get('off_course_count', 0)}</div></div>
      <div class="kpi"><div class="lbl">Peak Speed</div><div class="val">{_fmt_num(m_stack.get('peak_speed_m_s'), ' m/s', 2)}</div></div>
      <div class="kpi"><div class="lbl">Centerline RMSE</div><div class="val">{_fmt_num(m_pc.get('centerline_rmse_m'), ' m')}</div></div>
      <div class="kpi"><div class="lbl">Estimation ATE</div><div class="val">{_fmt_num(m_est.get('ate_rmse_m'), ' m')}</div></div>
    </div>

    {viewer_block}

    <div class="cols">
      <div class="panel">
        <h2>Lap Breakdown</h2>
        <div class="table-wrap"><table>
          <thead><tr><th>Segment</th><th>Time</th><th>Cones Hit</th><th>Off-Course</th><th>Penalties</th></tr></thead>
          <tbody>{''.join(lap_rows) or '<tr><td colspan="5">No completed lap records for this run.</td></tr>'}</tbody>
        </table></div>
      </div>
      <div class="panel">
        <h2>Scenario &amp; Environment</h2>
        <div class="table-wrap"><table>
          <tbody>
            <tr><th>Rules</th><td>{html.escape(str(scen.get('rules', '-')))}</td></tr>
            <tr><th>Seed</th><td>{html.escape(str(scen.get('seed', '-')))}</td></tr>
            <tr><th>Drive / Perception</th><td>{html.escape(str(meta.get('drive_mode', '-')))} / {html.escape(str(meta.get('perception_mode', '-')))}</td></tr>
            <tr><th>Recording Profile</th><td><code>{html.escape(str(meta.get('recording', '-')))}</code></td></tr>
            <tr><th>Vehicle Profile</th><td><code>{html.escape(str((meta.get('vehicle_profile') or {}).get('id', '-')))}</code></td></tr>
            <tr><th>ROS 2 Distro / Arch</th><td>{html.escape(str(meta.get('ros_distro', '-')))} / {html.escape(str((meta.get('platform') or {}).get('arch', '-')))}</td></tr>
          </tbody>
        </table></div>
      </div>
    </div>

    <div class="panel">
      <details>
        <summary>Raw Metadata &amp; Metrics JSON</summary>
        <pre>{html.escape(json.dumps({"metadata": meta, "metrics": metrics}, indent=2))}</pre>
      </details>
    </div>
    """
    return _page_shell(f"Run {rid_raw}", "home", body)


def _render_live_view(host_url: str, rerun_port: int | None, rerun_grpc_port: int) -> str:
    parsed = urllib.parse.urlparse(host_url)
    hostname = parsed.hostname or "127.0.0.1"
    grpc_url = f"rerun+http://{hostname}:{rerun_grpc_port}/proxy"
    iframe_src = _rerun_viewer_url(host_url, grpc_url, rerun_port)
    rerun_port_js = str(rerun_port) if rerun_port else "null"
    body = f"""
    <h1>Live Rerun 3D Telemetry Stream</h1>
    <p class="sub">Stream a live simulation directly into this embedded viewer via gRPC proxy <code>{html.escape(grpc_url)}</code>.</p>
    <div class="panel" style="margin-bottom:16px;">
      <h3>Stream from CLI</h3>
      <pre>PYTHONPATH=cli:core/build python3 -m fsdw run --track spec/examples/track_trackdrive.yaml --record-lidar --live-rerun rerun+http://127.0.0.1:{rerun_grpc_port}/proxy --live-pace 0.02</pre>
    </div>
    <div class="panel" style="padding:0; overflow:hidden;">
      <div class="viewer-shell" style="border:0;">
        <div class="viewer-bar">
          <span><strong>Live gRPC Viewer</strong> — listening on port <code>{rerun_grpc_port}</code></span>
          <a class="btn" id="live-newtab" href="{html.escape(iframe_src)}" target="_blank">Open in New Tab ↗</a>
        </div>
        <iframe id="live-frame" class="rerun-embed" src="{html.escape(iframe_src)}" allow="fullscreen" allowfullscreen></iframe>
      </div>
    </div>
    <script>
    (function() {{
      var rerunPort = {rerun_port_js};
      var grpcUrl = "rerun+http://" + window.location.hostname + ":{rerun_grpc_port}/proxy";
      var base = rerunPort ? ("http://" + window.location.hostname + ":" + rerunPort + "/") : "https://app.rerun.io/version/latest/";
      var target = base + "?url=" + encodeURIComponent(grpcUrl);
      var f = document.getElementById("live-frame");
      var a = document.getElementById("live-newtab");
      if (f && f.src !== target) f.src = target;
      if (a) a.href = target;
    }})();
    </script>
    """
    return _page_shell("Live Rerun", "live", body)


def _render_compare_view(compare_data: dict[str, Any]) -> str:
    suites = compare_data["suites"]
    chart_items = [
        (f"{s['stack']} ({s['suite_id']})", float(s["total_score"]), f"[{s.get('dynamics_backend', '-')}]")
        for s in suites
    ]
    score_svg = _svg_horizontal_bars(chart_items, unit=" pts", bar_color="#38bdf8")

    rows = []
    for s in suites:
        discs = s.get("disciplines") or {}

        def _disc_cell(name: str) -> str:
            d = discs.get(name)
            if not d:
                return "—"
            rid = d.get("run_id")
            t_s = _fmt_num(d.get("corrected_time_s"), "s", 2)
            sc = _fmt_num(d.get("score"), "pt", 1)
            cl = _fmt_num(d.get("centerline_rmse_m"), "m", 2)
            cell = f"{t_s} · {sc} (CL {cl})"
            if rid:
                return f'<a href="/runs/{urllib.parse.quote(str(rid), safe="")}/view">{cell}</a>'
            return cell

        rows.append(
            f"<tr><td><code>{html.escape(str(s['suite_id']))}</code></td>"
            f"<td><code>{html.escape(str(s['stack']))}</code></td>"
            f"<td>{html.escape(str(s.get('dynamics_backend', '-')))}</td>"
            f"<td><strong>{float(s['total_score']):.2f} pts</strong></td>"
            f"<td>{_disc_cell('acceleration')}</td>"
            f"<td>{_disc_cell('skidpad')}</td>"
            f"<td>{_disc_cell('trackdrive')}</td></tr>"
        )

    grp_rows = []
    for g in compare_data["run_groups"]:
        grp_rows.append(
            f"<tr><td><code>{html.escape(str(g['stack']))}</code></td>"
            f"<td>{html.escape(str(g['discipline']))}</td>"
            f"<td>{g['count']}</td>"
            f"<td>{_fmt_num(g.get('best_elapsed_s'), ' s')}</td>"
            f"<td>{_fmt_num(g.get('mean_cl_rmse_m'), ' m')}</td></tr>"
        )

    body = f"""
    <h1>Stack Version Comparison</h1>
    <p class="sub">Compare benchmark scores, corrected times, and centerline RMSE across stack versions. JSON: <a href="/api/compare">/api/compare</a></p>

    <div class="panel">
      <h2>Total Benchmark Score by Stack Version</h2>
      {score_svg}
    </div>

    <div class="panel">
      <h2>Per-Discipline Benchmark Breakdown</h2>
      <div class="table-wrap"><table>
        <thead><tr><th>Suite ID</th><th>Stack</th><th>Dynamics</th><th>Total Score</th><th>Acceleration</th><th>Skidpad</th><th>Trackdrive</th></tr></thead>
        <tbody>{''.join(rows) or '<tr><td colspan="7">No benchmark suites recorded yet (run <code>fsdw bench</code>).</td></tr>'}</tbody>
      </table></div>
    </div>

    <div class="panel">
      <h2>All Runs Grouped by Stack &amp; Discipline</h2>
      <div class="table-wrap"><table>
        <thead><tr><th>Stack</th><th>Discipline</th><th>Runs</th><th>Best Elapsed</th><th>Mean Centerline RMSE</th></tr></thead>
        <tbody>{''.join(grp_rows) or '<tr><td colspan="5">No runs recorded yet.</td></tr>'}</tbody>
      </table></div>
    </div>
    """
    return _page_shell("Compare Versions", "compare", body)


def _render_benchmarks_view(suites: list[dict[str, Any]]) -> str:
    rows = []
    for rank, s in enumerate(suites, start=1):
        st = s.get("stack") or {}
        disc_parts = []
        for d in s.get("disciplines", []):
            sm = d.get("summary") or {}
            rid = d.get("run_id")
            txt = f"{d.get('discipline')}: {_fmt_num(sm.get('score'), 'pt', 1)} ({_fmt_num(sm.get('corrected_time'), 's', 2)})"
            if rid:
                disc_parts.append(f'<a href="/runs/{urllib.parse.quote(str(rid), safe="")}/view">{txt}</a>')
            else:
                disc_parts.append(txt)
        rows.append(
            f"<tr><td><strong>#{rank}</strong></td>"
            f"<td><code>{html.escape(str(s.get('suite_id', '-')))}</code></td>"
            f"<td><code>{html.escape(str(st.get('name', 'fsdw-auto-follow')))}@{html.escape(str(st.get('git_sha', '-')))}</code></td>"
            f"<td>{html.escape(str(s.get('dynamics_backend', '-')))}</td>"
            f"<td>{html.escape(str(s.get('rules', '-')))}</td>"
            f"<td>{s.get('seed', '-')}</td>"
            f"<td><strong>{float(s.get('total_score', 0.0)):.2f} pts</strong></td>"
            f"<td>{' · '.join(disc_parts) or '—'}</td></tr>"
        )

    body = f"""
    <h1>Benchmark Leaderboard</h1>
    <p class="sub">Ranked multi-discipline FSG suites. Click any discipline link to inspect its 3D run in Rerun. JSON: <a href="/benchmarks">/benchmarks</a></p>
    <div class="panel">
      <div class="table-wrap"><table>
        <thead><tr><th>Rank</th><th>Suite ID</th><th>Stack</th><th>Dynamics</th><th>Rules</th><th>Seed</th><th>Total Score</th><th>Disciplines</th></tr></thead>
        <tbody>{''.join(rows) or '<tr><td colspan="8">No benchmark suites yet (run <code>fsdw bench</code>).</td></tr>'}</tbody>
      </table></div>
    </div>
    """
    return _page_shell("Benchmarks", "benchmarks", body)


def _render_simreal_list(simreals: list[dict[str, Any]]) -> str:
    rows = []
    for sr in simreals:
        rep_id = str(sr.get("report_id", ""))
        rep_q = urllib.parse.quote(rep_id, safe="")
        tr = sr.get("trajectory") or {}
        shifts = sr.get("shift_statistics") or {}
        max_ks = max((float(v.get("ks_statistic", 0.0)) for v in shifts.values()), default=0.0)
        badge = (
            '<span class="badge warn">SLAM MAP (CIRCULAR)</span>'
            if sr.get("circular_flags")
            else '<span class="badge ok">LAYOUT TWIN</span>'
        )
        rows.append(
            f'<tr><td><a href="/simreal/{rep_q}"><strong><code>{html.escape(rep_id)}</code></strong></a></td>'
            f"<td>{html.escape(str(sr.get('track', '-')))} ({html.escape(str(sr.get('discipline', '-')))})</td>"
            f"<td><code>{html.escape(str(sr.get('vehicle_run_id', '-')))}</code></td>"
            f"<td><code>{html.escape(str(sr.get('twin_run_id', '-')))}</code></td>"
            f"<td>{badge}</td>"
            f"<td>{_fmt_num(tr.get('mean_lateral_deviation_m'), ' m')}</td>"
            f"<td>{_fmt_num(tr.get('speed_profile_rmse_m_s'), ' m/s')}</td>"
            f"<td>{max_ks:.3f}</td></tr>"
        )

    body = f"""
    <h1>Sim-vs-Real Comparisons</h1>
    <p class="sub">Vehicle recordings paired against closed-loop digital twin simulations and open-loop dynamics replay. JSON: <a href="/api/simreal">/api/simreal</a></p>
    <div class="panel">
      <div class="table-wrap"><table>
        <thead><tr><th>Report ID</th><th>Track</th><th>Vehicle Run</th><th>Twin Run</th><th>Twin Source</th><th>Mean Lat Dev</th><th>Speed RMSE</th><th>Max KS</th></tr></thead>
        <tbody>{''.join(rows) or '<tr><td colspan="8">No Sim-vs-Real reports found yet (run <code>fsdw simreal demo</code>).</td></tr>'}</tbody>
      </table></div>
    </div>
    """
    return _page_shell("Sim vs Real", "simreal", body)


def _render_simreal_detail(sr: dict[str, Any]) -> str:
    rep_id = str(sr.get("report_id", "simreal"))
    rep_q = urllib.parse.quote(rep_id, safe="")
    veh_id = str(sr.get("vehicle_run_id", ""))
    twin_id = sr.get("twin_run_id")

    warn_banner = ""
    if sr.get("circular_flags"):
        flags_li = "".join(f"<li>{html.escape(str(f))}</li>" for f in sr["circular_flags"])
        warn_banner = (
            f'<div class="banner-warn"><strong>⚠ Circularity Warning ({html.escape(str(sr.get("twin_source")))}):</strong>'
            f"<ul>{flags_li}</ul></div>"
        )

    sl = sr.get("stack_level") or {}
    sl_rows = []
    for key, label in (
        ("elapsed_time_s", "Elapsed Time (s)"),
        ("corrected_time_s", "Corrected Time (s)"),
        ("best_lap_s", "Best Lap (s)"),
        ("cones_hit", "Cones Hit"),
        ("off_course", "Off-Course Count"),
    ):
        e = sl.get(key) or {}
        sl_rows.append(
            f"<tr><td>{label}</td><td>{html.escape(str(e.get('real', '—')))}</td>"
            f"<td>{html.escape(str(e.get('sim', '—')))}</td>"
            f"<td><strong>{html.escape(str(e.get('delta', '—')))}</strong></td></tr>"
        )

    tr = sr.get("trajectory") or {}
    rp = sr.get("replay") or {}
    shifts = sr.get("shift_statistics") or {}
    shift_rows = []
    ks_chart_items: list[tuple[str, float, str]] = []
    for sig, st in shifts.items():
        ks = float(st.get("ks_statistic", 0.0))
        w1 = float(st.get("wasserstein_1", 0.0))
        ks_chart_items.append((sig, ks, f"(W1={w1:.3f})"))
        shift_rows.append(
            f"<tr><td><code>{html.escape(sig)}</code></td>"
            f"<td>{st.get('real_mean', 0):.3f} ± {st.get('real_std', 0):.3f}</td>"
            f"<td>{st.get('sim_mean', 0):.3f} ± {st.get('sim_std', 0):.3f}</td>"
            f"<td><strong>{ks:.3f}</strong></td>"
            f"<td>{w1:.3f}</td></tr>"
        )

    ks_svg = _svg_horizontal_bars(ks_chart_items, max_val=1.0, unit="", bar_color="#f59e0b")

    links = [
        f'<a class="btn primary" href="/runs/{urllib.parse.quote(veh_id, safe="")}/view">Inspect Vehicle Run ({html.escape(veh_id)})</a>'
    ]
    if twin_id:
        links.append(
            f'<a class="btn" href="/runs/{urllib.parse.quote(str(twin_id), safe="")}/view">Inspect Twin Sim ({html.escape(str(twin_id))})</a>'
        )
    links.append(f'<a class="btn" href="/api/simreal/{rep_q}" target="_blank">JSON API</a>')

    body = f"""
    <p class="sub"><a href="/simreal">← Back to Sim vs Real</a></p>
    <h1>Sim vs Real: {html.escape(rep_id)}</h1>
    <p class="sub">Track: <strong>{html.escape(str(sr.get('track', '-')))}</strong> ({html.escape(str(sr.get('discipline', '-')))}) · Twin Source: <code>{html.escape(str(sr.get('twin_source', '-')))}</code></p>
    <div class="actions">{''.join(links)}</div>
    {warn_banner}

    <div class="kpis">
      <div class="kpi"><div class="lbl">Mean Lateral Dev</div><div class="val">{_fmt_num(tr.get('mean_lateral_deviation_m'), ' m')}</div></div>
      <div class="kpi"><div class="lbl">Max Lateral Dev</div><div class="val">{_fmt_num(tr.get('max_lateral_deviation_m'), ' m')}</div></div>
      <div class="kpi"><div class="lbl">Speed Profile RMSE</div><div class="val">{_fmt_num(tr.get('speed_profile_rmse_m_s'), ' m/s')}</div></div>
      <div class="kpi"><div class="lbl">Open-Loop Pos RMSE</div><div class="val">{_fmt_num(rp.get('position_rmse_m'), ' m')}</div></div>
      <div class="kpi"><div class="lbl">Open-Loop Vx RMSE</div><div class="val">{_fmt_num(rp.get('vx_rmse_m_s'), ' m/s')}</div></div>
    </div>

    <div class="cols">
      <div class="panel">
        <h2>Stack-Level Deltas (Real − Sim)</h2>
        <div class="table-wrap"><table>
          <thead><tr><th>Metric</th><th>Real</th><th>Twin Sim</th><th>Delta</th></tr></thead>
          <tbody>{''.join(sl_rows)}</tbody>
        </table></div>
      </div>
      <div class="panel">
        <h2>Distribution Shift (KS Statistic &amp; 1-Wasserstein)</h2>
        {ks_svg}
      </div>
    </div>

    <div class="panel">
      <h2>Signal Distribution Shift Table</h2>
      <div class="table-wrap"><table>
        <thead><tr><th>Signal</th><th>Real (mean ± std)</th><th>Sim (mean ± std)</th><th>KS Statistic</th><th>Wasserstein-1</th></tr></thead>
        <tbody>{''.join(shift_rows) or '<tr><td colspan="5">No signal shift data available.</td></tr>'}</tbody>
      </table></div>
    </div>
    """
    return _page_shell(f"Sim vs Real {rep_id}", "simreal", body)


def _render_tracks_gallery(
    tracks: dict[str, dict[str, Any]],
    runs: list[dict[str, Any]],
    discipline_filter: str | None = None,
) -> str:
    run_counts: dict[str, int] = {}
    for r in runs:
        tname = str((r["metadata"].get("scenario") or {}).get("track", ""))
        if tname:
            run_counts[tname] = run_counts.get(tname, 0) + 1

    disciplines = sorted({t["discipline"] for t in tracks.values()})
    filter_pills = [
        f'<a class="btn {"primary" if not discipline_filter else ""}" href="/tracks">All ({len(tracks)})</a>'
    ]
    for d in disciplines:
        cnt = sum(1 for t in tracks.values() if t["discipline"] == d)
        cls = "primary" if discipline_filter == d else ""
        filter_pills.append(
            f'<a class="btn {cls}" href="/tracks?discipline={urllib.parse.quote(d, safe="")}">{html.escape(d.title())} ({cnt})</a>'
        )

    cards = []
    for name, tr in sorted(tracks.items()):
        if discipline_filter and tr["discipline"] != discipline_filter:
            continue
        name_q = urllib.parse.quote(name, safe="")
        st = tr["stats"]
        val_badge = (
            '<span class="badge ok">FSG VALID</span>'
            if tr["validation"]["valid"]
            else '<span class="badge warn">CHECK RULES</span>'
        )
        svg = _render_track_svg(tr["raw"], width=420, height=230)
        rc = run_counts.get(name, 0)
        min_r = f"{st['min_radius_m']} m" if st.get("min_radius_m") is not None else "—"
        max_st = f"{st['max_straight_m']} m" if st.get("max_straight_m") is not None else "—"
        cards.append(
            f"""
            <div class="track-card">
              <div style="display:flex;justify-content:space-between;align-items:center;gap:8px;">
                <a href="/tracks/{name_q}" style="font-size:15px;font-weight:700;"><code>{html.escape(name)}</code></a>
                <div><span class="badge sim">{html.escape(tr['discipline'].upper())}</span> {val_badge}</div>
              </div>
              <a href="/tracks/{name_q}" style="display:block;">{svg}</a>
              <div class="track-meta">
                <span>Length: <strong>{st.get('length_m', '—')} m</strong></span>
                <span>Min R: <strong>{min_r}</strong></span>
                <span>Max Str: <strong>{max_st}</strong></span>
                <span>Cones: <strong>{tr['cone_count']}</strong></span>
                <span>Runs: <strong>{rc}</strong></span>
              </div>
              <div style="display:flex;justify-content:space-between;align-items:center;font-size:12px;">
                <span style="color:#64748b;">{html.escape(tr['rel_path'])}</span>
                <span><a href="/tracks/{name_q}">Inspect →</a> · <a href="/tracks/{name_q}/yaml">YAML</a></span>
              </div>
            </div>
            """
        )

    body = f"""
    <h1>Track Library ({len(cards)})</h1>
    <p class="sub">Browse canonical FSG circuits and procedural Trackdrive layouts. Click any track to inspect geometry, download YAML, or jump into runs executed on it. JSON: <a href="/api/tracks">/api/tracks</a></p>
    <div class="actions">{''.join(filter_pills)}</div>
    <div class="track-grid">{''.join(cards) or '<div class="panel">No tracks found. Generate one with <code>fsdw track generate --seed 11 --out tracks/t.yaml</code>.</div>'}</div>
    """
    return _page_shell("Tracks", "tracks", body)


def _render_track_detail(tr: dict[str, Any], runs: list[dict[str, Any]]) -> str:
    name = tr["name"]
    name_q = urllib.parse.quote(name, safe="")
    st = tr["stats"]
    val = tr["validation"]
    matching_runs = [
        r for r in runs if str((r["metadata"].get("scenario") or {}).get("track", "")) == name
    ]

    run_rows = []
    for r in matching_runs:
        rid_raw = r["run_id"]
        rid_q = urllib.parse.quote(rid_raw, safe="")
        meta = r["metadata"]
        m_st = (r.get("metrics") or {}).get("stack") or {}
        pc = (r.get("metrics") or {}).get("planning_control") or {}
        stack = meta.get("stack") or {}
        run_rows.append(
            f'<tr><td><a href="/runs/{rid_q}/view"><strong><code>{html.escape(rid_raw)}</code></strong></a></td>'
            f"<td><code>{html.escape(str(stack.get('name', '-')))}@{html.escape(str(stack.get('git_sha', '-')))}</code></td>"
            f"<td>{html.escape(str(m_st.get('status', '—')))}</td>"
            f"<td>{_fmt_num(m_st.get('elapsed_time_s'), ' s')}</td>"
            f"<td>{m_st.get('cones_hit', 0)} / {m_st.get('off_course_count', 0)}</td>"
            f"<td>{_fmt_num(pc.get('centerline_rmse_m'), ' m')}</td>"
            f'<td><a href="/runs/{rid_q}/view">Open 3D View →</a></td></tr>'
        )

    svg = _render_track_svg(tr["raw"], width=860, height=460)
    val_badge = (
        '<span class="badge ok">FSG VALID</span>'
        if val["valid"]
        else '<span class="badge warn">VALIDATION WARNINGS</span>'
    )
    cone_counts = st.get("cone_counts") or {}
    cli_snippet = (
        f"PYTHONPATH=cli:core/build python3 -m fsdw run --track {tr['rel_path']} --out runs"
    )

    body = f"""
    <p class="sub"><a href="/tracks">← Back to Track Library</a></p>
    <h1>{html.escape(name)} <span class="badge sim">{html.escape(tr['discipline'].upper())}</span> {val_badge}</h1>
    <p class="sub">File: <code>{html.escape(tr['rel_path'])}</code> · Source: <code>{html.escape(tr['source'])}</code> · Closed loop: <strong>{'Yes' if tr['closed_loop'] else 'No'}</strong></p>

    <div class="actions">
      <a class="btn primary" href="/tracks/{name_q}/yaml">Download YAML</a>
      <a class="btn" href="/api/tracks/{name_q}" target="_blank">JSON API</a>
    </div>

    <div class="kpis">
      <div class="kpi"><div class="lbl">Lap Length</div><div class="val">{_fmt_num(st.get('length_m'), ' m', 1)}</div></div>
      <div class="kpi"><div class="lbl">Min Turn Radius</div><div class="val">{_fmt_num(st.get('min_radius_m'), ' m', 2)}</div></div>
      <div class="kpi"><div class="lbl">Max Straight</div><div class="val">{_fmt_num(st.get('max_straight_m'), ' m', 1)}</div></div>
      <div class="kpi"><div class="lbl">Min Width</div><div class="val">{_fmt_num(st.get('min_width_m'), ' m', 2)}</div></div>
      <div class="kpi"><div class="lbl">Max Cone Spacing</div><div class="val">{_fmt_num(st.get('max_cone_spacing_m'), ' m', 2)}</div></div>
      <div class="kpi"><div class="lbl">Cones (B/Y/O)</div><div class="val">{cone_counts.get('blue', 0)}/{cone_counts.get('yellow', 0)}/{cone_counts.get('orange_large', 0) + cone_counts.get('orange_small', 0)}</div></div>
    </div>

    <div class="panel">
      <h2>Top-Down Track Layout</h2>
      <p class="sub">Blue = left boundary · Yellow = right boundary · Red/Orange = start/finish gate · Green arrow = start pose</p>
      {svg}
    </div>

    <div class="panel">
      <h2>Runs on This Track ({len(matching_runs)})</h2>
      <div class="table-wrap"><table>
        <thead><tr><th>Run ID</th><th>Stack</th><th>Status</th><th>Elapsed</th><th>Cones / OC</th><th>Centerline RMSE</th><th>Inspect</th></tr></thead>
        <tbody>{''.join(run_rows) or '<tr><td colspan="7">No runs recorded on this track yet. Run it with the CLI command below.</td></tr>'}</tbody>
      </table></div>
      <h3 style="margin-top:16px;">Run This Track from CLI</h3>
      <pre>{html.escape(cli_snippet)}</pre>
    </div>
    """
    return _page_shell(f"Track {name}", "tracks", body)


# ---------------------------------------------------------------------------
# HTTP Server
# ---------------------------------------------------------------------------


def create_server(
    runs_dir: Path,
    host: str = "127.0.0.1",
    port: int = 8080,
    rerun_port: int | None = None,
    rerun_grpc_port: int = 9876,
    store: RunStore | None = None,
    tracks_dirs: list[Path] | None = None,
) -> ThreadingHTTPServer:
    active_store: RunStore = store or FilesystemStore(Path(runs_dir).resolve())

    class FsdwHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: object) -> None:  # noqa: A002
            return

        def _host_url(self) -> str:
            host_hdr = self.headers.get("Host", f"{host}:{self.server.server_port}")
            return f"http://{host_hdr}"

        def _send_json(self, payload: Any, status: int = HTTPStatus.OK) -> None:
            data = json.dumps(payload, indent=2).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _send_bytes(
            self,
            data: bytes,
            content_type: str,
            status: int = HTTPStatus.OK,
            head_only: bool = False,
            allow_range: bool = False,
        ) -> None:
            total = len(data)
            range_hdr = self.headers.get("Range") if allow_range else None
            if range_hdr and range_hdr.startswith("bytes="):
                spec = range_hdr[6:].split(",", 1)[0].strip()
                start_s, end_s = spec.split("-", 1)
                start = int(start_s) if start_s else 0
                end = int(end_s) if end_s else total - 1
                end = min(end, total - 1)
                if start <= end < total:
                    chunk = data[start : end + 1]
                    self.send_response(HTTPStatus.PARTIAL_CONTENT)
                    self.send_header("Content-Type", content_type)
                    self.send_header("Access-Control-Allow-Origin", "*")
                    self.send_header(
                        "Access-Control-Expose-Headers", "Content-Length, Content-Range, Accept-Ranges"
                    )
                    self.send_header("Accept-Ranges", "bytes")
                    self.send_header("Content-Range", f"bytes {start}-{end}/{total}")
                    self.send_header("Content-Length", str(len(chunk)))
                    self.end_headers()
                    if not head_only:
                        self.wfile.write(chunk)
                    return

            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Access-Control-Allow-Origin", "*")
            if allow_range:
                self.send_header(
                    "Access-Control-Expose-Headers", "Content-Length, Content-Range, Accept-Ranges"
                )
                self.send_header("Accept-Ranges", "bytes")
            self.send_header("Content-Length", str(total))
            self.end_headers()
            if not head_only:
                self.wfile.write(data)

        def do_OPTIONS(self) -> None:  # noqa: N802
            self.send_response(HTTPStatus.NO_CONTENT)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, HEAD, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Range, Content-Type")
            self.end_headers()

        def do_HEAD(self) -> None:  # noqa: N802
            self._handle_get(head_only=True)

        def do_GET(self) -> None:  # noqa: N802
            self._handle_get(head_only=False)

        def do_POST(self) -> None:  # noqa: N802
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path.rstrip("/") or "/"
            if path in ("/api/jobs", "/jobs"):
                length = int(self.headers.get("Content-Length", "0") or "0")
                raw = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    body = json.loads(raw.decode("utf-8"))
                    kind = str(body.get("kind") or "")
                    if not kind:
                        self._send_json({"error": "Missing required field 'kind'"}, status=HTTPStatus.BAD_REQUEST)
                        return
                    payload = body.get("payload") if isinstance(body.get("payload"), dict) else {
                        k: v for k, v in body.items() if k != "kind"
                    }
                    job = active_store.submit_job(kind, payload)
                    self._send_json(job, status=HTTPStatus.ACCEPTED)
                except Exception as exc:
                    self._send_json({"error": f"Invalid job request: {exc}"}, status=HTTPStatus.BAD_REQUEST)
                return
            self._send_json({"error": "Not found"}, status=HTTPStatus.NOT_FOUND)

        def _handle_get(self, head_only: bool = False) -> None:
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path.rstrip("/") or "/"
            qs = urllib.parse.parse_qs(parsed.query)
            host_url = self._host_url()

            if path == "/":
                runs = active_store.list_runs()
                suites = active_store.list_benchmarks()
                simreals = active_store.list_simreal()
                body = _render_home(runs, suites, simreals, host_url, rerun_port).encode("utf-8")
                self._send_bytes(body, "text/html; charset=utf-8", head_only=head_only)
                return

            if path == "/live":
                body = _render_live_view(host_url, rerun_port, rerun_grpc_port).encode("utf-8")
                self._send_bytes(body, "text/html; charset=utf-8", head_only=head_only)
                return

            if path == "/tracks":
                tracks = discover_tracks(tracks_dirs)
                disc_f = qs.get("discipline", [None])[0]
                body = _render_tracks_gallery(tracks, active_store.list_runs(), discipline_filter=disc_f).encode("utf-8")
                self._send_bytes(body, "text/html; charset=utf-8", head_only=head_only)
                return

            if path == "/api/tracks":
                tracks = discover_tracks(tracks_dirs)
                payload = [
                    {k: v for k, v in tr.items() if k != "raw"}
                    for tr in sorted(tracks.values(), key=lambda x: x["name"])
                ]
                self._send_json(payload)
                return

            if path.startswith("/api/tracks/"):
                tname = urllib.parse.unquote(path.split("/", 3)[3])
                tr = discover_tracks(tracks_dirs).get(tname)
                if tr is None:
                    self._send_json({"error": f"Track '{tname}' not found"}, status=HTTPStatus.NOT_FOUND)
                    return
                self._send_json({k: v for k, v in tr.items() if k != "raw"})
                return

            if path.startswith("/tracks/"):
                parts = [urllib.parse.unquote(p) for p in path.split("/")[2:]]
                tname = parts[0]
                tr = discover_tracks(tracks_dirs).get(tname)
                if tr is None:
                    self._send_json({"error": f"Track '{tname}' not found"}, status=HTTPStatus.NOT_FOUND)
                    return
                if len(parts) == 2 and parts[1] == "yaml":
                    data = Path(tr["path"]).read_bytes()
                    self._send_bytes(data, "text/yaml; charset=utf-8", head_only=head_only)
                    return
                body = _render_track_detail(tr, active_store.list_runs()).encode("utf-8")
                self._send_bytes(body, "text/html; charset=utf-8", head_only=head_only)
                return

            if path == "/compare":
                data = build_compare_payload(active_store.list_runs(), active_store.list_benchmarks())
                body = _render_compare_view(data).encode("utf-8")
                self._send_bytes(body, "text/html; charset=utf-8", head_only=head_only)
                return

            if path == "/api/compare":
                data = build_compare_payload(active_store.list_runs(), active_store.list_benchmarks())
                self._send_json(data)
                return

            if path == "/benchmarks/view":
                body = _render_benchmarks_view(active_store.list_benchmarks()).encode("utf-8")
                self._send_bytes(body, "text/html; charset=utf-8", head_only=head_only)
                return

            if path == "/benchmarks":
                self._send_json(active_store.list_benchmarks())
                return

            if path == "/simreal":
                body = _render_simreal_list(active_store.list_simreal()).encode("utf-8")
                self._send_bytes(body, "text/html; charset=utf-8", head_only=head_only)
                return

            if path == "/api/simreal":
                self._send_json(active_store.list_simreal())
                return

            if path.startswith("/api/simreal/"):
                rep_id = urllib.parse.unquote(path.split("/", 3)[3])
                rep = active_store.get_simreal(rep_id)
                if rep is None:
                    self._send_json({"error": f"SimReal report '{rep_id}' not found"}, status=HTTPStatus.NOT_FOUND)
                    return
                self._send_json(rep)
                return

            if path.startswith("/simreal/"):
                rep_id = urllib.parse.unquote(path.split("/", 2)[2])
                rep = active_store.get_simreal(rep_id)
                if rep is None:
                    self._send_json({"error": f"SimReal report '{rep_id}' not found"}, status=HTTPStatus.NOT_FOUND)
                    return
                body = _render_simreal_detail(rep).encode("utf-8")
                self._send_bytes(body, "text/html; charset=utf-8", head_only=head_only)
                return

            if path in ("/api/jobs", "/jobs"):
                self._send_json(active_store.list_jobs())
                return

            if path.startswith("/api/jobs/"):
                jid = urllib.parse.unquote(path.split("/", 3)[3])
                job = active_store.get_job(jid)
                if job is None:
                    self._send_json({"error": f"Job '{jid}' not found"}, status=HTTPStatus.NOT_FOUND)
                    return
                self._send_json(job)
                return

            if path == "/runs":
                source_f = qs.get("source", [None])[0]
                track_f = qs.get("track", [None])[0]
                disc_f = qs.get("discipline", [None])[0]
                stack_f = qs.get("stack", [None])[0]
                limit_v = int(qs.get("limit", ["200"])[0])
                runs = active_store.list_runs(
                    source=source_f, track=track_f, discipline=disc_f, stack=stack_f, limit=limit_v
                )
                self._send_json([r["metadata"] for r in runs])
                return

            if path.startswith("/runs/"):
                parts = [urllib.parse.unquote(p) for p in path.split("/")[2:]]
                rid = parts[0]
                run = active_store.get_run(rid)
                if run is None:
                    self._send_json({"error": f"Run '{rid}' not found"}, status=HTTPStatus.NOT_FOUND)
                    return
                if len(parts) == 1:
                    self._send_json({"metadata": run["metadata"], "metrics": run["metrics"]})
                    return
                sub = parts[1]
                if sub == "view":
                    body = _render_run_detail(
                        run, active_store.list_simreal(), host_url, rerun_port
                    ).encode("utf-8")
                    self._send_bytes(body, "text/html; charset=utf-8", head_only=head_only)
                    return
                if sub == "report":
                    data = active_store.get_artifact_bytes(rid, "report")
                    if data is not None:
                        self._send_bytes(data, "text/html; charset=utf-8", head_only=head_only)
                        return
                if sub in ("mcap", "run.mcap"):
                    data = active_store.get_artifact_bytes(rid, "mcap")
                    if data is not None:
                        self._send_bytes(
                            data, "application/octet-stream", head_only=head_only, allow_range=True
                        )
                        return
                if sub in ("rrd", "run.rrd"):
                    try:
                        data = active_store.get_artifact_bytes(rid, "rrd")
                    except Exception as exc:
                        self._send_json(
                            {"error": f"Failed to export Rerun .rrd: {exc}"},
                            status=HTTPStatus.INTERNAL_SERVER_ERROR,
                        )
                        return
                    if data is not None:
                        self._send_bytes(
                            data, "application/octet-stream", head_only=head_only, allow_range=True
                        )
                        return

            self._send_json({"error": "Not found"}, status=HTTPStatus.NOT_FOUND)

    return ThreadingHTTPServer((host, port), FsdwHandler)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="FSD Workbench Web UI & API")
    parser.add_argument("--runs", type=Path, default=Path("runs"))
    parser.add_argument("--store", choices=["fs", "platform"], default="fs")
    parser.add_argument("--host", type=str, default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--rerun-port", type=int, default=9090, help="Self-hosted Rerun web viewer port (0 to disable)")
    parser.add_argument("--rerun-grpc-port", type=int, default=9876, help="Self-hosted Rerun gRPC proxy port")
    ns = parser.parse_args()

    store_obj = create_store(ns.store, runs_dir=ns.runs.resolve())
    if ns.store == "platform" and hasattr(store_obj, "init"):
        store_obj.init()  # type: ignore[attr-defined]

    rerun_proc = None
    active_rerun_port = None
    if ns.rerun_port > 0:
        try:
            from fsdw.rerun_viewer import start_rerun_web_viewer

            rerun_proc = start_rerun_web_viewer(
                bind=ns.host, port=ns.rerun_port, grpc_port=ns.rerun_grpc_port
            )
            if rerun_proc is not None:
                active_rerun_port = ns.rerun_port
                print(
                    f"Rerun Web Viewer listening on http://{ns.host}:{ns.rerun_port} "
                    f"(gRPC proxy :{ns.rerun_grpc_port})",
                    flush=True,
                )
        except Exception:
            pass

    srv = create_server(
        ns.runs,
        host=ns.host,
        port=ns.port,
        rerun_port=active_rerun_port,
        rerun_grpc_port=ns.rerun_grpc_port,
        store=store_obj,
    )
    print(
        f"FSD Workbench UI listening on http://{ns.host}:{ns.port} (store={ns.store}, runs={ns.runs.resolve()})",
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
