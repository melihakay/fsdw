"""Lightweight local Web UI and REST API over the `runs/` directory (`fsw ui`).

Zero external database or Node dependencies (< 20 MB RAM):
  - GET /                   Dashboard (Vehicle vs Sim runs side-by-side + Benchmarks)
  - GET /runs               List/filter runs (?source=&track=&discipline=)
  - GET /runs/{id}          Run metadata + metrics JSON
  - GET /runs/{id}/report   Embedded static HTML run report
  - GET /runs/{id}/mcap     Download/stream run.mcap (CORS-enabled for Lichtblick)
  - GET /benchmarks         List local benchmark suites
"""

from __future__ import annotations

import html
import json
import urllib.parse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any


def discover_runs(runs_dir: Path) -> dict[str, dict[str, Any]]:
    runs: dict[str, dict[str, Any]] = {}
    if not runs_dir.exists():
        return runs
    for meta_path in sorted(runs_dir.rglob("metadata.json"), reverse=True):
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            rid = str(meta["run_id"])
        except Exception:
            continue
        run_dir = meta_path.parent
        metrics_path = run_dir / "metrics.json"
        metrics = json.loads(metrics_path.read_text(encoding="utf-8")) if metrics_path.exists() else {}
        runs[rid] = {
            "run_id": rid,
            "run_dir": str(run_dir),
            "metadata": meta,
            "metrics": metrics,
            "has_report": (run_dir / "report.html").exists(),
            "has_mcap": (run_dir / "run.mcap").exists(),
        }
    return runs


def discover_benchmarks(runs_dir: Path) -> list[dict[str, Any]]:
    suites: list[dict[str, Any]] = []
    if not runs_dir.exists():
        return suites
    for p in sorted(runs_dir.rglob("bench_summary.json"), reverse=True):
        try:
            suites.append(json.loads(p.read_text(encoding="utf-8")))
        except Exception:
            continue
    return suites


def _render_dashboard(runs: dict[str, dict[str, Any]], suites: list[dict[str, Any]], host_url: str) -> str:
    def _row(r: dict[str, Any]) -> str:
        meta = r["metadata"]
        m = r["metrics"].get("stack", {})
        audit = meta.get("audit")
        if audit is None:
            badge = '<span class="badge ok">SIM</span>'
        elif audit.get("passed"):
            badge = '<span class="badge ok">AUDIT PASS</span>'
        else:
            badge = '<span class="badge warn">FLAGGED</span>'
        rid = html.escape(r["run_id"])
        track = html.escape(meta.get("scenario", {}).get("track", "-"))
        disc = html.escape(meta.get("scenario", {}).get("discipline", "-"))
        elapsed = m.get("elapsed_time_s")
        time_s = f"{elapsed:.3f} s" if isinstance(elapsed, (int, float)) else "-"
        report_link = f'<a href="/runs/{rid}/report">Report</a>' if r["has_report"] else "-"
        mcap_url = urllib.parse.quote(f"{host_url}/runs/{rid}/mcap", safe="")
        lb_link = (
            f'<a href="https://lichtblick-suite.github.io/lichtblick/?ds=remote-file&ds.url={mcap_url}" target="_blank">Lichtblick</a>'
            if r["has_mcap"]
            else "-"
        )
        return (
            f"<tr><td><code>{rid}</code></td><td>{track}</td><td>{disc}</td>"
            f"<td>{time_s}</td><td>{badge}</td><td>{report_link} · {lb_link}</td></tr>"
        )

    veh_rows = [_row(r) for r in runs.values() if r["metadata"].get("source") == "vehicle"]
    sim_rows = [_row(r) for r in runs.values() if r["metadata"].get("source") != "vehicle"]

    suite_rows = []
    for s in suites:
        suite_rows.append(
            f"<tr><td><code>{html.escape(str(s.get('suite_id', '-')))}</code></td>"
            f"<td>{html.escape(str(s.get('dynamics_backend', '-')))}</td>"
            f"<td>{html.escape(str(s.get('rules', '-')))}</td>"
            f"<td>{s.get('seed', '-')}</td>"
            f"<td><strong>{float(s.get('total_score', 0.0)):.2f} pts</strong></td></tr>"
        )

    return f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<title>FS Workbench — Local Dashboard</title>
<style>
  body {{ font-family: system-ui, sans-serif; margin: 24px; background: #0f172a; color: #e2e8f0; }}
  .cols {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(460px, 1fr)); gap: 16px; }}
  .panel {{ background: #1e293b; border-radius: 8px; padding: 16px; border: 1px solid #334155; margin-top: 16px; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 13px; margin-top: 8px; }}
  th, td {{ text-align: left; padding: 8px 6px; border-bottom: 1px solid #334155; }}
  th {{ color: #94a3b8; }}
  a {{ color: #38bdf8; text-decoration: none; }}
  .badge {{ padding: 2px 6px; border-radius: 4px; font-size: 11px; font-weight: 700; }}
  .badge.ok {{ background: #14532d; color: #86efac; }}
  .badge.warn {{ background: #7f1d1d; color: #fca5a5; }}
  code {{ background: #334155; padding: 2px 5px; border-radius: 4px; }}
</style>
</head>
<body>
  <h1>FS Workbench — Runs &amp; Benchmarks</h1>
  <p>API: <a href="/runs">/runs</a> · <a href="/benchmarks">/benchmarks</a></p>
  <div class="cols">
    <div class="panel">
      <h2>Vehicle Runs ({len(veh_rows)})</h2>
      <table>
        <thead><tr><th>Run ID</th><th>Track</th><th>Discipline</th><th>Time</th><th>Audit</th><th>View</th></tr></thead>
        <tbody>{''.join(veh_rows) or '<tr><td colspan="6">No uploaded vehicle runs yet (use <code>fsw upload</code>)</td></tr>'}</tbody>
      </table>
    </div>
    <div class="panel">
      <h2>Simulation Runs ({len(sim_rows)})</h2>
      <table>
        <thead><tr><th>Run ID</th><th>Track</th><th>Discipline</th><th>Time</th><th>Audit</th><th>View</th></tr></thead>
        <tbody>{''.join(sim_rows) or '<tr><td colspan="6">No simulation runs yet (use <code>fsw run</code> or <code>fsw bench</code>)</td></tr>'}</tbody>
      </table>
    </div>
  </div>
  <div class="panel">
    <h2>Benchmark Suites ({len(suite_rows)})</h2>
    <table>
      <thead><tr><th>Suite ID</th><th>Dynamics</th><th>Rules</th><th>Seed</th><th>Total Score</th></tr></thead>
      <tbody>{''.join(suite_rows) or '<tr><td colspan="5">No benchmark suites yet (use <code>fsw bench</code>)</td></tr>'}</tbody>
    </table>
  </div>
</body>
</html>
"""


def create_server(runs_dir: Path, host: str = "127.0.0.1", port: int = 8080) -> ThreadingHTTPServer:
    resolved_dir = Path(runs_dir).resolve()

    class FswHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: object) -> None:  # noqa: A002
            return

        def _send_json(self, payload: Any, status: int = HTTPStatus.OK) -> None:
            data = json.dumps(payload, indent=2).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _send_bytes(self, data: bytes, content_type: str, status: int = HTTPStatus.OK) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self) -> None:  # noqa: N802
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path.rstrip("/") or "/"
            qs = urllib.parse.parse_qs(parsed.query)

            runs = discover_runs(resolved_dir)
            if path == "/":
                suites = discover_benchmarks(resolved_dir)
                host_hdr = self.headers.get("Host", f"{host}:{self.server.server_port}")
                body = _render_dashboard(runs, suites, f"http://{host_hdr}").encode("utf-8")
                self._send_bytes(body, "text/html; charset=utf-8")
                return

            if path == "/runs":
                source_f = qs.get("source", [None])[0]
                track_f = qs.get("track", [None])[0]
                disc_f = qs.get("discipline", [None])[0]
                out = []
                for r in runs.values():
                    meta = r["metadata"]
                    if source_f and meta.get("source") != source_f:
                        continue
                    if track_f and meta.get("scenario", {}).get("track") != track_f:
                        continue
                    if disc_f and meta.get("scenario", {}).get("discipline") != disc_f:
                        continue
                    out.append(meta)
                self._send_json(out)
                return

            if path == "/benchmarks":
                self._send_json(discover_benchmarks(resolved_dir))
                return

            if path.startswith("/runs/"):
                parts = path.split("/")[2:]
                rid = parts[0]
                if rid not in runs:
                    self._send_json({"error": f"Run '{rid}' not found"}, status=HTTPStatus.NOT_FOUND)
                    return
                r = runs[rid]
                if len(parts) == 1:
                    self._send_json({"metadata": r["metadata"], "metrics": r["metrics"]})
                    return
                if parts[1] == "report" and r["has_report"]:
                    data = (Path(r["run_dir"]) / "report.html").read_bytes()
                    self._send_bytes(data, "text/html; charset=utf-8")
                    return
                if parts[1] == "mcap" and r["has_mcap"]:
                    data = (Path(r["run_dir"]) / "run.mcap").read_bytes()
                    self._send_bytes(data, "application/octet-stream")
                    return

            self._send_json({"error": "Not found"}, status=HTTPStatus.NOT_FOUND)

    return ThreadingHTTPServer((host, port), FswHandler)
