"""Pre-ingest audit for car and simulation MCAP runs (`fsdw upload`).

Checks the four criteria defined in the System Design before metrics/comparisons:
  1. Timestamp monotonicity per topic (no backward steps or duplicate timestamps)
  2. Inter-sensor clock skew against the IMU/GNSS time base
  3. Message drop rates against nominal rates in the vehicle profile
  4. Missing required topics for the declared recording profile
"""

from __future__ import annotations

import datetime as dt
import hashlib
import json
import shutil
import statistics
from pathlib import Path
from typing import Any

import yaml

from fsdw.mcap_reader import McapReader

REQUIRED_TOPICS_BY_PROFILE: dict[str, list[str]] = {
    "ci_minimal": [
        "/fsdw/control/command",
        "/fsdw/vehicle/wheel_speeds",
        "/fsdw/race/state",
    ],
    "debug_compressed": [
        "/fsdw/control/command",
        "/fsdw/vehicle/wheel_speeds",
        "/fsdw/sensors/imu_main/data",
        "/fsdw/race/state",
    ],
    "dataset_full": [
        "/fsdw/control/command",
        "/fsdw/vehicle/wheel_speeds",
        "/fsdw/sensors/imu_main/data",
        "/fsdw/sensors/lidar_main/points",
        "/fsdw/race/state",
    ],
}


def audit_mcap(
    mcap_path: Path,
    recording_profile: str = "ci_minimal",
    vehicle_profile: dict[str, Any] | None = None,
    max_drop_rate: float = 0.25,
    max_clock_skew_ms: float = 100.0,
) -> dict[str, Any]:
    """Run pre-ingest quality audit on an MCAP recording.

    Returns a schema-valid `audit` dict: {"passed": bool, "warnings": [...], "errors": [...]}.
    """
    errors: list[str] = []
    warnings: list[str] = []

    try:
        reader = McapReader(mcap_path)
        by_topic = reader.read_by_topic(log_time_order=False)
    except Exception as exc:
        return {"passed": False, "warnings": [], "errors": [f"Failed to read MCAP: {exc}"]}

    if not by_topic:
        return {"passed": False, "warnings": [], "errors": ["MCAP contains zero readable messages"]}

    # 1. Missing required topics for recording profile
    required = REQUIRED_TOPICS_BY_PROFILE.get(recording_profile, REQUIRED_TOPICS_BY_PROFILE["ci_minimal"])
    present_topics = set(by_topic.keys())
    for req in required:
        if req not in present_topics:
            errors.append(f"Missing required topic for profile '{recording_profile}': {req}")

    # 2. Timestamp monotonicity & duplicate check per topic
    topic_ranges: dict[str, tuple[int, int, int]] = {}
    for topic, msgs in by_topic.items():
        if not msgs:
            continue
        backwards = 0
        duplicates = 0
        prev_t = msgs[0][0]
        for t_ns, _ in msgs[1:]:
            if t_ns < prev_t:
                backwards += 1
            elif t_ns == prev_t:
                duplicates += 1
            prev_t = t_ns
        if backwards > 0:
            errors.append(f"Topic '{topic}' has {backwards} non-monotonic (backward) timestamps")
        if duplicates > 0:
            warnings.append(f"Topic '{topic}' has {duplicates} duplicate timestamps")
        topic_ranges[topic] = (msgs[0][0], msgs[-1][0], len(msgs))

    # 3. Inter-sensor clock skew against IMU (or earliest sensor time base)
    ref_topic = "/fsdw/sensors/imu_main/data"
    if ref_topic not in topic_ranges:
        ref_topic = next(iter(topic_ranges))
    ref_start, ref_end, _ = topic_ranges[ref_topic]
    for topic, (t_start, t_end, count) in topic_ranges.items():
        if topic == ref_topic or count < 2:
            continue
        if topic in ("/fsdw/race/events", "/fsdw/race/laps"):
            continue  # sparse discrete event topics
        skew_start_ms = abs(t_start - ref_start) * 1e-6
        skew_end_ms = abs(t_end - ref_end) * 1e-6
        if max(skew_start_ms, skew_end_ms) > max_clock_skew_ms:
            errors.append(
                f"Clock skew on '{topic}' vs '{ref_topic}': start={skew_start_ms:.1f} ms, end={skew_end_ms:.1f} ms (> {max_clock_skew_ms:.1f} ms)"
            )

    # 4. Drop rate check against nominal sensor rates (when vehicle profile provided)
    nominal_rates: dict[str, float] = {}
    if vehicle_profile:
        for s in vehicle_profile.get("sensors", []):
            if s["type"] == "imu":
                nominal_rates[f"/fsdw/sensors/{s['name']}/data"] = float(s["rate_hz"])
            elif s["type"] == "lidar":
                nominal_rates[f"/fsdw/sensors/{s['name']}/points"] = float(s["rate_hz"])
            elif s["type"] == "gnss":
                nominal_rates[f"/fsdw/sensors/{s['name']}/fix"] = float(s["rate_hz"])

    for topic, nominal_hz in nominal_rates.items():
        if topic not in by_topic or len(by_topic[topic]) < 3 or nominal_hz <= 0.0:
            continue
        times = [t for t, _ in by_topic[topic]]
        duration_s = (times[-1] - times[0]) * 1e-9
        if duration_s <= 0.1:
            continue
        # Only enforce nominal-rate drops when recording actually logs at sensor rate (> 0.5*nominal or explicit)
        dts = [(times[i + 1] - times[i]) * 1e-9 for i in range(len(times) - 1) if times[i + 1] > times[i]]
        if not dts:
            continue
        median_dt = statistics.median(dts)
        expected_dt = 1.0 / nominal_hz
        # Detect gaps > 2.5x median step (packet drops) regardless of downsampled sim control rate
        gaps = sum(1 for d in dts if d > 2.5 * max(median_dt, expected_dt))
        drop_frac = gaps / max(1, len(dts))
        if drop_frac > max_drop_rate:
            errors.append(
                f"Excessive drop rate on '{topic}': {drop_frac * 100:.1f}% gap steps (> {max_drop_rate * 100:.1f}%)"
            )
        elif gaps > 0:
            warnings.append(f"Topic '{topic}' had {gaps} irregular gap step(s) ({drop_frac * 100:.1f}%)")

    return {
        "passed": len(errors) == 0,
        "warnings": warnings,
        "errors": errors,
    }


def ingest_car_run(
    mcap_path: Path,
    profile_path: Path,
    output_dir: Path,
    track_name: str = "unknown-track",
    discipline: str = "autocross",
    stack_sha: str = "0000000",
    stack_name: str = "team-stack",
    source: str = "vehicle",
    run_id: str | None = None,
) -> dict[str, Any]:
    """Import an MCAP recording (sim or vehicle), run pre-ingest audit, and store metadata."""
    profile_raw = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
    rec_profile = profile_raw.get("recording_profile", "ci_minimal")
    audit = audit_mcap(mcap_path, recording_profile=rec_profile, vehicle_profile=profile_raw)

    now_utc = dt.datetime.now(dt.timezone.utc)
    if run_id is None:
        run_id = f"r-{now_utc.strftime('%Y-%m-%d-%H%M%S')}"
    run_dir = output_dir / run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    dest_mcap = run_dir / "run.mcap"
    if mcap_path.resolve() != dest_mcap.resolve():
        shutil.copy2(mcap_path, dest_mcap)

    spec_version = (Path(__file__).resolve().parents[2] / "spec/VERSION").read_text(encoding="utf-8").strip()
    metadata = {
        "run_id": run_id,
        "spec_version": spec_version,
        "created_at": now_utc.strftime("%Y-%m-%dT%H:%M:%SZ"),
        "source": source,
        "loop": "vehicle" if source == "vehicle" else "sil",
        "clock": "realtime" if source == "vehicle" else "step_synced",
        "ros_distro": profile_raw["ros_distro"],
        "drive_mode": "autonomous",
        "perception_mode": "raw",
        "ecu": profile_raw["ecu"]["mode"],
        "recording": rec_profile,
        "stack": {
            "name": stack_name,
            "git_sha": stack_sha,
        },
        "vehicle_profile": {
            "id": profile_raw["profile"],
            "version": int(profile_raw["version"]),
            "sha256": hashlib.sha256(profile_path.read_bytes()).hexdigest(),
        },
        "scenario": {
            "track": track_name,
            "discipline": discipline,
            "seed": 0,
        },
        "platform": {
            "arch": "arm64" if "jetson" in profile_raw["compute"]["target"].lower() else "amd64",
        },
        "artifacts": {
            "mcap": str(dest_mcap),
            "mcap_sha256": hashlib.sha256(dest_mcap.read_bytes()).hexdigest(),
        },
        "audit": audit,
    }
    meta_path = run_dir / "metadata.json"
    meta_path.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")

    return {
        "run_id": run_id,
        "run_dir": str(run_dir),
        "metadata_path": str(meta_path),
        "audit": audit,
        "metadata": metadata,
    }
