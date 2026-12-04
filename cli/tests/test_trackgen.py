"""Tests for procedural FSG track generator, validator, CLI, and core closed-loop driveability."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest
import yaml

from fsdw.cli import main as fsdw_main
from fsdw.runner import REPO_ROOT, _import_core, load_rules, load_vehicle_profile
from fsdw.trackgen import (
    _point_to_polyline_min_dist,
    generate_track,
    track_dict_to_core,
    validate_track,
    write_track_yaml,
)


def _validate_against_schema(track_dict: dict) -> None:
    schema_path = REPO_ROOT / "spec/schemas/track.schema.json"
    schema = json.loads(schema_path.read_text(encoding="utf-8"))
    try:
        import jsonschema  # type: ignore[import-not-found]

        jsonschema.validate(instance=track_dict, schema=schema)
    except ImportError:
        # Lightweight structural fallback when jsonschema isn't installed
        for req in schema["required"]:
            assert req in track_dict, f"Missing required schema key: {req}"
        allowed = set(schema["properties"].keys())
        extra = set(track_dict.keys()) - allowed
        assert not extra, f"Unexpected additionalProperties: {extra}"


def test_determinism_and_variety() -> None:
    t1 = generate_track(seed=42, discipline="trackdrive")
    t2 = generate_track(seed=42, discipline="trackdrive")
    t3 = generate_track(seed=43, discipline="trackdrive")

    assert t1 == t2, "Same seed must produce identical track dicts"
    assert t1["cones"] != t3["cones"], "Different seeds must produce distinct tracks"


def test_twenty_seeds_valid_and_schema_compliant() -> None:
    lengths = []
    for seed in range(1, 21):
        disc = "autocross" if seed % 2 == 0 else "trackdrive"
        t = generate_track(seed=seed, discipline=disc)
        _validate_against_schema(t)
        res = validate_track(t)
        assert res["valid"], f"Seed {seed} failed validation: {res['errors']}"
        st = res["stats"]
        assert 200.0 <= st["length_m"] <= 500.0
        assert st["min_radius_m"] >= 4.5
        assert st["max_straight_m"] <= 80.0
        assert st["min_width_m"] >= 3.0
        assert st["max_cone_spacing_m"] <= 5.05
        assert st["cone_counts"]["orange_large"] == 4
        lengths.append(st["length_m"])
    assert max(lengths) - min(lengths) > 25.0, "Generated tracks should vary in length"


def test_blue_left_yellow_right_cross_product() -> None:
    t = generate_track(seed=7, discipline="trackdrive")
    pts = [(p["x"], p["y"]) for p in t["centerline"]]
    blue_checked = 0
    yellow_checked = 0
    for c in t["cones"]:
        col = c["color"]
        if col not in ("blue", "yellow"):
            continue
        _, seg_idx, (tx, ty) = _point_to_polyline_min_dist(c["x"], c["y"], pts, closed=True)
        rx, ry = pts[seg_idx]
        cross = tx * (c["y"] - ry) - ty * (c["x"] - rx)
        if col == "blue":
            assert cross > 0.0, f"Blue cone {c['id']} not on left side (cross={cross})"
            blue_checked += 1
        else:
            assert cross < 0.0, f"Yellow cone {c['id']} not on right side (cross={cross})"
            yellow_checked += 1
    assert blue_checked >= 20
    assert yellow_checked >= 20


def test_validator_catches_violations() -> None:
    base = generate_track(seed=9, discipline="trackdrive")
    assert validate_track(base)["valid"]

    # 1. Swapped blue/yellow colors
    swapped = yaml.safe_load(yaml.safe_dump(base))
    for c in swapped["cones"]:
        if c["color"] == "blue":
            c["color"] = "yellow"
        elif c["color"] == "yellow":
            c["color"] = "blue"
    res_swap = validate_track(swapped)
    assert not res_swap["valid"]
    assert any("wrong side" in e for e in res_swap["errors"])

    # 2. Excessive cone spacing (drop every second blue cone)
    sparse = yaml.safe_load(yaml.safe_dump(base))
    kept = []
    blue_i = 0
    for c in sparse["cones"]:
        if c["color"] == "blue":
            if blue_i % 2 == 0:
                kept.append(c)
            blue_i += 1
        else:
            kept.append(c)
    sparse["cones"] = kept
    res_sparse = validate_track(sparse)
    assert not res_sparse["valid"]
    assert any("spacing" in e.lower() for e in res_sparse["errors"])

    # 3. Narrow track (< 3.0 m)
    narrow = generate_track(seed=9, width_m=3.5)
    # Pull cones 0.6 m closer to centerline -> width ~ 2.3 m
    pts = [(p["x"], p["y"]) for p in narrow["centerline"]]
    for c in narrow["cones"]:
        if c["color"] in ("blue", "yellow"):
            _, idx, _ = _point_to_polyline_min_dist(c["x"], c["y"], pts, closed=True)
            px, py = pts[idx]
            c["x"] = px + 0.65 * (c["x"] - px)
            c["y"] = py + 0.65 * (c["y"] - py)
    res_narrow = validate_track(narrow)
    assert not res_narrow["valid"]
    assert any("width" in e.lower() for e in res_narrow["errors"])

    # 4. Self-intersecting figure-8 centerline
    fig8 = yaml.safe_load(yaml.safe_dump(base))
    fig8["centerline"] = [
        {"x": 45.0 * math.sin(2.0 * math.pi * i / 120), "y": 25.0 * math.sin(4.0 * math.pi * i / 120)}
        for i in range(120)
    ]
    res_fig8 = validate_track(fig8)
    assert not res_fig8["valid"]
    assert any("self-intersect" in e.lower() or "clearance" in e.lower() for e in res_fig8["errors"])


def test_example_trackdrive_passes_validator() -> None:
    raw = yaml.safe_load((REPO_ROOT / "spec/examples/track_trackdrive.yaml").read_text(encoding="utf-8"))
    res = validate_track(raw)
    assert res["valid"], f"Example trackdrive failed: {res['errors']}"


def test_closed_loop_orchestrator_autofollow_finishes_three_seeds() -> None:
    core = _import_core()
    rules, _ = load_rules(core, REPO_ROOT / "spec/examples/rules_fsg_2026.yaml", "autocross")
    vp, sc, _ = load_vehicle_profile(core, REPO_ROOT / "spec/examples/vehicle_profile.yaml")

    for seed in (3, 17, 29):
        raw = generate_track(seed=seed, discipline="autocross")
        track = track_dict_to_core(core, raw)
        af = core.AutoFollowConfig()
        af.target_speed_m_s = 12.0
        af.max_lateral_accel_m_s2 = 6.5

        oc = core.OrchestratorConfig()
        oc.control_dt_s = 0.02
        oc.dynamics_dt_s = 0.001
        oc.dynamics_backend = "single-track-mf"
        oc.drive_mode = core.DriveMode.AUTO_FOLLOW
        oc.seed = seed
        oc.start_immediately = True
        oc.lidar.enabled = False

        orch = core.Orchestrator(track, rules, vp, sc, af, oc)
        orch.reset(seed)
        for _ in range(4500):  # up to 90 s sim time for 1 autocross lap + stop
            orch.step()
            if orch.is_done():
                break
        summary = orch.race_summary()
        assert summary.status == core.RaceStatus.FINISHED, (
            f"Seed {seed} did not finish cleanly: status={summary.status}, "
            f"off_course={summary.off_course_count}, cones_hit={summary.cones_hit}"
        )
        assert summary.off_course_count == 0, f"Seed {seed} had {summary.off_course_count} off-course events"
        assert summary.cones_hit == 0, f"Seed {seed} hit {summary.cones_hit} cones"


def test_cli_track_generate_and_validate(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    out_file = tmp_path / "gen_track.yaml"
    rc_gen = fsdw_main(["track", "generate", "--seed", "11", "--discipline", "trackdrive", "--out", str(out_file)])
    assert rc_gen == 0
    assert out_file.exists()

    capsys.readouterr()
    rc_val = fsdw_main(["track", "validate", str(out_file), "--json"])
    assert rc_val == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["valid"] is True
    assert payload["stats"]["cone_counts"]["orange_large"] == 4
