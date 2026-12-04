"""Tests for Phase 3 (pre-ingest audit, open-loop replay, SysID, local Web UI)
and Phase 5 (DBC codec, Reference FSG ECU emulator, CAN-log replay, fault injection).
"""

from __future__ import annotations

import json
import threading
import urllib.request
from pathlib import Path

import jsonschema

from fsdw.audit import audit_mcap, ingest_car_run
from fsdw.ecu import (
    AS_DRIVING,
    AS_EMERGENCY,
    AS_FINISHED,
    AS_OFF,
    AS_READY,
    EBS_ACTIVATED,
    CanFrame,
    DbcDatabase,
    ReferenceFsgEcuPlugin,
    replay_can_log,
)
from fsdw.faults import FaultInjector, FaultSpec
from fsdw.mcap_writer import McapWriter
from fsdw.runner import REPO_ROOT, run_simulation
from fsdw.sysid import fit_coast_down, fit_skidpad_understeer, open_loop_dynamics_check
from fsdw.web import create_server


def test_pre_ingest_audit_pass_and_flag(tmp_path: Path) -> None:
    # 1. Clean sim run passes audit & produces schema-valid vehicle ingest metadata
    sim_res = run_simulation(
        track_path=REPO_ROOT / "spec/examples/track_acceleration.yaml",
        rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path / "sim_runs",
        seed=7,
        run_id="r-2026-12-03-clean",
    )
    ingest = ingest_car_run(
        mcap_path=Path(sim_res["mcap"]),
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path / "ingested",
        track_name="fsg-acceleration-75m",
        discipline="acceleration",
        stack_sha="abcdef1",
        source="vehicle",
        run_id="r-2026-12-03-car-ok",
    )
    assert ingest["audit"]["passed"], f"Expected clean audit pass, got {ingest['audit']}"
    schema = json.loads((REPO_ROOT / "spec/schemas/run_metadata.schema.json").read_text())
    jsonschema.Draft202012Validator(schema).validate(ingest["metadata"])

    # 2. Corrupted MCAP (backward timestamp + missing required topics) fails audit and is flagged
    bad_mcap = tmp_path / "bad.mcap"
    with McapWriter(bad_mcap) as w:
        ch = w.register_json_channel("/fsdw/control/command", "fsdw_msgs/ControlCommand")
        w.write_json_message(ch, 2_000_000_000, {"steering_angle": 0.0, "acceleration": 1.0})
        w.write_json_message(ch, 1_000_000_000, {"steering_angle": 0.0, "acceleration": 1.0})  # backward!
    bad_audit = audit_mcap(bad_mcap, recording_profile="ci_minimal")
    assert not bad_audit["passed"]
    assert any("non-monotonic" in e for e in bad_audit["errors"])
    assert any("Missing required topic" in e for e in bad_audit["errors"])


def test_open_loop_dynamics_replay_and_sysid_fitting(tmp_path: Path) -> None:
    # Open-loop replay of a logged Open-Car-Dynamics run reproduces dynamics closely
    sim_res = run_simulation(
        track_path=REPO_ROOT / "spec/examples/track_acceleration.yaml",
        rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path,
        seed=7,
        target_speed=16.0,
        run_id="r-2026-12-03-replay",
    )
    replay = open_loop_dynamics_check(
        mcap_path=Path(sim_res["mcap"]),
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
    )
    assert replay["samples"] > 50
    assert replay["vx_rmse_m_s"] < 0.35
    assert replay["position_rmse_m"] < 1.5

    # Coast-down SysID exact recovery
    mass = 210.0
    rho = 1.225
    true_cr = 0.015
    true_cda = 1.15
    samples = [
        (float(v), -(true_cr * 9.80665 + (0.5 * rho * true_cda / mass) * (v * v)))
        for v in range(4, 28, 2)
    ]
    fit = fit_coast_down(samples, mass_kg=mass, air_density=rho)
    assert abs(fit["rolling_resistance"] - true_cr) < 1e-6
    assert abs(fit["drag_coeff_area"] - true_cda) < 1e-6

    # Skidpad understeer gradient recovery
    L = 1.55
    true_kus = 0.004  # rad / (m/s^2)
    r_circle = 9.125
    skid_samples = []
    for v in (6.0, 8.0, 10.0, 11.5):
        r = v / r_circle
        ay = v * v / r_circle
        delta = L * (r / v) + true_kus * ay
        skid_samples.append((v, delta, r, ay))
    skid_fit = fit_skidpad_understeer(skid_samples, wheelbase_m=L)
    assert abs(skid_fit["understeer_gradient_rad_per_mps2"] - true_kus) < 1e-6
    assert skid_fit["estimated_peak_mu"] > 1.4


def test_dbc_codec_and_fsg_ecu_replay() -> None:
    dbc_path = REPO_ROOT / "spec/examples/can/fsg_reference.dbc"
    dbc = DbcDatabase.load(dbc_path)
    assert 0x500 in dbc.messages_by_id
    assert 0x501 in dbc.messages_by_id
    assert 0x502 in dbc.messages_by_id
    assert 0x510 in dbc.messages_by_id

    # Round-trip encode/decode of 0x500, 0x501, 0x502 via ReferenceFsgEcuPlugin
    ecu = ReferenceFsgEcuPlugin(dbc)
    tx_frames = ecu.encode_vehicle_state(
        1.0,
        {"vx": 15.0, "steering_angle": 0.1, "ax": 5.5, "ay": -3.25, "yaw_rate": 0.4, "lap_counter": 3, "cones_all": 42},
    )
    assert len(tx_frames) == 3
    name0, dec0 = dbc.decode(tx_frames[0].frame_id, tx_frames[0].data)
    assert name0 == "DV_Driving_Dynamics_1"
    assert abs(dec0["Speed_actual"] - 54.0) <= 1.0
    name2, dec2 = dbc.decode(tx_frames[2].frame_id, tx_frames[2].data)
    assert name2 == "DV_System_Status"
    assert dec2["Lap_counter"] == 3.0 and dec2["Cones_count_all"] == 42.0

    # CAN-log replay verifying:
    #   1) AS_OFF -> AS_READY at t=0.1s
    #   2) RES Go at t=3.0s REJECTED (< 5.0 s FSG T 14.9 dwell)
    #   3) RES Go at t=5.2s ACCEPTED -> AS_DRIVING
    #   4) Heartbeat stop after t=5.4s -> watchdog triggers AS_EMERGENCY + EBS_ACTIVATED at t=5.7s
    rx_frames: list[CanFrame] = []
    hb = 0
    for step in range(55):
        t = 0.1 * (step + 1)
        if t > 5.45:
            break
        fid, data = dbc.encode(
            "FSDW_Stack_Command",
            {
                "Steering_target_rad": 0.12,
                "Accel_target_mps2": 4.5,
                "AS_ready": 1.0,
                "AS_finished": 0.0,
                "AS_emergency": 0.0,
                "Heartbeat_counter": float(hb % 256),
            },
        )
        hb += 1
        rx_frames.append(CanFrame(timestamp_s=t, frame_id=fid, data=data))

    res_events = [
        (3.0, True, False),   # too early (< 5.0 s dwell)
        (5.2, True, False),   # valid (>= 5.0 s dwell) -> AS_DRIVING
        (5.7, False, False),  # 300 ms since last RX (> 200 ms watchdog) -> AS_EMERGENCY
    ]
    replay = replay_can_log(dbc_path, rx_frames, res_events=res_events)
    states_only = [s for _, s in replay["state_history"]]
    assert states_only == [AS_OFF, AS_READY, AS_DRIVING, AS_EMERGENCY]
    assert replay["final_as_state"] == AS_EMERGENCY
    assert replay["final_ebs_state"] == EBS_ACTIVATED
    assert replay["fault_summary"] == "stack_watchdog_timeout"
    assert not replay["watchdog_ok"]
    assert replay["error_frames"] == 0

    # Also verify clean AS_FINISHED transition when stack finishes before watchdog expires
    fin_frames = list(rx_frames[:53])
    fid, data = dbc.encode(
        "FSDW_Stack_Command",
        {
            "Steering_target_rad": 0.0,
            "Accel_target_mps2": 0.0,
            "AS_ready": 1.0,
            "AS_finished": 1.0,
            "AS_emergency": 0.0,
            "Heartbeat_counter": 200.0,
        },
    )
    fin_frames.append(CanFrame(timestamp_s=5.35, frame_id=fid, data=data))
    fin_replay = replay_can_log(dbc_path, fin_frames, res_events=[(5.2, True, False)])
    assert fin_replay["final_as_state"] == AS_FINISHED


def test_seeded_fault_injection() -> None:
    faults = [
        FaultSpec(kind="rtk_downgrade", start_time_s=1.0, duration_s=1.0, magnitude=1.0),
        FaultSpec(kind="imu_spike", start_time_s=2.0, duration_s=0.2, magnitude=2.0),
        FaultSpec(kind="res_emergency_trigger", start_time_s=3.0, duration_s=0.5),
    ]
    f1 = FaultInjector(faults, seed=42)
    f2 = FaultInjector(faults, seed=42)

    imu1, gnss1 = {"ax": 0.0, "gz": 0.0}, {"x": 10.0, "y": 0.0, "rtk_status": 3}
    imu2, gnss2 = {"ax": 0.0, "gz": 0.0}, {"x": 10.0, "y": 0.0, "rtk_status": 3}
    f1.apply_to_sensors(1.5, imu1, gnss1)
    f2.apply_to_sensors(1.5, imu2, gnss2)
    assert gnss1["rtk_status"] == 2
    assert gnss1["x"] == gnss2["x"]  # seeded determinism

    f1.apply_to_sensors(2.1, imu1, gnss1)
    assert imu1["ax"] == 30.0
    flags = f1.apply_to_sensors(3.1, imu1, gnss1)
    assert flags["res_emergency"] is True
    assert len(f1.event_log) == 3


def test_local_web_ui_endpoints(tmp_path: Path) -> None:
    sim_res = run_simulation(
        track_path=REPO_ROOT / "spec/examples/track_acceleration.yaml",
        rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path,
        seed=7,
        run_id="r-2026-12-03-web-sim",
    )
    ingest_car_run(
        mcap_path=Path(sim_res["mcap"]),
        profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
        output_dir=tmp_path,
        track_name="fsg-acceleration-75m",
        discipline="acceleration",
        source="vehicle",
        run_id="r-2026-12-03-web-car",
    )

    srv = create_server(tmp_path, host="127.0.0.1", port=0)
    port = srv.server_address[1]
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    try:
        base = f"http://127.0.0.1:{port}"
        with urllib.request.urlopen(f"{base}/") as resp:
            body = resp.read().decode("utf-8")
            assert resp.status == 200
            assert "r-2026-12-03-web-sim" in body
            assert "r-2026-12-03-web-car" in body
            assert "rerun" in body.lower()
            assert "run.rrd" in body

        with urllib.request.urlopen(f"{base}/runs?source=vehicle") as resp:
            runs = json.loads(resp.read().decode("utf-8"))
            assert len(runs) == 1 and runs[0]["run_id"] == "r-2026-12-03-web-car"

        with urllib.request.urlopen(f"{base}/runs/r-2026-12-03-web-sim/run.mcap") as resp:
            assert resp.headers.get("Access-Control-Allow-Origin") == "*"
            raw = resp.read()
            assert raw[:8] == b"\x89MCAP0\r\n"

        try:
            import rerun  # noqa: F401

            with urllib.request.urlopen(f"{base}/runs/r-2026-12-03-web-sim/run.rrd") as resp:
                assert resp.status == 200
                assert resp.headers.get("Access-Control-Allow-Origin") == "*"
                rrd_raw = resp.read()
                assert len(rrd_raw) > 1000 and rrd_raw[:4] == b"RRF2"
        except ImportError:
            pass
    finally:
        srv.shutdown()
        srv.server_close()
        thread.join(timeout=2.0)
