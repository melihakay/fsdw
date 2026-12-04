"""Tests for network-capable ECU plant bridge, UdpCanBus, and external controller/ECU plugins."""

from __future__ import annotations

import time
from pathlib import Path

import pytest

from fsdw.ecu import (
    AS_DRIVING,
    AS_EMERGENCY,
    AS_READY,
    CanFrame,
    DbcDatabase,
    EBS_ACTIVATED,
    InProcessEcuPlantLink,
    PlantState,
    ReferenceFsgEcuPlugin,
    TcpEcuPlantClient,
    TcpEcuPlantServer,
    UdpCanBus,
    encode_stack_command_frame,
)
from fsdw.mcap_reader import McapReader
from fsdw.plugins import load_controller_plugin, load_ecu_link, parse_plugin_spec
from fsdw.runner import REPO_ROOT, run_simulation

DBC_PATH = REPO_ROOT / "spec/examples/can/fsg_reference.dbc"


# Module-level plugin fixtures imported dynamically by string spec in tests
def _sample_controller_factory(target_accel: float = 3.5, steer: float = 0.0):
    class _Ctrl:
        stack_name = "test-plugin-ctrl"

        def __init__(self) -> None:
            self.reset_calls = 0

        def reset(self, track_raw, rules_raw) -> None:
            self.reset_calls += 1

        def __call__(self, orch, last_step) -> tuple[float, float]:
            return float(steer), float(target_accel)

    return _Ctrl()


def _sample_ecu_factory(min_ready_dwell_s: float = 0.1):
    dbc = DbcDatabase.load(DBC_PATH)
    return ReferenceFsgEcuPlugin(dbc, min_ready_dwell_s=float(min_ready_dwell_s))


def test_udp_can_bus_roundtrip() -> None:
    bus_a = UdpCanBus(bind_addr=("127.0.0.1", 0))
    bus_b = UdpCanBus(bind_addr=("127.0.0.1", 0), peer_addr=bus_a.local_addr)
    bus_a.peer_addr = bus_b.local_addr
    try:
        sent = CanFrame(timestamp_s=1.25, frame_id=0x510, data=b"\x01\x02\x03\x04\x05\x06\x07\x08")
        bus_b.send(sent)
        rx: list[CanFrame] = []
        for _ in range(20):
            rx = bus_a.recv_all()
            if rx:
                break
            time.sleep(0.005)
        assert len(rx) == 1
        assert rx[0].frame_id == 0x510
        assert rx[0].data == sent.data
        assert abs(rx[0].timestamp_s - 1.25) < 1e-6
    finally:
        bus_a.close()
        bus_b.close()


def test_tcp_ecu_plant_server_and_client_lifecycle() -> None:
    dbc = DbcDatabase.load(DBC_PATH)
    plugin = ReferenceFsgEcuPlugin(dbc, min_ready_dwell_s=5.0, watchdog_timeout_s=0.20)
    link = InProcessEcuPlantLink(plugin)
    srv = TcpEcuPlantServer(link, bind_host="127.0.0.1", bind_port=0, ecu_name="wheelie-test-ecu")
    srv.start_background()
    host, port = srv.server_address

    client = TcpEcuPlantClient(host=host, port=port, timeout_s=2.0)
    try:
        assert client.ping() == "wheelie-test-ecu"
        client.reset()

        # t=0.0: stack asserts AS_ready -> AS_READY (must hold stationary during 5 s dwell)
        f0 = encode_stack_command_frame(dbc, 0.0, 0.25, 6.0, heartbeat=0, as_ready=True)
        act0 = client.step(PlantState(sim_time_s=0.0, res_go=True), stack_can_frames=[f0])
        assert act0.as_state == AS_READY
        assert act0.acceleration_m_s2 <= 0.0

        # t=5.05: dwell satisfied + RES Go -> AS_DRIVING, steering/accel pass through
        f1 = encode_stack_command_frame(dbc, 5.05, 0.25, 6.0, heartbeat=1, as_ready=True)
        act1 = client.step(PlantState(sim_time_s=5.05, res_go=True), stack_can_frames=[f1])
        assert act1.as_state == AS_DRIVING
        assert abs(act1.steering_angle_rad - 0.25) < 0.01
        assert abs(act1.acceleration_m_s2 - 6.0) < 0.1

        # t=5.40: no new stack CAN frame (>200 ms) -> watchdog timeout -> AS_EMERGENCY + EBS braking
        act2 = client.step(PlantState(sim_time_s=5.40, vx=10.0, res_go=True), stack_can_frames=None)
        assert act2.as_state == AS_EMERGENCY
        assert act2.ebs_state == EBS_ACTIVATED
        assert act2.watchdog_ok is False
        assert act2.acceleration_m_s2 < -10.0

        # Reset allows clean reuse across sequential episodes
        client.reset()
        act3 = client.step(PlantState(sim_time_s=0.0), stack_can_frames=[f0])
        assert act3.as_state == AS_READY
        assert act3.watchdog_ok is True
    finally:
        client.close()
        srv.shutdown()


def test_plugin_spec_parsing_and_dynamic_loading() -> None:
    target, kwargs = parse_plugin_spec(
        "tests.test_plugins_ecu_network:_sample_controller_factory?target_accel=4.25&steer=-0.05",
        extra_args=["target_accel=5.0"],
    )
    assert target == "tests.test_plugins_ecu_network:_sample_controller_factory"
    assert kwargs == {"target_accel": 5.0, "steer": -0.05}

    ctrl, stack_name = load_controller_plugin(
        f"{__name__}:_sample_controller_factory?target_accel=4.0&steer=0.02"
    )
    assert stack_name == "test-plugin-ctrl"
    assert ctrl(None, None) == (0.02, 4.0)

    ecu_link, dbc = load_ecu_link(
        f"{__name__}:_sample_ecu_factory?min_ready_dwell_s=0.05",
        default_dbc_path=DBC_PATH,
    )
    try:
        assert isinstance(ecu_link, InProcessEcuPlantLink)
        assert dbc is not None
    finally:
        ecu_link.close()


def test_run_simulation_with_plugin_controller_and_tcp_ecu(tmp_path: Path) -> None:
    try:
        from fsdw.runner import _import_core

        _import_core()
    except Exception:
        pytest.skip("_fsdw_core not compiled in this environment")

    dbc = DbcDatabase.load(DBC_PATH)
    plugin = ReferenceFsgEcuPlugin(dbc, min_ready_dwell_s=0.05, watchdog_timeout_s=0.25)
    srv = TcpEcuPlantServer(InProcessEcuPlantLink(plugin), bind_host="127.0.0.1", bind_port=0)
    srv.start_background()
    host, port = srv.server_address

    ctrl, stack_name = load_controller_plugin(
        f"{__name__}:_sample_controller_factory?target_accel=5.0&steer=0.0"
    )
    ecu_link, ecu_dbc = load_ecu_link(f"tcp://{host}:{port}", default_dbc_path=DBC_PATH)
    try:
        res = run_simulation(
            track_path=REPO_ROOT / "spec/examples/track_acceleration.yaml",
            rules_path=REPO_ROOT / "spec/examples/rules_fsg_2026.yaml",
            profile_path=REPO_ROOT / "spec/examples/vehicle_profile.yaml",
            output_dir=tmp_path,
            seed=7,
            max_sim_time_s=3.0,
            dynamics_backend="single-track-mf",
            stack_name=stack_name,
            controller=ctrl,
            ecu_link=ecu_link,
            ecu_dbc=ecu_dbc,
        )
        assert res["metadata_obj"]["stack"]["name"] == "test-plugin-ctrl"
        assert ctrl.reset_calls == 1
        assert Path(res["mcap"]).exists()
        assert res["metrics"]["stack"]["peak_speed_m_s"] > 5.0
        reader = McapReader(Path(res["mcap"]))
        ecu_msgs = reader.read_by_topic().get("/fsdw/ecu/state", [])
        assert len(ecu_msgs) > 50
        assert any(payload["as_state"] == AS_DRIVING for _t, payload in ecu_msgs)
    finally:
        ecu_link.close()
        srv.shutdown()
