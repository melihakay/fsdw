"""Phase 5 CAN/ECU Emulator Framework, Intel DBC codec, and Reference FSG ECU plugin.

Supports:
  - Standard `.dbc` parsing, Intel little-endian signed/unsigned bit-packing & decoding
  - Linux SocketCAN (`vcan0` / USB-CAN `can0`) via stdlib `socket.AF_CAN` AND deterministic
    in-memory `LoopbackCanBus` for CI and unit tests
  - `EcuEmulatorPlugin` interface + `ReferenceFsgEcuPlugin` implementing:
      * FSG T 14.2 `0x500`, `0x501`, `0x502` Data Logger telemetry encoding
      * Stack command `0x510` decoding + steering/accel limits
      * FSG T 14.9 5.0 s minimum AS_READY dwell before RES Go -> AS_DRIVING
      * FSG T 15 <= 200 ms watchdog timeout -> AS_EMERGENCY + EBS_ACTIVATED
      * Bus health stats (`/fsdw/ecu/bus_stats`) and CAN-log replay regression tests
"""

from __future__ import annotations

import math
import re
import socket
import struct
from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

# FSG AS & EBS enum values matching fsdw_msgs/VehicleState and FSG Data Logger 0x502
AS_OFF = 1
AS_READY = 2
AS_DRIVING = 3
AS_EMERGENCY = 4
AS_FINISHED = 5

EBS_UNAVAILABLE = 1
EBS_ARMED = 2
EBS_ACTIVATED = 3


@dataclass
class DbcSignal:
    name: str
    start_bit: int
    length: int
    is_signed: bool
    scale: float
    offset: float
    minimum: float
    maximum: float
    unit: str = ""


@dataclass
class DbcMessage:
    frame_id: int
    name: str
    dlc: int
    signals: dict[str, DbcSignal] = field(default_factory=dict)

    def encode(self, values: dict[str, float]) -> bytes:
        raw_int = 0
        for name, sig in self.signals.items():
            val = float(values.get(name, 0.0))
            scaled = int(round((val - sig.offset) / sig.scale))
            if sig.is_signed:
                min_i = -(1 << (sig.length - 1))
                max_i = (1 << (sig.length - 1)) - 1
                scaled = max(min_i, min(max_i, scaled))
                if scaled < 0:
                    scaled = (1 << sig.length) + scaled
            else:
                max_u = (1 << sig.length) - 1
                scaled = max(0, min(max_u, scaled))
            mask = (1 << sig.length) - 1
            raw_int |= (scaled & mask) << sig.start_bit
        return raw_int.to_bytes(self.dlc, byteorder="little", signed=False)

    def decode(self, data: bytes) -> dict[str, float]:
        if len(data) < self.dlc:
            raise ValueError(f"Frame 0x{self.frame_id:X} expected {self.dlc} bytes, got {len(data)}")
        raw_int = int.from_bytes(data[: self.dlc], byteorder="little", signed=False)
        out: dict[str, float] = {}
        for name, sig in self.signals.items():
            mask = (1 << sig.length) - 1
            bits = (raw_int >> sig.start_bit) & mask
            if sig.is_signed and (bits & (1 << (sig.length - 1))):
                bits -= 1 << sig.length
            out[name] = bits * sig.scale + sig.offset
        return out


class DbcDatabase:
    """Minimal Intel little-endian DBC parser and codec."""

    _RE_MSG = re.compile(r"^BO_\s+(\d+)\s+(\w+)\s*:\s*(\d+)\s+(\w+)")
    _RE_SIG = re.compile(
        r"^\s+SG_\s+(\w+)\s*:\s*(\d+)\|(\d+)@([01])([+-])\s*\(([^,]+),([^)]+)\)\s*\[([^|]+)\|([^\]]+)\]\s*\"([^\"]*)\""
    )

    def __init__(self) -> None:
        self.messages_by_id: dict[int, DbcMessage] = {}
        self.messages_by_name: dict[str, DbcMessage] = {}

    @classmethod
    def load(cls, path: Path) -> "DbcDatabase":
        db = cls()
        current: DbcMessage | None = None
        for line in Path(path).read_text(encoding="utf-8").splitlines():
            m = cls._RE_MSG.match(line)
            if m:
                current = DbcMessage(frame_id=int(m.group(1)), name=m.group(2), dlc=int(m.group(3)))
                db.messages_by_id[current.frame_id] = current
                db.messages_by_name[current.name] = current
                continue
            if current is not None:
                s = cls._RE_SIG.match(line)
                if s:
                    if s.group(4) != "1":
                        raise ValueError(f"Only Intel little-endian (@1) signals supported (got {s.group(1)})")
                    sig = DbcSignal(
                        name=s.group(1),
                        start_bit=int(s.group(2)),
                        length=int(s.group(3)),
                        is_signed=(s.group(5) == "-"),
                        scale=float(s.group(6)),
                        offset=float(s.group(7)),
                        minimum=float(s.group(8)),
                        maximum=float(s.group(9)),
                        unit=s.group(10),
                    )
                    current.signals[sig.name] = sig
        return db

    def encode(self, msg_name_or_id: str | int, values: dict[str, float]) -> tuple[int, bytes]:
        msg = (
            self.messages_by_id[msg_name_or_id]
            if isinstance(msg_name_or_id, int)
            else self.messages_by_name[msg_name_or_id]
        )
        return msg.frame_id, msg.encode(values)

    def decode(self, frame_id: int, data: bytes) -> tuple[str, dict[str, float]]:
        msg = self.messages_by_id[frame_id]
        return msg.name, msg.decode(data)


@dataclass
class CanFrame:
    timestamp_s: float
    frame_id: int
    data: bytes


class CanBus(ABC):
    @abstractmethod
    def send(self, frame: CanFrame) -> None: ...

    @abstractmethod
    def recv_all(self) -> list[CanFrame]: ...


class LoopbackCanBus(CanBus):
    """Deterministic in-memory CAN bus for SIL and CI replay tests."""

    def __init__(self, name: str = "vcan_loopback") -> None:
        self.name = name
        self._queue: deque[CanFrame] = deque()

    def send(self, frame: CanFrame) -> None:
        self._queue.append(frame)

    def recv_all(self) -> list[CanFrame]:
        out = list(self._queue)
        self._queue.clear()
        return out


class SocketCanBus(CanBus):
    """Linux SocketCAN raw interface (`vcan0` or USB-CAN `can0`) using stdlib `socket.AF_CAN`."""

    _CAN_FMT = "=IB3x8s"

    def __init__(self, interface: str = "vcan0") -> None:
        self.name = interface
        self._sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self._sock.bind((interface,))
        self._sock.setblocking(False)

    def send(self, frame: CanFrame) -> None:
        padded = frame.data.ljust(8, b"\x00")[:8]
        pkt = struct.pack(self._CAN_FMT, frame.frame_id, len(frame.data), padded)
        self._sock.send(pkt)

    def recv_all(self) -> list[CanFrame]:
        out: list[CanFrame] = []
        while True:
            try:
                pkt = self._sock.recv(16)
            except BlockingIOError:
                break
            can_id, dlc, data = struct.unpack(self._CAN_FMT, pkt)
            out.append(CanFrame(timestamp_s=0.0, frame_id=can_id & 0x1FFFFFFF, data=data[:dlc]))
        return out

    def close(self) -> None:
        self._sock.close()


@dataclass
class EcuDecodedCommand:
    steering_angle_rad: float = 0.0
    acceleration_m_s2: float = 0.0
    as_ready: bool = False
    as_finished: bool = False
    as_emergency: bool = False


@dataclass
class EcuStatus:
    as_state: int = AS_OFF
    ebs_state: int = EBS_ARMED
    watchdog_ok: bool = True
    active_fault_mask: int = 0
    fault_summary: str = ""
    tx_frames: int = 0
    rx_frames: int = 0
    missed_frames: int = 0
    error_frames: int = 0
    mean_cycle_time_ms: float = 0.0
    max_cycle_time_ms: float = 0.0


class EcuEmulatorPlugin(ABC):
    """Base interface implemented by teams for their vehicle-specific ECU behavior."""

    @abstractmethod
    def encode_vehicle_state(self, sim_time_s: float, vehicle_state: dict[str, Any]) -> list[CanFrame]: ...

    @abstractmethod
    def on_rx_frame(self, frame: CanFrame) -> EcuDecodedCommand | None: ...

    @abstractmethod
    def tick(self, sim_time_s: float, res_go: bool = False, res_emergency: bool = False) -> EcuStatus: ...


class ReferenceFsgEcuPlugin(EcuEmulatorPlugin):
    """Reference FSG ECU implementing T 14.2 CAN logging, T 14.9 5s Ready dwell, and T 15 watchdog."""

    def __init__(
        self,
        dbc: DbcDatabase,
        min_ready_dwell_s: float = 5.0,
        watchdog_timeout_s: float = 0.20,
        max_steer_rad: float = 0.45,
        max_accel_m_s2: float = 12.0,
        max_decel_m_s2: float = 18.0,
    ) -> None:
        self.dbc = dbc
        self.min_ready_dwell_s = min_ready_dwell_s
        self.watchdog_timeout_s = watchdog_timeout_s
        self.max_steer_rad = max_steer_rad
        self.max_accel_m_s2 = max_accel_m_s2
        self.max_decel_m_s2 = max_decel_m_s2

        self.status = EcuStatus()
        self.last_cmd = EcuDecodedCommand()
        self._ready_since_s: float | None = None
        self._last_rx_s: float | None = None
        self._last_hb: int | None = None
        self._cycle_times_ms: list[float] = []

    def encode_vehicle_state(self, sim_time_s: float, vehicle_state: dict[str, Any]) -> list[CanFrame]:
        vx_kmh = max(0.0, float(vehicle_state.get("vx", 0.0)) * 3.6)
        steer_deg = math.degrees(float(vehicle_state.get("steering_angle", 0.0)))
        steer_tgt_deg = math.degrees(self.last_cmd.steering_angle_rad)

        f0_id, f0_data = self.dbc.encode(
            "DV_Driving_Dynamics_1",
            {
                "Speed_actual": vx_kmh,
                "Speed_target": max(0.0, float(vehicle_state.get("target_speed_kmh", vx_kmh))),
                "Steering_angle_actual": steer_deg,
                "Steering_angle_target": steer_tgt_deg,
                "Brake_hydr_actual": float(vehicle_state.get("brake_pct", 0.0)),
                "Brake_hydr_target": max(0.0, -self.last_cmd.acceleration_m_s2 / self.max_decel_m_s2 * 100.0),
                "Motor_moment_actual": float(vehicle_state.get("motor_pct", 0.0)),
                "Motor_moment_target": max(0.0, self.last_cmd.acceleration_m_s2 / self.max_accel_m_s2 * 100.0),
            },
        )
        f1_id, f1_data = self.dbc.encode(
            "DV_Driving_Dynamics_2",
            {
                "Acceleration_longitudinal": float(vehicle_state.get("ax", 0.0)),
                "Acceleration_lateral": float(vehicle_state.get("ay", 0.0)),
                "Yaw_rate": math.degrees(float(vehicle_state.get("yaw_rate", 0.0))),
            },
        )
        f2_id, f2_data = self.dbc.encode(
            "DV_System_Status",
            {
                "AS_status": float(self.status.as_state),
                "ASB_EBS_state": float(self.status.ebs_state),
                "AMI_state": float(vehicle_state.get("ami_state", 3)),
                "Steering_state": 1.0,
                "Service_brake_state": 1.0 if self.status.ebs_state == EBS_ACTIVATED else 0.0,
                "Lap_counter": float(vehicle_state.get("lap_counter", 0)),
                "Cones_count_actual": float(vehicle_state.get("cones_actual", 0)),
                "Cones_count_all": float(vehicle_state.get("cones_all", 0)),
            },
        )
        self.status.tx_frames += 3
        return [
            CanFrame(sim_time_s, f0_id, f0_data),
            CanFrame(sim_time_s, f1_id, f1_data),
            CanFrame(sim_time_s, f2_id, f2_data),
        ]

    def on_rx_frame(self, frame: CanFrame) -> EcuDecodedCommand | None:
        if frame.frame_id not in self.dbc.messages_by_id:
            self.status.error_frames += 1
            return None
        try:
            name, sigs = self.dbc.decode(frame.frame_id, frame.data)
        except Exception:
            self.status.error_frames += 1
            return None

        self.status.rx_frames += 1
        if name != "FSDW_Stack_Command":
            return None

        if self._last_rx_s is not None and frame.timestamp_s > self._last_rx_s:
            dt_ms = (frame.timestamp_s - self._last_rx_s) * 1000.0
            self._cycle_times_ms.append(dt_ms)
            self.status.mean_cycle_time_ms = sum(self._cycle_times_ms) / len(self._cycle_times_ms)
            self.status.max_cycle_time_ms = max(self.status.max_cycle_time_ms, dt_ms)
        self._last_rx_s = frame.timestamp_s

        hb = int(round(sigs["Heartbeat_counter"]))
        if self._last_hb is not None and hb == self._last_hb:
            self.status.missed_frames += 1
        self._last_hb = hb

        steer = max(-self.max_steer_rad, min(self.max_steer_rad, float(sigs["Steering_target_rad"])))
        accel = max(-self.max_decel_m_s2, min(self.max_accel_m_s2, float(sigs["Accel_target_mps2"])))
        self.last_cmd = EcuDecodedCommand(
            steering_angle_rad=steer,
            acceleration_m_s2=accel,
            as_ready=bool(sigs["AS_ready"] >= 0.5),
            as_finished=bool(sigs["AS_finished"] >= 0.5),
            as_emergency=bool(sigs["AS_emergency"] >= 0.5),
        )

        # Transition AS_OFF -> AS_READY on stack ready flag
        if self.status.as_state == AS_OFF and self.last_cmd.as_ready:
            self.status.as_state = AS_READY
            self._ready_since_s = frame.timestamp_s

        if self.last_cmd.as_emergency:
            self._enter_emergency("stack_emergency_request", mask=0x01)
        elif self.status.as_state == AS_DRIVING and self.last_cmd.as_finished:
            self.status.as_state = AS_FINISHED

        return self.last_cmd

    def _enter_emergency(self, reason: str, mask: int) -> None:
        self.status.as_state = AS_EMERGENCY
        self.status.ebs_state = EBS_ACTIVATED
        self.status.watchdog_ok = False
        self.status.active_fault_mask |= mask
        self.status.fault_summary = reason
        self.last_cmd.acceleration_m_s2 = -self.max_decel_m_s2

    def tick(self, sim_time_s: float, res_go: bool = False, res_emergency: bool = False) -> EcuStatus:
        if res_emergency:
            self._enter_emergency("res_emergency_stop", mask=0x02)
            return self.status

        if self.status.as_state == AS_EMERGENCY:
            return self.status

        # FSG T 14.9: Must dwell in AS_READY for >= 5.0 s before RES Go transitions to AS_DRIVING
        if self.status.as_state == AS_READY and res_go and self._ready_since_s is not None:
            if (sim_time_s - self._ready_since_s) >= self.min_ready_dwell_s:
                self.status.as_state = AS_DRIVING

        # Watchdog check while actively driving (FSG T 15 <= 200 ms reaction)
        if self.status.as_state == AS_DRIVING and self._last_rx_s is not None:
            if (sim_time_s - self._last_rx_s) > self.watchdog_timeout_s:
                self.status.missed_frames += 1
                self._enter_emergency("stack_watchdog_timeout", mask=0x04)

        return self.status


def replay_can_log(
    dbc_path: Path,
    rx_frames: list[CanFrame],
    res_events: list[tuple[float, bool, bool]] | None = None,
) -> dict[str, Any]:
    """Replay a CAN log against ReferenceFsgEcuPlugin for CI verification."""
    dbc = DbcDatabase.load(dbc_path)
    ecu = ReferenceFsgEcuPlugin(dbc)
    res_list = sorted(res_events or [], key=lambda x: x[0])
    res_idx = 0

    decoded_cmds: list[dict[str, Any]] = []
    state_history: list[tuple[float, int]] = [(0.0, ecu.status.as_state)]

    for frame in sorted(rx_frames, key=lambda f: f.timestamp_s):
        while res_idx < len(res_list) and res_list[res_idx][0] <= frame.timestamp_s:
            t_ev, go, emg = res_list[res_idx]
            st = ecu.tick(t_ev, res_go=go, res_emergency=emg)
            if state_history[-1][1] != st.as_state:
                state_history.append((t_ev, st.as_state))
            res_idx += 1

        cmd = ecu.on_rx_frame(frame)
        st = ecu.tick(frame.timestamp_s)
        if state_history[-1][1] != st.as_state:
            state_history.append((frame.timestamp_s, st.as_state))
        if cmd is not None:
            decoded_cmds.append(
                {
                    "time": frame.timestamp_s,
                    "steering_angle_rad": cmd.steering_angle_rad,
                    "acceleration_m_s2": cmd.acceleration_m_s2,
                    "as_state": st.as_state,
                }
            )

    while res_idx < len(res_list):
        t_ev, go, emg = res_list[res_idx]
        st = ecu.tick(t_ev, res_go=go, res_emergency=emg)
        if state_history[-1][1] != st.as_state:
            state_history.append((t_ev, st.as_state))
        res_idx += 1

    return {
        "final_as_state": ecu.status.as_state,
        "final_ebs_state": ecu.status.ebs_state,
        "watchdog_ok": ecu.status.watchdog_ok,
        "fault_summary": ecu.status.fault_summary,
        "state_history": state_history,
        "decoded_count": len(decoded_cmds),
        "rx_frames": ecu.status.rx_frames,
        "missed_frames": ecu.status.missed_frames,
        "error_frames": ecu.status.error_frames,
        "mean_cycle_time_ms": ecu.status.mean_cycle_time_ms,
        "max_cycle_time_ms": ecu.status.max_cycle_time_ms,
        "decoded_commands": decoded_cmds,
    }
