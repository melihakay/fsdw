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

import json
import math
import re
import socket
import socketserver
import struct
import threading
from abc import ABC, abstractmethod
from collections import deque
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable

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


class UdpCanBus(CanBus):
    """Lightweight CAN-over-UDP transport for cross-machine CIL (e.g. Dell <-> celebi).

    Wire format (24 bytes, network byte order):
      float64 timestamp_s | uint32 frame_id | uint8 dlc | 3x pad | 8s payload
    """

    _UDP_FMT = "!dIB3x8s"

    def __init__(
        self,
        bind_addr: tuple[str, int] = ("0.0.0.0", 0),
        peer_addr: tuple[str, int] | None = None,
        auto_peer: bool = False,
    ) -> None:
        self.peer_addr = peer_addr
        self.auto_peer = auto_peer
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(bind_addr)
        self._sock.setblocking(False)
        self.local_addr: tuple[str, int] = self._sock.getsockname()
        self.name = f"udp://{self.local_addr[0]}:{self.local_addr[1]}"

    def send(self, frame: CanFrame) -> None:
        if self.peer_addr is None:
            return
        dlc = min(8, len(frame.data))
        padded = frame.data[:8].ljust(8, b"\x00")
        pkt = struct.pack(self._UDP_FMT, float(frame.timestamp_s), int(frame.frame_id) & 0x1FFFFFFF, dlc, padded)
        try:
            self._sock.sendto(pkt, self.peer_addr)
        except OSError:
            pass

    def recv_all(self) -> list[CanFrame]:
        out: list[CanFrame] = []
        while True:
            try:
                pkt, addr = self._sock.recvfrom(64)
            except BlockingIOError:
                break
            if len(pkt) < 24:
                continue
            if self.auto_peer and self.peer_addr is None:
                self.peer_addr = addr
            ts, can_id, dlc, data = struct.unpack(self._UDP_FMT, pkt[:24])
            out.append(CanFrame(timestamp_s=ts, frame_id=can_id & 0x1FFFFFFF, data=data[: min(8, dlc)]))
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

    def reset(self) -> None:
        """Reset internal ECU state between simulation episodes."""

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

    def reset(self) -> None:
        self.status = EcuStatus()
        self.last_cmd = EcuDecodedCommand()
        self._ready_since_s = None
        self._last_rx_s = None
        self._last_hb = None
        self._cycle_times_ms.clear()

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


# ---------------------------------------------------------------------------
# Plant <-> Team ECU bridge (in-process OR network TCP)
# ---------------------------------------------------------------------------


@dataclass
class PlantState:
    """Vehicle plant state published from fsdw sim core to a team ECU simulator."""

    sim_time_s: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    ax: float = 0.0
    ay: float = 0.0
    yaw_rate: float = 0.0
    steering_angle: float = 0.0
    wheel_fl: float = 0.0
    wheel_fr: float = 0.0
    wheel_rl: float = 0.0
    wheel_rr: float = 0.0
    brake_pct: float = 0.0
    motor_pct: float = 0.0
    ami_state: int = 3
    lap_counter: int = 0
    cones_actual: int = 0
    cones_all: int = 0
    res_go: bool = False
    res_emergency: bool = False

    def to_vehicle_state_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "PlantState":
        valid = {f.name for f in cls.__dataclass_fields__.values()}
        return cls(**{k: v for k, v in data.items() if k in valid})


@dataclass
class PlantActuatorCommand:
    """ECU-gated actuator command returned from a team ECU simulator to fsdw sim core."""

    sim_time_s: float = 0.0
    steering_angle_rad: float = 0.0
    acceleration_m_s2: float = 0.0
    as_state: int = AS_OFF
    ebs_state: int = EBS_ARMED
    watchdog_ok: bool = True
    active_fault_mask: int = 0
    fault_summary: str = ""
    tx_frames: int = 0
    rx_frames: int = 0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "PlantActuatorCommand":
        valid = {f.name for f in cls.__dataclass_fields__.values()}
        return cls(**{k: v for k, v in data.items() if k in valid})


def _can_frame_to_dict(frame: CanFrame) -> dict[str, Any]:
    return {
        "timestamp_s": float(frame.timestamp_s),
        "frame_id": int(frame.frame_id),
        "data_hex": frame.data.hex(),
    }


def _can_frame_from_dict(raw: dict[str, Any]) -> CanFrame:
    return CanFrame(
        timestamp_s=float(raw.get("timestamp_s", 0.0)),
        frame_id=int(raw["frame_id"]),
        data=bytes.fromhex(str(raw.get("data_hex", ""))),
    )


def encode_stack_command_frame(
    dbc: DbcDatabase,
    sim_time_s: float,
    steering_angle_rad: float,
    acceleration_m_s2: float,
    heartbeat: int,
    as_ready: bool = True,
    as_finished: bool = False,
    as_emergency: bool = False,
    msg_name: str = "FSDW_Stack_Command",
) -> CanFrame:
    """Encode an autonomy stack command into a canonical CAN frame using the provided DBC."""
    fid, data = dbc.encode(
        msg_name,
        {
            "Steering_target_rad": float(steering_angle_rad),
            "Accel_target_mps2": float(acceleration_m_s2),
            "AS_ready": 1.0 if as_ready else 0.0,
            "AS_finished": 1.0 if as_finished else 0.0,
            "AS_emergency": 1.0 if as_emergency else 0.0,
            "Heartbeat_counter": float(int(heartbeat) % 16),
        },
    )
    return CanFrame(timestamp_s=sim_time_s, frame_id=fid, data=data)


class EcuPlantLink(ABC):
    """Transport-agnostic link between fsdw sim core (plant) and a team's ECU simulator."""

    @abstractmethod
    def reset(self) -> None: ...

    @abstractmethod
    def step(
        self,
        plant: PlantState,
        stack_can_frames: list[CanFrame] | None = None,
    ) -> PlantActuatorCommand: ...

    def close(self) -> None:
        """Release any underlying sockets or resources."""


class InProcessEcuPlantLink(EcuPlantLink):
    """Runs a team's EcuEmulatorPlugin directly in-process (same process / SIL / CI).

    When ``can_bus`` is a ``SocketCanBus`` or ``UdpCanBus``, external autonomy stacks
    (such as ``wheelie-stack`` running on another machine in CIL) exchange CAN frames
    over that bus while ``fsdw`` ticks the plant in lockstep. When ``can_bus`` is a
    ``LoopbackCanBus`` (default), inline ``stack_can_frames`` are routed cleanly without
    echoing ECU TX frames back into RX.
    """

    def __init__(
        self,
        plugin: EcuEmulatorPlugin,
        can_bus: CanBus | None = None,
        tx_bus: CanBus | None = None,
    ) -> None:
        self.plugin = plugin
        self.can_bus: CanBus = can_bus if can_bus is not None else LoopbackCanBus()
        self._is_loopback = isinstance(self.can_bus, LoopbackCanBus)
        self.tx_bus: CanBus | None = tx_bus if tx_bus is not None else (None if self._is_loopback else self.can_bus)
        self.last_tx_frames: list[CanFrame] = []

    def reset(self) -> None:
        self.plugin.reset()
        self.can_bus.recv_all()
        self.last_tx_frames.clear()

    def step(
        self,
        plant: PlantState,
        stack_can_frames: list[CanFrame] | None = None,
    ) -> PlantActuatorCommand:
        if stack_can_frames:
            for f in stack_can_frames:
                self.can_bus.send(f)

        for frame in self.can_bus.recv_all():
            # External CAN transports (SocketCAN / UDP-CAN) do not share sender clocks with
            # the vehicle ECU; stamp arrival with the ECU's own simulation time just like real hardware.
            if not self._is_loopback or frame.timestamp_s <= 0.0:
                frame = CanFrame(timestamp_s=plant.sim_time_s, frame_id=frame.frame_id, data=frame.data)
            self.plugin.on_rx_frame(frame)

        st = self.plugin.tick(
            plant.sim_time_s,
            res_go=plant.res_go,
            res_emergency=plant.res_emergency,
        )
        tx_frames = self.plugin.encode_vehicle_state(plant.sim_time_s, plant.to_vehicle_state_dict())
        self.last_tx_frames = tx_frames
        if self.tx_bus is not None:
            for f in tx_frames:
                self.tx_bus.send(f)

        max_decel = float(getattr(self.plugin, "max_decel_m_s2", 18.0))
        last_cmd: EcuDecodedCommand = getattr(self.plugin, "last_cmd", EcuDecodedCommand())
        if st.as_state == AS_DRIVING and st.ebs_state != EBS_ACTIVATED:
            steer = float(last_cmd.steering_angle_rad)
            accel = float(last_cmd.acceleration_m_s2)
        elif st.as_state == AS_EMERGENCY or st.ebs_state == EBS_ACTIVATED:
            steer = 0.0
            accel = -abs(max_decel)
        else:
            steer = 0.0
            accel = -4.0 if abs(plant.vx) > 0.1 else 0.0

        return PlantActuatorCommand(
            sim_time_s=plant.sim_time_s,
            steering_angle_rad=steer,
            acceleration_m_s2=accel,
            as_state=st.as_state,
            ebs_state=st.ebs_state,
            watchdog_ok=st.watchdog_ok,
            active_fault_mask=st.active_fault_mask,
            fault_summary=st.fault_summary,
            tx_frames=st.tx_frames,
            rx_frames=st.rx_frames,
        )

    def close(self) -> None:
        close_fn = getattr(self.can_bus, "close", None)
        if callable(close_fn):
            close_fn()
        if self.tx_bus is not None and self.tx_bus is not self.can_bus:
            tx_close = getattr(self.tx_bus, "close", None)
            if callable(tx_close):
                tx_close()


class _ThreadedTcpServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True
    daemon_threads = True


class TcpEcuPlantServer:
    """Network server hosted inside a team's standalone ECU daemon (e.g. ``wheelie-ecu``).

    Accepts lockstep JSON-over-TCP plant ticks from ``fsdw`` sim core over localhost
    (same machine, recommended for CIL) or LAN (cross-machine).
    """

    def __init__(
        self,
        ecu_link: InProcessEcuPlantLink,
        bind_host: str = "0.0.0.0",
        bind_port: int = 9700,
        ecu_name: str = "reference-fsg-ecu",
    ) -> None:
        self.ecu_link = ecu_link
        self.ecu_name = ecu_name
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None

        parent = self

        class _Handler(socketserver.StreamRequestHandler):
            def handle(self) -> None:
                try:
                    self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except OSError:
                    pass
                for raw_line in self.rfile:
                    line = raw_line.strip()
                    if not line:
                        continue
                    try:
                        req = json.loads(line.decode("utf-8"))
                        resp = parent._dispatch(req)
                    except Exception as exc:
                        resp = {"ok": False, "error": str(exc)}
                    self.wfile.write((json.dumps(resp) + "\n").encode("utf-8"))
                    self.wfile.flush()

        self._server = _ThreadedTcpServer((bind_host, bind_port), _Handler)
        self.server_address: tuple[str, int] = self._server.server_address

    def _dispatch(self, req: dict[str, Any]) -> dict[str, Any]:
        op = req.get("op")
        with self._lock:
            if op == "ping":
                return {"ok": True, "ecu": self.ecu_name}
            if op == "reset":
                self.ecu_link.reset()
                return {"ok": True}
            if op == "step":
                plant = PlantState.from_dict(req.get("plant", {}))
                raw_frames = req.get("stack_can_frames") or []
                frames = [_can_frame_from_dict(f) for f in raw_frames] if raw_frames else None
                cmd = self.ecu_link.step(plant, stack_can_frames=frames)
                return {"ok": True, "cmd": cmd.to_dict()}
            return {"ok": False, "error": f"Unknown op: {op!r}"}

    def serve_forever(self) -> None:
        self._server.serve_forever()

    def start_background(self) -> None:
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def shutdown(self) -> None:
        self._server.shutdown()
        self._server.server_close()
        self.ecu_link.close()


class TcpEcuPlantClient(EcuPlantLink):
    """Client used by ``fsdw`` sim core to drive an out-of-process team ECU over TCP."""

    def __init__(self, host: str = "127.0.0.1", port: int = 9700, timeout_s: float = 2.0) -> None:
        self.host = host
        self.port = int(port)
        self.timeout_s = float(timeout_s)
        self._sock = socket.create_connection((self.host, self.port), timeout=self.timeout_s)
        self._sock.settimeout(self.timeout_s)
        try:
            self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        self._rfile = self._sock.makefile("rb")
        self._wfile = self._sock.makefile("wb")

    def _rpc(self, payload: dict[str, Any]) -> dict[str, Any]:
        self._wfile.write((json.dumps(payload) + "\n").encode("utf-8"))
        self._wfile.flush()
        line = self._rfile.readline()
        if not line:
            raise ConnectionError(f"ECU server {self.host}:{self.port} closed connection")
        resp = json.loads(line.decode("utf-8"))
        if not resp.get("ok"):
            raise RuntimeError(f"ECU server error: {resp.get('error', 'unknown')}")
        return resp

    def ping(self) -> str:
        return str(self._rpc({"op": "ping"}).get("ecu", ""))

    def reset(self) -> None:
        self._rpc({"op": "reset"})

    def step(
        self,
        plant: PlantState,
        stack_can_frames: list[CanFrame] | None = None,
    ) -> PlantActuatorCommand:
        payload: dict[str, Any] = {"op": "step", "plant": plant.to_vehicle_state_dict()}
        if stack_can_frames:
            payload["stack_can_frames"] = [_can_frame_to_dict(f) for f in stack_can_frames]
        resp = self._rpc(payload)
        return PlantActuatorCommand.from_dict(resp["cmd"])

    def close(self) -> None:
        for obj in (self._wfile, self._rfile, self._sock):
            try:
                obj.close()
            except OSError:
                pass
