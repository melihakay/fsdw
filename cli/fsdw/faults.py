"""Seeded scenario fault injection (GNSS/RTK, IMU, wheel speeds, actuator lag, RES trigger).

Every injected fault is recorded deterministically so its effect appears in run reports.
"""

from __future__ import annotations

import random
from dataclasses import dataclass, field
from typing import Any

SUPPORTED_FAULTS = {
    "rtk_downgrade",
    "gnss_outage",
    "imu_spike",
    "wheel_speed_failure",
    "actuator_lag_spike",
    "res_emergency_trigger",
    "lidar_packet_drop",
}


@dataclass
class FaultSpec:
    kind: str
    start_time_s: float
    duration_s: float = 1.0
    magnitude: float = 1.0
    params: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.kind not in SUPPORTED_FAULTS:
            raise ValueError(f"Unsupported fault kind '{self.kind}'; expected one of {sorted(SUPPORTED_FAULTS)}")


class FaultInjector:
    """Evaluates timed or seeded random faults during simulation steps."""

    def __init__(self, faults: list[FaultSpec], seed: int = 7) -> None:
        self._faults = list(faults)
        self._rng = random.Random(seed)
        self._triggered_indices: set[int] = set()
        self.event_log: list[dict[str, Any]] = []

    def reset(self, seed: int = 7) -> None:
        self._rng.seed(seed)
        self._triggered_indices.clear()
        self.event_log.clear()

    def active_faults(self, sim_time_s: float) -> list[FaultSpec]:
        active: list[FaultSpec] = []
        for idx, f in enumerate(self._faults):
            if f.start_time_s <= sim_time_s <= (f.start_time_s + f.duration_s):
                active.append(f)
                if idx not in self._triggered_indices:
                    self._triggered_indices.add(idx)
                    self.event_log.append(
                        {
                            "time": sim_time_s,
                            "type": "FAULT_INJECTED",
                            "cone_id": -1,
                            "penalty_seconds": 0.0,
                            "details": f"{f.kind} (duration={f.duration_s:.2f}s, mag={f.magnitude})",
                        }
                    )
        return active

    def apply_to_sensors(self, sim_time_s: float, imu: dict[str, float], gnss: dict[str, Any]) -> dict[str, Any]:
        """Mutate sensor dictionaries according to active faults and return fault flags."""
        flags = {
            "wheel_speed_valid": True,
            "drop_lidar_packet": False,
            "res_emergency": False,
            "extra_actuator_delay_ms": 0.0,
        }
        for f in self.active_faults(sim_time_s):
            if f.kind == "rtk_downgrade":
                gnss["rtk_status"] = 2  # RTK_FLOAT
                gnss["x"] = float(gnss.get("x", 0.0)) + self._rng.gauss(0.0, 0.35 * f.magnitude)
                gnss["y"] = float(gnss.get("y", 0.0)) + self._rng.gauss(0.0, 0.35 * f.magnitude)
            elif f.kind == "gnss_outage":
                gnss["rtk_status"] = 0  # NO_FIX
            elif f.kind == "imu_spike":
                imu["ax"] = float(imu.get("ax", 0.0)) + 15.0 * f.magnitude
                imu["gz"] = float(imu.get("gz", 0.0)) + 3.0 * f.magnitude
            elif f.kind == "wheel_speed_failure":
                flags["wheel_speed_valid"] = False
            elif f.kind == "lidar_packet_drop":
                flags["drop_lidar_packet"] = True
            elif f.kind == "res_emergency_trigger":
                flags["res_emergency"] = True
            elif f.kind == "actuator_lag_spike":
                flags["extra_actuator_delay_ms"] = max(flags["extra_actuator_delay_ms"], 100.0 * f.magnitude)
        return flags
