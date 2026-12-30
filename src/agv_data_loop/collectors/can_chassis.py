"""Standalone SocketCAN parser for the bus chassis feedback bus.

Protocol ``bus`` decodes the 29-bit extended feedback frames defined by
``NewZt_zhd_1005.dbc`` (``0x0C01A5A7`` Steer_Feedback and ``0x0C02A5A7``
Drive_Feedback). An optional generic ``dbc`` mode can decode simple chassis
signals (``steering_deg`` / ``speed_mps`` / ``throttle_pct`` / ``brake_mpa`` /
``gear``) from any standard DBC file.

Zero dependency on main-project ROS messages or external CAN libraries.
"""

from __future__ import annotations

import struct
import threading
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from ..config import CanChassisConfig, resolve_dbc_path
from ..core.ring_buffer import SensorRingBuffer
from .base import BaseCollector, RateMeter
from .can_utils import CAN_EFF_FLAG, CAN_EFF_MASK, DbcRuleSet, SocketCanReader


# Feedback frame IDs (29-bit extended) from NewZt_zhd_1005.dbc
BUS_STEER_FEEDBACK_ID = 0x0C01A5A7
BUS_DRIVE_FEEDBACK_ID = 0x0C02A5A7


def encode_bus_feedback_frames(
    steering_deg: float = 0.0,
    speed_mps: float = 0.0,
    gear_raw: int = 1,
    throttle_pct: float = 0.0,
    brake_pedal_pct: float = 0.0,
    drive_mode: int = 1,
    e_stop: int = 0,
) -> List[Tuple[int, bytes]]:
    """Synthesize bus chassis feedback frames (used by simulation and tests).

    ``gear_raw`` follows the DBC ``Gear_signal`` values: 0 neutral, 1 drive, 2 reverse.
    ``speed_mps`` is the unsigned vehicle speed magnitude (the decoder applies the
    reverse sign from ``gear_raw``).
    """
    steer_raw = max(0, min(65535, int(round((float(steering_deg) + 1575.0) / 0.1))))
    steer_payload = struct.pack("<H", steer_raw) + b"\x00" * 6

    gear = int(gear_raw) & 0x03
    accel_raw = max(0, min(255, int(round(max(0.0, float(throttle_pct)) / 0.4))))
    brake_raw = max(0, min(255, int(round(max(0.0, float(brake_pedal_pct)) / 0.4))))
    v_speed_kmh = abs(float(speed_mps)) * 3.6
    v_speed_raw = max(0, min(255, int(round(v_speed_kmh / 0.5))))
    state_bits = ((int(drive_mode) & 0x03) << 4) | ((int(e_stop) & 0x03) << 6)
    drive_payload = bytes([gear, accel_raw, brake_raw, v_speed_raw, state_bits, 0, 0, 0])
    return [
        (BUS_STEER_FEEDBACK_ID, steer_payload),
        (BUS_DRIVE_FEEDBACK_ID, drive_payload),
    ]


class ChassisCanCollector(BaseCollector):
    """Decodes bus chassis kinematics and safety flags from SocketCAN frames."""

    def __init__(
        self,
        cfg: CanChassisConfig,
        chassis_buffer: SensorRingBuffer,
        enable_socket: bool = True,
    ) -> None:
        self.cfg = cfg
        self.chassis_buffer = chassis_buffer
        self.enable_socket = enable_socket

        self._lock = threading.Lock()
        self._dbc: Optional[DbcRuleSet] = (
            DbcRuleSet.from_file(resolve_dbc_path(cfg.dbc_path))
            if cfg.protocol == "dbc" and cfg.dbc_path
            else None
        )

        # Stateful decoded telemetry registers (generic chassis state vector)
        self._steering_deg: float = 0.0
        self._speed_mps: float = 0.0
        self._throttle_pct: float = 0.0
        self._brake_mpa: float = 0.0
        self._gear: int = 0
        self._drive_mode: int = -1
        self._e_stop: int = 0
        self._fault: int = 0
        self._soc_pct: float = 0.0
        self._mileage_km: float = 0.0

        self._recording_active: bool = True
        self._idle_push_interval_s: float = 0.1
        self._last_chassis_push_ts: float = 0.0
        self._chassis_rate = RateMeter(window_s=1.0, stale_after_s=2.0)

        self._reader: Optional[SocketCanReader] = None
        if self.cfg.enabled and self.enable_socket:
            self._reader = SocketCanReader(
                self.cfg.channel,
                self.process_can_frame,
                can_ids=self.expected_can_ids(),
            )

    def expected_can_ids(self) -> List[int]:
        if self._dbc is not None:
            return sorted(self._dbc.messages.keys())
        # 29-bit extended frames: kernel filter/callback keep CAN_EFF_FLAG
        return [CAN_EFF_FLAG | BUS_STEER_FEEDBACK_ID, CAN_EFF_FLAG | BUS_DRIVE_FEEDBACK_ID]

    def set_recording_active(self, active: bool) -> None:
        with self._lock:
            self._recording_active = bool(active)
            if self._recording_active:
                self._last_chassis_push_ts = 0.0

    def start(self) -> None:
        if self._reader is not None:
            self._reader.start()

    def stop(self) -> None:
        if self._reader is not None:
            self._reader.stop()

    def process_can_frame(self, can_id: int, data: bytes, recv_ts: float) -> None:
        """Decode a single raw CAN frame and push the standardized chassis state."""
        payload = bytes(data[:8]).ljust(8, b"\x00")
        push_chassis = False

        with self._lock:
            if self._dbc is not None:
                vals = self._dbc.decode_frame(can_id, payload)
                if vals:
                    if "steering_deg" in vals:
                        self._steering_deg = float(vals["steering_deg"])
                        push_chassis = True
                    if "speed_mps" in vals:
                        self._speed_mps = float(vals["speed_mps"])
                        push_chassis = True
                    if "throttle_pct" in vals:
                        self._throttle_pct = float(vals["throttle_pct"])
                    if "brake_mpa" in vals:
                        self._brake_mpa = float(vals["brake_mpa"])
                    if "gear" in vals:
                        self._gear = int(round(float(vals["gear"])))
            else:
                cid = int(can_id) & CAN_EFF_MASK
                if cid == BUS_STEER_FEEDBACK_ID:  # Steer_Feedback
                    raw_steer = struct.unpack_from("<H", payload, 0)[0]
                    self._steering_deg = float(raw_steer) * 0.1 - 1575.0
                    push_chassis = True
                elif cid == BUS_DRIVE_FEEDBACK_ID:  # Drive_Feedback
                    gear_raw = int(payload[0] & 0x03)             # Gear_signal bits0..1
                    acc_pedal_pct = float(payload[1]) * 0.4       # ACC_pedal bits8..15 (%)
                    v_speed_kmh = float(payload[3]) * 0.5         # V_speed bits24..31 (km/h)
                    state_bits = int(payload[4])
                    self._gear = -1 if gear_raw == 2 else gear_raw
                    self._speed_mps = (-v_speed_kmh if gear_raw == 2 else v_speed_kmh) / 3.6
                    self._throttle_pct = acc_pedal_pct
                    self._drive_mode = int((state_bits >> 4) & 0x03)  # Veh_running_state bits36..37
                    self._e_stop = 1 if ((state_bits >> 6) & 0x03) != 0 else 0  # Emergency_break bits38..39
                    push_chassis = True

            if push_chassis:
                self._chassis_rate.tick()
                if not self._recording_active:
                    if (recv_ts - self._last_chassis_push_ts) < self._idle_push_interval_s:
                        push_chassis = False
                    else:
                        self._last_chassis_push_ts = recv_ts

            if push_chassis:
                c_vec = np.array(
                    [
                        self._steering_deg,
                        self._speed_mps,
                        self._throttle_pct,
                        self._brake_mpa,
                        float(self._gear),
                    ],
                    dtype=np.float32,
                )
                ctx = {
                    "drive_mode": self._drive_mode,
                    "e_stop": self._e_stop,
                    "fault": self._fault,
                    "soc_pct": round(self._soc_pct, 1),
                    "mileage_km": round(self._mileage_km, 2),
                }
                c_summary = {
                    "speed_mps": round(self._speed_mps, 3),
                    "steering_deg": round(self._steering_deg, 2),
                    "throttle_pct": round(self._throttle_pct, 1),
                    "gear": self._gear,
                    "drive_mode": self._drive_mode,
                    "e_stop": self._e_stop,
                }

        if push_chassis:
            self.chassis_buffer.push(
                timestamp=recv_ts,
                payload={"vector": c_vec, "context": ctx},
                summary=c_summary,
            )

    def raw_rates(self) -> Dict[str, float]:
        return {"chassis": self._chassis_rate.hz()}

    def status(self) -> Dict[str, Any]:
        return {
            "enabled": self.cfg.enabled,
            "channel": self.cfg.channel,
            "protocol": self.cfg.protocol,
            "bound": self._reader.bound if self._reader else False,
            "frames_read": self._reader.frames_read if self._reader else 0,
            "kernel_filter_active": self._reader.kernel_filter_active if self._reader else False,
            "kernel_timestamp_active": self._reader.kernel_timestamp_active if self._reader else False,
            "recording_active": self._recording_active,
            "last_error": self._reader.last_error if self._reader else "",
        }
