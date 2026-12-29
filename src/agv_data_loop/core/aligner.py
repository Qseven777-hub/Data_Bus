"""Multi-sensor fixed-rate time aligner with strict monotonic timestamp guard, bounded hold, and lazy decode."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, Optional, Tuple

import numpy as np

from .ring_buffer import BufferSample, SensorRingBuffer


@dataclass(frozen=True)
class InterpolationSpec:
    """Physics-aware temporal interpolation rules for continuous state vectors."""

    linear_dims: Tuple[int, ...] = ()
    angle_360_dims: Tuple[int, ...] = ()
    angle_180_dims: Tuple[int, ...] = ()
    require_equal_dims: Tuple[int, ...] = ()
    max_gap_s: float = 0.08


DEFAULT_STATE_INTERP_SPECS: Dict[str, InterpolationSpec] = {
    # [steering_deg, speed_mps, throttle_pct, brake_mpa, gear(discrete)]
    "chassis": InterpolationSpec(linear_dims=(0, 1, 2, 3), max_gap_s=0.08),
    # [fork_height_m, pitch_raw, clamp_width_m, lateral_shift_m, left_travel_m, right_travel_m]
    "arm": InterpolationSpec(linear_dims=(0, 1, 2, 3, 4, 5), max_gap_s=0.08),
    # [steer, speed, brake, gear, fork_mode, fork_h, tilt_mode, tilt_raw, clamp_mode, clamp_w, lat_mode, lat_m, wire_en]
    "action_cmd": InterpolationSpec(
        linear_dims=(0, 1, 2, 5, 7, 9, 11),
        require_equal_dims=(3, 4, 6, 8, 10, 12),
        max_gap_s=0.08,
    ),
    # [wx, wy, wz, ax, ay, az, roll, pitch, heading(0..360), ins_status(discrete)]
    "imu": InterpolationSpec(
        linear_dims=(0, 1, 2, 3, 4, 5, 6, 7),
        angle_360_dims=(8,),
        max_gap_s=0.06,
    ),
    # [lat, lon, alt, vel_e, vel_n, vel_u, std_e, std_n, sats(discrete), gnss_status(discrete)]
    "rtk": InterpolationSpec(
        linear_dims=(0, 1, 2, 3, 4, 5, 6, 7),
        max_gap_s=0.06,
    ),
    # [map_x, map_y, map_z, yaw(-180..180), speed]
    "localization": InterpolationSpec(
        linear_dims=(0, 1, 2, 4),
        angle_180_dims=(3,),
        max_gap_s=0.06,
    ),
}


def _interp_angle_shortest(a_deg: float, b_deg: float, alpha: float, wrap_360: bool) -> float:
    """Interpolate along the shortest circular arc in degrees."""
    delta = (b_deg - a_deg + 180.0) % 360.0 - 180.0
    val = a_deg + alpha * delta
    if wrap_360:
        return val % 360.0
    return (val + 180.0) % 360.0 - 180.0


def interpolate_state_payload(
    left_val: Any,
    right_val: Any,
    alpha: float,
    spec: InterpolationSpec,
) -> Tuple[Any, bool]:
    """Interpolate two decoded state payloads at normalized weight `alpha` in `[0, 1]`.

    Returns `(value, did_interpolate)`. Discrete fields and `chassis` context dict always
    use nearest-neighbor selection (`left` when `alpha <= 0.5`, else `right`).
    """
    nearest = left_val if alpha <= 0.5 else right_val
    if alpha <= 1e-9:
        return left_val, True
    if alpha >= 1.0 - 1e-9:
        return right_val, True

    is_chassis_dict = isinstance(left_val, dict) and isinstance(right_val, dict)
    if is_chassis_dict:
        lv = left_val.get("vector")
        rv = right_val.get("vector")
        ctx = left_val.get("context") if alpha <= 0.5 else right_val.get("context")
    else:
        lv = left_val
        rv = right_val
        ctx = None

    if lv is None or rv is None:
        return nearest, False

    a_arr = np.asarray(lv)
    b_arr = np.asarray(rv)
    if a_arr.ndim != 1 or b_arr.shape != a_arr.shape:
        return nearest, False

    a64 = a_arr.astype(np.float64, copy=False)
    b64 = b_arr.astype(np.float64, copy=False)
    dim = int(a64.shape[0])

    # Avoid blending across discrete mode transitions (e.g. wire_enable or fork/clamp mode changes)
    for d in spec.require_equal_dims:
        if 0 <= d < dim:
            if not (np.isfinite(a64[d]) and np.isfinite(b64[d])) or a64[d] != b64[d]:
                return nearest, False

    out64 = (a64 if alpha <= 0.5 else b64).copy()
    for d in spec.linear_dims:
        if 0 <= d < dim and np.isfinite(a64[d]) and np.isfinite(b64[d]):
            out64[d] = (1.0 - alpha) * a64[d] + alpha * b64[d]
    for d in spec.angle_360_dims:
        if 0 <= d < dim and np.isfinite(a64[d]) and np.isfinite(b64[d]):
            out64[d] = _interp_angle_shortest(float(a64[d]), float(b64[d]), alpha, wrap_360=True)
    for d in spec.angle_180_dims:
        if 0 <= d < dim and np.isfinite(a64[d]) and np.isfinite(b64[d]):
            out64[d] = _interp_angle_shortest(float(a64[d]), float(b64[d]), alpha, wrap_360=False)

    out_dtype = a_arr.dtype if np.issubdtype(a_arr.dtype, np.floating) else np.float32
    vec_out = out64.astype(out_dtype, copy=False)
    if is_chassis_dict:
        return {"vector": vec_out, "context": ctx}, True
    return vec_out, True


@dataclass
class RegisteredSensor:
    name: str
    buffer: SensorRingBuffer
    tolerance_s: float
    allow_hold: bool = True
    max_hold_s: float = 1.0
    interp_spec: Optional[InterpolationSpec] = None


@dataclass
class AlignedSensorValue:
    status: str  # "new" | "hold" | "skip"
    timestamp: float
    offset_ms: float
    data: Any
    interpolated: bool = False
    bracket_span_ms: float = 0.0


@dataclass
class AlignedFrame:
    slot_time: float
    anchor_source: str  # master sensor name, "clock", or "explicit"
    sensors: Dict[str, AlignedSensorValue] = field(default_factory=dict)


class MultiSensorAligner:
    """Aligns asynchronous multi-rate sensors onto a strictly monotonic target rate grid."""

    def __init__(
        self,
        rate_hz: float = 10.0,
        master_sensor: str = "front_cam",
        fallback_to_clock: bool = True,
    ) -> None:
        if rate_hz <= 0:
            raise ValueError("rate_hz must be > 0")
        self.rate_hz = float(rate_hz)
        self.period_s = 1.0 / self.rate_hz
        self.master_sensor = master_sensor
        self.fallback_to_clock = bool(fallback_to_clock)

        self._sensors: Dict[str, RegisteredSensor] = {}
        self.reset_episode_state()

    def register_sensor(
        self,
        name: str,
        buffer: SensorRingBuffer,
        tolerance_ms: float = 100.0,
        allow_hold: bool = True,
        max_hold_s: float = 1.0,
        interp_spec: Optional[InterpolationSpec] = None,
    ) -> None:
        self._sensors[name] = RegisteredSensor(
            name=name,
            buffer=buffer,
            tolerance_s=max(0.001, float(tolerance_ms) / 1000.0),
            allow_hold=allow_hold,
            max_hold_s=max(0.0, float(max_hold_s)),
            interp_spec=interp_spec,
        )
        self._stats.setdefault(name, {"new": 0, "hold": 0, "skip": 0})

    def unregister_sensor(self, name: str) -> None:
        self._sensors.pop(name, None)
        self._last_matched_sample.pop(name, None)
        self._last_decoded_data.pop(name, None)
        self._last_data_ts.pop(name, None)
        self._stats.pop(name, None)

    def set_master_sensor(self, master_sensor: str) -> None:
        self.master_sensor = str(master_sensor or "").strip()
        self.last_master_ts = None

    def reset_episode_state(self) -> None:
        """Full reset for starting a fresh recording session."""
        self.last_slot_t: Optional[float] = None
        self.last_master_ts: Optional[float] = None
        self._last_matched_sample: Dict[str, BufferSample] = {}
        self._last_decoded_data: Dict[str, Any] = {}
        self._last_data_ts: Dict[str, float] = {}
        self._stats: Dict[str, Dict[str, int]] = {
            name: {"new": 0, "hold": 0, "skip": 0} for name in self._sensors
        }

    def reset_for_split(self) -> None:
        """Reset per-episode counters while keeping continuity state across seamless auto-splits."""
        self._stats = {name: {"new": 0, "hold": 0, "skip": 0} for name in self._sensors}

    def get_stats_snapshot(self) -> Dict[str, Dict[str, int]]:
        return {k: dict(v) for k, v in self._stats.items()}

    def _select_slot_time(self, clock_now: float) -> Optional[tuple[float, str]]:
        """Determine a strictly monotonic slot timestamp, protecting against stalled master sensors."""
        master_reg = self._sensors.get(self.master_sensor)
        master_sample = master_reg.buffer.latest_sample() if master_reg is not None else None
        master_ts = master_sample.timestamp if master_sample is not None else None

        # Master is fresh if a new sample arrived whose timestamp is strictly advancing
        # and within reasonable wall-clock proximity (so cross-sensor timestamps align).
        master_fresh = (
            master_ts is not None
            and (self.last_master_ts is None or master_ts > self.last_master_ts + 1e-6)
            and (self.last_slot_t is None or master_ts > self.last_slot_t + 1e-6)
            and abs(clock_now - master_ts) <= max(1.0, 3.0 * self.period_s)
        )

        if master_fresh and master_ts is not None:
            if self.last_slot_t is not None and (master_ts - self.last_slot_t) < 0.4 * self.period_s:
                return None
            self.last_master_ts = master_ts
            return master_ts, self.master_sensor

        if not self.fallback_to_clock:
            return None

        if self.last_slot_t is not None:
            if clock_now <= self.last_slot_t + 1e-6:
                return None
            if (clock_now - self.last_slot_t) < 0.5 * self.period_s:
                return None

        return clock_now, "clock"

    def step(self, clock_now: float, explicit_slot_time: Optional[float] = None) -> Optional[AlignedFrame]:
        """Produce one aligned multi-sensor frame or None if monotonic/period guard blocks it."""
        if explicit_slot_time is not None:
            if self.last_slot_t is not None and explicit_slot_time <= self.last_slot_t + 1e-6:
                return None
            slot_t = float(explicit_slot_time)
            anchor = "explicit"
        else:
            chosen = self._select_slot_time(clock_now)
            if chosen is None:
                return None
            slot_t, anchor = chosen

        self.last_slot_t = slot_t
        aligned: Dict[str, AlignedSensorValue] = {}

        for name, spec in self._sensors.items():
            stat = self._stats.setdefault(name, {"new": 0, "hold": 0, "skip": 0})
            prev_sample = self._last_matched_sample.get(name)

            if spec.interp_spec is not None:
                bracket = spec.buffer.find_bracketing(slot_t, spec.interp_spec.max_gap_s)
                if bracket is not None:
                    left_s, right_s = bracket
                    left_dec = left_s.decode()
                    right_dec = right_s.decode()
                    span_s = right_s.timestamp - left_s.timestamp
                    if span_s <= 1e-12:
                        alpha = 0.0
                    else:
                        alpha = min(1.0, max(0.0, (slot_t - left_s.timestamp) / span_s))
                    interp_val, did_interp = interpolate_state_payload(
                        left_dec, right_dec, alpha, spec.interp_spec
                    )
                    if did_interp:
                        self._last_matched_sample[name] = right_s if alpha > 0.5 else left_s
                        self._last_decoded_data[name] = interp_val
                        self._last_data_ts[name] = slot_t
                        stat["new"] += 1
                        aligned[name] = AlignedSensorValue(
                            status="new",
                            timestamp=slot_t,
                            offset_ms=0.0,
                            data=interp_val,
                            interpolated=True,
                            bracket_span_ms=span_s * 1000.0,
                        )
                        continue
                    # Mode transition / non-interpolatable -> use nearest sample cleanly
                    chosen_s = left_s if alpha <= 0.5 else right_s
                    chosen_dec = left_dec if alpha <= 0.5 else right_dec
                    self._last_matched_sample[name] = chosen_s
                    self._last_decoded_data[name] = chosen_dec
                    self._last_data_ts[name] = chosen_s.timestamp
                    stat["new"] += 1
                    aligned[name] = AlignedSensorValue(
                        status="new",
                        timestamp=chosen_s.timestamp,
                        offset_ms=(chosen_s.timestamp - slot_t) * 1000.0,
                        data=chosen_dec,
                        interpolated=False,
                        bracket_span_ms=span_s * 1000.0,
                    )
                    continue

            min_ts = prev_sample.timestamp if (not spec.allow_hold and prev_sample is not None) else None
            sample = spec.buffer.find_nearest(slot_t, spec.tolerance_s, min_exclusive_ts=min_ts)

            if sample is not None:
                is_same = prev_sample is sample or (
                    prev_sample is not None and abs(prev_sample.timestamp - sample.timestamp) < 1e-9
                )
                decoded = sample.decode()
                self._last_matched_sample[name] = sample
                self._last_decoded_data[name] = decoded
                self._last_data_ts[name] = sample.timestamp
                offset_ms = (sample.timestamp - slot_t) * 1000.0

                if is_same and spec.allow_hold:
                    stat["hold"] += 1
                    aligned[name] = AlignedSensorValue(
                        status="hold", timestamp=sample.timestamp, offset_ms=offset_ms, data=decoded
                    )
                elif is_same and not spec.allow_hold:
                    stat["skip"] += 1
                    aligned[name] = AlignedSensorValue(
                        status="skip", timestamp=0.0, offset_ms=0.0, data=None
                    )
                else:
                    stat["new"] += 1
                    aligned[name] = AlignedSensorValue(
                        status="new", timestamp=sample.timestamp, offset_ms=offset_ms, data=decoded
                    )
            else:
                prev_ts = self._last_data_ts.get(name)
                can_hold = (
                    spec.allow_hold
                    and name in self._last_decoded_data
                    and prev_ts is not None
                    and 0.0 <= (slot_t - prev_ts) <= spec.max_hold_s
                )
                if can_hold and prev_ts is not None:
                    stat["hold"] += 1
                    aligned[name] = AlignedSensorValue(
                        status="hold",
                        timestamp=prev_ts,
                        offset_ms=(prev_ts - slot_t) * 1000.0,
                        data=self._last_decoded_data[name],
                    )
                else:
                    stat["skip"] += 1
                    aligned[name] = AlignedSensorValue(
                        status="skip", timestamp=0.0, offset_ms=0.0, data=None
                    )

        return AlignedFrame(slot_time=slot_t, anchor_source=anchor, sensors=aligned)
