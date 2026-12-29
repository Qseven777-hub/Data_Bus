from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from agv_data_loop.core.aligner import (
    DEFAULT_STATE_INTERP_SPECS,
    MultiSensorAligner,
    interpolate_state_payload,
)
from agv_data_loop.core.context_tracker import DrivingContextTracker
from agv_data_loop.core.ring_buffer import SensorRingBuffer


class TestAlignerAndContext(unittest.TestCase):
    def test_monotonic_slot_guard_and_lazy_decode(self) -> None:
        cam_buf = SensorRingBuffer("front_cam", "camera", maxlen=20)
        lid_buf = SensorRingBuffer("main_lidar", "lidar", maxlen=20)

        aligner = MultiSensorAligner(rate_hz=5.0, master_sensor="front_cam", fallback_to_clock=True)
        aligner.register_sensor("front_cam", cam_buf, tolerance_ms=100.0, allow_hold=True)
        aligner.register_sensor("main_lidar", lid_buf, tolerance_ms=100.0, allow_hold=False)

        decode_calls = {"cam": 0, "lid": 0}

        def dec_cam(v: int) -> np.ndarray:
            decode_calls["cam"] += 1
            return np.full((8, 8, 3), v, dtype=np.uint8)

        def dec_lid(v: int) -> np.ndarray:
            decode_calls["lid"] += 1
            return np.full((v, 4), 1.0, dtype=np.float32)

        t0 = 1000.0
        # Push 3 camera frames closely spaced; middle one should NEVER be decoded when unaligned
        cam_buf.push(t0 + 0.00, 10, decoder=dec_cam)
        cam_buf.push(t0 + 0.03, 20, decoder=dec_cam)
        cam_buf.push(t0 + 0.21, 30, decoder=dec_cam)
        lid_buf.push(t0 + 0.01, 16, decoder=dec_lid)

        f1 = aligner.step(clock_now=t0 + 0.21)
        self.assertIsNotNone(f1)
        assert f1 is not None
        self.assertEqual(f1.slot_time, t0 + 0.21)
        self.assertEqual(decode_calls["cam"], 1)  # Only selected sample decoded!
        self.assertEqual(f1.sensors["main_lidar"].status, "skip")  # Outside 100ms tol, allow_hold=False

        # Now master stalls -> clock falls back, must advance monotonically AND never repeat timestamp
        f_blocked = aligner.step(clock_now=t0 + 0.22)  # < 0.5 * period_s -> blocked
        self.assertIsNone(f_blocked)

        f2 = aligner.step(clock_now=t0 + 0.45)
        self.assertIsNotNone(f2)
        assert f2 is not None
        self.assertGreater(f2.slot_time, f1.slot_time)
        self.assertEqual(f2.anchor_source, "clock")

        # Duplicate clock_now rejected strictly
        self.assertIsNone(aligner.step(clock_now=t0 + 0.45))

    def test_context_takeover_retroactive_backfill_and_manual_mark(self) -> None:
        # 5Hz with 0.6s window = 3 frames before and 3 frames after
        tracker = DrivingContextTracker(rate_hz=5.0, takeover_window_seconds=0.6)

        modes = [1, 1, 1, 1, 1, 0, 0, 0, 0, 1, 1, 1]
        #                      ^ k=5: 1->0 takeover edge!
        for k, m in enumerate(modes):
            tracker.step(timestamp=100.0 + k * 0.2, drive_mode=m, e_stop=1 if k == 10 else 0, fault=0)
            if k == 10:
                tracker.trigger_manual_mark("tight_aisle")

        arrs = tracker.export_arrays()
        tf = arrs["takeover_flag"].tolist()
        mm = arrs["manual_mark"].tolist()

        # Window k=5 +- 3 -> indices [2..8] must all be 1!
        self.assertEqual(tf, [0, 0, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0])
        # Manual mark triggered at k=10 -> backfills [7..10] and will continue +3 frames
        self.assertEqual(mm, [0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1])

        summary = tracker.summary()
        self.assertTrue(summary["has_takeover"])
        self.assertEqual(summary["takeover_count"], 1)
        self.assertEqual(summary["e_stop_count"], 1)
        self.assertEqual(summary["manual_mark_count"], 1)
        self.assertEqual(len(summary["segments"]), 3)

    def test_parked_estop_and_fault_no_false_event_while_midrun_rising_edge_kept(self) -> None:
        # Parked at episode start with e_stop=1 and fault=1 -> should NOT emit false events
        tracker = DrivingContextTracker(rate_hz=5.0, takeover_window_seconds=0.6)
        for k in range(5):
            dm = -1 if k == 0 else 0
            tracker.step(timestamp=200.0 + k * 0.2, drive_mode=dm, e_stop=1, fault=1)
        arrs = tracker.export_arrays()
        self.assertEqual(arrs["e_stop"].tolist(), [1, 1, 1, 1, 1])
        self.assertEqual(tracker.summary()["e_stop_count"], 0)
        self.assertEqual(tracker.summary()["fault_count"], 0)

        # Release e_stop mid-run, then press again -> real 0 -> 1 rising edge IS recorded
        tracker.step(timestamp=201.0, drive_mode=0, e_stop=0, fault=0)
        tracker.step(timestamp=201.2, drive_mode=0, e_stop=1, fault=1)
        summary = tracker.summary()
        self.assertEqual(summary["e_stop_count"], 1)
        self.assertEqual(summary["fault_count"], 1)

    def test_10hz_lidar_midpoint_never_skips_available_scan(self) -> None:
        """At 10Hz alignment, a 10Hz LiDAR (allow_hold=False) must advance to unconsumed scan past midpoint."""
        cam_buf = SensorRingBuffer("front_cam", "camera", maxlen=20)
        lid_buf = SensorRingBuffer("front_lidar", "lidar", maxlen=20)

        aligner = MultiSensorAligner(rate_hz=10.0, master_sensor="front_cam", fallback_to_clock=False)
        aligner.register_sensor("front_cam", cam_buf, tolerance_ms=120.0, allow_hold=True)
        aligner.register_sensor("front_lidar", lid_buf, tolerance_ms=120.0, allow_hold=False)

        # Scans arrive at 10Hz: t = 100.00, 100.10, 100.20
        for idx, lt in enumerate((100.00, 100.10, 100.20)):
            lid_buf.push(lt, np.full((8, 4), float(idx + 1), dtype=np.float32))

        # Camera slot f0 at 100.06 consumes closest scan 100.10 (40ms vs 60ms).
        # Next slot f1 at 100.148 is closer to already-consumed 100.10 (48ms) than 100.20 (52ms),
        # so min_exclusive_ts prevents skipping and advances cleanly to unconsumed 100.20.
        cam_buf.push(100.06, np.zeros((4, 4, 3), dtype=np.uint8))
        f0 = aligner.step(clock_now=100.06)
        self.assertIsNotNone(f0)
        assert f0 is not None
        self.assertEqual(f0.sensors["front_lidar"].status, "new")
        self.assertAlmostEqual(f0.sensors["front_lidar"].timestamp, 100.10, places=4)

        cam_buf.push(100.148, np.zeros((4, 4, 3), dtype=np.uint8))
        f1 = aligner.step(clock_now=100.148)
        self.assertIsNotNone(f1)
        assert f1 is not None
        self.assertEqual(f1.sensors["front_lidar"].status, "new")
        self.assertAlmostEqual(f1.sensors["front_lidar"].timestamp, 100.20, places=4)

    def test_find_bracketing_and_exact_hit_and_gap_reject(self) -> None:
        buf = SensorRingBuffer("imu", "can_imu", maxlen=16)
        buf.push(100.00, np.zeros(10, dtype=np.float32))
        buf.push(100.01, np.ones(10, dtype=np.float32))
        buf.push(100.20, np.full(10, 2.0, dtype=np.float32))  # 190ms gap

        # Normal bracket
        br = buf.find_bracketing(100.004, max_gap_s=0.06)
        self.assertIsNotNone(br)
        assert br is not None
        self.assertAlmostEqual(br[0].timestamp, 100.00)
        self.assertAlmostEqual(br[1].timestamp, 100.01)

        # Exact hit
        ex = buf.find_bracketing(100.01, max_gap_s=0.06)
        self.assertIsNotNone(ex)
        assert ex is not None
        self.assertIs(ex[0], ex[1])

        # Rejected across 190ms gap
        self.assertIsNone(buf.find_bracketing(100.10, max_gap_s=0.06))

        # Missing right boundary -> None
        self.assertIsNone(buf.find_bracketing(100.25, max_gap_s=0.06))

    def test_physics_aware_state_interpolation(self) -> None:
        # 1. Chassis dict: linear dims interpolated, discrete gear & context taken from nearest
        c_left = {
            "vector": np.array([10.0, 1.0, 20.0, 0.0, 3.0], dtype=np.float32),
            "context": {"drive_mode": 2, "e_stop": 0, "fault": 0},
        }
        c_right = {
            "vector": np.array([20.0, 3.0, 40.0, 2.0, 1.0], dtype=np.float32),
            "context": {"drive_mode": 1, "e_stop": 1, "fault": 0},
        }
        c_out, ok = interpolate_state_payload(c_left, c_right, 0.25, DEFAULT_STATE_INTERP_SPECS["chassis"])
        self.assertTrue(ok)
        np.testing.assert_allclose(c_out["vector"][:4], [12.5, 1.5, 25.0, 0.5], atol=1e-5)
        self.assertEqual(float(c_out["vector"][4]), 3.0)  # nearest (alpha=0.25 -> left)
        self.assertEqual(c_out["context"]["drive_mode"], 2)

        # 2. IMU heading wrap-around 359.5 <-> 0.5 deg -> midpoint 0.0 deg (NOT 180!)
        imu_l = np.array([0.0, 0.0, 0.1, 0.0, 0.0, -9.8, -1.0, 2.0, 359.5, 4.0], dtype=np.float32)
        imu_r = np.array([0.0, 0.0, 0.3, 0.0, 0.0, -9.8, 1.0, 4.0, 0.5, 4.0], dtype=np.float32)
        imu_mid, ok = interpolate_state_payload(imu_l, imu_r, 0.5, DEFAULT_STATE_INTERP_SPECS["imu"])
        self.assertTrue(ok)
        self.assertAlmostEqual(float(imu_mid[2]), 0.2, places=5)
        self.assertAlmostEqual(float(imu_mid[6]), 0.0, places=5)
        self.assertAlmostEqual(float(imu_mid[8]) % 360.0, 0.0, places=4)
        self.assertEqual(float(imu_mid[9]), 4.0)

        # 3. Localization yaw wrap-around +179.5 <-> -179.5 deg -> midpoint ±180 deg (NOT 0!)
        loc_l = np.array([10.0, 20.0, 1.0, 179.5, 1.0], dtype=np.float32)
        loc_r = np.array([12.0, 24.0, 1.0, -179.5, 2.0], dtype=np.float32)
        loc_mid, ok = interpolate_state_payload(loc_l, loc_r, 0.5, DEFAULT_STATE_INTERP_SPECS["localization"])
        self.assertTrue(ok)
        self.assertAlmostEqual(float(loc_mid[0]), 11.0, places=5)
        self.assertAlmostEqual(abs(float(loc_mid[3])), 180.0, places=4)

        # 4. action_cmd mode transition (wire_enable 0 -> 1) refuses blending & uses nearest
        cmd_l = np.array([0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float32)
        cmd_r = np.array([10.0, 2.0, 0.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], dtype=np.float32)
        cmd_out, ok = interpolate_state_payload(cmd_l, cmd_r, 0.7, DEFAULT_STATE_INTERP_SPECS["action_cmd"])
        self.assertFalse(ok)
        np.testing.assert_allclose(cmd_out, cmd_r)

    def test_aligner_interpolates_state_and_falls_back_cleanly(self) -> None:
        cam_buf = SensorRingBuffer("front_cam", "camera", maxlen=10)
        imu_buf = SensorRingBuffer("imu", "can_imu", maxlen=20)
        aligner = MultiSensorAligner(rate_hz=10.0, master_sensor="front_cam", fallback_to_clock=False)
        aligner.register_sensor("front_cam", cam_buf, tolerance_ms=100.0, allow_hold=True)
        aligner.register_sensor(
            "imu", imu_buf, tolerance_ms=100.0, allow_hold=True, interp_spec=DEFAULT_STATE_INTERP_SPECS["imu"]
        )

        # Bracketed slot at 100.100 between 100.095 and 100.105
        imu_buf.push(100.095, np.array([0.0, 0.0, 0.0, 0.0, 0.0, -9.8, 0.0, 0.0, 359.0, 4.0], dtype=np.float32))
        imu_buf.push(100.105, np.array([0.0, 0.0, 1.0, 0.0, 0.0, -9.8, 0.0, 0.0, 1.0, 4.0], dtype=np.float32))
        cam_buf.push(100.100, np.zeros((4, 4, 3), dtype=np.uint8))

        f0 = aligner.step(clock_now=100.12)
        assert f0 is not None
        iv = f0.sensors["imu"]
        self.assertEqual(iv.status, "new")
        self.assertTrue(iv.interpolated)
        self.assertAlmostEqual(iv.offset_ms, 0.0, places=5)
        self.assertAlmostEqual(iv.bracket_span_ms, 10.0, places=3)
        self.assertAlmostEqual(float(iv.data[2]), 0.5, places=5)
        self.assertAlmostEqual(float(iv.data[8]) % 360.0, 0.0, places=4)

        # Unbracketed slot at 100.200 (no right sample yet) falls back to hold cleanly
        cam_buf.push(100.200, np.zeros((4, 4, 3), dtype=np.uint8))
        f1 = aligner.step(clock_now=100.22)
        assert f1 is not None
        iv1 = f1.sensors["imu"]
        self.assertFalse(iv1.interpolated)
        self.assertEqual(iv1.status, "new")  # closest sample 100.105 within 100ms tol
        self.assertAlmostEqual(iv1.offset_ms, -95.0, places=3)
        st = aligner.get_stats_snapshot()["imu"]
        self.assertEqual(st["new"] + st["hold"] + st["skip"], 2)


if __name__ == "__main__":
    unittest.main()
