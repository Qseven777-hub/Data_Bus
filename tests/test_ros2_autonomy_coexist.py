from __future__ import annotations

import os
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from agv_data_loop.collectors.ros2_std_bridge import (
    Ros2StdBridgeCollector,
    choose_subscription_reliability,
)
from agv_data_loop.config import AppConfig, CameraSpec, LidarSpec, load_config
from agv_data_loop.core.engine import DataLoopEngine
from agv_data_loop.core.ring_buffer import SensorRingBuffer


class TestRos2AutonomyCoexist(unittest.TestCase):
    def test_clamp_flipcar_ros2_profile_defaults(self) -> None:
        """clamp_flipcar_ros2 configures all 3 cams + 3 lidars as read-only ROS2 on domain 187."""
        cfg = load_config("clamp_flipcar_ros2", apply_runtime_overrides=False)
        self.assertEqual(cfg.profile_name, "clamp_flipcar_ros2")
        self.assertEqual(cfg.ros2_rmw, "rmw_cyclonedds_cpp")
        self.assertEqual(cfg.ros2_domain_id, 187)
        self.assertTrue(cfg.ros2_prefer_best_effort)
        self.assertFalse(cfg.auto_bringup_sensors)
        self.assertFalse(cfg.simulation_mode)

        self.assertEqual(cfg.can_chassis.channel, "can0")
        self.assertEqual(cfg.can_chassis.protocol, "jiabao_new")
        self.assertEqual(cfg.can_ins.channel, "can1")
        self.assertEqual(cfg.can_ins.protocol, "huace_ins")

        cams = cfg.enabled_cameras()
        self.assertEqual([c.name for c in cams], ["front_cam", "left_cam", "right_cam"])
        for c in cams:
            self.assertEqual(c.source, "ros2")
            self.assertEqual(c.msg_type, "Image")
            self.assertEqual((c.width, c.height), (1920, 1080))
            self.assertEqual(c.fps, 5)
            self.assertFalse(c.undistort)
        self.assertEqual(
            [c.topic for c in cams],
            [
                "/camera/color/front_image_raw",
                "/camera/color/left_image_raw",
                "/camera/color/right_image_raw",
            ],
        )

        lids = cfg.enabled_lidars()
        self.assertEqual([l.name for l in lids], ["front_lidar", "left_lidar", "right_lidar"])
        for l in lids:
            self.assertEqual(l.source, "ros2")
        self.assertEqual([l.topic for l in lids], ["/front_points", "/left_lidar", "/right_lidar"])

        self.assertEqual(cfg.effective_master_sensor(), "front_cam")
        self.assertEqual(cfg.alignment.rate_hz, 5.0)
        self.assertEqual(cfg.alignment.record_mode, "full")

    def test_domain_id_validation(self) -> None:
        cfg = AppConfig(vehicle_id="clamp_agv_01", ros2_domain_id=233)
        with self.assertRaises(ValueError):
            cfg.validate()
        cfg2 = AppConfig(vehicle_id="clamp_agv_01", ros2_domain_id=-1)
        with self.assertRaises(ValueError):
            cfg2.validate()
        cfg3 = AppConfig(vehicle_id="clamp_agv_01", ros2_domain_id=187)
        cfg3.validate()
        self.assertEqual(cfg3.ros2_domain_id, 187)

    def test_choose_subscription_reliability_prefers_best_effort_when_enabled(self) -> None:
        # Autonomy coexistence mode: always BEST_EFFORT (compatible with RELIABLE & BEST_EFFORT pubs)
        self.assertEqual(choose_subscription_reliability("RELIABLE", prefer_best_effort=True), ("BEST_EFFORT", "BEST_EFFORT"))
        self.assertEqual(choose_subscription_reliability("BEST_EFFORT", prefer_best_effort=True), ("BEST_EFFORT", "BEST_EFFORT"))
        self.assertEqual(choose_subscription_reliability(None, prefer_best_effort=True), ("BEST_EFFORT", "BEST_EFFORT_DEFAULT"))

        # Legacy mode: mirror publisher reliability
        self.assertEqual(choose_subscription_reliability("RELIABLE", prefer_best_effort=False), ("RELIABLE", "RELIABLE"))
        self.assertEqual(choose_subscription_reliability("BEST_EFFORT", prefer_best_effort=False), ("BEST_EFFORT", "BEST_EFFORT"))
        self.assertEqual(choose_subscription_reliability(None, prefer_best_effort=False), ("BEST_EFFORT", "BEST_EFFORT_DEFAULT"))

    def test_ros2_bridge_propagates_domain_qos_and_workspace_discovery(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            fake_syc = tmp_path / "Syc_demo_agv"
            (fake_syc / "install" / "decision_msgs").mkdir(parents=True)

            cfg = load_config("clamp_flipcar_ros2", apply_runtime_overrides=False)
            cfg.storage.root_dir = str(tmp_path / "store")
            cfg.can_chassis.enabled = False
            cfg.can_ins.enabled = False
            cfg.perception_workspace_dir = str(fake_syc)

            eng = DataLoopEngine(cfg, base_dir=tmp_path)
            try:
                self.assertIsNotNone(eng.ros2_collector)
                self.assertEqual(eng.ros2_collector.ros2_domain_id, 187)
                self.assertTrue(eng.ros2_collector.prefer_best_effort)
                self.assertIn(fake_syc, eng.ros2_collector.extra_workspaces)
                self.assertEqual(eng.v4l2_collectors, {})

                st = eng.ros2_collector.status()
                self.assertTrue(st["prefer_best_effort"])
                if "ROS_DOMAIN_ID" not in os.environ:
                    self.assertEqual(st["domain_id"], "187")

                settings = eng.get_settings()
                self.assertEqual(settings["ros2_domain_id"], 187)
                self.assertTrue(settings["ros2_prefer_best_effort"])

                # Verify full vs vla_only subscription toggling on ROS2 collector
                eng.ros2_collector.set_recording_active(True, wait_sync_s=0.0, wait_first_frame_s=0.0, include_lidars=True)
                cams_full, lids_full = eng.ros2_collector.desired_active_sensors()
                self.assertEqual(cams_full, {"front_cam", "left_cam", "right_cam"})
                self.assertEqual(lids_full, {"front_lidar", "left_lidar", "right_lidar"})

                eng.ros2_collector.set_recording_active(True, wait_sync_s=0.0, wait_first_frame_s=0.0, include_lidars=False)
                cams_vla, lids_vla = eng.ros2_collector.desired_active_sensors()
                self.assertEqual(cams_vla, {"front_cam", "left_cam", "right_cam"})
                self.assertEqual(lids_vla, set())
            finally:
                eng.stop()

    def test_ros2_5hz_high_transport_delay_aligns_3cam_and_3lidar_zero_hold(self) -> None:
        """Reproduces live Syc_demo_agv timing: 5Hz cams with 160ms transport lag & +20/+32ms peer skew."""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            cfg = load_config("clamp_flipcar_ros2", apply_runtime_overrides=False)
            cfg.storage.root_dir = str(tmp_path / "store")
            cfg.can_chassis.enabled = False
            cfg.can_ins.enabled = False

            eng = DataLoopEngine(cfg, base_dir=tmp_path)
            try:
                img = np.zeros((24, 32, 3), dtype=np.uint8)
                pts = np.zeros((16, 4), dtype=np.float32)

                # Slot 0: 200ms earlier, all 3 cams + 3 lidars aligned
                now = time.time()
                t1 = now - 0.160  # 160ms transport/CUDA lag (exceeds V4L2 75ms cap!)
                t0 = t1 - 0.200

                for cname in ("front_cam", "left_cam", "right_cam"):
                    eng.camera_buffers[cname].push(t0, img)
                for lname in ("front_lidar", "left_lidar", "right_lidar"):
                    eng.lidar_buffers[lname].push(t0 + 0.001, pts)
                f0 = eng.aligner.step(now - 0.200)
                self.assertIsNotNone(f0)

                # Slot 1: 10Hz lidars already arrived at t1+0.001; front_cam arrives now;
                # left_cam arrives +18ms later, right_cam arrives +30ms later (same trigger stamp t1!)
                for lname in ("front_lidar", "left_lidar", "right_lidar"):
                    eng.lidar_buffers[lname].push(t1 + 0.001, pts)
                eng.camera_buffers["front_cam"].push(t1, img)
                m_sample = eng.camera_buffers["front_cam"].latest_sample()
                self.assertIsNotNone(m_sample)

                def _delayed_peers() -> None:
                    time.sleep(0.018)
                    eng.camera_buffers["left_cam"].push(t1, img)
                    time.sleep(0.012)
                    eng.camera_buffers["right_cam"].push(t1, img)

                th = threading.Thread(target=_delayed_peers, daemon=True)
                th.start()
                eng._wait_for_slot_siblings(
                    t1,
                    "front_cam",
                    master_arrival_t=m_sample.arrival_timestamp,
                )
                th.join(timeout=1.0)

                f1 = eng.aligner.step(time.time())
                self.assertIsNotNone(f1)
                for cname in ("front_cam", "left_cam", "right_cam"):
                    self.assertEqual(f1.sensors[cname].status, "new", msg=f"{cname} fell back to hold")
                    self.assertAlmostEqual(f1.sensors[cname].offset_ms, 0.0, places=3)
                for lname in ("front_lidar", "left_lidar", "right_lidar"):
                    self.assertEqual(f1.sensors[lname].status, "new")
                    self.assertLess(abs(f1.sensors[lname].offset_ms), 2.5)
            finally:
                eng.stop()


if __name__ == "__main__":
    unittest.main()
