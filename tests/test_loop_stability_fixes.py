from __future__ import annotations

import json
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from agv_data_loop.catalog.sqlite_store import SQLiteEpisodeStore
from agv_data_loop.collectors.can_manager import (
    clear_can_status_cache,
    inspect_single_can_interface,
)
from agv_data_loop.collectors.miivii_sync import (
    SyncPulseMatcher,
    should_retrieve_on_sync_grid,
)
from agv_data_loop.config import AppConfig, CameraSpec
from agv_data_loop.core.engine import DataLoopEngine
from agv_data_loop.uploader.base import UploadCancelledError, UploadDriver, sha256_file
from agv_data_loop.uploader.manager import UploadManager


class _BlockingDriver(UploadDriver):
    def __init__(self) -> None:
        self.started = threading.Event()
        self.calls = 0

    def test_connection(self):
        return {"ok": True}

    def upload_episode(
        self,
        episode_id,
        episode_dir,
        vehicle_id,
        progress_cb=None,
        cancel_check=None,
    ):
        self.calls += 1
        self.started.set()
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if cancel_check is not None and cancel_check():
                raise UploadCancelledError(f"yielded {episode_id}")
            time.sleep(0.01)
        return {"uploaded_bytes": 123}


class TestLoopStabilityFixes(unittest.TestCase):
    def test_can_inspect_zero_fork_and_bitrate_cache(self) -> None:
        """CAN status reads sysfs flags without forking when allow_subprocess=False or cached."""
        clear_can_status_cache()
        with mock.patch("agv_data_loop.collectors.can_manager.subprocess.check_output") as m_sub:
            m_sub.return_value = "1: lo: <LOOPBACK,UP,LOWER_UP> mtu 65536\n    link/loopback bitrate 500000\n"
            st0 = inspect_single_can_interface("lo", allow_subprocess=False)
            self.assertTrue(st0["exists"])
            self.assertTrue(st0["up"])
            self.assertEqual(m_sub.call_count, 0)

            st1 = inspect_single_can_interface("lo", allow_subprocess=True)
            self.assertEqual(st1["bitrate"], 500000)
            self.assertEqual(m_sub.call_count, 1)

            st2 = inspect_single_can_interface("lo", allow_subprocess=True)
            self.assertEqual(st2["bitrate"], 500000)
            self.assertEqual(m_sub.call_count, 1)
        clear_can_status_cache()

    def test_sync_grid_recovers_single_missed_center_without_double_drop(self) -> None:
        """Missing one 10Hz grid center (.600) must recover on .633 and still take .700."""
        period = 1.0 / 30.0
        base = 1798191290.500213  # slot 5 (.5002)
        pulses = [
            base + 0 * period,  # .5002 -> take (slot 5)
            base + 1 * period,  # .5335 -> skip
            base + 2 * period,  # .5668 -> skip
            # .6002 dropped under brief CPU hiccup
            base + 4 * period,  # .6335 -> must recover here (slot 6, dt=133.3ms)
            base + 5 * period,  # .6668 -> skip (already took slot 6)
            base + 6 * period,  # .7002 -> must take (slot 7, dt=66.7ms)
            base + 7 * period,  # .7335 -> skip
            base + 8 * period,  # .7668 -> skip
            base + 9 * period,  # .8002 -> take (slot 8, dt=100.0ms)
        ]
        last_slot = None
        last_ts = None
        chosen = []
        for ts in pulses:
            take, next_slot = should_retrieve_on_sync_grid(
                trig_ts=ts,
                target_hz=10.0,
                last_slot_idx=last_slot,
                last_retrieved_trig_ts=last_ts,
                period_s=period,
            )
            if take:
                chosen.append(ts)
                last_slot = next_slot
                last_ts = ts

        self.assertEqual(len(chosen), 4)
        dts_ms = [(chosen[i] - chosen[i - 1]) * 1000.0 for i in range(1, len(chosen))]
        self.assertAlmostEqual(dts_ms[0], 133.33, delta=0.5)
        self.assertAlmostEqual(dts_ms[1], 66.67, delta=0.5)
        self.assertAlmostEqual(dts_ms[2], 100.00, delta=0.5)
        self.assertLess(max(dts_ms), 150.0)

    def test_sync_matcher_rejects_positive_wakeup_jitter_and_stalled_reads(self) -> None:
        """Heavy positive OS wakeup jitter must not bounce clock_bias_ms away from 0."""
        matcher = SyncPulseMatcher()
        period = 1.0 / 30.0
        base = 1798191290.000213
        # 2 clean reads + 18 reads with +4ms..+15ms positive OS scheduling lag + stalled reads
        lags = [0.0002, 0.0003] + [0.004 + 0.001 * (i % 12) for i in range(18)]
        for i, lag in enumerate(lags):
            raw_s = base + i * period
            read_dt = 0.080 if (i in (7, 13)) else period
            matcher.add_pulse(
                raw_ts_ns=int(round(raw_s * 1e9)),
                host_recv_s=raw_s + lag,
                read_elapsed_s=read_dt,
                now_mono=10.0 + i * period,
            )
        st = matcher.status(now_mono=11.0)
        self.assertEqual(st["clock_bias_ms"], 0.0)

    def test_sha256_file_honors_cancel_check(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            fp = Path(tmp) / "blob.bin"
            fp.write_bytes(b"A" * 4096)
            with self.assertRaises(UploadCancelledError):
                sha256_file(fp, chunk_size=512, cancel_check=lambda: True)

    def test_upload_manager_defers_during_recording_without_failing(self) -> None:
        """Recording pauses queued & in-flight uploads, yielding cleanly back to PENDING."""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            ep_dir = tmp_path / "episodes" / "ep_rec_pause"
            ep_dir.mkdir(parents=True)
            (ep_dir / "metadata.json").write_text('{"episode_id": "ep_rec_pause"}', encoding="utf-8")

            cfg = AppConfig(vehicle_id="clamp_car_01", simulation_mode=True)
            cfg.storage.root_dir = str(tmp_path)
            cfg.upload.auto_upload = True
            store = SQLiteEpisodeStore(tmp_path / "catalog.db")
            mgr = UploadManager(cfg, store, base_dir=tmp_path)
            driver = _BlockingDriver()
            mgr.build_driver = lambda target_url=None: driver  # type: ignore[method-assign]

            store.register_episode(
                {
                    "episode_id": "ep_rec_pause",
                    "local_dir": str(ep_dir),
                    "size_bytes": 100,
                    "valid_status": "VALID",
                    "upload_status": "PENDING",
                }
            )
            mgr.start()
            try:
                self.assertTrue(driver.started.wait(timeout=3.0))
                mgr.set_recording_active(True)
                self.assertTrue(mgr.status()["recording_paused"])

                deadline = time.monotonic() + 3.0
                while mgr.active_episode_id is not None and time.monotonic() < deadline:
                    time.sleep(0.02)
                self.assertIsNone(mgr.active_episode_id)

                ep = store.get_episode("ep_rec_pause")
                self.assertIsNotNone(ep)
                self.assertEqual(ep["upload_status"], "PENDING")
                self.assertEqual(ep["upload_retries"], 0)
                self.assertEqual(ep["upload_error"], "")

                calls_before = driver.calls
                time.sleep(0.15)
                self.assertEqual(driver.calls, calls_before)

                driver.started.clear()
                mgr.set_recording_active(False)
                self.assertFalse(mgr.status()["recording_paused"])
                self.assertTrue(driver.started.wait(timeout=3.0))
            finally:
                mgr.set_recording_active(True)
                mgr.stop()
                store.close()

    def test_update_episode_labels_syncs_language_instruction(self) -> None:
        """Updating operator_note syncs metadata.json language_instruction when task_context lacks one."""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            ep1 = tmp_path / "episodes" / "ep_lang_1"
            ep2 = tmp_path / "episodes" / "ep_lang_2"
            ep1.mkdir(parents=True)
            ep2.mkdir(parents=True)
            m1 = ep1 / "metadata.json"
            m2 = ep2 / "metadata.json"
            m1.write_text(
                json.dumps({"episode_id": "ep_lang_1", "operator_note": "", "language_instruction": "", "tags": [], "context": {}}),
                encoding="utf-8",
            )
            m2.write_text(
                json.dumps({
                    "episode_id": "ep_lang_2",
                    "operator_note": "",
                    "language_instruction": "task_from_ros",
                    "task_context": {"language_instruction": "task_from_ros"},
                    "tags": [],
                    "context": {},
                }),
                encoding="utf-8",
            )
            store = SQLiteEpisodeStore(tmp_path / "catalog.db")
            try:
                for eid, edir in (("ep_lang_1", ep1), ("ep_lang_2", ep2)):
                    store.register_episode({"episode_id": eid, "local_dir": str(edir), "valid_status": "VALID", "upload_status": "PENDING"})
                store.update_episode_labels("ep_lang_1", operator_note="夹取棉包并倒车下降")
                store.update_episode_labels("ep_lang_2", operator_note="人工备注")
                d1 = json.loads(m1.read_text(encoding="utf-8"))
                d2 = json.loads(m2.read_text(encoding="utf-8"))
                self.assertEqual(d1["language_instruction"], "夹取棉包并倒车下降")
                self.assertEqual(d2["language_instruction"], "task_from_ros")
            finally:
                store.close()

    def test_v4l2_preview_fast_path_skips_full_decode(self) -> None:
        """Preview thumbnail downscales raw V4L2 BGR directly without invoking full-res decoder."""
        with tempfile.TemporaryDirectory() as tmp:
            cfg = AppConfig(vehicle_id="clamp_car_01", simulation_mode=False)
            cfg.can_chassis.enabled = False
            cfg.can_ins.enabled = False
            cfg.cameras = [CameraSpec(name="front_cam", source="v4l2", width=1920, height=1080)]
            cfg.lidars = []
            cfg.storage.root_dir = str(Path(tmp) / "store")

            eng = DataLoopEngine(cfg, base_dir=Path(tmp))
            try:
                decode_calls = 0

                def _fail_if_called(raw: np.ndarray) -> np.ndarray:
                    nonlocal decode_calls
                    decode_calls += 1
                    return raw[:, :, ::-1]

                bgr = np.zeros((1080, 1920, 3), dtype=np.uint8)
                bgr[:, :, 0] = 255
                eng.camera_buffers["front_cam"].push(
                    time.time(),
                    bgr,
                    decoder=_fail_if_called,
                    summary={"source": "v4l2"},
                )
                rgb = eng._extract_preview_rgb("front_cam", 320, 180)
                self.assertIsNotNone(rgb)
                self.assertEqual(rgb.shape, (180, 320, 3))
                self.assertEqual(tuple(int(x) for x in rgb[0, 0]), (0, 0, 255))
                self.assertEqual(decode_calls, 0)
            finally:
                eng.stop()

    def test_wait_for_slot_siblings_eliminates_peer_camera_hold(self) -> None:
        """Micro-wait lets lagging sibling cameras finish the same trigger edge without hold."""
        with tempfile.TemporaryDirectory() as tmp:
            cfg = AppConfig(vehicle_id="clamp_car_01", simulation_mode=False)
            cfg.can_chassis.enabled = False
            cfg.can_ins.enabled = False
            cfg.lidars = []
            cfg.cameras = [
                CameraSpec(name="front_cam", source="mock_black", width=32, height=24, tolerance_ms=45.0),
                CameraSpec(name="left_cam", source="mock_black", width=32, height=24, tolerance_ms=45.0),
                CameraSpec(name="right_cam", source="mock_black", width=32, height=24, tolerance_ms=45.0),
            ]
            cfg.alignment.master_sensor = "front_cam"
            cfg.alignment.rate_hz = 10.0
            cfg.storage.root_dir = str(Path(tmp) / "store")

            eng = DataLoopEngine(cfg, base_dir=Path(tmp))
            try:
                img = np.zeros((24, 32, 3), dtype=np.uint8)
                t0 = time.time() - 0.135
                t1 = t0 + 0.100  # age ~35ms -> wait budget ~32ms

                # Slot 0: all 3 cameras aligned
                for cname in ("front_cam", "left_cam", "right_cam"):
                    eng.camera_buffers[cname].push(t0, img)
                f0 = eng.aligner.step(t0 + 0.04)
                self.assertIsNotNone(f0)

                # Slot 1: front_cam arrives first; left_cam arrives 8ms later; right_cam stays stale (>0.45s)
                eng.camera_buffers["front_cam"].push(t1, img)
                eng.camera_buffers["right_cam"].clear()
                eng.camera_buffers["right_cam"].push(t0 - 1.0, img)

                def _delayed_left() -> None:
                    time.sleep(0.008)
                    eng.camera_buffers["left_cam"].push(t1, img)

                th = threading.Thread(target=_delayed_left, daemon=True)
                th.start()
                eng._wait_for_slot_siblings(t1, "front_cam")
                th.join(timeout=1.0)

                f1 = eng.aligner.step(time.time())
                self.assertIsNotNone(f1)
                self.assertEqual(f1.sensors["front_cam"].status, "new")
                self.assertEqual(f1.sensors["left_cam"].status, "new")
                self.assertAlmostEqual(f1.sensors["left_cam"].offset_ms, 0.0, places=3)
            finally:
                eng.stop()


if __name__ == "__main__":
    unittest.main()
