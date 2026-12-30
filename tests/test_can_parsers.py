from __future__ import annotations

import math
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from agv_data_loop.collectors.can_chassis import (
    BUS_DRIVE_FEEDBACK_ID,
    BUS_STEER_FEEDBACK_ID,
    ChassisCanCollector,
    encode_bus_feedback_frames,
)
from agv_data_loop.collectors.can_ins_rtk import InsRtkCanCollector, encode_huace_frames, wgs84_to_utm
from agv_data_loop.collectors.can_utils import (
    DbcRuleSet,
    SCM_TIMESTAMPNS,
    extract_bits_be_sint,
    extract_bits_be_uint,
    extract_cmsg_timestamp_s,
    pack_bits_be,
)
import socket
import struct
from agv_data_loop.config import CanChassisConfig, CanInsConfig
from agv_data_loop.core.ring_buffer import SensorRingBuffer


class TestCanParsers(unittest.TestCase):
    def test_be_bit_packing_and_unpacking_signed(self) -> None:
        raw = pack_bits_be([(0, 16, 40500), (16, 20, -12345), (36, 20, 54321)])
        self.assertEqual(extract_bits_be_uint(raw, 0, 16), 40500)
        self.assertEqual(extract_bits_be_sint(raw, 16, 20), -12345)
        self.assertEqual(extract_bits_be_sint(raw, 36, 20), 54321)

    def test_bus_chassis_feedback(self) -> None:
        c_buf = SensorRingBuffer("chassis", "can_chassis")
        cfg = CanChassisConfig(protocol="bus")
        col = ChassisCanCollector(cfg, c_buf, enable_socket=False)

        t0 = time.time()
        frames = encode_bus_feedback_frames(
            steering_deg=-15.2,
            speed_mps=1.3888889,
            gear_raw=1,
            throttle_pct=32.0,
            drive_mode=1,
            e_stop=0,
        )
        for cid, payload in frames:
            col.process_can_frame(cid, payload, t0)

        latest = c_buf.latest_decoded()
        self.assertIsNotNone(latest)
        assert latest is not None
        vec = latest[1]["vector"]
        ctx = latest[1]["context"]
        self.assertAlmostEqual(float(vec[0]), -15.2, places=1)
        self.assertAlmostEqual(float(vec[1]), 1.3888889, places=2)
        self.assertAlmostEqual(float(vec[2]), 32.0, places=1)
        self.assertEqual(int(vec[4]), 1)
        self.assertEqual(ctx["drive_mode"], 1)
        self.assertEqual(ctx["e_stop"], 0)
        self.assertEqual(col.expected_can_ids(), [0x80000000 | BUS_STEER_FEEDBACK_ID, 0x80000000 | BUS_DRIVE_FEEDBACK_ID])

    def test_bus_reverse_signed_speed_and_e_stop(self) -> None:
        c_buf = SensorRingBuffer("chassis", "can_chassis")
        col = ChassisCanCollector(CanChassisConfig(protocol="bus"), c_buf, enable_socket=False)
        t0 = time.time()
        for cid, payload in encode_bus_feedback_frames(
            steering_deg=8.0, speed_mps=0.6944444, gear_raw=2, drive_mode=0, e_stop=1
        ):
            col.process_can_frame(cid, payload, t0)
        latest = c_buf.latest_decoded()
        assert latest is not None
        self.assertAlmostEqual(float(latest[1]["vector"][1]), -0.6944444, places=2)
        self.assertEqual(int(latest[1]["vector"][4]), -1)
        self.assertEqual(latest[1]["context"]["e_stop"], 1)
        self.assertEqual(latest[1]["context"]["drive_mode"], 0)

        for cid, payload in encode_bus_feedback_frames(
            steering_deg=0.0, speed_mps=0.8333333, gear_raw=1, drive_mode=1, e_stop=0
        ):
            col.process_can_frame(cid, payload, t0 + 0.02)
        latest = c_buf.latest_decoded()
        assert latest is not None
        self.assertAlmostEqual(float(latest[1]["vector"][1]), 0.8333333, places=2)

    def test_huace_ins_rtk_and_localization(self) -> None:
        imu_buf = SensorRingBuffer("imu", "can_imu")
        rtk_buf = SensorRingBuffer("rtk", "can_rtk")
        loc_buf = SensorRingBuffer("localization", "can_localization")

        lat, lon = 37.51521234, 121.32481234
        east0, north0, _ = wgs84_to_utm(lat, lon)
        cfg = CanInsConfig(
            protocol="huace_ins",
            world_origin_utm=(east0, north0, 0.0),
            lever_arm_offset_m=(1.0, 0.0),
        )
        col = InsRtkCanCollector(cfg, imu_buf, rtk_buf, loc_buf, enable_socket=False)

        unix_ts = 1731740000.5
        frames = encode_huace_frames(
            lat_deg=lat,
            lon_deg=lon,
            alt_m=15.5,
            heading_deg=90.0,  # Due East -> ENU yaw = 0 deg
            pitch_deg=1.2,
            roll_deg=-0.8,
            vel_e=1.5,
            vel_n=0.2,
            vel_u=0.0,
            vel_total=1.51,
            raw_gx_deg_s=10.0,
            raw_gy_deg_s=-5.0,
            raw_gz_deg_s=2.0,
            raw_ax_g=0.1,
            raw_ay_g=0.2,
            raw_az_g=-1.0,
            system_state=4,
            sats_used=27,
            pos_std_m=0.02,
            unix_ts=unix_ts,
        )
        t0 = time.time()
        for cid, payload in frames:
            col.process_can_frame(cid, payload, t0)

        self.assertIsNotNone(col.status()["gnss_unix_ts"])
        self.assertAlmostEqual(col.status()["gnss_unix_ts"], unix_ts, places=2)

        imu = imu_buf.latest_decoded()[1]
        # Body frame: wx = -raw_gy, wy = raw_gx, wz = raw_gz in rad/s
        self.assertAlmostEqual(float(imu[0]), math.radians(5.0), places=4)
        self.assertAlmostEqual(float(imu[1]), math.radians(10.0), places=4)
        self.assertAlmostEqual(float(imu[2]), math.radians(2.0), places=4)
        self.assertAlmostEqual(float(imu[8]), 90.0, places=2)

        rtk = rtk_buf.latest_decoded()[1]
        self.assertAlmostEqual(float(rtk[0]), lat, places=5)
        self.assertAlmostEqual(float(rtk[1]), lon, places=5)
        self.assertAlmostEqual(float(rtk[8]), 27.0, places=1)
        self.assertAlmostEqual(float(rtk[9]), 4.0, places=1)

        loc = loc_buf.latest_decoded()[1]
        # heading=90 deg -> yaw=0 deg -> cos=1, sin=0 -> map_x = +offset_x = 1.0
        self.assertAlmostEqual(float(loc[0]), 1.0, places=2)
        self.assertAlmostEqual(float(loc[1]), 0.0, places=2)
        self.assertAlmostEqual(float(loc[2]), 15.5, places=2)
        self.assertAlmostEqual(float(loc[3]), 0.0, places=1)

    def test_huace_ins_le_real_frames_and_localization(self) -> None:
        imu_buf = SensorRingBuffer("imu", "can_imu")
        rtk_buf = SensorRingBuffer("rtk", "can_rtk")
        loc_buf = SensorRingBuffer("localization", "can_localization")

        # 1. Verify exact raw Intel little-endian frames captured on vehicle can0 @ 500k
        cfg_live = CanInsConfig(channel="can0", bitrate=500000, protocol="huace_ins_le")
        col_live = InsRtkCanCollector(cfg_live, imu_buf, rtk_buf, loc_buf, enable_socket=False)
        t0 = time.time()
        col_live.process_can_frame(0x320, bytes.fromhex("0100868b16000000"), t0)
        col_live.process_can_frame(0x321, bytes.fromhex("fdffffffffffff0f"), t0)
        col_live.process_can_frame(0x322, bytes.fromhex("dcff6ff2ff142700"), t0)
        col_live.process_can_frame(0x32A, bytes.fromhex("00003801e2ff0000"), t0)
        col_live.process_can_frame(0x32D, bytes.fromhex("0000000000000000"), t0)
        col_live.process_can_frame(0x32E, bytes.fromhex("0000000000000000"), t0)

        imu = imu_buf.latest_decoded()[1]
        # 0x321 LE: gx=-0.03, gy=-0.01, gz=-0.01 deg/s -> body: wx=-gy, wy=gx, wz=gz
        self.assertAlmostEqual(float(imu[0]), math.radians(0.01), places=5)
        self.assertAlmostEqual(float(imu[1]), math.radians(-0.03), places=5)
        self.assertAlmostEqual(float(imu[2]), math.radians(-0.01), places=5)
        # 0x322 LE: ax=-0.0036g, ay=-0.0218g, az=+1.0004g -> body: ax=ay*g, ay=-ax*g, az=-az*g
        self.assertAlmostEqual(float(imu[3]), -0.0218 * 9.81, places=3)
        self.assertAlmostEqual(float(imu[4]), 0.0036 * 9.81, places=3)
        self.assertAlmostEqual(float(imu[5]), -1.0004 * 9.81, places=3)
        # 0x32A LE: heading=0.00, huace_pitch=+3.12, huace_roll=-0.30 -> body roll=-3.12, pitch=-0.30
        self.assertAlmostEqual(float(imu[6]), -3.12, places=2)
        self.assertAlmostEqual(float(imu[7]), -0.30, places=2)
        self.assertAlmostEqual(float(imu[8]), 0.0, places=2)

        # 2. Verify full outdoor GNSS + yaw-rate roundtrip in Intel little-endian mode
        lat, lon = 37.51521234, 121.32481234
        east0, north0, _ = wgs84_to_utm(lat, lon)
        cfg_rt = CanInsConfig(
            protocol="huace_ins_le",
            world_origin_utm=(east0, north0, 0.0),
            lever_arm_offset_m=(1.0, 0.0),
        )
        col_rt = InsRtkCanCollector(cfg_rt, imu_buf, rtk_buf, loc_buf, enable_socket=False)
        unix_ts = 1731740000.5
        frames = encode_huace_frames(
            lat_deg=lat,
            lon_deg=lon,
            alt_m=15.5,
            heading_deg=90.0,
            pitch_deg=1.2,
            roll_deg=-0.8,
            vel_e=1.5,
            vel_n=0.2,
            vel_u=0.0,
            vel_total=1.51,
            raw_gx_deg_s=10.0,
            raw_gy_deg_s=-5.0,
            raw_gz_deg_s=12.5,
            raw_ax_g=0.1,
            raw_ay_g=0.2,
            raw_az_g=1.0,
            system_state=4,
            sats_used=27,
            pos_std_m=0.02,
            unix_ts=unix_ts,
            little_endian=True,
        )
        for cid, payload in frames:
            col_rt.process_can_frame(cid, payload, t0 + 0.1)

        self.assertAlmostEqual(col_rt.status()["gnss_unix_ts"], unix_ts, places=2)
        imu2 = imu_buf.latest_decoded()[1]
        self.assertAlmostEqual(float(imu2[2]), math.radians(12.5), places=4)
        self.assertAlmostEqual(float(imu2[5]), -9.81, places=2)
        self.assertAlmostEqual(float(imu2[6]), -1.2, places=2)
        self.assertAlmostEqual(float(imu2[7]), -0.8, places=2)
        loc2 = loc_buf.latest_decoded()[1]
        self.assertAlmostEqual(float(loc2[0]), 1.0, places=2)
        self.assertAlmostEqual(float(loc2[2]), 15.5, places=2)

    def test_huace_ins_le_bus_alias_ids(self) -> None:
        imu_buf = SensorRingBuffer("imu", "can_imu")
        rtk_buf = SensorRingBuffer("rtk", "can_rtk")
        loc_buf = SensorRingBuffer("localization", "can_localization")
        cfg = CanInsConfig(channel="can0", bitrate=500000, protocol="huace_ins_le")
        col = InsRtkCanCollector(cfg, imu_buf, rtk_buf, loc_buf, enable_socket=False)
        t0 = time.time()
        # Actual frames captured on the bus can0: 0x31D heading/pitch/roll, 0x31E lon, 0x31F lat
        col.process_can_frame(0x31D, bytes.fromhex("d16c20007bff0000"), t0)
        col.process_can_frame(0x31E, bytes.fromhex("031f26bb02000000"), t0)
        col.process_can_frame(0x31F, bytes.fromhex("514571e800000000"), t0)
        imu = imu_buf.latest_decoded()[1]
        self.assertAlmostEqual(float(imu[6]), -0.32, places=2)   # body roll = -huace_pitch
        self.assertAlmostEqual(float(imu[7]), -1.33, places=2)   # body pitch = huace_roll
        self.assertAlmostEqual(float(imu[8]), 278.57, places=2)
        rtk = rtk_buf.latest_decoded()[1]
        self.assertAlmostEqual(float(rtk[0]), 38.99737425, places=4)
        self.assertAlmostEqual(float(rtk[1]), 117.29772291, places=4)
        self.assertIn(797, col.expected_can_ids())
        self.assertIn(799, col.expected_can_ids())

    def test_dbc_ruleset_parser(self) -> None:
        dbc_text = """
BO_ 513 CHASSIS_TEST: 8 VCU
 SG_ steering_deg : 8|16@1- (0.01,0) [-500|500] "deg" Vector__XXX
 SG_ speed_mps : 32|16@1+ (0.001,0) [0|50] "m/s" Vector__XXX
"""
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "test.dbc"
            p.write_text(dbc_text, encoding="utf-8")
            rules = DbcRuleSet.from_file(p)
            payload = (
                b"\x00"
                + struct.pack("<h", 2345)
                + b"\x00"
                + struct.pack("<H", 1800)
                + b"\x00\x00"
            )
            decoded = rules.decode_frame(513, payload)
            self.assertAlmostEqual(decoded["steering_deg"], 23.45, places=2)
            self.assertAlmostEqual(decoded["speed_mps"], 1.80, places=3)

    def test_extract_cmsg_timestamp_s(self) -> None:
        sec, nsec = 1797940000, 123456789
        raw = struct.pack("ll", sec, nsec)
        anc = [(socket.SOL_SOCKET, SCM_TIMESTAMPNS, raw)]
        ts = extract_cmsg_timestamp_s(anc)
        self.assertIsNotNone(ts)
        assert ts is not None
        self.assertAlmostEqual(ts, sec + nsec * 1e-9, places=7)

        # Invalid/unrelated ancdata returns None safely
        self.assertIsNone(extract_cmsg_timestamp_s([]))
        self.assertIsNone(extract_cmsg_timestamp_s([(socket.SOL_SOCKET, SCM_TIMESTAMPNS, struct.pack("ll", 0, 500))]))
        self.assertIsNone(extract_cmsg_timestamp_s([(socket.SOL_SOCKET, SCM_TIMESTAMPNS, struct.pack("ll", sec, 1_500_000_000))]))
        self.assertIsNone(extract_cmsg_timestamp_s([(socket.SOL_SOCKET, SCM_TIMESTAMPNS, b"\x00\x01")]))


if __name__ == "__main__":
    unittest.main()
