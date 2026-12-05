"""Offline unit tests for src/imu_pi.py, src/c3.py, and src/head_web.py."""
import binascii
import json
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

import c3
import head_web
import imu_pi


class TestImuPi(unittest.TestCase):
    def test_parse_mount_valid_and_invalid(self):
        self.assertEqual(imu_pi.parse_mount("+x+y+z"), [(0, 1), (1, 1), (2, 1)])
        # Active helmet mount (--mount=-y+x+z): forward=-y, left=+x, up=+z
        self.assertEqual(imu_pi.parse_mount("-y+x+z"), [(1, -1), (0, 1), (2, 1)])
        self.assertEqual(imu_pi.parse_mount(" -Y +X +Z "), [(1, -1), (0, 1), (2, 1)])

        # Invalid length, duplicate axis, left-handed frame
        with self.assertRaises(ValueError):
            imu_pi.parse_mount("+x+y")
        with self.assertRaises(ValueError):
            imu_pi.parse_mount("+x+x+z")
        with self.assertRaises(ValueError):
            imu_pi.parse_mount("+x+y-z")  # left-handed

    def test_s16_conversion(self):
        self.assertEqual(imu_pi.s16(0x00, 0x00), 0)
        self.assertEqual(imu_pi.s16(0xFF, 0x7F), 32767)
        self.assertEqual(imu_pi.s16(0x00, 0x80), -32768)
        self.assertEqual(imu_pi.s16(0xFF, 0xFF), -1)

    def test_attitude_helmet_mount_signs(self):
        # Level upright with active helmet mount -y+x+z
        att = imu_pi.Attitude("-y+x+z")
        att.step([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.005)
        pitch, roll = att.angles()
        self.assertAlmostEqual(pitch, 0.0, places=3)
        self.assertAlmostEqual(roll, 0.0, places=3)

        # Nose up 30 deg: world up tilts toward helmet forward (-y chip)
        att_up = imu_pi.Attitude("-y+x+z")
        att_up.step([0.0, 0.0, 0.0], [0.0, -math.sin(math.radians(30)), math.cos(math.radians(30))], 0.005)
        p_up, r_up = att_up.angles()
        self.assertAlmostEqual(p_up, 30.0, places=2)
        self.assertAlmostEqual(r_up, 0.0, places=2)

        # Right side down 20 deg: world up tilts toward helmet left (+x chip)
        att_rd = imu_pi.Attitude("-y+x+z")
        att_rd.step([0.0, 0.0, 0.0], [math.sin(math.radians(20)), 0.0, math.cos(math.radians(20))], 0.005)
        p_rd, r_rd = att_rd.angles()
        self.assertAlmostEqual(p_rd, 0.0, places=2)
        self.assertAlmostEqual(r_rd, 20.0, places=2)

        # Upside down (on bench calibration table): |roll| == 180 deg
        att_inv = imu_pi.Attitude("-y+x+z")
        att_inv.step([0.0, 0.0, 0.0], [0.0, 0.0, -1.0], 0.005)
        _, r_inv = att_inv.angles()
        self.assertAlmostEqual(abs(r_inv), 180.0, places=2)

    def test_attitude_heading_sign_right_is_positive(self):
        # Turning right (CW from above) -> negative rotation about up (+z) -> heading integrates POSITIVE
        att = imu_pi.Attitude("-y+x+z")
        for _ in range(200):
            att.step([0.0, 0.0, -90.0], [0.0, 0.0, 1.0], 0.005)
        self.assertAlmostEqual(att.heading, 90.0, delta=0.5)
        self.assertAlmostEqual(att.rate, 90.0, delta=0.5)


class TestC3Protocol(unittest.TestCase):
    @staticmethod
    def _make_frame(seq=42, t_ms=123456, pitch=5.5, yaw=-12.25, pan=10.0, tilt=15.0, flags=0x0D):
        body = c3.BODY.pack(seq, t_ms, pitch, yaw, pan, tilt, flags)
        crc = binascii.crc_hqx(body, 0)
        return c3.SYNC + body + crc.to_bytes(2, "little")

    def test_check_frame_valid_and_corrupt(self):
        raw = self._make_frame()
        self.assertEqual(len(raw), c3.FRAME_LEN)
        st = c3.check_frame(raw)
        self.assertIsNotNone(st)
        seq, t_ms, pitch, yaw, pan, tilt, flags = st
        self.assertEqual(seq, 42)
        self.assertEqual(t_ms, 123456)
        self.assertAlmostEqual(pitch, 5.5, places=4)
        self.assertAlmostEqual(yaw, -12.25, places=4)
        self.assertAlmostEqual(pan, 10.0, places=4)
        self.assertAlmostEqual(tilt, 15.0, places=4)
        self.assertEqual(flags, 0x0D)

        # Bad sync
        self.assertIsNone(c3.check_frame(b"\x00\x00" + raw[2:]))
        # Bad CRC
        bad = bytearray(raw)
        bad[-1] ^= 0x01
        self.assertIsNone(c3.check_frame(bytes(bad)))
        # Truncated frame
        self.assertIsNone(c3.check_frame(raw[:-1]))

    def test_c3spi_state_flag_decoding(self):
        spi = object.__new__(c3.C3Spi)
        spi.st = c3.check_frame(self._make_frame(flags=0b1101))  # hold=1, pan_on=True, imu_ok=True
        d = spi.state()
        self.assertEqual(d["hold"], 1)
        self.assertTrue(d["pan_on"])
        self.assertTrue(d["imu_ok"])


class TestHeadWebCalGlobs(unittest.TestCase):
    def test_timestamped_cal_globs_not_shadowed_by_model_files(self):
        orig_root = head_web.ROOT
        with tempfile.TemporaryDirectory() as tmp:
            try:
                cal_dir = Path(tmp) / "cal"
                cal_dir.mkdir()
                (cal_dir / "head_curve_20261125_1710.json").write_text(json.dumps({"peak_snr": 19.0}))
                (cal_dir / "head_curve_20261126_0921.json").write_text(json.dumps({"peak_snr": 23.0}))
                (cal_dir / "head_curve_20261122_1355_switch.json").write_text(json.dumps({"peak_snr": 15.0}))
                (cal_dir / "head_el_20261126_0921.json").write_text("{}")
                # Alphabetically later than digits: must NOT shadow timestamped elevation cal
                (cal_dir / "head_el_worn_model_20261126.json").write_text("{}")

                head_web.ROOT = tmp
                path, snr = head_web.latest_cal()
                self.assertEqual(path, os.path.join("cal", "head_curve_20261126_0921.json"))
                self.assertEqual(snr, 23.0)

                el_path = head_web.newest("head_el_[0-9]*_[0-9][0-9][0-9][0-9].json")
                self.assertEqual(el_path, os.path.join("cal", "head_el_20261126_0921.json"))
            finally:
                head_web.ROOT = orig_root


if __name__ == "__main__":
    unittest.main()
