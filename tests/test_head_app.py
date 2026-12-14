"""Offline unit tests for src/head_app.py sign conventions, OSD/MSP, cal grids, RF switches, and AutoGain."""
import json
import math
import os
import struct
import sys
import tempfile
import threading
import types
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

import head_app


def _msp_v1_reply(cmd, payload):
    crc = len(payload) ^ cmd
    for b in payload:
        crc ^= b
    return b"$M>" + bytes([len(payload), cmd]) + payload + bytes([crc])


def _make_osd_headless():
    osd = head_app.Osd(dev="")
    osd.port = object()  # allow _set() / set_row2() to update fields without opening serial or spawning a thread
    return osd


def _make_panel_headless():
    p = object.__new__(head_app.Panel)
    p.keys = False
    p._cv = threading.Condition()
    p._buf = b""
    p.errors = 0
    p.n1 = 0
    p.b2 = 0
    p.seen = 100.0
    p._down = None
    p._off_since = None
    p._n1_used = 0
    p._warned = False
    return p


class TestOsdAndSigns(unittest.TestCase):
    def test_canonical_sign_constant(self):
        # head_app internal bearing + = left; OSD/OLED display + and > = right
        self.assertEqual(head_app.SHOW_SIGN, -1)

    def test_msp_v1_frame_crc(self):
        f = head_app.Osd._frame(11, b"ABC")
        self.assertTrue(f.startswith(b"$M<"))
        self.assertEqual(f[3], 3)
        self.assertEqual(f[4], 11)
        self.assertEqual(f[5:8], b"ABC")
        expected_crc = 3 ^ 11 ^ ord("A") ^ ord("B") ^ ord("C")
        self.assertEqual(f[8], expected_crc)

    def test_msp_v2_frame_header_and_crc(self):
        payload = bytes([1, 2]) + b"OK"
        f = head_app.Osd._frame2(0x3007, payload)
        self.assertTrue(f.startswith(b"$X<\x00"))
        cmd = int.from_bytes(f[4:6], "little")
        sz = int.from_bytes(f[6:8], "little")
        self.assertEqual(cmd, 0x3007)
        self.assertEqual(sz, len(payload))
        self.assertEqual(f[8:-1], payload)
        self.assertEqual(len(f), 3 + 5 + len(payload) + 1)

    def test_osd_clean(self):
        osd = _make_osd_headless()
        self.assertEqual(osd._clean("hello_world!123456789"), "HELLO WORLD 1234")
        self.assertEqual(osd._clean("   "), " ")
        self.assertEqual(osd._clean("fpv? +12<>^"), "FPV? +12<>^")

    def test_osd_lock_bearing_sign_arrows_and_elevation_row(self):
        osd = _make_osd_headless()

        # Internal brg < 0 -> source to the RIGHT -> OSD shows '+' and '>' and col > MID
        osd.lock(brg=-20.0, el="U")
        self.assertIn("+20", osd.text)
        self.assertIn(">", osd.text)
        self.assertNotIn("<", osd.text)
        self.assertTrue(osd.text.endswith("U"))
        self.assertGreater(osd.col, osd.MID)
        self.assertEqual(osd.row, osd.ROW - osd.EL_ROWS)

        # Internal brg > 0 -> source to the LEFT -> OSD shows '-' and '<' and col < MID
        osd.lock(brg=+20.0, el="D")
        self.assertIn("-20", osd.text)
        self.assertIn("<", osd.text)
        self.assertNotIn(">", osd.text)
        self.assertTrue(osd.text.endswith("D"))
        self.assertLess(osd.col, osd.MID)
        self.assertEqual(osd.row, osd.ROW + osd.EL_ROWS)

        # Within 1 deg -> ON, centered
        osd.lock(brg=0.0, el="-")
        self.assertTrue(osd.text.startswith("ON"))
        self.assertEqual(osd.col, osd.MID)
        self.assertEqual(osd.row, osd.ROW)

    def test_panel_msp_rc_buttons_and_debounce(self):
        p = _make_panel_headless()
        self.assertEqual((p.B1_CH, p.B2_CH), (8, 9))  # CH9 = next/align, CH10 = lock/search

        def send_rc(ch10, ch9, now, ch5=1000):
            chs = [1500] * 12
            chs[4] = ch5        # CH5 = ARM (must be ignored)
            chs[p.B2_CH] = ch10
            chs[p.B1_CH] = ch9
            payload = struct.pack("<12H", *chs)
            p._feed(_msp_v1_reply(105, payload), now)

        # Initial reading with B1 already high must NOT count as a press; CH5 ARM high must NOT lock
        send_rc(1000, 2000, 1.00, ch5=2000)
        self.assertEqual(p.n1, 0)
        self.assertEqual(p.b2, 0)

        # Brief release (< RELEASE_S=0.1s) does NOT arm a new press
        send_rc(1000, 1000, 1.05)
        send_rc(1000, 2000, 1.08)
        self.assertEqual(p.n1, 0)

        # Sustained release (>= 0.1s) followed by short press (< 1.0s) and release counts as 1 short press
        send_rc(1000, 1000, 1.10)
        send_rc(1000, 1000, 1.25)
        send_rc(2000, 2000, 1.30)
        self.assertEqual(p.n1, 0)  # still held: could become long press
        self.assertEqual(p.b2, 1)
        send_rc(2000, 1000, 1.40)
        send_rc(2000, 1000, 1.55)
        self.assertEqual(p.n1, 1)
        self.assertEqual(getattr(p, "n1_long", 0), 0)

        # Mid-range B2 (between OFF=1300 and ON=1700) keeps previous B2 state
        send_rc(1500, 1000, 1.60)
        self.assertEqual(p.b2, 1)

        # Corrupt CRC and MSP error frames increment errors without crashing
        bad_crc = bytearray(_msp_v1_reply(105, b"\x00" * 24))
        bad_crc[-1] ^= 0xFF
        p._feed(b"junk" + bytes(bad_crc) + b"$M!\x00\x69\x69", 1.65)
        self.assertEqual(p.errors, 2)

    def test_panel_long_press_and_osd_center_align(self):
        p = _make_panel_headless()
        p.n1_long = 0
        p._n1_long_used = 0
        p._down_since = None
        p._long_fired = False
        p._align_rc = None

        def send_rc(ch5, ch10, ch11, ch12, now):
            chs = [1500] * 12
            chs[p.B2_CH] = ch5
            chs[p.B1_CH] = ch10
            chs[p.ALIGN_X_CH] = ch11
            chs[p.ALIGN_Y_CH] = ch12
            p._feed(_msp_v1_reply(105, struct.pack("<12H", *chs)), now)

        # Initial idle
        send_rc(2000, 1000, 1500, 1500, 10.0)
        # Hold B1 for >= 1.0s -> fires long press without firing short press on release
        send_rc(2000, 2000, 1000, 2000, 10.2)
        send_rc(2000, 2000, 1000, 2000, 11.25)
        nl, col, row = p.align_input()
        self.assertEqual(nl, 1)
        self.assertEqual((col, row), (0, 0))  # CH11=1000 -> left col 0, CH12=2000 -> top row 0
        send_rc(2000, 1000, 2000, 1000, 11.4)
        send_rc(2000, 1000, 2000, 1000, 11.55)
        self.assertEqual(p.n1, 0)  # long press must NOT trigger short press
        nl2, col2, row2 = p.align_input()
        self.assertEqual(nl2, 0)
        self.assertEqual((col2, row2), (27, 12))  # CH11=2000 -> right col 27, CH12=1000 -> bottom row 12

        # Osd align, persist, and reload center
        with tempfile.TemporaryDirectory() as td:
            old_path = head_app.Osd.CENTER_PATH
            try:
                head_app.Osd.CENTER_PATH = str(Path(td) / "osd_center.json")
                osd = _make_osd_headless()
                osd.align(18, 4)
                self.assertEqual(osd.text, "ALIGN X:18 Y: 4")
                self.assertEqual((osd.col, osd.row), (18, 4))
                self.assertTrue(osd._align_snap)

                osd.set_center(18, 4, save=True)
                osd2 = _make_osd_headless()
                self.assertEqual((osd2.mid_col, osd2.mid_row), (18, 4))
                osd2.lock(brg=0.0, el="-")
                self.assertEqual((osd2.col, osd2.row), (18, 4))
            finally:
                head_app.Osd.CENTER_PATH = old_path

    def test_osd_msp_gps_altitude_attitude_and_wrap_log(self):
        osd = _make_osd_headless()
        logged = []
        wrapped = osd.wrap_log(lambda **k: logged.append(k))

        # MSPv2 reply ($X>) before GPS should be cleanly skipped without incrementing errors
        v2_ok = b"$X>\x00\x07\x30\x00\x00\x25"
        alt_pkt = _msp_v1_reply(109, struct.pack("<ih", 12345, -150))      # 123.45 m, -1.5 m/s
        att_pkt = _msp_v1_reply(108, struct.pack("<hhh", -125, 85, 270))   # -12.5 deg, +8.5 deg, 270 deg
        rtc_bad = _msp_v1_reply(247, struct.pack("<HBBBBBH", 0, 0, 0, 0, 0, 0, 0))  # invalid -> ignored
        rtc_pkt = _msp_v1_reply(247, struct.pack("<HBBBBBH", 2026, 12, 13, 15, 20, 30, 500))
        gps_pkt = _msp_v1_reply(
            106,
            struct.pack("<BBiihHHH", 2, 11, 490637160, 284383780, 265, 1234, 1415, 115),
        )
        now = head_app.time.monotonic()
        osd._feed(v2_ok + alt_pkt + att_pkt + rtc_bad + rtc_pkt + gps_pkt, now)
        self.assertEqual(osd.errors, 0)

        snap = osd.gps(max_age=5.0)
        self.assertIsNotNone(snap)
        self.assertEqual(snap["fix"], 2)
        self.assertEqual(snap["sats"], 11)
        self.assertAlmostEqual(snap["lat"], 49.063716, places=6)
        self.assertAlmostEqual(snap["lon"], 28.438378, places=6)
        self.assertEqual(snap["alt_m"], 265)
        self.assertAlmostEqual(snap["speed_ms"], 12.34, places=2)
        self.assertAlmostEqual(snap["course_deg"], 141.5, places=1)
        self.assertAlmostEqual(snap["hdop"], 1.15, places=2)
        self.assertAlmostEqual(snap["baro_alt_m"], 123.45, places=2)
        self.assertAlmostEqual(snap["fc_roll"], -12.5, places=1)
        self.assertAlmostEqual(snap["fc_pitch"], 8.5, places=1)
        self.assertEqual(snap["fc_yaw"], 270)
        expected_utc = head_app.datetime.datetime(
            2026, 12, 13, 15, 20, 30, 500000, tzinfo=head_app.datetime.timezone.utc
        ).timestamp()
        self.assertAlmostEqual(snap["fc_utc"], expected_utc, places=2)
        self.assertIn("pi_minus_gps_s", snap)

        # Standalone mode='gps' record emitted on fix > 0
        self.assertEqual(len(logged), 1)
        self.assertEqual(logged[0]["mode"], "gps")
        self.assertAlmostEqual(logged[0]["lat"], 49.063716, places=6)

        # Wrapped scan_lock record automatically attaches gps dict
        wrapped(mode="scan_lock", shown=-12.0)
        self.assertEqual(len(logged), 2)
        self.assertEqual(logged[1]["mode"], "scan_lock")
        self.assertAlmostEqual(logged[1]["gps"]["lon"], 28.438378, places=6)


class TestCalibrationGeometry(unittest.TestCase):
    def _synthetic_grid(self, flip=False):
        """Build a clean synthetic 3-row calibration grid with elevation data."""
        pts = []
        src_az = 0.0
        for tilt, pitch in ((-10, -10.0), (0, 0.0), (10, 10.0)):
            for pan in range(-30, 31, 5):
                # True source angle from boresight = src_az - pan (upright) or pan - src_az (upside down)
                ang = (pan - src_az) if flip else (src_az - pan)
                # dDB decreases linearly with source angle (+ = left -> - = right)
                ddb = -0.4 * ang
                # Elevation above helmet front: upright = -pitch, upside-down = +pitch (for src_elev=0)
                el_above = pitch if flip else -pitch
                d_el = 0.3 * el_above
                pts.append(dict(tilt=tilt, pan=float(pan), pitch=pitch, ddb=ddb, d_el=d_el, snr1=20.0, snr2=18.0))
        return pts

    def test_grid_row_upright_vs_upside_down(self):
        pts_up = self._synthetic_grid(flip=False)
        ang_up, dd_up, _ = head_app.grid_row(pts_up, 0, src_az=0.0, flip=False)
        self.assertEqual(ang_up[0], -30.0)
        self.assertEqual(ang_up[-1], +30.0)
        # Positive angle -> negative dDB
        self.assertGreater(dd_up[0], dd_up[-1])

        pts_flip = self._synthetic_grid(flip=True)
        ang_fl, dd_fl, _ = head_app.grid_row(pts_flip, 0, src_az=0.0, flip=True)
        self.assertEqual(ang_fl, ang_up)
        np.testing.assert_allclose(dd_fl, dd_up)

    def test_row_keys_upright_and_upside_down(self):
        pts = [
            dict(tilt=0, pitch=-4.0),
            dict(tilt=0, pitch=-6.0),
            dict(tilt=10, pitch=6.0),
        ]
        # Upright, measured pitch: medians are -5 and +6
        self.assertEqual(head_app.row_keys(pts, flip=False, elev=2.0, measured=True), {0: -5.0, 10: 6.0})
        # Upright, command only
        self.assertEqual(head_app.row_keys(pts, flip=False, elev=2.0, measured=False), {0: 0.0, 10: 10.0})
        # Upside down: 2 * elev - pitch
        self.assertEqual(head_app.row_keys(pts, flip=True, elev=2.0, measured=True), {0: 9.0, 10: -2.0})

    def test_save_cal_and_save_el_cal_upside_down(self):
        pts = self._synthetic_grid(flip=True)
        args = types.SimpleNamespace(
            src_az=0.0, src_dist=10.0, src_dh=0.0, fc=5819.5, tone=0.5, gain=56,
            upside_down=True, el_az=10.0,
        )
        dummy_oled = types.SimpleNamespace(show=lambda *a, **k: None)
        cwd = os.getcwd()
        with tempfile.TemporaryDirectory() as tmp:
            try:
                os.chdir(tmp)
                head_app.save_cal(args, [-10, 0, 10], pts, "20261204_0000", 0.0, dummy_oled)
                head_app.save_el_cal(args, pts, "20261204_0000")
                curve = json.loads(Path("cal/head_curve_20261204_0000.json").read_text())
                el = json.loads(Path("cal/head_el_20261204_0000.json").read_text())
                # Azimuth curve matches synthetic linear slope
                self.assertEqual(curve["row"], 0.0)
                self.assertAlmostEqual(curve["delta_db"][curve["angle_deg"].index(0.0)], 0.0, places=5)
                # Upside-down elevation curve: angle_deg + = source above helmet front, d_el increases with angle_deg
                self.assertEqual(el["angle_deg"], [-10.0, 0.0, 10.0])
                np.testing.assert_allclose(el["delta_db"], [-3.0, 0.0, 3.0])
            finally:
                os.chdir(cwd)

    def test_save_el_cal_with_standing_wave_dip_retains_full_span(self):
        """Fix 1 guard: a 0.5 dB indoor standing-wave dip in save_el_cal must not truncate or invert elevation."""
        import df_live

        pts = []
        # Upside down, src_elev=0 => el_above = +pitch; inject a -0.5 dB standing-wave dip at +5 deg
        row_data = [(-10, -4.0), (-5, -2.5), (0, -0.5), (5, -1.0), (10, 1.5), (15, 3.5), (20, 5.5), (25, 7.5)]
        for pitch, d_el_c in row_data:
            for pan in (-10.0, 0.0, 10.0):
                pts.append(dict(tilt=float(pitch), pan=pan, pitch=float(pitch),
                                snr1=20.0, snr2=20.0, ddb=0.0, d_el=d_el_c, d_el_c=d_el_c))
        args = types.SimpleNamespace(
            src_az=0.0, src_dist=10.0, src_dh=0.0, fc=5800.0, tone=0.25, gain=50,
            upside_down=True, el_az=10.0,
        )
        cwd = os.getcwd()
        with tempfile.TemporaryDirectory() as tmp:
            try:
                os.chdir(tmp)
                Path("cal").mkdir()
                head_app.save_el_cal(args, pts, "20261205_0000")
                el_path = Path("cal/head_el_20261205_0000.json")
                ae, de = df_live.load_el_cal(el_path)
                ae2, de2 = df_live.load_cal(el_path)
                np.testing.assert_allclose(ae, ae2)
                np.testing.assert_allclose(de, de2)
                self.assertAlmostEqual(ae[0], -10.0)
                self.assertAlmostEqual(ae[-1], +25.0)
                self.assertTrue(np.all(np.diff(de) > 0))
                est20, side20 = df_live.angle_from((ae, de), 5.5)
                self.assertIsNone(side20)
                self.assertAlmostEqual(est20, 20.0, delta=0.5)
            finally:
                os.chdir(cwd)

    def test_load_curves_and_curve_at_on_repo_cal(self):
        curve = ROOT / "cal" / "head_curve_20261126_0921.json"
        if not curve.exists():
            self.skipTest("calibration curve not present")
        cwd = os.getcwd()
        try:
            os.chdir(ROOT)
            curves = head_app.load_curves(str(curve))
            self.assertGreaterEqual(len(curves), 1)
            picked = head_app.curve_at(curves, 0.0)
            self.assertEqual(len(picked), 2)
            self.assertTrue(np.all(np.diff(picked[1]) > 0))
        finally:
            os.chdir(cwd)


class TestSwitchesAndAutoGain(unittest.TestCase):
    def test_antennas_cascaded_gpio_routing(self):
        class FakeSwitch:
            def __init__(self):
                self.val = None
                self.closed = False

            def set(self, v):
                self.val = v
                return v

            def close(self):
                self.closed = True

        # Production 3-antenna helmet: SW1 (GPIO17) el_ctrl=0, SW2 (GPIO24) 0=az0 (right), 1=az1 (left)
        ants = object.__new__(head_app.Antennas)
        ants.sw1, ants.sw2, ants.el_ctrl = FakeSwitch(), FakeSwitch(), 0
        ants.names = ("az0", "az1", "el")

        ants.select("el")
        self.assertEqual(ants.sw1.val, 0)

        ants.select("az0")
        self.assertEqual((ants.sw1.val, ants.sw2.val), (1, 0))

        ants.select("az1")
        self.assertEqual((ants.sw1.val, ants.sw2.val), (1, 1))

        ants.close()
        self.assertTrue(ants.sw1.closed and ants.sw2.closed)

    def test_switched_rx_and_measure_ants(self):
        calls = []

        class FakeAnts:
            names = ("az0", "az1", "el")

            def select(self, name):
                calls.append(("sel", name))

        class FakeRx:
            def get(self, fc):
                return ("x_ch0", "x_ch1")

            def check(self):
                calls.append(("check",))

        srx = head_app.SwitchedRx(FakeRx(), FakeAnts())
        self.assertTrue(srx.apart)
        x0, x1 = srx.get(5806.0)
        self.assertEqual((x0, x1), ("x_ch0", "x_ch0"))
        self.assertEqual(calls, [("sel", "az0"), ("sel", "az1")])

        # --sim mode (ants=None): ch0 for az0/el, ch1 for az1
        srx_sim = head_app.SwitchedRx(FakeRx(), None)
        self.assertEqual(srx_sim.get(5806.0), ("x_ch0", "x_ch1"))
        self.assertEqual(srx_sim.one(5806.0, "el"), "x_ch0")

        # measure_ants: capture all antennas first, then compute dDB = az0 - az1 and d_el = el - mean(az0, az1)
        order = []

        class FakeDf:
            def __init__(self):
                self.t_at = 0.0
                self.extra = {}
                self._i = 0

            def grab(self):
                self._i += 1
                self.t_at = float(self._i)
                order.append(("grab", self._i))
                return self._i

            def measure(self, x):
                order.append(("meas", x))
                lvls = {1: (20.0, -5.0, 8.0), 2: (14.0, -9.0, 12.0), 3: (21.0, -4.0, 6.0)}
                snr, p1, contrast = lvls[x]
                self.extra = dict(p1=p1, contrast=contrast)
                return (snr, snr, 0.0)

        class TraceAnts:
            names = ("az0", "az1", "el")

            def select(self, name):
                order.append(("sel", name))

        df = FakeDf()
        s0, s1, ddb = head_app.measure_ants(df, TraceAnts(), mavic=False)
        # All grabs happen before any measure()
        grab_idxs = [i for i, e in enumerate(order) if e[0] == "grab"]
        meas_idxs = [i for i, e in enumerate(order) if e[0] == "meas"]
        self.assertLess(max(grab_idxs), min(meas_idxs))
        self.assertEqual((s0, s1), (20.0, 14.0))
        self.assertAlmostEqual(ddb, 6.0)
        # d_el = 21 - mean(20, 14) = 21 - 17 = +4.0
        self.assertAlmostEqual(df.extra["d_el"], 4.0)
        self.assertAlmostEqual(df.extra["snr_el"], 21.0)

        # Mavic mode uses p1 instead of snr, and takes max contrast across antennas
        df_m = FakeDf()
        _, _, ddb_m = head_app.measure_ants(df_m, TraceAnts(), mavic=True)
        self.assertAlmostEqual(ddb_m, -5.0 - (-9.0))
        self.assertAlmostEqual(df_m.extra["d_el"], -4.0 - (-7.0))
        self.assertEqual(df_m.extra["contrast"], 12.0)

    def test_peak_and_autogain(self):
        x = np.full(20000, 0.1 + 0.0j, dtype=np.complex64)
        x[0] = 0.99  # single outlier (1 in 20000) ignored by 1-in-10000 peak
        self.assertAlmostEqual(head_app.peak(x), 0.1, places=5)
        x[:5] = 0.8  # 5 in 20000 exceeds 1-in-10000
        self.assertAlmostEqual(head_app.peak(x), 0.8, places=5)

        gains = []

        class FakeBase:
            def set_gain(self, g):
                gains.append(g)

        class FakeRx:
            def __init__(self):
                self.amp = 0.05

            def one(self, fc, name):
                return np.full(10000, self.amp, dtype=np.complex64)

            def get(self, fc):
                return self.one(fc, "az0"), self.one(fc, "az1")

        rx = FakeRx()
        ag = head_app.AutoGain(rx, FakeBase(), top=56, bottom=26)
        self.assertEqual(gains, [56])

        # Strong peak (>= 0.5) drops gain immediately by 10 dB -> 46
        rx.amp = 0.7
        ag.one(5806.0, "az0")
        r1 = ag.adjust(now=0.0)
        self.assertEqual((r1["gain"], r1["new"]), (56, 46))

        # Mid-range peak (between RAISE_BELOW ~0.079 and DROP_AT 0.5) holds at 46
        rx.amp = 0.25
        ag.one(5806.0, "az0")
        r2 = ag.adjust(now=0.1)
        self.assertEqual((r2["gain"], r2["new"]), (46, 46))

        # Hunting rejection: brief quiet dips / Mavic inter-frame gaps must NOT bounce gain back up
        for k in range(10):
            t = 0.2 + k * 0.25
            rx.amp = 0.03 if k % 2 == 0 else 0.12
            ag.one(5806.0, "az0")
            rk = ag.adjust(now=t)
            self.assertEqual(rk["new"], 46)

        # Quiet streak shorter than RAISE_HOLD_S holds at 46; reset_peak clears the streak
        rx.amp = 0.03
        for t in (3.0, 3.5, 4.0):
            ag.one(5806.0, "az0")
            self.assertEqual(ag.adjust(now=t)["new"], 46)
        ag.reset_peak(now=4.1)
        ag.one(5806.0, "az0")
        self.assertEqual(ag.adjust(now=4.5)["new"], 46)

        # Sustained quiet (>= RAISE_HOLD_S and >= RAISE_MIN_N consecutive updates) recovers 46 -> 56
        rx.amp = 0.03
        for t in (5.0, 5.8, 6.6):
            ag.one(5806.0, "az0")
            r_rec = ag.adjust(now=t)
        self.assertEqual((r_rec["gain"], r_rec["new"]), (46, 56))
        self.assertEqual(gains, [56, 46, 56])

        # Slow band-sweep recovery: single quiet adjust() spanning >= RAISE_HOLD_S recovers cleanly
        rx.amp = 0.7
        ag.one(5806.0, "az0")
        self.assertEqual(ag.adjust(now=10.0)["new"], 46)
        rx.amp = 0.03
        ag.one(5806.0, "az0")
        self.assertEqual(ag.adjust(now=12.5)["new"], 56)

    def test_summarize_lock_burst_immune_to_noise_pollution(self):
        """Bug 1 guard: close-range I/Q image or +10 MHz pilot raising noise_db on strongest port must NOT crush dDB,
        and low-SNR thermal-noise subtraction must prevent S+N compression on weaker off-axis ports."""
        # Source on right (az0): true band power az0=-5, c=-10, az1=-17 dB.
        # I/Q image raises noise_db on az0 ONLY from -38 to -26 dB (old snr_db would give az0=21 < c=28 -> sign flip!).
        reps = [
            dict(ant="az0", band_db=-5.0, noise_db=-26.0, snr_db=21.0, cp_p1=-8.0),
            dict(ant="c",   band_db=-10.0, noise_db=-38.0, snr_db=28.0, cp_p1=-13.0),
            dict(ant="az1", band_db=-17.0, noise_db=-38.0, snr_db=21.0, cp_p1=-20.0),
        ] * 3
        snr_by, lvl_by = head_app.summarize_lock_burst(reps, fpv=True)
        # lvl_by uses noise-subtracted band_db -> exact +5 dB (az0-c) and +12 dB (az0-az1), zero sign flip
        self.assertAlmostEqual(lvl_by["az0"] - lvl_by["c"], +5.0, delta=0.05)
        self.assertAlmostEqual(lvl_by["az0"] - lvl_by["az1"], +12.0, delta=0.05)
        # snr_by references cleanest noise floor (-38.0 dB) across all ports
        self.assertAlmostEqual(snr_by["az0"], 33.0, places=5)
        self.assertAlmostEqual(snr_by["c"], 28.0, places=5)
        self.assertAlmostEqual(snr_by["az1"], 21.0, places=5)

        # Low-SNR thermal noise subtraction: C has S/N = 3.0 (S+N = +6.02 dB), R is 6.02 dB weaker (S/N = 0.75, S+N = +2.43 dB).
        # Raw band_db would compress d_rc to -3.59 dB; noise subtraction recovers the exact -6.02 dB true ratio.
        low_reps = [
            dict(ant="c",   band_db=-38.0 + 10.0 * math.log10(4.00), noise_db=-38.0, snr_db=6.02),
            dict(ant="az0", band_db=-38.0 + 10.0 * math.log10(1.75), noise_db=-38.0, snr_db=2.43),
            dict(ant="az1", band_db=-38.0 + 10.0 * math.log10(1.75), noise_db=-38.0, snr_db=2.43),
        ] * 3
        _, low_lvl = head_app.summarize_lock_burst(low_reps, fpv=True)
        self.assertAlmostEqual(low_lvl["az0"] - low_lvl["c"], -6.02, delta=0.05)

        # Mavic mode keeps cp_p1 for lvl_by and CP snr_db for snr_by
        snr_m, lvl_m = head_app.summarize_lock_burst(reps, fpv=False)
        self.assertAlmostEqual(lvl_m["az0"] - lvl_m["c"], +5.0, places=5)
        self.assertAlmostEqual(snr_m["az0"], 21.0, places=5)


class TestSp4tAndWorldFusion(unittest.TestCase):
    def test_hmc7992_sp4t_truth_table_and_custom_map(self):
        class FakeSwitch:
            def __init__(self):
                self.val = None

            def set(self, v):
                self.val = v
                return v

            def close(self):
                pass

        # HMC7992 datasheet: (A=0,B=0)=RF1, (A=1,B=0)=RF2, (A=0,B=1)=RF3, (A=1,B=1)=RF4
        self.assertEqual(head_app.DEFAULT_SP4T_MAP, "R,U,C,L")
        self.assertEqual(
            head_app.parse_sp4t_map(head_app.DEFAULT_SP4T_MAP),
            {"az0": (0, 0), "el": (1, 0), "c": (0, 1), "az1": (1, 1)},
        )
        bits = head_app.parse_sp4t_map("L,C,R,U")
        self.assertEqual(bits, {"az1": (0, 0), "c": (1, 0), "az0": (0, 1), "el": (1, 1)})

        ants = object.__new__(head_app.Antennas)
        ants.sp4t = True
        ants.sw1, ants.sw2 = FakeSwitch(), FakeSwitch()
        ants.bits = bits
        ants.names = ("az0", "az1", "c", "el")

        ants.select("az1")
        self.assertEqual((ants.sw1.val, ants.sw2.val), (0, 0))
        ants.select("c")
        self.assertEqual((ants.sw1.val, ants.sw2.val), (1, 0))
        ants.select("az0")
        self.assertEqual((ants.sw1.val, ants.sw2.val), (0, 1))
        ants.select("el")
        self.assertEqual((ants.sw1.val, ants.sw2.val), (1, 1))

        with self.assertRaises(ValueError):
            head_app.parse_sp4t_map("R,L,C")
        with self.assertRaises(ValueError):
            head_app.parse_sp4t_map("R,R,C,U")

    def test_4ant_2d_calibration_and_wide_angle_lookup_no_foldback(self):
        """Simulated 4-antenna Inverted-T (L=-30, C=0, R=+30, U=+22 el): ML 3-ant lookup resolves -50..+50 deg cleanly."""
        # Realistic Maple 14 dBi ~40 deg HPBW beam with deep null at ~55 deg and -16 dB sidelobe
        def beam_db(off_deg):
            a = abs(off_deg)
            main = 10.0 ** (-1.2 * (a / 44.0) ** 2)
            return 10.0 * np.log10(main + 0.008)

        pts = []
        # head_app internal angle + = left -> L points at +30 deg, C at 0 deg, R at -30 deg
        for tilt, pitch in ((-10, -10.0), (0, 0.0), (10, 10.0)):
            for pan in range(-60, 61, 2):
                # Upside down: ang = pan - src_az (src_az = 0)
                ang = float(pan)
                el_above = float(pitch)  # upside down, src_elev = 0
                g_r = 25.0 + beam_db(ang - (-30.0)) + beam_db(el_above)
                g_l = 25.0 + beam_db(ang - (+30.0)) + beam_db(el_above)
                g_c = 25.0 + beam_db(ang - 0.0) + beam_db(el_above)
                g_u = 25.0 + beam_db(ang - 0.0) + beam_db(el_above - 22.0)
                pts.append(dict(
                    tilt=tilt, pan=float(pan), pitch=pitch,
                    snr1=g_r, snr2=g_l, snr_c=g_c, snr_el=g_u,
                    ddb=g_r - g_l, d_rc=g_r - g_c, d_lc=g_l - g_c,
                    d_el=g_u - 0.5 * (g_r + g_l), d_el_c=g_u - g_c,
                ))

        args = types.SimpleNamespace(
            src_az=0.0, src_dist=10.0, src_dh=0.0, fc=5819.5, tone=0.5, gain=56,
            upside_down=True, el_az=10.0,
        )
        dummy_oled = types.SimpleNamespace(show=lambda *a, **k: None)
        cwd = os.getcwd()
        with tempfile.TemporaryDirectory() as tmp:
            try:
                os.chdir(tmp)
                head_app.save_cal(args, [-10, 0, 10], pts, "20261204_0100", 0.0, dummy_oled)
                head_app.save_el_cal(args, pts, "20261204_0100")

                el_doc = json.loads(Path("cal/head_el_20261204_0100.json").read_text())
                self.assertEqual(el_doc["el_ref"], "c")
                self.assertGreater(el_doc["delta_db"][-1], el_doc["delta_db"][0])

                cal4 = head_app.load_cal_4ant("cal/head_curve_20261204_0100.json")
                self.assertIsNotNone(cal4)

                # Test across -50..+50 deg (far wider than 2-antenna ~+-25 deg)
                for true_ang in (-50.0, -35.0, -15.0, 0.0, +15.0, +35.0, +50.0):
                    g_r = 25.0 + beam_db(true_ang + 30.0)
                    g_l = 25.0 + beam_db(true_ang - 30.0)
                    g_c = 25.0 + beam_db(true_ang)
                    est, side = head_app.angle_from_4ant(cal4, g_r - g_c, g_l - g_c, snr_r=g_r, snr_l=g_l, snr_c=g_c)
                    self.assertIsNone(side)
                    self.assertAlmostEqual(est, true_ang, delta=1.2)

                # Verify single-antenna multipath fade on C (-5 dB) at 0 deg does NOT teleport bearing!
                g_r0 = 25.0 + beam_db(30.0)
                g_l0 = 25.0 + beam_db(-30.0)
                g_c0_faded = 25.0 + beam_db(0.0) - 5.0
                est_fade, _, res_front = head_app.angle_from_4ant(
                    cal4, g_r0 - g_c0_faded, g_l0 - g_c0_faded,
                    snr_r=g_r0, snr_l=g_l0, snr_c=g_c0_faded, return_res=True,
                )
                self.assertIsNotNone(est_fade)
                self.assertAlmostEqual(est_fade, 0.0, delta=1.0)
                # Clean front match has near-zero fit residual, whereas flat sidelobe/backlobe (d_rc~0, d_lc~0)
                # sits far off the front calibration arc (> SIDELOBE_RES_DB)
                _, _, res_clean = head_app.angle_from_4ant(
                    cal4, beam_db(30.0) - beam_db(0.0), beam_db(-30.0) - beam_db(0.0),
                    snr_r=18.0, snr_l=18.0, snr_c=25.0, return_res=True,
                )
                _, _, res_back = head_app.angle_from_4ant(
                    cal4, 0.2, -0.3, snr_r=10.0, snr_l=10.0, snr_c=10.0, return_res=True,
                )
                self.assertLess(res_clean, 0.5)
                self.assertGreater(res_back, head_app.SIDELOBE_RES_DB)
            finally:
                os.chdir(cwd)

    def test_world_tracker_canonical_signs_az_and_el(self):
        """Canonical signs: brg + = left, BMI160 heading + = turning right; el + = above, pitch + = nose up."""
        wt = head_app.WorldTracker(tau_az=0.15, tau_el=0.35)

        # Stationary drone at world 0 deg (ahead when heading=0)
        b0 = wt.update_az(rf_brg=0.0, imu_heading=0.0, now=1.00)
        self.assertAlmostEqual(b0, 0.0, places=4)
        self.assertAlmostEqual(wt.world_az, 0.0, places=4)

        # Wearer turns 25 deg RIGHT -> heading = +25 deg.
        # Stationary drone is now 25 deg to the LEFT of helmet nose -> live_az must be +25 deg!
        self.assertAlmostEqual(wt.live_az(imu_heading=+25.0), +25.0, places=4)

        # Next RF measurement at heading=+25 deg reads +25 deg -> world_az stays 0.0 deg!
        b1 = wt.update_az(rf_brg=+25.0, imu_heading=+25.0, now=1.05)
        self.assertAlmostEqual(wt.world_az, 0.0, places=4)
        self.assertAlmostEqual(b1, +25.0, places=4)

        # Wearer turns 15 deg LEFT -> heading = -15 deg -> drone is 15 deg RIGHT -> live_az = -15 deg
        self.assertAlmostEqual(wt.live_az(imu_heading=-15.0), -15.0, places=4)

        # Elevation: drone at world +10 deg; nose level (pitch=0) -> rf_el = +10 deg
        e0 = wt.update_el(rf_el=+10.0, imu_pitch=0.0, now=1.00)
        self.assertAlmostEqual(e0, +10.0, places=4)
        # Wearer pitches nose +15 deg UP -> drone is now 5 deg BELOW helmet nose -> live_el = -5 deg!
        self.assertAlmostEqual(wt.live_el(imu_pitch=+15.0), -5.0, places=4)
        # Next RF el reading confirms -5 deg at pitch=+15 -> world_el stays +10 deg
        wt.update_el(rf_el=-5.0, imu_pitch=+15.0, now=1.10)
        self.assertAlmostEqual(wt.world_el, +10.0, places=4)

    def test_overhead_4ant_detection_osd_up_and_snr_res_thr(self):
        """Bug 3 guard: overhead (+35..+55 el) shows UP with top-row crosshair; low-SNR residual slack works cleanly."""
        # Overhead: U beats C by +10 dB and beats max(R, L) by +6 dB
        self.assertTrue(head_app.is_overhead_4ant(dict(az0=-18.0, az1=-17.0, c=-22.0, el=-11.0)))
        # Rear/horizontal: U near C or below R/L
        self.assertFalse(head_app.is_overhead_4ant(dict(az0=-18.0, az1=-17.0, c=-20.0, el=-18.5)))
        self.assertFalse(head_app.is_overhead_4ant(dict(az0=-10.0, az1=-12.0, c=-15.0, el=-9.5)))
        # Missing el port
        self.assertFalse(head_app.is_overhead_4ant(dict(az0=-18.0, az1=-17.0, c=-22.0)))

        # OSD UP cue puts crosshair on top row (ROW - EL_ROWS) while SIDE keeps crosshair centered
        osd = _make_osd_headless()
        osd.show("UP   F 5806", el="U")
        self.assertEqual(osd.text, "UP   F 5806")
        self.assertEqual(osd.col, osd.MID)
        self.assertEqual(osd.row, osd.ROW - osd.EL_ROWS)
        osd.show("SIDE F 5806")
        self.assertEqual(osd.row, osd.ROW)

        # Principled SNR-aware residual slack below 10 dB (caps at +1.0 dB)
        self.assertAlmostEqual(head_app.sidelobe_res_thr(25.0), head_app.SIDELOBE_RES_DB, places=5)
        self.assertAlmostEqual(head_app.sidelobe_res_thr(10.0), head_app.SIDELOBE_RES_DB, places=5)
        self.assertGreater(head_app.sidelobe_res_thr(6.0), head_app.SIDELOBE_RES_DB + 0.4)
        self.assertAlmostEqual(head_app.sidelobe_res_thr(2.0), head_app.SIDELOBE_RES_DB + 1.0, places=5)

        # C-peaked constructive bump dead ahead (R, L both -12 dB below C vs -7 dB cal) must NOT trigger sidelobe
        ang = np.arange(-40.0, 40.5, 0.5)
        f_rc = -7.0 + 0.35 * (-ang) - 0.002 * ang ** 2
        f_lc = -7.0 + 0.35 * (+ang) - 0.002 * ang ** 2
        cal4 = (ang, f_rc, f_lc)
        est, side, res = head_app.angle_from_4ant(cal4, -12.0, -12.2, 20.0, 20.0, 32.0, return_res=True)
        self.assertIsNone(side)
        self.assertAlmostEqual(est, 0.0, delta=1.0)
        self.assertLess(res, 1.0)

    def test_world_tracker_so3_roll_and_spherical_pitch(self):
        """Bug 5 guard: exact SO(3) WorldTracker handles 15 deg roll, spherical pitch coupling, and stalled IMU slots."""
        wt = head_app.WorldTracker(tau_az=0.15, tau_el=0.35)

        # Pure roll coupling check: target straight ahead at +35 deg elevation, helmet rolled right-side-down +15 deg.
        # In rolled helmet frame, the elevated target shifts ~10 deg to the LEFT (+az_b), unlike naive wrap180(az+h)=0.
        az_roll, el_roll = head_app._world_to_body(0.0, +35.0, heading_deg=0.0, pitch_deg=0.0, roll_deg=+15.0)
        self.assertGreater(az_roll, 8.0)
        self.assertAlmostEqual(el_roll, 33.7, delta=0.5)

        # Combined 3D pose: heading=+20, pitch=+12, roll=+15
        world_az, world_el = +10.0, +35.0
        az_b0, el_b0 = head_app._world_to_body(world_az, world_el, heading_deg=+20.0, pitch_deg=+12.0, roll_deg=+15.0)
        show0 = wt.update_az(az_b0, imu_heading=+20.0, now=1.00, imu_pitch=+12.0, imu_roll=+15.0, rf_el=el_b0)
        el0 = wt.update_el(el_b0, imu_pitch=+12.0, now=1.00, imu_heading=+20.0, imu_roll=+15.0, rf_brg=az_b0)
        self.assertAlmostEqual(wt.world_az, world_az, delta=0.05)
        self.assertAlmostEqual(wt.world_el, world_el, delta=0.05)
        self.assertAlmostEqual(show0, az_b0, delta=0.05)
        self.assertAlmostEqual(el0, el_b0, delta=0.05)

        # Now pilot rapidly flicks left (heading=-15), pitches +25, and rolls left (-18): live() stays exact!
        exp_az, exp_el = head_app._world_to_body(world_az, world_el, heading_deg=-15.0, pitch_deg=+25.0, roll_deg=-18.0)
        got_az, got_el = wt.live(imu_heading=-15.0, imu_pitch=+25.0, imu_roll=-18.0)
        self.assertAlmostEqual(got_az, exp_az, delta=0.05)
        self.assertAlmostEqual(got_el, exp_el, delta=0.05)
        self.assertAlmostEqual(wt.live_az(-15.0, +25.0, -18.0), exp_az, delta=0.05)
        self.assertAlmostEqual(wt.live_el(+25.0, -15.0, -18.0), exp_el, delta=0.05)

        # burst_imu_pose anchors stalled slots (cap_us > 15 ms or slot_ms > 15 ms) to imu0 instead of 350 ms-stale imu1
        reps_stalled = [
            dict(cap_us=3100, imu0=dict(heading=10.0, pitch=5.0, roll=12.0), imu1=dict(heading=10.6, pitch=5.0, roll=12.0)),
            dict(cap_us=353000, imu0=dict(heading=10.6, pitch=5.0, roll=12.0), imu1=dict(heading=80.0, pitch=20.0, roll=-5.0)),
        ]
        hm, pm, rm = head_app.burst_imu_pose(reps_stalled, fpv=True)
        self.assertAlmostEqual(hm, 10.45, delta=0.1)
        self.assertAlmostEqual(pm, 5.0, delta=0.1)
        self.assertAlmostEqual(rm, 12.0, delta=0.1)
        # Stall on final slot only: all imu0 captures happened before stall -> coherent (not torn)
        self.assertFalse(head_app.burst_imu_torn(reps_stalled, fpv=True))
        # Mid-burst stall followed by post-stall slots at +35 deg heading -> torn burst (coast on IMU)
        reps_torn = reps_stalled + [
            dict(cap_us=3100, imu0=dict(heading=45.0, pitch=5.0, roll=12.0), imu1=dict(heading=45.5, pitch=5.0, roll=12.0)),
        ]
        self.assertTrue(head_app.burst_imu_torn(reps_torn, fpv=True))

    def test_fast_osd_settings_and_async_logger(self):
        osd = head_app.Osd(dev="", hz=50)
        self.assertAlmostEqual(osd.text_s, 0.02, places=5)
        self.assertAlmostEqual(osd.cross_s, 0.02, places=5)
        self.assertTrue(osd.cross_snap)

        cwd = os.getcwd()
        with tempfile.TemporaryDirectory() as tmp:
            try:
                os.chdir(tmp)
                log = head_app.logger("test")
                for i in range(10):
                    log(mode="scan_lock", i=i)
                log.close()
                lines = Path(log.path).read_text().strip().splitlines()
                self.assertEqual(len(lines), 11)
                hdr = json.loads(lines[0])
                self.assertEqual(hdr["mode"], "clock")
                self.assertIsInstance(hdr["online"], bool)
                self.assertIsInstance(hdr["ntp_synced"], bool)
                self.assertTrue(hdr["utc"].endswith("Z"))
                self.assertIsInstance(hdr["mono"], float)
                self.assertEqual(json.loads(lines[-1])["i"], 9)
            finally:
                os.chdir(cwd)

    def test_lo_side_selector_adaptive_flip_and_anti_oscillation(self):
        """Fix 2 guard: LoSideSelector flips +4 -> -4 MHz on +12 MHz friendly, stays +4 on -12 MHz / weak."""
        sel = head_app.LoSideSelector(4.0, cooldown_s=1.0, switch_margin_db=2.0)
        self.assertEqual(sel.offset_mhz, +4.0)

        # Pre-selection from band_scan srcs: upper adjacent (+12 MHz) starts on -4 MHz; lower (-12 MHz) stays +4 MHz
        srcs_hi = [dict(kind="fpv", mhz=5806.0, level=15.0), dict(kind="fpv", mhz=5818.0, level=30.0)]
        self.assertEqual(sel.reset(fc_mhz=5806.0, srcs=srcs_hi, now=0.0), -4.0)
        srcs_lo = [dict(kind="fpv", mhz=5806.0, level=15.0), dict(kind="fpv", mhz=5794.0, level=30.0)]
        self.assertEqual(sel.reset(fc_mhz=5806.0, srcs=srcs_lo, now=0.0), +4.0)

        # Runtime adaptation without prior band sweep (srcs=None): +12 MHz interferer pollutes noise & clips ADC
        sel.reset(now=0.0)
        self.assertEqual(sel.offset_mhz, +4.0)
        off1 = sel.observe(snr_best=4.5, noise_ref=+22.0, peak_val=1.0, gain_db=56, top_gain=56, now=0.50)
        self.assertEqual(off1, -4.0)  # probes opposite LO side
        # Probe on -4.0 MHz sees friendly pushed out to +16 MHz: SNR jumps +23 dB, peak drops!
        off2 = sel.observe(snr_best=27.5, noise_ref=-16.0, peak_val=0.10, gain_db=46, top_gain=56, now=0.54)
        self.assertEqual(off2, -4.0)  # keeps -4.0 MHz!
        self.assertEqual(sel.flips, 1)

        # Subsequent clean bursts stay locked on -4.0 MHz with zero extra flips
        for k in range(5):
            self.assertEqual(
                sel.observe(snr_best=26.0, noise_ref=-16.0, peak_val=0.12, gain_db=46, top_gain=56, now=1.0 + 0.5 * k),
                -4.0,
            )
        self.assertEqual(sel.flips, 1)

        # Weak clean target (low SNR, low peak, thermal floor, top gain): NEVER probes or flips
        sel.reset(now=0.0)
        for k in range(5):
            self.assertEqual(
                sel.observe(snr_best=4.0, noise_ref=-6.1, peak_val=0.05, gain_db=56, top_gain=56, now=float(k)),
                +4.0,
            )
        self.assertEqual(sel.flips, 0)

        # Symmetric interferers (probe brings no SNR gain): reverts to +4.0 MHz and honors cooldown
        sel.reset(now=0.0)
        self.assertEqual(sel.observe(snr_best=3.0, noise_ref=+18.0, peak_val=0.8, gain_db=56, top_gain=56, now=1.0), -4.0)
        self.assertEqual(sel.observe(snr_best=3.5, noise_ref=+17.5, peak_val=0.8, gain_db=46, top_gain=56, now=1.04), +4.0)
        self.assertEqual(sel.flips, 0)
        # During 1.0 s cooldown after failed probe, stays on +4.0 MHz without re-probing
        self.assertEqual(sel.observe(snr_best=3.0, noise_ref=+18.0, peak_val=0.8, gain_db=46, top_gain=56, now=1.50), +4.0)

    def test_el_letter_hysteresis_and_side_up_stability(self):
        """Fix 3 guard: Schmitt-trigger el_letter() and SideUpHysteresis eliminate OSD boundary chatter."""
        # Stateless fallback (prev=None) preserves +-5.0 deg behavior
        self.assertIsNone(head_app.el_letter(None))
        self.assertEqual(head_app.el_letter(+5.1), "U")
        self.assertEqual(head_app.el_letter(+4.9), "-")
        self.assertEqual(head_app.el_letter(-5.1), "D")

        # Stateful Schmitt trigger: enter +-5.5, exit +-3.5
        self.assertEqual(head_app.el_letter(+5.2, prev="-"), "-")
        self.assertEqual(head_app.el_letter(+5.6, prev="-"), "U")
        self.assertEqual(head_app.el_letter(+4.0, prev="U"), "U")
        self.assertEqual(head_app.el_letter(+3.4, prev="U"), "-")
        self.assertEqual(head_app.el_letter(-5.2, prev="-"), "-")
        self.assertEqual(head_app.el_letter(-5.6, prev="-"), "D")
        self.assertEqual(head_app.el_letter(-4.0, prev="D"), "D")
        self.assertEqual(head_app.el_letter(-3.4, prev="D"), "-")
        # Direct jump across deadband
        self.assertEqual(head_app.el_letter(-6.0, prev="U"), "D")
        self.assertEqual(head_app.el_letter(+6.0, prev="D"), "U")

        # Walking bob oscillating +3.8..+5.3 deg around +4.5 deg produces ZERO flips once settled
        cue = head_app.el_letter(+4.5, prev=None)
        self.assertEqual(cue, "-")
        for v in (5.2, 4.1, 5.4, 3.8, 5.1, 4.2, 5.3):
            cue = head_app.el_letter(v, prev=cue)
            self.assertEqual(cue, "-")

        # SideUpHysteresis: initial drop adopts immediately; suppresses 1-frame & borderline UP blips
        su = head_app.SideUpHysteresis(confirm=2, margin_db=1.5)
        self.assertEqual(su.update(False, dict(el=-18.0, c=-20.0, az0=-17.0, az1=-17.0)), "SIDE")
        # Single-frame strong UP blip stays SIDE
        strong_up = dict(el=-10.0, c=-16.0, az0=-15.0, az1=-15.0)
        self.assertEqual(su.update(True, strong_up), "SIDE")
        # Interrupted by SIDE -> streak resets
        self.assertEqual(su.update(False, dict(el=-18.0, c=-20.0, az0=-17.0, az1=-17.0)), "SIDE")
        # Borderline UP (U-C = 3.0 dB < 2.5 + 1.5 = 4.0 dB) stays SIDE even on 2 frames
        borderline_up = dict(el=-15.0, c=-18.0, az0=-17.5, az1=-17.5)
        self.assertEqual(su.update(True, borderline_up), "SIDE")
        self.assertEqual(su.update(True, borderline_up), "SIDE")
        # Two consecutive strong UP frames flip cleanly to UP
        self.assertEqual(su.update(True, strong_up), "SIDE")
        self.assertEqual(su.update(True, strong_up), "UP")
        # Single-frame non-overhead dip holds UP; 2 consecutive clear SIDE frames flip back to SIDE
        clear_side = dict(el=-22.0, c=-20.0, az0=-18.0, az1=-18.0)
        self.assertEqual(su.update(False, clear_side), "UP")
        self.assertEqual(su.update(False, clear_side), "SIDE")
        # After reset (e.g., dropping straight from LOCK on a real overhead pass), UP enters immediately
        su.reset()
        self.assertEqual(su.update(True, strong_up), "UP")

    def test_4ant_relative_to_peak_leakage_weighting_and_rear_rejection(self):
        """Relative-to-peak weighting protects shadowed far-side ports from switch leakage without blinding rear rejection."""
        def beam_db(off_deg):
            a = abs(off_deg)
            main = 10.0 ** (-1.8 * (a / 42.0) ** 2)
            return 10.0 * np.log10(main + 0.002)

        angs = np.arange(-45.0, 45.5, 0.5)
        f_rc = np.array([beam_db(a + 30.0) - beam_db(a) for a in angs])
        f_lc = np.array([beam_db(a - 30.0) - beam_db(a) for a in angs])
        cal4 = (angs, f_rc, f_lc)

        # Valid close/mid-range front target at +20 deg LEFT: L is peak (38 dB), C is strong (35.5 dB),
        # R sits deep in its off-axis null (~22 dB below L) — high absolute SNR (~16 dB), yet inside the RF switch floor.
        # Exact 25 dB HMC7992 switch leakage envelope at a -22 dB null: +4.5 dB constructive lift / -9 dB destructive dip.
        true_ang = +20.0
        true_rc = float(np.interp(true_ang, angs, f_rc))
        true_lc = float(np.interp(true_ang, angs, f_lc))
        for delta_r in (-9.0, +4.0):
            meas_rc = true_rc + delta_r
            snr_r = 35.5 + meas_rc
            est_leak, side_leak, res_leak = head_app.angle_from_4ant(
                cal4, meas_rc, true_lc, snr_r=snr_r, snr_l=38.0, snr_c=35.5, return_res=True,
            )
            self.assertIsNone(side_leak)
            self.assertAlmostEqual(est_leak, true_ang, delta=3.5)
            self.assertLess(res_leak, head_app.acquire_res_thr(38.0))

        # Verify flat rear [0, 0, 0] keeps full weights and still rejects far above SIDELOBE_RES_DB
        _, _, res_rear_flat = head_app.angle_from_4ant(
            cal4, 0.0, 0.0, snr_r=10.0, snr_l=10.0, snr_c=10.0, return_res=True,
        )
        self.assertGreater(res_rear_flat, head_app.SIDELOBE_RES_DB + 2.0)

        # Verify realistic rear backlobe (L 5 dB above C, R 1.5 dB below C, snr=8..10 dB) still rejects
        _, _, res_rear_skew = head_app.angle_from_4ant(
            cal4, -1.5, +4.8, snr_r=2.5, snr_l=8.8, snr_c=4.0, return_res=True,
        )
        self.assertGreater(res_rear_skew, head_app.acquire_res_thr(8.8))

    def test_front_lock_gate_rear_rejection_and_coast_hysteresis(self):
        """Tightened SIDE -> LOCK acquisition gate rejects low-SNR rear bursts while preserving weak front hold."""
        # acquire_res_thr is strictly tighter than sidelobe_res_thr across low/mid/high SNR
        self.assertAlmostEqual(head_app.acquire_res_thr(25.0), head_app.SIDELOBE_RES_DB - head_app.ACQUIRE_RES_MARGIN_DB, places=5)
        self.assertAlmostEqual(head_app.acquire_res_thr(8.0), head_app.SIDELOBE_RES_DB - head_app.ACQUIRE_RES_MARGIN_DB, places=5)
        self.assertLess(head_app.acquire_res_thr(8.5), 2.85)
        self.assertLess(head_app.acquire_res_thr(6.0), head_app.sidelobe_res_thr(6.0) - 0.5)
        self.assertLessEqual(head_app.acquire_res_thr(2.0), head_app.SIDELOBE_RES_DB)

        # Flat high-el rear backlobe (low 3-port spread < ACQUIRE_MIN_SPREAD_DB) rejected by acquire_fit_ok
        self.assertFalse(head_app.acquire_fit_ok(-10.0, 1.2, 20.0, d_rc=+0.8, d_lc=-1.8))
        # Genuine front main-lobe spread passes acquire_fit_ok
        self.assertTrue(head_app.acquire_fit_ok(+18.0, 1.2, 20.0, d_rc=-9.5, d_lc=+2.0))

        gate = head_app.FrontLockGate()
        self.assertFalse(gate.has_front_lock)
        self.assertEqual(gate.acquire_streak, head_app.ACQUIRE_STREAK)

        # Noisy rear burst at 8.5 dB SNR with res=2.95 dB (would have passed old 3.22 dB gate) -> SIDE
        st = gate.step(+25.0, 2.95, 8.5)
        self.assertFalse(st["locked"])
        self.assertTrue(st["sidelobe"])

        # Two lucky rear frames followed by a bad frame NEVER acquire (needs ACQUIRE_STREAK=3)
        st1 = gate.step(+25.0, 2.1, 9.0)
        st2 = gate.step(+25.2, 2.3, 9.0)
        self.assertTrue(st1["acquiring"] and st2["acquiring"] and not gate.has_front_lock)
        st3 = gate.step(+25.0, 3.6, 9.0)
        self.assertTrue(st3["sidelobe"] and not gate.has_front_lock)

        # Large inter-frame azimuth jump (> ACQUIRE_MAX_JUMP_DEG) resets acquisition streak
        gate.step(+20.0, 1.0, 15.0)
        gate.step(+21.0, 1.0, 15.0)
        st_jmp = gate.step(-5.0, 1.0, 15.0)  # 26 deg jump resets streak to 1
        self.assertTrue(st_jmp["acquiring"] and not gate.has_front_lock)

        # Three clean consistent front frames acquire lock cleanly
        gate.reset()
        for a_deg in (+18.0, +19.0):
            s = gate.step(a_deg, 1.1, 18.0)
            self.assertTrue(s["acquiring"] and not s["locked"])
        s_lock = gate.step(+20.0, 1.2, 18.0)
        self.assertTrue(s_lock["locked"] and not s_lock["coast"] and gate.has_front_lock)

        # While locked, weak front target at SNR=6 dB with res=3.5 dB (> acquire_thr, <= hold thr 3.8) holds cleanly
        s_weak_hold = gate.step(+19.5, 3.5, 6.0)
        self.assertTrue(s_weak_hold["locked"] and not s_weak_hold["coast"])

        # Brief 2-frame fade coasts on IMU; 3rd bad frame drops to UP when overhead probe says overhead
        self.assertTrue(gate.step(+20.0, 5.0, 18.0)["coast"])
        self.assertTrue(gate.step(+20.0, 5.0, 18.0)["coast"])
        s_drop = gate.step(+20.0, 5.0, 18.0, check_ovh_fn=lambda: (True, dict(el=-10.0, c=-18.0, az0=-16.0, az1=-16.0)))
        self.assertFalse(s_drop["locked"])
        self.assertTrue(s_drop["overhead"] and not gate.has_front_lock)

        # Mavic (12 ms coherent CP bursts, fpv=False) acquires in ACQUIRE_STREAK_MAVIC (2) consistent frames
        gate.reset()
        self.assertTrue(gate.step(+10.0, 1.0, 20.0, fpv=False)["acquiring"])
        self.assertTrue(gate.step(+11.0, 1.1, 20.0, fpv=False)["locked"])

        # WorldTracker requires 2 consecutive same-sign jumps before accelerating tau (suppresses 1-frame spikes)
        wt = head_app.WorldTracker(tau_az=0.15, jump_deg=15.0)
        wt.update_az(0.0, 0.0, now=1.0)
        one_spike = wt.update_az(-24.0, 0.0, now=1.10)  # single 100 ms spike -> normal tau (alpha~0.49), NOT 0.85
        self.assertGreater(one_spike, -14.0)
        wt.update_az(0.0, 0.0, now=1.20)
        # Sustained 2-frame jump in same direction accelerates on frame 2
        wt.update_az(+25.0, 0.0, now=1.30)
        sustained = wt.update_az(+25.0, 0.0, now=1.40)
        self.assertGreater(sustained, 20.0)


if __name__ == "__main__":
    unittest.main()
