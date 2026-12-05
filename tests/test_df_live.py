"""Offline unit tests for src/df_live.py signal-processing and calibration helpers."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

import df_live


def _synth_ofdm_cp(rng, n_slots=24, cfo_hz=0.0, fs=20e6):
    """Synthesize an O3/LTE-like 20 MS/s waveform: 7 symbols per 10000-sample slot, 1333 FFT + 94 CP."""
    slot_len = df_live.CP_SLOT
    n_sym = df_live.CP_SYM
    cp_n, cp_w = df_live.CP_N, df_live.CP_W
    sym_len = cp_n + cp_w  # 1427; 7 * 1427 = 9989 <= 10000
    x = np.zeros(n_slots * slot_len, dtype=np.complex64)
    for sl in range(n_slots):
        base = sl * slot_len
        for k in range(n_sym):
            payload = (rng.standard_normal(cp_n) + 1j * rng.standard_normal(cp_n)) / math.sqrt(2)
            sym = np.concatenate([payload[-cp_w:], payload])
            pos = base + k * sym_len
            x[pos:pos + sym_len] = sym.astype(np.complex64)
    if cfo_hz:
        t = np.arange(len(x), dtype=np.float64) / fs
        x = (x * np.exp(1j * 2 * np.pi * cfo_hz * t)).astype(np.complex64)
    return x


class TestDfLiveHelpers(unittest.TestCase):
    def test_db_floor_and_values(self):
        self.assertAlmostEqual(df_live.db(1.0), 0.0, places=6)
        self.assertAlmostEqual(df_live.db(10.0), 10.0, places=6)
        self.assertAlmostEqual(df_live.db(0.0), -150.0, places=6)
        self.assertAlmostEqual(df_live.db(-5.0), -150.0, places=6)

    def test_parse_freqs_inclusive(self):
        self.assertEqual(df_live.parse_freqs("5750:5870:40"), [5750.0, 5790.0, 5830.0, 5870.0])
        self.assertEqual(df_live.parse_freqs("5800:5800:10"), [5800.0])

    def test_bar_orientation(self):
        mid = df_live.bar(0.0, 15.0, width=21)
        self.assertEqual(mid.index("#"), 10)
        left = df_live.bar(+10.0, 15.0, width=21)
        self.assertLess(left.index("#"), 10)
        right = df_live.bar(-10.0, 15.0, width=21)
        self.assertGreater(right.index("#"), 10)


class TestDfLiveMeasurements(unittest.TestCase):
    def test_measure_wideband_burst_and_failures(self):
        rng = np.random.default_rng(42)
        fs = 20e6
        n_bins = 100
        L = 200  # 10 us at 20 MS/s
        n = n_bins * L
        noise1 = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * 0.03
        noise2 = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * 0.03

        # 40 bins ON, 60 bins OFF; P1/P2 = +6 dB, phase(x2/x1) = +35 deg
        sig = np.zeros(n, dtype=np.complex128)
        burst_len = 40 * L
        sig[:burst_len] = (rng.standard_normal(burst_len) + 1j * rng.standard_normal(burst_len)) * 0.5
        scale2 = 10 ** (-6.0 / 20.0) * np.exp(1j * np.radians(35.0))
        x1 = (sig + noise1).astype(np.complex64)
        x2 = (sig * scale2 + noise2).astype(np.complex64)

        r = df_live.measure_wideband(x1, x2, fs)
        self.assertTrue(r["ok"])
        self.assertAlmostEqual(r["duty"], 0.4, delta=0.05)
        self.assertAlmostEqual(df_live.db(r["p1"]) - df_live.db(r["p2"]), 6.0, delta=0.4)
        self.assertAlmostEqual(r["phase"], 35.0, delta=3.0)
        self.assertGreater(r["coh"], 0.95)

        # Pure noise -> no signal
        r_no_sig = df_live.measure_wideband(noise1.astype(np.complex64), noise2.astype(np.complex64), fs)
        self.assertFalse(r_no_sig["ok"])
        self.assertEqual(r_no_sig["why"], "no sig")

        # High duty cycle (92% ON, only 8 quiet bins < 10) -> no noise reference
        high_duty = noise1.copy()
        high_duty[8 * L:] += (rng.standard_normal(n - 8 * L) + 1j * rng.standard_normal(n - 8 * L)) * 0.5
        r_no_ref = df_live.measure_wideband(high_duty.astype(np.complex64), high_duty.astype(np.complex64), fs)
        self.assertFalse(r_no_ref["ok"])
        self.assertEqual(r_no_ref["why"], "no ref")

    def test_measure_tone_dual_and_rx1_only(self):
        rng = np.random.default_rng(7)
        fs = 20e6
        n = 4 * 4096
        t = np.arange(n) / fs
        f0 = 0.5e6
        tone = 0.2 * np.exp(1j * 2 * np.pi * f0 * t)
        n1 = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * 0.01
        n2 = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * 0.01
        x1 = (tone + n1).astype(np.complex64)
        x2 = (tone * 10 ** (-3.0 / 20.0) * np.exp(1j * np.radians(-45.0)) + n2).astype(np.complex64)

        r = df_live.measure_tone(x1, x2, fs, offset=0.5e6, search=0.1e6)
        self.assertTrue(r["ok"])
        self.assertAlmostEqual(r["f_tone"], f0, delta=fs / 4096)
        self.assertAlmostEqual(df_live.db(r["p1"]) - df_live.db(r["p2"]), 3.0, delta=0.2)
        self.assertAlmostEqual(r["phase"], -45.0, delta=2.0)
        self.assertGreater(r["coh"], 0.99)

        # RX1-only mode (x2 is None)
        r1 = df_live.measure_tone(x1, None, fs, offset=0.5e6, search=0.1e6)
        self.assertTrue(r1["ok"])
        self.assertAlmostEqual(r1["p1"], r1["p2"], places=8)
        self.assertAlmostEqual(r1["phase"], 0.0, places=5)
        self.assertAlmostEqual(r1["coh"], 1.0, places=5)

    def test_measure_band_and_band_detail(self):
        rng = np.random.default_rng(11)
        fs = 20e6
        n = 48 * 4096  # ~9.8 ms
        t = np.arange(n) / fs
        # Continuous multi-tone proxy inside BAND (0.3..5.0 MHz), leaving BAND_NOISE (7.5..9.5 MHz) clean
        sig = sum(0.08 * np.exp(1j * 2 * np.pi * f * t) for f in (1.0e6, 2.0e6, -1.5e6, -3.0e6))
        noise1 = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * 0.02
        noise2 = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * 0.02
        x1 = (sig + noise1).astype(np.complex64)
        x2 = (sig * 10 ** (-4.0 / 20.0) + noise2).astype(np.complex64)

        r = df_live.measure_band(x1, x2, fs)
        self.assertGreater(r["snr1"], 10.0)
        self.assertGreater(r["snr2"], 6.0)
        self.assertAlmostEqual(r["ddb"], 4.0, delta=0.4)

        pn = df_live.band_pn(x1, fs)
        pn_d, blocks, spec = df_live.band_detail(x1, fs, nblk=12, nspec=32)
        self.assertAlmostEqual(pn[0], pn_d[0], places=3)
        self.assertAlmostEqual(pn[1], pn_d[1], places=3)
        self.assertEqual(len(blocks), 12)
        self.assertEqual(len(spec), 32)

        # Fallback to raw ratio when a channel is not above noise
        raw_pair = df_live.band_pair((10.0, 20.0), (5.0, 2.0))
        self.assertAlmostEqual(raw_pair["ddb"], df_live.db(10.0) - df_live.db(5.0), places=6)

    def test_measure_cp_signal_and_noise(self):
        rng = np.random.default_rng(99)
        fs = 20e6
        sig = _synth_ofdm_cp(rng, n_slots=24, cfo_hz=1200.0, fs=fs)
        noise1 = (rng.standard_normal(len(sig)) + 1j * rng.standard_normal(len(sig))) * 0.15
        noise2 = (rng.standard_normal(len(sig)) + 1j * rng.standard_normal(len(sig))) * 0.15
        x1 = (sig + noise1).astype(np.complex64)
        x2 = (sig * 10 ** (-4.0 / 20.0) + noise2).astype(np.complex64)

        r = df_live.measure_cp(x1, x2, fs)
        self.assertGreater(r["contrast"], 10.0)
        self.assertAlmostEqual(r["ddb"], 4.0, delta=0.4)
        self.assertAlmostEqual(r["cfo_hz"], 1200.0, delta=60.0)

        # Pure white noise should stay below the contrast=5 detection threshold
        r_noise = df_live.measure_cp(noise1.astype(np.complex64), noise2.astype(np.complex64), fs)
        self.assertLess(r_noise["contrast"], 5.0)


class TestDfLiveCalibration(unittest.TestCase):
    def test_monotonic_decreasing_and_duplicate_avg(self):
        # Decreasing around 0 deg, with fold-backs beyond +-20 deg and duplicate 0 deg
        ang = [-40, -30, -20, -10, 0, 0, 10, 20, 30, 40]
        dd = [4.0, 8.0, 10.0, 5.0, -1.0, 1.0, -5.0, -10.0, -8.0, -4.0]
        a, d = df_live.monotonic(ang, dd)
        # Deltas are always returned increasing
        self.assertTrue(np.all(np.diff(d) > 0))
        self.assertAlmostEqual(a[0], 20.0)
        self.assertAlmostEqual(a[-1], -20.0)
        self.assertAlmostEqual(float(np.interp(0.0, d, a)), 0.0, places=5)

        val, side = df_live.angle_from((a, d), 5.0)
        self.assertAlmostEqual(val, -10.0, places=5)
        self.assertIsNone(side)

        # Beyond d[0] (-10 dB, at edge a[0]=+20 -> "R") and beyond d[-1] (+10 dB, at edge a[-1]=-20 -> "L")
        self.assertEqual(df_live.angle_from((a, d), -15.0), (None, "R"))
        self.assertEqual(df_live.angle_from((a, d), +15.0), (None, "L"))

    def test_monotonic_increasing(self):
        ang = [-20, -10, 0, 10, 20]
        dd = [-8.0, -4.0, 0.0, 4.0, 8.0]
        a, d = df_live.monotonic(ang, dd)
        self.assertEqual(a.tolist(), [-20.0, -10.0, 0.0, 10.0, 20.0])
        self.assertEqual(df_live.angle_from((a, d), 2.0), (5.0, None))
        self.assertEqual(df_live.angle_from((a, d), -12.0), (None, "L"))
        self.assertEqual(df_live.angle_from((a, d), +12.0), (None, "R"))

    def test_real_curve_loads_cleanly(self):
        curve = ROOT / "cal" / "head_curve_20261126_0921.json"
        if not curve.exists():
            self.skipTest("calibration curve not present")
        a, d = df_live.load_cal(curve)
        self.assertTrue(np.all(np.diff(d) > 0))
        self.assertLessEqual(a.min(), -20.0)
        self.assertGreaterEqual(a.max(), 20.0)

    def test_monotonic_increasing_pava_and_real_el_cal(self):
        # Clean strictly increasing curve is returned untouched
        ang_clean = [-10.0, 0.0, 10.0, 20.0]
        dd_clean = [-3.0, 0.0, 3.0, 6.0]
        ac, dc = df_live.monotonic_increasing(ang_clean, dd_clean)
        np.testing.assert_allclose(ac, ang_clean)
        np.testing.assert_allclose(dc, dd_clean)

        # Indoor standing-wave dip (-3.51 -> -3.98) must NOT truncate +3..+25 deg
        ang_dip = [-11.5, -7.7, -0.8, 3.1, 10.1, 13.8, 20.9, 24.8]
        dd_dip = [-13.0, -8.29, -3.51, -3.98, -0.47, 0.86, 4.01, 6.39]
        ad, dd = df_live.monotonic_increasing(ang_dip, dd_dip)
        self.assertEqual(len(ad), len(ang_dip))
        self.assertAlmostEqual(ad[0], -11.5)
        self.assertAlmostEqual(ad[-1], 24.8)
        self.assertTrue(np.all(np.diff(dd) > 0))
        e_hi, side_hi = df_live.angle_from((ad, dd), 4.01)
        self.assertIsNone(side_hi)
        self.assertAlmostEqual(e_hi, 20.9, delta=0.5)

        # Purely decreasing / flat curve has no increasing elevation trend -> SystemExit
        with self.assertRaises(SystemExit):
            df_live.monotonic_increasing([-10.0, 0.0, 10.0], [5.0, 2.0, -1.0])
        with self.assertRaises(SystemExit):
            df_live.monotonic_increasing([-10.0, 0.0, 10.0], [2.0, 2.0, 2.0])

        # Real 26 Nov file: previously inverted elevation sign & chopped +17..+31 deg
        el_file = ROOT / "cal" / "head_el_20261126_0921.json"
        if el_file.exists():
            for loader in (df_live.load_cal, df_live.load_el_cal):
                ae, de = loader(el_file)
                self.assertTrue(np.all(np.diff(ae) > 0))
                self.assertTrue(np.all(np.diff(de) > 0))
                self.assertLessEqual(ae[0], -13.0)
                self.assertGreaterEqual(ae[-1], 30.0)
                # Higher d_el must map to higher (positive) elevation, never inverted
                e_lo, _ = df_live.angle_from((ae, de), 7.0)
                e_hi, _ = df_live.angle_from((ae, de), 13.0)
                self.assertIsNotNone(e_lo)
                self.assertIsNotNone(e_hi)
                self.assertGreater(e_hi, e_lo)
                self.assertGreater(e_hi, 20.0)


if __name__ == "__main__":
    unittest.main()
