"""Offline unit tests for src/band_scan.py sweep, classification, and burst rejection."""
import sys
import types
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

import band_scan
import df_live
SIM_CAPTURES = [
    ROOT / "captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8",
    ROOT / "captures/mavic_2026-10-13/mavic_5819M5_20Msps_20261013_134317.cs8",
    ROOT / "captures/fpv_2026-11-12/bg_E3_off_lna40.cs8",
]


class TestBandScanHelpers(unittest.TestCase):
    def test_smooth_edge_padding(self):
        const = np.full(10, 3.5)
        np.testing.assert_allclose(band_scan.smooth(const, 5), const)
        step = np.array([0.0, 0.0, 0.0, 10.0, 10.0, 10.0])
        sm = band_scan.smooth(step, 3)
        self.assertEqual(len(sm), len(step))
        self.assertAlmostEqual(sm[0], 0.0)
        self.assertAlmostEqual(sm[-1], 10.0)
        self.assertGreater(sm[3], sm[2])

    def test_hump_center_and_width(self):
        f = np.arange(5700.0, 5750.0, 0.5)
        s = np.exp(-0.5 * ((f - 5725.0) / 3.0) ** 2)
        i = int(np.argmax(s))
        c0, w = band_scan.hump(f, s, i)
        self.assertAlmostEqual(c0, 5725.0, delta=0.5)
        # FWHM for sigma=3 is ~7.06 MHz
        self.assertAlmostEqual(w, 7.06, delta=1.2)

    def test_snap_channels(self):
        self.assertEqual(band_scan.snap(5806.0), (5806, "R5"))
        self.assertEqual(band_scan.snap(5806.8), (5806, "R5"))
        # Shared channel frequency
        self.assertEqual(band_scan.snap(5880.0), (5880, "F8/R7"))
        # Outside +-2 MHz tolerance
        self.assertEqual(band_scan.snap(5600.0), (None, None))

    def test_cp_pair_separate_antennas(self):
        a = dict(contrast=8.0, cfo_hz=150.0, snr1=5.0, p1=-10.0)
        b = dict(contrast=12.0, cfo_hz=-200.0, snr1=2.0, p1=-14.0)
        r = band_scan.cp_pair(a, b)
        self.assertEqual(r["contrast"], 12.0)
        self.assertEqual(r["cfo_hz"], -200.0)
        self.assertEqual(r["snr1"], 5.0)
        self.assertEqual(r["snr2"], 2.0)
        self.assertAlmostEqual(r["ddb"], 4.0)
        self.assertEqual(r["p1"], -10.0)
        self.assertEqual(r["p2"], -14.0)

    def test_steady_continuous_vs_short_burst(self):
        """Regression guard for 25 Nov false-FPV burst rejection (STEADY = 0.75 over 12x 1 ms blocks)."""
        rng = np.random.default_rng(123)
        fs = band_scan.FS
        n = int(round(0.012 * fs))  # 12 ms -> 12x 1 ms blocks
        t = np.arange(n) / fs
        noise = ((rng.standard_normal(n) + 1j * rng.standard_normal(n)) * 0.05).astype(np.complex64)
        fm_like = sum(0.08 * np.exp(1j * 2 * np.pi * f * t) for f in (0.8e6, 1.8e6, -1.2e6, -2.5e6)).astype(np.complex64)

        # Continuous analog FPV proxy -> steady ~ 1.0
        x_cont = noise + fm_like
        p, n0 = df_live.band_pn(x_cont, fs)
        snr_cont = df_live.db(p / n0)
        self.assertGreaterEqual(band_scan.steady(x_cont, snr_cont), band_scan.STEADY)

        # Short 1.5 ms burst inside 12 ms capture -> steady well below STEADY (0.75)
        x_burst = noise.copy()
        burst_len = int(0.0015 * fs)
        x_burst[:burst_len] += fm_like[:burst_len] * 4.0
        pb, nb = df_live.band_pn(x_burst, fs)
        snr_burst = df_live.db(pb / nb)
        self.assertGreater(snr_burst, 6.0)
        self.assertLess(band_scan.steady(x_burst, snr_burst), 0.5)

    def test_analyse_recovers_floor_and_source_hump(self):
        bins = band_scan.Bins(8.0)  # step = 16 MHz
        steps = 5648.0 + 16.0 * np.arange(20)  # 20 steps: 5648..5952 MHz
        # Shaped receiver floor (same across all steps)
        shape = 1.0 + 0.3 * np.cos(np.linspace(-1.2, 1.2, bins.nb))
        P = np.tile(shape[None, None, :], (len(steps), 2, 1))
        # Inject a +50% hump around 5806 MHz (step index 10 -> 5808 MHz, offset -2 MHz)
        step_i = 10
        hump_mask = np.abs(bins.c - (-2.0)) < 3.0
        P[step_i, :, hump_mask] *= 1.8

        f, s, floor, e1, e, _ = band_scan.analyse(P, steps, bins)
        np.testing.assert_allclose(floor[0], shape, rtol=1e-6)
        peak_f = f[int(np.argmax(s))]
        self.assertAlmostEqual(peak_f, 5806.0, delta=1.5)
        self.assertGreater(s.max(), 0.2)

    def test_cw_spur_rejected_and_does_not_exhaust_max_src(self):
        """Bug 4 guard: narrowband 1-bin Pluto XO spurs are masked pre-dwell and wide/burst do not starve max_src."""
        bins = band_scan.Bins(8.0)
        steps = 5648.0 + 16.0 * np.arange(18)
        P = np.ones((len(steps), 3, bins.nb), dtype=np.float64)

        # Inject 5 Pluto XO 1-bin CW spurs (excess 10..60% after 4 MHz smooth) + 2 wideband Wi-Fi humps + 1 real FPV
        f_all = (steps[:, None] + bins.c[None, :]).ravel()
        for f_sp, amp in ((5658.5, 1.8), (5706.5, 4.0), (5762.5, 5.0), (5866.75, 6.5), (5906.0, 2.5)):
            si = int(np.argmin(np.abs(steps - f_sp)))
            bi = int(np.argmin(np.abs(bins.c - (f_sp - steps[si]))))
            P[si, :, bi] += amp
        # Two 16 MHz flat-top Wi-Fi APs
        for f_w in (5744.0, 5784.0):
            for si, fc in enumerate(steps):
                m = np.abs((fc + bins.c) - f_w) <= 7.5
                P[si, :, m] += 20.0
        # One real FM FPV at 5843.75 MHz with realistic +-2 MHz FM video sidebands
        for si, fc in enumerate(steps):
            df = (fc + bins.c) - 5843.75
            P[si, :, :] += 12.0 * np.exp(-0.5 * (df / 1.1) ** 2)[None, :]

        f, s, floor, e1, e, _ = band_scan.analyse(P, steps, bins)

        dwelled_fpv = []
        dwelled_mav = []

        class FakeRx:
            def dwell_fpv(self, fc, b):
                dwelled_fpv.append(fc)
                sp = np.ones(b.nb, dtype=np.float64)
                sp[b.sig] += 10.0
                return [dict(spec=sp, band_snr=18.0, steady=1.0, peak=0.15) for _ in range(3)]

            def dwell_mavic(self, fc, b):
                dwelled_mav.append(fc)
                sp = np.ones(b.nb, dtype=np.float64) * 15.0
                # Simulate 3-antenna Wi-Fi tail contrast = 5.4 (above 5.0, below 3-ant scaled 6.5!)
                return [
                    dict(contrast=5.4, cfo_hz=0.0, snr1=-12.0, p1=-30.0, spec=sp),
                    dict(contrast=3.1, cfo_hz=0.0, snr1=-15.0, p1=-32.0, spec=sp),
                    dict(contrast=2.8, cfo_hz=0.0, snr1=-14.0, p1=-31.0, spec=sp),
                ]

        args = types.SimpleNamespace(thr=0.03, peaky=2.5, cp_thr=5.0, max_src=2)
        srcs, _ = band_scan.find(FakeRx(), args, f, s, e1, e, floor, bins)

        # Zero CW spurs were dwelled; only the real 5843 MHz FPV was dwelled and returned
        self.assertEqual(dwelled_fpv, [5843])
        fpvs = [r for r in srcs if r["kind"] == "fpv"]
        mavs = [r for r in srcs if r["kind"] == "mav"]
        wides = [r for r in srcs if r["kind"] == "wide"]
        self.assertEqual(len(fpvs), 1)
        self.assertEqual(fpvs[0]["mhz"], 5843)
        # 3-antenna Wi-Fi tail (contrast=5.4) is rejected as wide, NOT listed as false Mavic
        self.assertEqual(len(mavs), 0)
        self.assertGreaterEqual(len(wides), 2)

    def test_3ant_mavic_cp_thr_accepts_weak_mavic_and_keeps_2ant_threshold(self):
        """Bug 4 guard: 3-ant Mavic threshold scales to 1.3*cp_thr (6.5) while 2-ant stays at cp_thr (5.0)."""
        bins = band_scan.Bins(8.0)
        steps = 5648.0 + 16.0 * np.arange(18)
        P = np.ones((len(steps), 3, bins.nb), dtype=np.float64)
        for si, fc in enumerate(steps):
            m = np.abs((fc + bins.c) - 5780.0) <= 7.5
            P[si, :, m] += 15.0
        f, s, floor, e1, e, _ = band_scan.analyse(P, steps, bins)

        class FakeMavRx:
            def __init__(self, n_ant, contrast):
                self.n_ant, self.contrast = n_ant, contrast

            def dwell_mavic(self, fc, b):
                sp = np.ones(b.nb, dtype=np.float64) * 15.0
                return [dict(contrast=self.contrast, cfo_hz=500.0, snr1=-4.0, p1=-15.0, spec=sp) for _ in range(self.n_ant)]

        args = types.SimpleNamespace(thr=0.03, peaky=2.5, cp_thr=5.0, max_src=4)
        # 3-ant with contrast=5.6 (Wi-Fi tail) -> wide; with contrast=15.0 (weak Mavic) -> mav
        s_wifi, _ = band_scan.find(FakeMavRx(3, 5.6), args, f, s, e1, e, floor, bins)
        self.assertEqual(s_wifi[0]["kind"], "wide")
        s_mav, _ = band_scan.find(FakeMavRx(3, 15.0), args, f, s, e1, e, floor, bins)
        self.assertEqual(s_mav[0]["kind"], "mav")
        # 2-ant keeps legacy cp_thr=5.0
        s_2ant, _ = band_scan.find(FakeMavRx(2, 5.6), args, f, s, e1, e, floor[:2], bins)
        self.assertEqual(s_2ant[0]["kind"], "mav")


class TestBandScanSim(unittest.TestCase):
    @unittest.skipUnless(all(p.exists() for p in SIM_CAPTURES), "raw .cs8 capture recordings not present")
    def test_sim_detects_fpv_and_mavic(self):
        n = int(round(0.012 * band_scan.FS))
        steps = 5648.0 + 16.0 * np.arange(20)
        bins = band_scan.Bins(8.0)
        rx = band_scan.Sim("fpv:5806:-4:+4,mav:5780:0:-3", n, seed=1)
        f, s, floor, e1, e, _ = band_scan.sweep(rx, steps, bins)
        args = types.SimpleNamespace(thr=0.03, peaky=2.5, cp_thr=5.0, max_src=8)
        srcs, _ = band_scan.find(rx, args, f, s, e1, e, floor, bins)

        by_kind = {r["kind"]: r for r in srcs}
        self.assertIn("fpv", by_kind)
        self.assertIn("mav", by_kind)
        self.assertEqual(by_kind["fpv"]["channel"], "R5")
        self.assertAlmostEqual(by_kind["fpv"]["ddb"], 4.0, delta=1.5)
        self.assertAlmostEqual(by_kind["mav"]["mhz"], 5780.0, delta=4.0)
        self.assertAlmostEqual(by_kind["mav"]["ddb"], -3.0, delta=2.0)


if __name__ == "__main__":
    unittest.main()
