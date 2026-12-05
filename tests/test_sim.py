"""Offline unit tests for the Phase 1 simulator & exact C DSP ctypes bridge."""
import json
import math
import subprocess
import sys
import tempfile
import threading
import unittest
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src"))

import head_app
from sim.antennas import MaplePatch2D, inverted_t_array
from sim.dsp_bridge import CMD_FPV, CMD_FPV_OFF, CMD_MAVIC, CMD_SPEC, PlutoDspC
from sim.frontend import (
    FlightChannel,
    GeometricChannel,
    RfFrontend,
    SpecularReflector,
    fresnel_rhcp_ground,
    make_hmc7992_isolation_matrix,
    quantize_pluto_i16,
)
from sim.room_cal import _patch_gain_for_unit_vec
from sim.runner import run_lock_mission
from sim.signals import (
    AdjacentFpvInterferer,
    FS_HZ,
    PalFmSignal,
    RealIqReplay,
    WifiBurstInterferer,
    WifiOfdmInterferer,
    cw_tone,
    freq_shift,
)
from sim.virtual_rx import DEFAULT_PLUTO_SPURS, VirtualPlutoSnrRx
from sim.world import DroneTarget, HelmetPose, PilotController, RealBmi160Sim, SimBmi160, SimClock


class TestPhase1Simulator(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dsp = PlutoDspC()

    def test_c_dsp_bridge_matches_pluto_snr_host_cli(self):
        """PlutoDspC ctypes bridge must match pluto_snr_host --test-raw identically."""
        host_bin = ROOT / "src" / "pluto_snr" / "pluto_snr_host"
        if not host_bin.exists():
            self.skipTest("pluto_snr_host not built")

        rng = np.random.default_rng(123)
        sig = PalFmSignal(seed=7)
        x = sig.sample(0.1, 20000, lo_offset_mhz=4.0)
        noise = (rng.standard_normal(20000) + 1j * rng.standard_normal(20000)).astype(np.complex64) / np.sqrt(2.0)
        iq = quantize_pluto_i16(3.5 * x + noise)

        for mode_str, cmd in [("fpv", CMD_FPV), ("fpv_off", CMD_FPV_OFF), ("spec", CMD_SPEC)]:
            res_lib = self.dsp.run(iq, cmd, nfft=512)
            proc = subprocess.run(
                [str(host_bin), "--test-raw", "-", "--mode", mode_str, "--nfft", "512", "--nsamp", "20000"],
                input=iq.tobytes(), capture_output=True, check=True,
            )
            res_cli = json.loads(proc.stdout.decode())
            self.assertAlmostEqual(res_lib["snr_db"], res_cli["snr_db"], delta=0.01, msg=mode_str)
            self.assertAlmostEqual(res_lib["band_db"], res_cli["band_db"], delta=0.01, msg=mode_str)
            self.assertAlmostEqual(res_lib["noise_db"], res_cli["noise_db"], delta=0.01, msg=mode_str)
            self.assertAlmostEqual(res_lib["peak"], res_cli["peak"], delta=0.002, msg=mode_str)

    def test_2d_measured_pattern_and_inverted_t_signs(self):
        pat = MaplePatch2D.from_measured()
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=pat)
        # Target to the left (+30 deg): az1 (L) > az0 (R)
        g_left = arr.gains_db(+30.0, 0.0)
        self.assertGreater(g_left["az1"], g_left["az0"] + 6.0)
        # Target to the right (-30 deg): az0 (R) > az1 (L)
        g_right = arr.gains_db(-30.0, 0.0)
        self.assertGreater(g_right["az0"], g_right["az1"] + 6.0)
        # Target above (+25 deg el): el (U) > c (C)
        g_up = arr.gains_db(0.0, +25.0)
        self.assertGreater(g_up["el"], g_up["c"] + 2.0)
        # Target behind helmet (180 deg) strongly attenuated by backlobe + head shadow
        g_back = arr.gains_db(180.0, 0.0)
        self.assertLess(g_back["c"], -20.0)

    def test_switch_leakage_raises_null_port_power(self):
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        sig = PalFmSignal(seed=5)
        x = sig.sample(0.2, 20000, lo_offset_mhz=4.0)
        # Target at -30 deg (R boresight = 0 dB, L is 60 deg off -> -12 dB)
        ch1 = FlightChannel(k_db=40.0, speed_mps=0.0, prop_dip_db=0.0, seed=1)
        fe_clean = RfFrontend(arr, ch1, isolation_db=99.0, seed=2)
        ch2 = FlightChannel(k_db=40.0, speed_mps=0.0, prop_dip_db=0.0, seed=1)
        fe_leaky = RfFrontend(arr, ch2, isolation_db=10.0, seed=2)

        snr_clean = self.dsp.fpv(fe_clean.capture_i16("az1", x, -30.0, 0.0, 0.2, 22.0, 4.0), offset_lo=True)["snr_db"]
        snr_leaky = self.dsp.fpv(fe_leaky.capture_i16("az1", x, -30.0, 0.0, 0.2, 22.0, 4.0), offset_lo=True)["snr_db"]
        # With 10 dB isolation, R leaks strongly into L (which is -12 dB down), visibly shifting L's SNR
        self.assertGreater(abs(snr_leaky - snr_clean), 1.0)

    def test_table_cal_simulation_and_adjacent_interferer(self):
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        cal4, cal_el = arr.simulate_table_cal(az_step=5.0, snr_noise_db=0.5, pitch_bias_deg=1.0, seed=3)
        self.assertGreaterEqual(float(cal4[0][-1]), 35.0)
        self.assertLessEqual(float(cal4[0][0]), -35.0)
        self.assertGreater(len(cal_el[0]), 2)

        adj = AdjacentFpvInterferer(offset_mhz=10.0, rel_power_db=0.0)
        xi = adj.sample(0.1, 20000, lo_offset_mhz=4.0)
        self.assertEqual(len(xi), 20000)
        self.assertGreater(float(np.sqrt(np.mean(np.abs(xi) ** 2))), 0.1)


class TestPhase2FullStack(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dsp = PlutoDspC()

    def test_helmet_pose_bmi160_and_world_tracker_canonical_signs(self):
        """WorldTarget -> HelmetPose (default exact_3d=True) -> head_app.WorldTracker must agree on SO(3) signs."""
        # Level helmet (pitch=roll=0): exact SO(3) reduces identically to az_h = az_w + heading, el_h = el_w
        pose_lvl = HelmetPose(heading_deg=+20.0, pitch_deg=0.0, roll_deg=0.0)
        self.assertTrue(pose_lvl.exact_3d)
        az_l, el_l = pose_lvl.target_angles(az_world=+15.0, el_world=+18.0, t_s=0.0)
        self.assertAlmostEqual(az_l, +35.0, delta=0.01)
        self.assertAlmostEqual(el_l, +18.0, delta=0.01)

        # Pitched & rolled helmet: HelmetPose -> WorldTracker exact SO(3) round-trip
        pose = HelmetPose(heading_deg=+20.0, pitch_deg=+10.0, roll_deg=+15.0)
        az_h, el_h = pose.target_angles(az_world=+15.0, el_world=+18.0, t_s=0.0)
        wt = head_app.WorldTracker(tau_az=0.15, tau_el=0.35)
        wt.update_az(az_h, +20.0, now=0.0, imu_pitch=+10.0, imu_roll=+15.0, rf_el=el_h)
        wt.update_el(el_h, +10.0, now=0.0, imu_heading=+20.0, imu_roll=+15.0, rf_brg=az_h)
        self.assertAlmostEqual(wt.world_az, +15.0, delta=0.02)
        self.assertAlmostEqual(wt.world_el, +18.0, delta=0.02)
        # Now pilot turns LEFT to heading = -15 deg, pitches UP to +18 deg, level roll = 0 -> directly on target
        live_az, live_el = wt.live(-15.0, +18.0, 0.0)
        self.assertAlmostEqual(live_az, 0.0, delta=0.02)
        self.assertAlmostEqual(live_el, 0.0, delta=0.02)

    def test_pilot_controller_centers_on_target_in_right_direction(self):
        """Pilot given +30 deg LEFT cue must turn LEFT (heading -> -30 deg) to zero the bearing."""
        pose = HelmetPose(heading_deg=0.0, pitch_deg=0.0)
        pilot = PilotController(pose, lag_s=0.10, kp=3.0, max_rate_dps=90.0)
        t = 0.0
        for _ in range(100):
            az_h, el_h = pose.target_angles(az_world=+30.0, el_world=+10.0, t_s=t)
            pilot.push_osd(t, az_h, el_h)
            t += 0.02
            pilot.step(t, 0.02, searching=False)
        az_final, el_final = pose.target_angles(az_world=+30.0, el_world=+10.0, t_s=t)
        self.assertLess(abs(az_final), 3.0)
        self.assertLess(abs(el_final), 3.0)

    def test_virtual_rx_lock_burst_and_autogain_step_down_close_range(self):
        """Close-range 20 m drone must trigger head_app.AutoGain step-down on VirtualPlutoSnrRx."""
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        pose = HelmetPose()
        clock = SimClock(0.0)
        imu = SimBmi160(pose, clock, drift_dps=0.0, noise_deg=0.0, skew_ms=0.0)
        tgt = DroneTarget("fpv", "fpv", 5806.0, PalFmSignal(seed=5), lambda t: (20.0, 0.0, 2.0), tx_power_dbm=28.0)
        rx = VirtualPlutoSnrRx(self.dsp, arr, pose, [tgt], clock, gain=56, seed=9)
        agc = head_app.AutoGain(rx, rx, top=56, bottom=10)

        rx.lock_burst(["az0", "c", "az1"], "fpv", 5806.0, 20000, nfft=512, imu_fn=imu.read)
        res = agc.adjust()
        self.assertGreaterEqual(res["peak"], agc.DROP_AT)
        self.assertEqual(res["new"], 46)
        self.assertEqual(rx.gain, 46)


class TestPhase3APhysics(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dsp = PlutoDspC()

    def test_fresnel_rhcp_ground_limits_and_asymmetric_hmc7992(self):
        # Grazing RHCP reflection stays mostly co-polar (~-0.7..-0.95), steep normal incidence flips to LHCP (small)
        g_graze = abs(fresnel_rhcp_ground(3.0, eps_r=12.0, roughness_m=0.02))
        g_steep = abs(fresnel_rhcp_ground(75.0, eps_r=12.0, roughness_m=0.02))
        self.assertGreater(g_graze, 0.55)
        self.assertLess(g_steep, 0.15)

        mat = make_hmc7992_isolation_matrix(["az0", "az1", "c", "el"], 25.0, asymmetric=True)
        # Adjacent pair (az0, az1) leaks 4 dB more than opposite pair (az0, el) -> > 7 dB ratio
        ratio_db = 20.0 * np.log10(abs(mat[("az0", "az1")]) / abs(mat[("az0", "el")]))
        self.assertAlmostEqual(ratio_db, 8.0, delta=0.1)

    def test_real_bmi160_attitude_so3_signs(self):
        """RealBmi160Sim feeding production imu_pi.Attitude must track heading (+ right), pitch (+ up), roll (+ R down)."""
        pose = HelmetPose(heading_deg=0.0, pitch_deg=0.0, roll_deg=0.0, exact_3d=True)
        clock = SimClock(0.0)
        imu = RealBmi160Sim(
            pose, clock, mount="-y+x+z", gyro_bias_dps=(0.0, 0.0, 0.0),
            gyro_noise_dps=0.0, gscale_err=1.0, acc_noise_g=0.0, skew_ms=0.0,
        )
        # Turn RIGHT +30 deg, pitch UP +15 deg, roll right-side-down +10 deg smoothly over 1.0 s
        for step in range(50):
            t = (step + 1) * 0.02
            pose.heading_deg = 30.0 * t
            pose.pitch_deg = 15.0 * t
            pose.roll_deg = 10.0 * t
            clock.t_s = t
            imu.record(t)
        st = imu.read(1.0)
        self.assertAlmostEqual(st["heading"], 30.0, delta=1.5)
        self.assertAlmostEqual(st["pitch"], 15.0, delta=1.5)
        self.assertAlmostEqual(st["roll"], 10.0, delta=1.5)

    def test_geometric_front_reflector_beats_rear_backlobe(self):
        """A -12 dB front reflector must produce higher voltage than a rear (+150 deg) direct path."""
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        pose = HelmetPose(heading_deg=0.0, exact_3d=True)
        ang = np.radians(150.0)
        st = dict(x=250.0 * np.cos(ang), y=250.0 * np.sin(ang), z=20.0, az_world=150.0, el_world=4.6)
        ch_bare = GeometricChannel(k_db=40.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0,
                                   ground_bounce=False, n_scat=0, seed=1)
        ch_refl = GeometricChannel(k_db=40.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0,
                                   ground_bounce=False, n_scat=0,
                                   reflectors=[SpecularReflector(az_world_deg=0.0, el_world_deg=2.0, refl_db=-12.0)],
                                   seed=1)
        v_bare = abs(ch_bare.port_voltages(arr, pose, st, 0.0)["c"])
        v_refl = abs(ch_refl.port_voltages(arr, pose, st, 0.0)["c"])
        self.assertGreater(20.0 * np.log10(v_refl / max(v_bare, 1e-9)), 10.0)

    def test_iq_image_raises_offset_lo_noise_floor(self):
        """AD9363 -22 dBc I/Q image on a +36 dB close textured FPV signal mirrors -4..-8 MHz into +4..+8 MHz noise window."""
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        pose = HelmetPose(exact_3d=True)
        tgt = DroneTarget("fpv", "fpv", 5806.0, PalFmSignal(seed=9), lambda t: (30.0, 0.0, 5.0), tx_power_dbm=26.0, k_db=30.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0)
        # t = 0.30 s -> scene 1 (full-deviation textured video: baseband sweeps -6..-1 MHz -> image lands in +3.5..+9 MHz!)
        rx_ideal = VirtualPlutoSnrRx(self.dsp, arr, pose, [tgt], SimClock(0.30), iq_image_dbc=-100.0, gain=36, seed=1)
        rx_img = VirtualPlutoSnrRx(self.dsp, arr, pose, [tgt], SimClock(0.30), iq_image_dbc=-22.0, gain=36, seed=1)
        r_ideal = rx_ideal.lock_burst(["c"], "fpv", 5806.0, 20000, nfft=512)[0]
        r_img = rx_img.lock_burst(["c"], "fpv", 5806.0, 20000, nfft=512)[0]
        self.assertGreater(r_img["noise_db"], r_ideal["noise_db"] + 1.5)


class TestSimulatorCorrectnessRegressions(unittest.TestCase):
    """Regression guards for all 19 verified simulator audit findings ([C-1]..[L-5])."""

    @classmethod
    def setUpClass(cls):
        cls.dsp = PlutoDspC()

    def test_c1_real_bmi160_cadence_invariance_and_stalls(self):
        """[C-1] RealBmi160Sim must integrate 30 deg/s over 1.0 s to 30.0 +/- 0.1 deg at ANY record() cadence."""
        for dt_ms in (3.1, 4.5, 8.0, 20.0, 30.5):
            pose = HelmetPose(heading_deg=0.0, pitch_deg=0.0, roll_deg=0.0)
            clock = SimClock(0.0)
            imu = RealBmi160Sim(
                pose, clock, mount="-y+x+z", gyro_bias_dps=(0.0, 0.0, 0.0),
                gyro_noise_dps=0.0, gscale_err=1.0, acc_noise_g=0.0, skew_ms=0.0,
            )
            dt_s = dt_ms * 1e-3
            t = 0.0
            while t < 1.0 - 1e-9:
                t = min(1.0, t + dt_s)
                pose.heading_deg = 30.0 * t
                clock.t_s = t
                imu.record(t)
            st = imu.read(1.0)
            self.assertAlmostEqual(st["heading"], 30.0, delta=0.1, msg=f"dt={dt_ms}ms")

        # Also verify across 350 ms stalls (0.35 + 0.35 + 0.30 = 1.0 s)
        pose = HelmetPose(heading_deg=0.0, pitch_deg=0.0, roll_deg=0.0)
        clock = SimClock(0.0)
        imu = RealBmi160Sim(
            pose, clock, mount="-y+x+z", gyro_bias_dps=(0.0, 0.0, 0.0),
            gyro_noise_dps=0.0, gscale_err=1.0, acc_noise_g=0.0, skew_ms=0.0,
        )
        for t in (0.35, 0.70, 1.00):
            pose.heading_deg = 30.0 * t
            clock.t_s = t
            imu.record(t)
        self.assertAlmostEqual(imu.read(1.0)["heading"], 30.0, delta=0.1, msg="350ms stalls")

    def test_h1_h2_wideband_non_aliasing_and_single_pass_butterworth(self):
        """[H-1][H-2] Wideband signal at df=+6 MHz must not alias into [-9,-3.5] MHz; CW at df=8 MHz gets 1x LPF (-1.74 dB)."""
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        pose = HelmetPose()

        class _WidebandCountingSig:
            half_bw_mhz = 9.2

            def __init__(self):
                self.calls = 0
                rng = np.random.default_rng(77)
                n = 40000
                w = (rng.standard_normal(n) + 1j * rng.standard_normal(n)).astype(np.complex64) / math.sqrt(2.0)
                f = np.fft.fftfreq(n, 1.0 / FS_HZ) / 1e6
                x = np.fft.ifft(np.fft.fft(w) * (np.abs(f) <= 9.0)).astype(np.complex64)
                self._buf = x / np.float32(np.sqrt(np.mean(np.abs(x) ** 2)))

            def sample(self, t0_s, n_samples, lo_offset_mhz=0.0):
                self.calls += 1
                return freq_shift(self._buf[:n_samples], -lo_offset_mhz, t0_s=t0_s)

        sig_wb = _WidebandCountingSig()
        tgt_wb = DroneTarget("wb", "mav", 5806.0, sig_wb, lambda t: (200.0, 0.0, 0.0),
                             tx_power_dbm=28.0, k_db=40.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0)
        rx = VirtualPlutoSnrRx(self.dsp, arr, pose, [tgt_wb], SimClock(0.0),
                               isolation_db=99.0, rf_bw_mhz=18.0, gain=40, seed=1)
        rep = rx._capture_slot("c", 5800.0, 40000, CMD_SPEC, 512, slot_dur_s=0.01)
        self.assertEqual(sig_wb.calls, 1)  # [H-1] never double-sample on anti-alias branch!
        self.assertEqual(rep["spec"].dtype, np.float64)  # [L-4] float64 spec matching PlutoSnrClient

        # CMD_SPEC has 72 bins across [-9, +9] MHz (0.25 MHz/bin, center at idx 36).
        # Signal occupies [-3, +15] MHz -> [-9, -3.5] MHz (bins 0..21) must stay at noise floor (no Nyquist wrap)!
        spec = rep["spec"]
        in_band = float(np.median(spec[36:64]))     # 0..+7 MHz (inside shifted wideband signal)
        oob_neg = float(np.median(spec[2:20]))      # -8.5..-4.0 MHz (must be pure noise floor!)
        ratio_db = 10.0 * math.log10(in_band / max(oob_neg, 1e-18))
        self.assertGreater(ratio_db, 20.0, "Wideband upper skirt wrapped across Nyquist into negative band!")

        # [H-2] CW tone at df = +8.0 MHz with rf_bw_mhz = 18.0 (fc = 9.0 MHz) -> single 3rd-order Butterworth = -1.74 dB
        expected_db = -10.0 * math.log10(1.0 + (8.0 / 9.0) ** 6)  # -1.741 dB
        for hbw in (0.5, 2.5):  # 0.5 -> 1x path; 2.5 -> triggers anti-alias path (8.0 + 2.5 > 9.8)
            class _CwSig:
                half_bw_mhz = hbw

                def sample(self, t0_s, n_samples, lo_offset_mhz=0.0):
                    return cw_tone(n_samples, -lo_offset_mhz)

            cap_iq = {}

            class _CaptureDsp:
                def run(self, iq, cmd, nfft=512):
                    cap_iq["iq"] = iq.copy()
                    return self_dsp.run(iq, cmd, nfft=nfft)

            self_dsp = self.dsp
            # Use +1.0 MHz reference (bin 2000, LPF = -0.000 dB, avoids DC-offset bin 0) vs +8.0 MHz (bin 16000)
            t1 = DroneTarget("cw1", "fpv", 5801.0, _CwSig(), lambda t: (200.0, 0.0, 0.0),
                             tx_power_dbm=20.0, k_db=50.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0)
            t8 = DroneTarget("cw8", "fpv", 5808.0, _CwSig(), lambda t: (200.0, 0.0, 0.0),
                             tx_power_dbm=20.0, k_db=50.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0)
            rx1 = VirtualPlutoSnrRx(_CaptureDsp(), arr, pose, [t1], SimClock(0.0), isolation_db=99.0, rf_bw_mhz=18.0, gain=40, dc_lsb=0.0j, seed=5)
            rx8 = VirtualPlutoSnrRx(_CaptureDsp(), arr, pose, [t8], SimClock(0.0), isolation_db=99.0, rf_bw_mhz=18.0, gain=40, dc_lsb=0.0j, seed=5)
            rx1._capture_slot("c", 5800.0, 40000, CMD_SPEC, 512, slot_dur_s=0.01)
            iq1 = cap_iq["iq"][:, 0].astype(np.float64) + 1j * cap_iq["iq"][:, 1].astype(np.float64)
            rx8._capture_slot("c", 5800.0, 40000, CMD_SPEC, 512, slot_dur_s=0.01)
            iq8 = cap_iq["iq"][:, 0].astype(np.float64) + 1j * cap_iq["iq"][:, 1].astype(np.float64)
            # Measure exact CW bin power at +1.0 MHz (bin 2000) and +8.0 MHz (bin 16000) for 40000 samples @ 20 MS/s
            p1 = float(np.abs(np.fft.fft(iq1)[2000]) ** 2)
            p8 = float(np.abs(np.fft.fft(iq8)[16000]) ** 2)
            atten_db = 10.0 * math.log10(p8 / max(p1, 1e-18))
            self.assertAlmostEqual(atten_db, expected_db, delta=0.10, msg=f"hbw={hbw}: got {atten_db:.2f} dB (2x LPF would be -3.50 dB)")

    def test_h3_on_step_stall_during_fast_flick_zero_error(self):
        """[H-3] A 350 ms Pi stall during a 210 dps head flick must not inject a 69 deg OSD timestamp mismatch."""
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        cal4, cal_el = arr.build_analytic_cals()
        pose = HelmetPose(heading_deg=0.0, pitch_deg=0.0, roll_deg=0.0)
        clock = SimClock(0.0)
        imu = RealBmi160Sim(
            pose, clock, mount="-y+x+z", odr_hz=200.0, fifo_drain_s=0.005,
            gyro_bias_dps=(0.0, 0.0, 0.0), gyro_noise_dps=0.0, gscale_err=1.0,
            acc_noise_g=0.0, r_neck_m=(0.0, 0.0, 0.0), skew_ms=0.0, seed=1,
        )
        # Scripted 210 dps flick spanning [0.25, 0.65] s; zero feedback so heading is purely the flick
        pilot = PilotController(
            pose, lag_s=0.2, kp=0.0, max_rate_dps=250.0, max_accel_dps2=10000.0,
            track_el=False, flick_events=[(0.25, 0.65, +210.0)],
        )
        tgt = DroneTarget("fpv", "fpv", 5806.0, PalFmSignal(seed=11), lambda t: (400.0, 0.0, 0.0),
                          tx_power_dbm=26.0, k_db=40.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0)
        rx = VirtualPlutoSnrRx(self.dsp, arr, pose, [tgt], clock, isolation_db=99.0, gain=46, seed=11)

        # Force one exact 350 ms stall right during the 210 dps flick (around t ~ 0.30 s)
        orig_adv = rx._advance
        stalled = {"done": False}

        def _stall_once(dt_s):
            if (not stalled["done"]) and clock.t_s >= 0.28:
                stalled["done"] = True
                orig_adv(dt_s + 0.350)
            else:
                orig_adv(dt_s)

        rx._advance = _stall_once
        m = run_lock_mission(rx, imu, pose, clock, cal4, cal_el, "fpv", 5806.0, tgt,
                             duration_s=0.90, pilot=pilot, use_world_tracker=True)
        self.assertTrue(stalled["done"])
        # Previously this scored ~69.3 deg p90 error during the 350 ms stall; now stays < 2.0 deg!
        self.assertLess(m["osd_wide_p90"], 2.0)

    def test_h4_adjacent_fpv_12mhz_changes_noise_and_snr(self):
        """[H-4] +12 MHz adjacent FPV interferer must clearly raise noise floor & alter SNR vs clean baseline."""
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        pose = HelmetPose()
        tgt = DroneTarget("fpv_main", "fpv", 5806.0, PalFmSignal(seed=81), lambda t: (500.0, 0.0, 30.0),
                          tx_power_dbm=26.0, k_db=20.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0)
        adj = DroneTarget("fpv_adj", "fpv", 5818.0, PalFmSignal(seed=82), lambda t: (480.0, 175.0, 40.0),
                          tx_power_dbm=26.0, k_db=20.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0)
        rx_clean = VirtualPlutoSnrRx(self.dsp, arr, pose, [tgt], SimClock(1.0),
                                     isolation_db=28.0, iq_image_dbc=-28.0, lna_p1db_dbm_at56=-28.0, gain=56, seed=108)
        rx_adj = VirtualPlutoSnrRx(self.dsp, arr, pose, [tgt, adj], SimClock(1.0),
                                   isolation_db=28.0, iq_image_dbc=-28.0, lna_p1db_dbm_at56=-28.0, gain=56, seed=108)
        r_clean = rx_clean.lock_burst(["az1", "c"], "fpv", 5806.0, 20000, nfft=512)
        r_adj = rx_adj.lock_burst(["az1", "c"], "fpv", 5806.0, 20000, nfft=512)
        self.assertGreater(r_adj[0]["noise_db"], r_clean[0]["noise_db"] + 5.0)
        self.assertLess(r_adj[0]["snr_db"], r_clean[0]["snr_db"] - 5.0)

    def test_m1_m2_zenith_continuity_and_inverted_t_port_order(self):
        """[M-1][M-2] Skull shadow must be continuous at zenith (<0.5 dB jump) and inverted_t_array ports match R,U,C,L."""
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical(),
                               head_shadow=True, rear_ripple_db=2.0, rear_c_shadow_db=3.0)
        # [M-1] Zenith continuity on AntennaArray.gains_db and room_cal._patch_gain_for_unit_vec
        g_fwd = arr.gains_db(0.0, 89.5)
        g_aft = arr.gains_db(180.0, 89.5)
        for nm in arr.port_order:
            self.assertLess(abs(g_fwd[nm] - g_aft[nm]), 0.5, msg=f"zenith jump on {nm}")
            u0 = np.array([math.cos(math.radians(89.5)), 0.0, math.sin(math.radians(89.5))])
            u1 = np.array([-math.cos(math.radians(89.5)), 0.0, math.sin(math.radians(89.5))])
            self.assertLess(
                abs(_patch_gain_for_unit_vec(arr, nm, u0, 5800.0) - _patch_gain_for_unit_vec(arr, nm, u1, 5800.0)),
                0.5, msg=f"room_cal zenith jump on {nm}",
            )
        # Horizon rear shadow must remain intact (el=0, az=180 -> full -8 dB + -3 dB on C)
        g_back = arr.gains_db(180.0, 0.0)
        self.assertLess(g_back["c"], -33.0)

        # [M-2] Port order matches head_app.DEFAULT_SP4T_MAP (`R,U,C,L`) separating (R, L) & (C, U) onto opposite QFN edges
        self.assertEqual(head_app.DEFAULT_SP4T_MAP, "R,U,C,L")
        self.assertEqual(arr.port_order, ["az0", "el", "c", "az1"])
        mat = make_hmc7992_isolation_matrix(arr.port_order, 25.0, asymmetric=True)
        iso_rl = -20.0 * math.log10(abs(mat[("az0", "az1")]))
        iso_cu = -20.0 * math.log10(abs(mat[("c", "el")]))
        self.assertAlmostEqual(iso_rl, 29.0, delta=0.01)
        self.assertAlmostEqual(iso_cu, 25.0, delta=0.01)

    def test_m3_lna_exact_p1db_and_zero_off_burst_desense(self):
        """[M-3] LNA compresses by exactly -1.00 dB at P1dB (not -3 dB) and 0.00 dB on silent OFF bursts."""
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        pose = HelmetPose()

        class _CwSig:
            half_bw_mhz = 0.0

            def sample(self, t0_s, n_samples, lo_offset_mhz=0.0):
                return cw_tone(n_samples, -lo_offset_mhz)

        des = DroneTarget("des", "fpv", 5800.0, _CwSig(), lambda t: (250.0, 0.0, 0.0),
                          tx_power_dbm=20.0, k_db=50.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0)
        # Place out-of-band CW blocker at +35 MHz (outside +-18.5 MHz baseband, inside +-60 MHz LNA)
        # Compute exact tx_power_dbm so incident pr_dbm at port 'c' equals p1db_now = -28.0 dBm at gain=56
        oob_probe = DroneTarget("oob", "fpv", 5835.0, _CwSig(), lambda t: (20.0, 0.0, 0.0),
                                tx_power_dbm=0.0, k_db=50.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0)
        pr0 = oob_probe.state_at(0.0)["pr_dbm"]
        oob = DroneTarget("oob", "fpv", 5835.0, _CwSig(), lambda t: (20.0, 0.0, 0.0),
                          tx_power_dbm=(-28.0 - pr0), k_db=50.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0)

        rx_ref = VirtualPlutoSnrRx(self.dsp, arr, pose, [des], SimClock(0.0),
                                   isolation_db=99.0, lna_p1db_dbm_at56=-28.0, gain=56, seed=1)
        rx_p1 = VirtualPlutoSnrRx(self.dsp, arr, pose, [des, oob], SimClock(0.0),
                                  isolation_db=99.0, lna_p1db_dbm_at56=-28.0, gain=56, seed=1)
        s_ref = rx_ref._capture_slot("c", 5800.0, 20000, CMD_SPEC, 512, slot_dur_s=0.005)["spec"]
        s_p1 = rx_p1._capture_slot("c", 5800.0, 20000, CMD_SPEC, 512, slot_dur_s=0.005)["spec"]
        comp_db = 10.0 * math.log10(float(np.max(s_p1[34:38])) / max(float(np.max(s_ref[34:38])), 1e-18))
        self.assertAlmostEqual(comp_db, -1.0, delta=0.15)

        # Silent OFF burst at +35 MHz must cause 0.00 dB desense; ON burst (+9.7 dB over P1dB) must compress > 4 dB
        burst_sig = WifiBurstInterferer(period_ms=20.0, duty_ms=1.0, bw_mhz=10.0, seed=5)
        oob_burst = DroneTarget("oob_b", "burst", 5835.0, burst_sig, lambda t: (4.0, 0.0, 0.0),
                                tx_power_dbm=30.0, k_db=50.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0)
        rx_off_ref = VirtualPlutoSnrRx(self.dsp, arr, pose, [des], SimClock(0.005),
                                       isolation_db=99.0, lna_p1db_dbm_at56=-28.0, gain=56, seed=2)
        rx_off_b = VirtualPlutoSnrRx(self.dsp, arr, pose, [des, oob_burst], SimClock(0.005),
                                     isolation_db=99.0, lna_p1db_dbm_at56=-28.0, gain=56, seed=2)
        p_off_ref = float(np.max(rx_off_ref._capture_slot("c", 5800.0, 20000, CMD_SPEC, 512, slot_dur_s=0.005)["spec"][34:38]))
        p_off_b = float(np.max(rx_off_b._capture_slot("c", 5800.0, 20000, CMD_SPEC, 512, slot_dur_s=0.005)["spec"][34:38]))
        self.assertAlmostEqual(10.0 * math.log10(p_off_b / max(p_off_ref, 1e-18)), 0.0, delta=0.08)

        rx_on_b = VirtualPlutoSnrRx(self.dsp, arr, pose, [des, oob_burst], SimClock(0.0),
                                    isolation_db=99.0, lna_p1db_dbm_at56=-28.0, gain=56, seed=2)
        p_on_b = float(np.max(rx_on_b._capture_slot("c", 5800.0, 20000, CMD_SPEC, 512, slot_dur_s=0.005)["spec"][34:38]))
        self.assertLess(10.0 * math.log10(p_on_b / max(p_off_ref, 1e-18)), -4.0)

    def test_m4_m5_m6_exact3d_roll_psd_clipping_and_float64_phase(self):
        """[M-4][M-5][M-6] Exact 3D roll at az=180 deg, constant PSD under clipping, and >120 dB SFDR on 12 ms captures."""
        # [M-4] Roll at az=180 deg must keep el_h == 0 (not fold to -89 deg!)
        pose = HelmetPose(heading_deg=0.0, pitch_deg=0.0, roll_deg=+30.0)
        az_h, el_h = pose.target_angles(180.0, 0.0, 0.0)
        self.assertAlmostEqual(abs(az_h), 180.0, delta=0.1)
        self.assertAlmostEqual(el_h, 0.0, delta=0.1)

        # [M-5] Constant in-band PSD when partially clipped at +10 MHz
        n = 65536
        f = np.fft.fftfreq(n, 1.0 / FS_HZ) / 1e6
        probe_band = (f >= 1.0) & (f <= 5.0)
        for sig in (
            WifiOfdmInterferer(bw_mhz=16.6, duty_frac=1.0, frame_ms=10.0, seed=11),
            WifiBurstInterferer(period_ms=10.0, duty_ms=10.0, bw_mhz=16.0, seed=12),
        ):
            x_center = sig.sample(0.0, n, lo_offset_mhz=0.0)
            x_clip = sig.sample(0.0, n, lo_offset_mhz=-6.0)  # centered at +6 MHz -> clipped at +10 MHz
            psd_c = float(np.mean(np.abs(np.fft.fft(x_center))[probe_band] ** 2))
            psd_k = float(np.mean(np.abs(np.fft.fft(x_clip))[probe_band] ** 2))
            diff_db = 10.0 * math.log10(psd_k / max(psd_c, 1e-18))
            self.assertAlmostEqual(diff_db, 0.0, delta=0.5, msg=f"{type(sig).__name__} PSD shifted {diff_db:+.2f} dB")

        # [M-6] 240k-sample (12 ms) tone SFDR > 120 dB & PAL FM frequency error < 1 Hz
        n12 = 240_000
        y_shift = freq_shift(np.ones(n12, dtype=np.complex64), 8.0, t0_s=0.123)
        S = np.abs(np.fft.fft(y_shift.astype(np.complex128))) ** 2
        pk = int(np.argmax(S))
        S_m = S.copy()
        S_m[pk] = 0.0
        sfdr_db = 10.0 * math.log10(float(S[pk]) / max(float(S_m.max()), 1e-30))
        self.assertGreater(sfdr_db, 120.0)

        # Verify PAL FM H-sync instantaneous frequency at t in [0, 4.7 us) has < 1 Hz error over 12 ms capture
        pal = PalFmSignal(freq_drift_mhz=0.0, vtx_ripple_db=0.0, realistic_pal=False, seed=3)
        x_pal = pal.sample(0.0, n12, lo_offset_mhz=4.0).astype(np.complex128)
        # Check H-sync interval near the END of the 12 ms capture (line 185: t = 185 * 64 us = 11.84 ms)
        i0 = int(round(185 * 64e-6 * FS_HZ)) + 5
        seg = x_pal[i0:i0 + 70]
        dph = np.angle(seg[1:] * np.conj(seg[:-1]))
        f_est = float(np.mean(dph)) * FS_HZ / (2.0 * math.pi)
        # H-sync = -4.0 MHz, lo_offset = +4.0 MHz -> expected baseband = -8.0 MHz
        self.assertLess(abs(f_est - (-8.0e6)), 1.0)

    def test_l1_l2_l4_boresight_upright_ground_bounce_and_contracts(self):
        """[L-1][L-2][L-4] Boresight=0 dB, upright grid mapping, z-above-helmet ground bounce, SimBmi160, RealIqReplay, slot_ms, PlutoDspC parity/lock."""
        # [L-1] Measured grid boresight must be 0.0 dB exactly
        pat_m = MaplePatch2D.from_measured()
        self.assertAlmostEqual(pat_m.gain_db(0.0, 0.0, 0.0), 0.0, delta=1e-9)

        # [L-1] Upright grid (upside_down=False) with asymmetric lobe at pan=-20 -> helmet az=+20 (src_az - pan)
        # Upright el_h = src_elev - tilt; el_centered = el_h - 10 -> tilt in [-20..0] spans el_loc in [+10..-10]
        pts_up = []
        for tl in (-20.0, -15.0, -10.0, -5.0, 0.0):
            for pan in range(-40, 42, 4):
                az_h = 0.0 - float(pan)
                el_h = 0.0 - float(tl)
                # Asymmetric sidelobe stronger at helmet az >= +22 deg (outside +-20 deg main-lobe centroid box)
                val = 25.0 - 0.02 * (az_h ** 2) - 0.02 * ((el_h - 10.0) ** 2) + (3.0 if az_h >= 22.0 else 0.0)
                pts_up.append(dict(tilt=float(tl), pan=float(pan), pitch=float(tl), snr_el=val))
        with tempfile.TemporaryDirectory() as td:
            gp = Path(td) / "upright_grid.json"
            gp.write_text(json.dumps(dict(src_az=0.0, src_elev=0.0, upside_down=False, points=pts_up)))
            pat_u = MaplePatch2D.from_measured(gp)
        self.assertAlmostEqual(pat_u.gain_db(0.0, 0.0, 0.0), 0.0, delta=1e-9)
        self.assertGreater(pat_u.gain_db(+24.0, 0.0, 24.0), pat_u.gain_db(-24.0, 0.0, 24.0) + 1.5)

        # [L-2] z is height above helmet: z=0.0 (eye level, 1.75 m above ground) still has ground bounce
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        pose = HelmetPose()
        st_eye = dict(x=120.0, y=0.0, z=0.0, az_world=0.0, el_world=0.0)
        ch_gb = GeometricChannel(k_db=50.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0, ground_bounce=True, n_scat=0, seed=1)
        ch_no = GeometricChannel(k_db=50.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0, ground_bounce=False, n_scat=0, seed=1)
        v_gb = ch_gb.port_voltages(arr, pose, st_eye, 0.0)["c"]
        v_no = ch_no.port_voltages(arr, pose, st_eye, 0.0)["c"]
        self.assertGreater(abs(v_gb - v_no), 0.1)

        # [L-4] SimBmi160 unwrapped heading + finite-difference rate across +-180 deg wrap
        pose_u = HelmetPose(heading_deg=170.0)
        clk_u = SimClock(0.0)
        imu_u = SimBmi160(pose_u, clk_u, drift_dps=0.0, noise_deg=0.0, skew_ms=0.0)
        for step, h_deg in [(0.1, 178.0), (0.2, -174.0)]:  # +80 dps turning right across +180
            pose_u.heading_deg = h_deg
            clk_u.t_s = step
            imu_u.record(step)
        st_u = imu_u.read(0.2)
        self.assertAlmostEqual(st_u["heading"], 186.0, delta=0.05)
        self.assertAlmostEqual(st_u["rate"], 80.0, delta=0.5)

        # [L-4] RealIqReplay wraps cleanly when n_samples > n_total
        with tempfile.TemporaryDirectory() as td:
            npzp = Path(td) / "tiny.npz"
            arr_i16 = np.column_stack([np.full(1000, 1000, dtype=np.int16), np.zeros(1000, dtype=np.int16)])
            np.savez(npzp, iq=arr_i16)
            rep_sig = RealIqReplay(npzp, strip_dc=False)
            x_long = rep_sig.sample(0.0, 3500, lo_offset_mhz=0.0)
            self.assertEqual(len(x_long), 3500)

        # [L-4] VirtualPlutoSnrRx slot_ms carries Pi stall while cap_us stays near DMA duration
        tgt = DroneTarget("fpv", "fpv", 5806.0, PalFmSignal(seed=9), lambda t: (250.0, 0.0, 10.0))
        rx_st = VirtualPlutoSnrRx(self.dsp, arr, pose, [tgt], SimClock(0.0),
                                  stall_prob=1.0, stall_ms=350.0, gain=46, seed=9)
        r_st = rx_st.lock_burst(["c"], "fpv", 5806.0, 20000, nfft=512)[0]
        self.assertIn("slot_ms", r_st)
        self.assertGreater(r_st["slot_ms"], 150.0)
        self.assertLess(r_st["cap_us"], 5000)

        # [L-4][L-5] PlutoDspC CMD_SPEC + CMD_MAVIC parity against pluto_snr_host & thread-safety under concurrent calls
        host_bin = ROOT / "src" / "pluto_snr" / "pluto_snr_host"
        rng = np.random.default_rng(99)
        # Synthesize a 12 ms CP-periodic OFDM-like waveform for CMD_MAVIC parity
        cp_n, cp_w, slot = 1333, 94, 10000
        buf = np.zeros(240_000, dtype=np.complex64)
        for sl in range(24):
            for k in range(7):
                s0 = sl * slot + k * (cp_n + cp_w)
                if s0 + cp_n + cp_w <= (sl + 1) * slot:
                    sym = (rng.standard_normal(cp_n) + 1j * rng.standard_normal(cp_n)).astype(np.complex64)
                    buf[s0:s0 + cp_w] = sym[-cp_w:]
                    buf[s0 + cp_w:s0 + cp_n + cp_w] = sym
        buf /= np.float32(np.sqrt(np.mean(np.abs(buf) ** 2)))
        noise = (rng.standard_normal(240_000) + 1j * rng.standard_normal(240_000)).astype(np.complex64) / np.float32(math.sqrt(2.0))
        iq_mav = quantize_pluto_i16(2.5 * buf + noise)
        res_mav = self.dsp.mavic(iq_mav)
        self.assertGreater(res_mav["contrast"], 15.0)
        if host_bin.exists():
            for mode_str, cmd in [("mavic", CMD_MAVIC), ("spec", CMD_SPEC)]:
                r_lib = self.dsp.run(iq_mav, cmd, nfft=512)
                proc = subprocess.run(
                    [str(host_bin), "--test-raw", "-", "--mode", mode_str, "--nfft", "512", "--nsamp", "240000"],
                    input=iq_mav.tobytes(), capture_output=True, check=True,
                )
                r_cli = json.loads(proc.stdout.decode())
                self.assertAlmostEqual(r_lib["snr_db"], r_cli["snr_db"], delta=0.02, msg=mode_str)
                self.assertAlmostEqual(r_lib["contrast"], r_cli["contrast"], delta=0.02, msg=mode_str)
                if mode_str == "mavic":
                    self.assertAlmostEqual(r_lib["cp_p1"], r_cli["cp_p1"], delta=0.02)
                    self.assertAlmostEqual(r_lib["cfo_hz"], r_cli["cfo_hz"], delta=1.0)

        # Thread-safety check for PlutoDspC.run()
        iq_small = iq_mav[:20000].copy()
        ref_spec = self.dsp.spec(iq_small, nfft=512)["spec"]
        errs = []

        def _worker():
            try:
                for _ in range(8):
                    sp = self.dsp.spec(iq_small, nfft=512)["spec"]
                    if float(np.max(np.abs(sp - ref_spec))) > 1e-6:
                        errs.append("spec mismatch under concurrency")
            except Exception as ex:
                errs.append(str(ex))

        ths = [threading.Thread(target=_worker) for _ in range(4)]
        for th in ths:
            th.start()
        for th in ths:
            th.join()
        self.assertEqual(errs, [])


if __name__ == "__main__":
    unittest.main()
