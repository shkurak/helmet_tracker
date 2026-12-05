"""Offline unit tests for the Phase 1 simulator & exact C DSP ctypes bridge."""
import json
import subprocess
import sys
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
from sim.signals import AdjacentFpvInterferer, FS_HZ, PalFmSignal, WifiOfdmInterferer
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
        """WorldTarget -> HelmetPose -> SimBmi160 -> head_app.WorldTracker must agree on all canonical signs."""
        pose = HelmetPose(heading_deg=+20.0, pitch_deg=+10.0)  # turned 20 deg RIGHT, nose 10 deg UP
        # Drone at world (+15 deg LEFT, +18 deg UP):
        # In helmet frame, drone is +35 deg LEFT and +8 deg UP!
        az_h, el_h = pose.target_angles(az_world=+15.0, el_world=+18.0, t_s=0.0)
        self.assertAlmostEqual(az_h, +35.0, delta=0.01)
        self.assertAlmostEqual(el_h, +8.0, delta=0.01)

        wt = head_app.WorldTracker(tau_az=0.15, tau_el=0.35)
        wt.update_az(az_h, +20.0, now=0.0)
        wt.update_el(el_h, +10.0, now=0.0)
        # Now pilot turns LEFT to heading = -15 deg (pointing directly at drone) and pitches UP to +18 deg
        self.assertAlmostEqual(wt.live_az(-15.0), 0.0, delta=0.01)
        self.assertAlmostEqual(wt.live_el(+18.0), 0.0, delta=0.01)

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


if __name__ == "__main__":
    unittest.main()
