"""Offline unit tests for Phase 3B simulator modules (`room_cal`, `osd_pilot`, `udp_loopback`, `validate_real`, `missions_p3b`)."""
from __future__ import annotations

import contextlib
import io
import math
import sys
import time
import unittest
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src"))

import band_scan as bs
import df_live
import head_app
from sim.antennas import MaplePatch2D, field_helmet_20261206_array, inverted_t_array
from sim.dsp_bridge import PlutoDspC
from sim.frontend import CHANNEL_PRESETS, GeometricChannel, make_hmc7992_isolation_matrix
from sim.missions_p3b import (
    PHASE3B_SCENARIOS,
    MavicHoppingSignal,
    RcUplinkBurstSignal,
    make_scan_lock_args,
    run_mavic_hop_and_rc_uplink,
    scen_udp_protocol_chaos,
)
from sim.osd_pilot import (
    OsdQuantizedPilot,
    VirtualLine,
    VirtualPanel,
    compute_osd_ux_metrics,
    parse_osd_frame,
)
from sim.room_cal import (
    RoomCalConfig,
    compare_indoor_vs_outdoor_cal,
    outdoor_clean_cal_config,
    run_real_head_app_cal,
    simulate_room_cal,
)
from sim.runner import scen_field_r2_open_road
from sim.signals import FS_HZ, PalFmSignal, cw_tone
from sim.udp_loopback import ChaosConfig, UdpLoopbackServer
from sim.validate_real import (
    DEFAULT_FIELD_LOGS,
    DEFAULT_REAL_GRID,
    format_scorecard,
    load_real_field_logs,
    load_real_room_cal,
    run_field_20261206_check,
)
from sim.virtual_rx import PLUTOSKY_R2_GAIN_NF_TABLE, VirtualPlutoSnrRx
from sim.world import PLUTOSKY_R2_5658_LINK, DroneTarget, HelmetPose, RealBmi160Sim, SimClock


class TestRoomCal(unittest.TestCase):
    def test_near_field_parallax_lever_arm_and_no_repo_pollution(self):
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        cal_before = set((ROOT / "cal").iterdir()) if (ROOT / "cal").exists() else set()

        cfg = RoomCalConfig(
            src_dist_m=1.5, src_dh_m=0.07, upside_down=True,
            pan_step=5.0, room_refl_db=-16.0, isolation_db=25.0,
            tilt_sag_deg=-4.2, tilt_scale=1.08, snr_noise_db=0.35, seed=101,
        )
        pts, sim_meta = simulate_room_cal(arr, cfg)
        self.assertGreater(len(pts), 100)
        # Authentic ~2.9 deg near-field parallax and >= 0.7 dB lever-arm distance swing at 1.5 m
        self.assertGreater(sim_meta["near_field_parallax_deg"], 2.4)
        self.assertLess(sim_meta["near_field_parallax_deg"], 3.6)
        self.assertGreater(sim_meta["lever_arm_swing_db"], 0.7)
        # Realistic 2-6 deg servo tilt sag
        sags = [abs(v) for v in sim_meta["tilt_sag_by_row"].values()]
        self.assertGreater(max(sags), 2.0)

        # Exact head_app grid point schema
        for key in ("tilt", "pan", "pitch", "snr1", "snr2", "ddb", "snr_c", "d_rc", "d_lc", "snr_el", "d_el", "d_el_c"):
            self.assertIn(key, pts[0])

        # Runs exact production head_app.save_cal / save_el_cal / load_cal_4ant / df_live.load_cal in temp dir
        cal4, cal_el, cal2, meta = run_real_head_app_cal(pts, cfg, quiet=True)
        self.assertIsNotNone(cal4)
        self.assertIsNotNone(cal_el)
        self.assertIsNotNone(cal2)
        # Measured pitch row keys must differ from commanded tilt keys because of linkage sag
        self.assertNotAlmostEqual(meta["row_keys_measured"][0.0], meta["row_keys_cmd"][0.0], delta=1.5)

        # Canonical upside-down sign check: target LEFT (+20 deg) => d_lc (L-C) > d_rc (R-C), ddb < 0
        gs_left = arr.gains_db(+20.0, 0.0)
        ang_l, _ = head_app.angle_from_4ant(cal4, gs_left["az0"] - gs_left["c"], gs_left["az1"] - gs_left["c"])
        self.assertIsNotNone(ang_l)
        self.assertGreater(ang_l, +12.0)
        gs_right = arr.gains_db(-20.0, 0.0)
        ang_r, _ = head_app.angle_from_4ant(cal4, gs_right["az0"] - gs_right["c"], gs_right["az1"] - gs_right["c"])
        self.assertIsNotNone(ang_r)
        self.assertLess(ang_r, -12.0)
        # Elevation sign check: target ABOVE (+20 deg) => el_deg > +10
        gs_up = arr.gains_db(0.0, +20.0)
        el_est, _ = df_live.angle_from(cal_el, gs_up["el"] - gs_up["c"])
        self.assertIsNotNone(el_est)
        self.assertGreater(el_est, +10.0)

        # Repo cal/ directory MUST NOT be polluted
        cal_after = set((ROOT / "cal").iterdir()) if (ROOT / "cal").exists() else set()
        self.assertEqual(cal_before, cal_after)

    def test_indoor_vs_outdoor_cal_transfer_difference(self):
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        cmp_res = compare_indoor_vs_outdoor_cal(
            arr,
            indoor_cfg=RoomCalConfig(src_dist_m=1.5, pan_step=5.0, room_refl_db=-16.0, seed=102),
            outdoor_cfg=outdoor_clean_cal_config(pan_step=5.0, seed=103),
        )
        self.assertLess(cmp_res["outdoor"]["eval"]["az_rms_deg"], 1.5)
        self.assertGreater(cmp_res["indoor"]["eval"]["az_rms_deg"], cmp_res["outdoor"]["eval"]["az_rms_deg"])
        self.assertGreater(cmp_res["indoor"]["sim"]["near_field_parallax_deg"], 2.0)
        self.assertLess(cmp_res["outdoor"]["sim"]["near_field_parallax_deg"], 0.6)


class TestOsdPilot(unittest.TestCase):
    def test_virtual_panel_exact_osd_format_flash_and_buttons(self):
        clk = SimClock(0.0)
        panel = VirtualPanel(clock=clk, hz=50.0, cross_snap=True, b2_init=0)
        panel.schedule_b1(0.4)
        panel.schedule_b1(0.55)
        panel.schedule_b2(0.8, 1)
        panel.schedule_b2(1.5, 0)

        self.assertEqual(panel.buttons(0.2), (0, 0, True))
        self.assertEqual(panel.buttons(0.6), (2, 0, True))
        self.assertEqual(panel.buttons(0.65), (0, 0, True))
        self.assertEqual(panel.buttons(0.9), (0, 1, True))
        self.assertEqual(panel.buttons(1.6), (0, 0, True))

        # Exact match to production head_app.Osd._format_lock()
        ref_osd = head_app.Osd(dev="")
        for brg, el in [(+25.0, "U"), (-18.0, "D"), (0.0, "-"), (+60.0, "-"), (-60.0, "U")]:
            panel.lock(brg, "", el=el)
            self.assertEqual((panel.text, panel.col, panel.row), ref_osd._format_lock(brg, el))
            self.assertGreaterEqual(panel.col, 0)
            self.assertLessEqual(panel.col, 27)
            self.assertIn(panel.row, (3, 7, 11))

        # VirtualLine 1.0 s flash lockout
        line = VirtualLine(panel, clk)
        clk.t_s = 2.0
        line.flash("LOCK F 5806", s=1.0)
        fr0 = panel.tick(2.0)
        self.assertTrue(fr0.flash_active)
        self.assertEqual(fr0.parsed.mode, "FLASH")

        clk.t_s = 2.5
        line.lock(+22.0, "F 5806", "U")  # locked out by flash
        fr1 = panel.tick(2.5)
        self.assertEqual(fr1.parsed.mode, "FLASH")

        clk.t_s = 3.05
        line.lock(+22.0, "F 5806", "U")
        fr2 = panel.tick(3.05, true_az_h=+22.0, true_el_h=+12.0)
        self.assertFalse(fr2.flash_active)
        self.assertEqual(fr2.parsed.mode, "LOCK")
        self.assertEqual(fr2.parsed.arrows, -3)       # +22 left => OSD -22 => <<<
        self.assertEqual(fr2.parsed.angle_osd_int, -22)
        self.assertEqual(fr2.parsed.el_cue, "U")

    def test_osd_quantized_pilot_wrong_way_search_and_ux_metrics(self):
        """Pilot sees ONLY rendered (text, col, row), reverses from wrong-way search, centers az & discrete U/-/D."""
        pose = HelmetPose(heading_deg=0.0, pitch_deg=0.0, exact_3d=True)
        clk = SimClock(0.0)
        panel = VirtualPanel(clock=clk, hz=50.0, cross_snap=True, b2_init=1)
        line = VirtualLine(panel, clk)
        # Target is at +95 deg LEFT, +18 deg UP; pilot searches RIGHT (+1) first then reverses!
        pilot = OsdQuantizedPilot(
            pose, lag_s=0.24, kp_az=3.0, max_rate_dps=200.0,
            el_step_dps=24.0, search_rate_dps=80.0,
            initial_search_dir=+1.0, reverse_after_deg=60.0,
            roll_from_turn=9.0, max_roll_deg=15.0,
        )
        line.flash("LOCK F 5806", s=1.0)
        dt = 0.02
        max_roll = 0.0
        for step in range(450):  # 9.0 s
            t = step * dt
            clk.t_s = t
            az_h, el_h = pose.target_angles(+95.0, +18.0, t)
            if abs(az_h) <= 45.0:
                ew = "U" if el_h > 5.0 else ("D" if el_h < -5.0 else "-")
                line.lock(az_h, "F 5806", ew)
            else:
                line.show("SIDE F 5806")
            fr = panel.tick(t, true_az_h=az_h, true_el_h=el_h)
            pilot.push_osd_frame(t, fr.text, fr.col, fr.row)
            pilot.step(t, dt)
            max_roll = max(max_roll, abs(pose.roll_deg))

        az_end, el_end = pose.target_angles(+95.0, +18.0, clk.t_s)
        ux = compute_osd_ux_metrics(panel.history)
        self.assertGreaterEqual(pilot._search_reversals, 1)
        self.assertGreater(ux.flash_blind_s, 0.85)
        self.assertGreater(max_roll, 8.0)   # authentic saccadic head roll coupling
        self.assertLess(abs(az_end), 4.0)
        self.assertLess(abs(el_end), 7.0)   # inside +-5 deg U/-/D deadband + lag margin
        self.assertEqual(ux.sign_flips, 0)
        self.assertEqual(ux.wrong_sign_frames, 0)


class TestUdpLoopback(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dsp = PlutoDspC()
        cls.arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())

    def _make_rx(self, seed: int) -> VirtualPlutoSnrRx:
        pose = HelmetPose(exact_3d=True)
        clk = SimClock(0.3)
        tgt = DroneTarget(
            "fpv", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=201),
            lambda t: (380.0, +80.0, 35.0), tx_power_dbm=26.0, k_db=10.0, speed_mps=10.0,
        )
        return VirtualPlutoSnrRx(self.dsp, self.arr, pose, [tgt], clk, isolation_db=28.0, gain=52, seed=seed)

    def test_udp_parity_all_cmds_and_switch_safety(self):
        rx_ref = self._make_rx(202)
        rx_udp = self._make_rx(202)
        ants = ["az0", "c", "az1", "el"]
        ref_fpv = rx_ref.lock_burst(ants, "fpv", 5806.0, 20_000, nfft=512)
        bins = bs.Bins(8.0)
        ref_spec = rx_ref.sweep_step(5806.0, bins)
        ref_neg = rx_ref.lock_burst(ants, "fpv", 5806.0, 20_000, nfft=512, fpv_offset_mhz=-4.0)

        with UdpLoopbackServer(rx_udp, chaos=ChaosConfig(dsp_delay_s=0.002, dma_delay_s=0.0)) as srv:
            cli, srx = srv.make_client_and_scan_rx(timeout=2.0)
            try:
                self.assertGreaterEqual(cli.ping(), 0.0)
                got_fpv = srx.lock_burst(ants, "fpv", 5806.0, 20_000, nfft=512)
                for a, b in zip(ref_fpv, got_fpv):
                    self.assertEqual(a["ant"], b["ant"])
                    self.assertAlmostEqual(a["snr_db"], b["snr_db"], delta=1e-3)
                    self.assertAlmostEqual(a["band_db"], b["band_db"], delta=1e-3)
                    self.assertAlmostEqual(a["peak"], b["peak"], delta=1e-4)

                got_spec = srx.sweep_step(5806.0, bins)
                self.assertEqual(len(got_spec), len(ref_spec))
                for s_ref, s_got in zip(ref_spec, got_spec):
                    self.assertLess(float(np.max(np.abs(s_ref - s_got))), 1e-4)

                # Also verify negative offset-LO (CMD_FPV_OFF_NEG = 8) exact parity through real UDP loopback
                neg_reps = srx.lock_burst(ants, "fpv", 5806.0, 20_000, nfft=512, fpv_offset_mhz=-4.0)
                self.assertEqual([r["ant"] for r in neg_reps], ants)
                self.assertTrue(all(r["cmd"] == 8 for r in neg_reps))
                for a, b in zip(ref_neg, neg_reps):
                    self.assertAlmostEqual(a["snr_db"], b["snr_db"], delta=1e-3)
                    self.assertAlmostEqual(a["band_db"], b["band_db"], delta=1e-3)
                self.assertGreater(max(r["snr_db"] for r in neg_reps), 10.0)

                ok_sw, msg = srv.verify_switch_safety()
                self.assertTrue(ok_sw, msg)
            finally:
                cli.close()

    def test_udp_chaos_drops_reorder_stale_and_disconnect_window(self):
        rx_udp = self._make_rx(205)
        chaos = ChaosConfig(
            dsp_delay_s=0.002, dma_delay_s=0.0002,
            drop_prob=0.12, reorder_prob=0.5, stale_pkt_prob=0.5,
            seed=206,
        )
        with UdpLoopbackServer(rx_udp, chaos=chaos) as srv:
            cli, srx = srv.make_client_and_scan_rx(timeout=0.08)
            try:
                ok_n = 0
                for _ in range(12):
                    try:
                        reps = srx.lock_burst(["az0", "c", "az1", "el"], "fpv", 5806.0, 20_000, nfft=512)
                        self.assertEqual([r["ant"] for r in reps], ["az0", "c", "az1", "el"])
                        ok_n += 1
                    except TimeoutError:
                        pass
                self.assertGreaterEqual(ok_n, 4)
                self.assertGreater(srv.stats["reordered"], 0)
                self.assertGreater(srv.stats["stale_injected"], 0)

                # Timed disconnect_window -> TimeoutError -> clean reconnect recovery
                now_rel = time.monotonic() - srv._t0
                srv.chaos.drop_prob = 0.0
                srv.chaos.disconnect_window = (now_rel, now_rel + 0.14)
                with self.assertRaises(TimeoutError):
                    cli.ping()
                time.sleep(0.10)
                cli.ping()
                reps_rec = srx.lock_burst(["az0", "c", "az1"], "fpv", 5806.0, 20_000, nfft=512)
                self.assertEqual([r["ant"] for r in reps_rec], ["az0", "c", "az1"])

                ok_sw, msg = srv.verify_switch_safety()
                self.assertTrue(ok_sw, msg)
            finally:
                cli.close()


class TestValidateReal(unittest.TestCase):
    def test_missing_files_graceful_and_real_logs_loaded(self):
        # Missing files must not crash
        empty = load_real_field_logs([ROOT / "logs" / "nonexistent_9999.jsonl"])
        self.assertEqual(empty["files"], [])
        self.assertEqual(empty["n_blocks"], 0)
        self.assertIsNone(load_real_room_cal(ROOT / "cal" / "nonexistent_9999.json"))

        # Real 26 Nov logs & cal grid (when present in repo)
        if DEFAULT_FIELD_LOGS[0].exists():
            rl = load_real_field_logs([DEFAULT_FIELD_LOGS[0]])
            self.assertGreater(rl["n_blocks"], 100)
            self.assertGreater(rl["block_spread"]["p50"], 0.5)
            self.assertGreater(rl["n_ddb_stat"], 100)
        if DEFAULT_REAL_GRID.exists():
            rc = load_real_room_cal(DEFAULT_REAL_GRID)
            self.assertIsNotNone(rc)
            self.assertLess(rc["az_slope_db_per_deg"], -0.1)
            self.assertGreater(rc["el_slope_db_per_deg"], 0.05)

        # Scorecard formatter handles synthetic/partial reports cleanly
        dummy = dict(
            elapsed_s=1.2,
            real_logs=empty,
            real_cal=None,
            real_npz={},
            sim_blocks=dict(combined=dict(p50=2.0, p90=5.0, p99=9.0), used_rotA=False),
            sim_ddb=dict(stat=dict(p50=0.9, p90=2.5), move=dict(p50=2.1, p90=5.5)),
            sim_scan=dict(resid_pct=dict(p50=2.5, p90=3.0), spur_humps_before_fix=4.0,
                          spur_humps_after_fix=0.0, listed_false_mean=0.0, n_sweeps=2),
            sim_cal=dict(
                sim_3ant_1p5m=dict(az_slope_db_per_deg=-0.6, el_slope_db_per_deg=0.25,
                                   el_lin_rms_db=1.2, near_field_parallax_deg=2.8, max_tilt_sag_deg=4.5),
                sim_4ant_1p5m=dict(az_slope_db_per_deg=-0.8, el_lin_rms_db=1.4),
            ),
        )
        txt = format_scorecard(dummy)
        self.assertIn("Sim-to-Real Validation Scorecard", txt)
        self.assertIn("0.5 ms block SNR spread", txt)
        self.assertIn("Room cal az slope", txt)


class TestMissionsP3B(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dsp = PlutoDspC()

    def test_mavic_hopping_signal_and_rc_uplink_burst(self):
        hop = MavicHoppingSignal(fc1_mhz=5780.0, fc2_mhz=5820.0, hop_t_s=2.0, preload_s=0.3)
        x_pre = hop.sample(0.5, 20_000, lo_offset_mhz=0.0)     # tuned to fc1 before hop
        x_post_old = hop.sample(2.5, 20_000, lo_offset_mhz=0.0)  # still on fc1 after hop -> zero!
        x_post_new = hop.sample(2.5, 20_000, lo_offset_mhz=+40.0)  # tuned to fc2 after hop -> active!
        self.assertGreater(float(np.sqrt(np.mean(np.abs(x_pre) ** 2))), 0.2)
        self.assertEqual(float(np.max(np.abs(x_post_old))), 0.0)
        self.assertGreater(float(np.sqrt(np.mean(np.abs(x_post_new) ** 2))), 0.2)

        # Mid-capture straddle across hop_t_s=2.0
        x_mid = hop.sample(1.9995, 20_000, lo_offset_mhz=0.0)
        self.assertGreater(float(np.max(np.abs(x_mid[:8000]))), 0.1)
        self.assertEqual(float(np.max(np.abs(x_mid[12000:]))), 0.0)

        # RC uplink intermittent burst: 1.5 ms on every 15 ms (~10% duty cycle)
        rc = RcUplinkBurstSignal(burst_ms=1.5, period_ms=15.0, bw_mhz=10.0, phase_offset_s=0.0, seed=7)
        x_rc = rc.sample(0.0, 300_000, lo_offset_mhz=0.0)  # 15 ms = 1 full period
        on_frac = float(np.mean(np.abs(x_rc) > 1e-6))
        self.assertAlmostEqual(on_frac, 0.10, delta=0.015)

    def test_mavic_hop_and_rc_uplink_end_to_end(self):
        res = run_mavic_hop_and_rc_uplink(self.dsp)
        self.assertEqual(res["b2_search"], 0)
        self.assertEqual(res["b2_lock"], 1)
        self.assertGreaterEqual(res["pre_locked_frac"], 0.7)
        self.assertGreaterEqual(res["post_weak_frac"], 0.8)
        self.assertIsNotNone(res["reacq_hit_mhz"])
        self.assertLess(abs(res["reacq_hit_mhz"] - 5820.0), 8.0)
        self.assertLess(res["reacq_err_med"], 8.0)

    def test_phase3b_registry_and_udp_chaos_scenario(self):
        names = [n for n, _ in PHASE3B_SCENARIOS]
        self.assertEqual(names, [
            "room_cal_to_outdoor_transfer",
            "quantized_osd_human_pilot",
            "near_far_lna_desense",
            "udp_protocol_chaos",
            "scan_lock_full_ui",
        ])
        r = scen_udp_protocol_chaos(self.dsp)
        self.assertTrue(r.passed, r.summary)

    def test_real_scan_lock_injection_b1_b2_hop_no_real_sleeps(self):
        """Exact production `head_app.scan_lock()` runs via virtual hooks (B1/B2, Mavic hop -> re-acquire) with zero real sleeps."""
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        cal4, cal_el = arr.build_analytic_cals()
        angs = np.arange(-50.0, 50.1, 2.0)
        ddbs = np.array([arr.gains_db(float(a), 0.0)["az0"] - arr.gains_db(float(a), 0.0)["az1"] for a in angs])
        cal2 = df_live.monotonic(angs, ddbs, "test_2ant")

        pose = HelmetPose(heading_deg=0.0, pitch_deg=0.0, exact_3d=True)
        clock = SimClock(0.0)
        panel = VirtualPanel(clock=clock, hz=50.0, cross_snap=True, b2_init=0)

        fpv_tgt = DroneTarget(
            "fpv", "fpv", 5806.0, PalFmSignal(seed=301),
            lambda t: (400.0, +60.0, 40.0), tx_power_dbm=26.0, k_db=12.0, speed_mps=5.0,
        )
        hop_sig = MavicHoppingSignal(fc1_mhz=5780.0, fc2_mhz=5820.0, hop_t_s=999.0, preload_s=0.4)
        mav_tgt = hop_sig.make_target("mav", lambda t: (360.0, -50.0, 40.0), clock, tx_power_dbm=25.0, k_db=12.0, speed_mps=5.0)
        rx = VirtualPlutoSnrRx(
            self.dsp, arr, pose, [fpv_tgt, mav_tgt], clock,
            sweep_ants=("az0", "az1", "c"), isolation_db=28.0, gain=56, seed=302,
        )

        # Inject one transient error on the first check() to verify sleep_fn is called instead of real time.sleep(1)!
        orig_check = rx.check
        err_state = {"tripped": False}

        def _flaky_check():
            if not err_state["tripped"]:
                err_state["tripped"] = True
                raise RuntimeError("simulated transient Pluto hiccup")
            return orig_check()

        rx.check = _flaky_check

        sleeps: list[float] = []
        logs: list[dict] = []
        ui = dict(phase="sweep1", done=False, b1_ok=False, locked_fpv=False,
                  mav_weak=False, mav_reacq_mhz=None, sweeps_at_drop=0, t_phase=0.0)

        def _sleep(dt):
            sleeps.append(float(dt))
            clock.advance(dt)

        def _on_tick(s):
            t = float(s["t"])
            ph = ui["phase"]
            if ph == "sweep1" and s["sweeps"] >= 1 and len(s["srcs"]) >= 2:
                first_sel = s["sel"]
                panel.press_b1(t)
                ui["first_sel"] = first_sel
                ui["phase"] = "check_b1"
            elif ph == "check_b1":
                if s["sel"] is not None and s["sel"] is not ui["first_sel"]:
                    ui["b1_ok"] = True
                # Lock onto Mavic 5780 directly (or step B1 until sel is mav)
                if s["sel"] and s["sel"]["kind"] == "mav":
                    panel.set_b2(1, t)
                    ui["phase"] = "lock_mav1"
                    ui["t_phase"] = t
                else:
                    panel.press_b1(t)
            elif ph == "lock_mav1":
                if s["tgt"] and s["tgt"]["kind"] == "mav":
                    if hop_sig.hop_t_s > 900.0:
                        hop_sig.hop_t_s = t + 0.35
                    if t > hop_sig.hop_t_s + 0.1 and s["was_weak"]:
                        ui["mav_weak"] = True
                        panel.set_b2(0, t)
                        ui["sweeps_at_drop"] = s["sweeps"]
                        ui["phase"] = "resweep"
            elif ph == "resweep":
                if s["tgt"] is None and s["sweeps"] > ui["sweeps_at_drop"]:
                    m2 = next((q for q in s["srcs"] if q["kind"] == "mav" and abs(q["mhz"] - 5820.0) <= 8.0), None)
                    if m2 is not None:
                        ui["mav_reacq_mhz"] = float(m2["mhz"])
                        if s["sel"] is m2:
                            panel.set_b2(1, t)
                            ui["phase"] = "relock"
                            ui["t_phase"] = t
                        else:
                            panel.press_b1(t)
            elif ph == "relock":
                if s["tgt"] and s["tgt"]["kind"] == "mav" and abs(s["tgt"]["mhz"] - 5820.0) <= 8.0 and not s["was_weak"] and s["has_front_lock"]:
                    ui["done"] = True

        a = make_scan_lock_args(scan_start=5760.0, scan_stop=5840.0, scan_step=16.0, imu=False, imu_tau=0.0)
        t_wall0 = time.monotonic()
        with contextlib.redirect_stdout(io.StringIO()):
            out = head_app.scan_lock(
                a, oled=panel, panel=panel, log=lambda **k: logs.append(k), curves={0.0: cal2},
                rx=rx, cal4=cal4, el_cal=cal_el, el_ref="c",
                now_fn=lambda: clock.t_s,
                sleep_fn=_sleep,
                stop_fn=lambda: ui["done"] or clock.t_s >= 20.0,
                on_tick=_on_tick,
            )
        wall_s = time.monotonic() - t_wall0

        self.assertTrue(ui["done"], f"did not complete full state machine: {ui}")
        self.assertTrue(ui["b1_ok"])
        self.assertTrue(ui["mav_weak"])
        self.assertIsNotNone(ui["mav_reacq_mhz"])
        self.assertLess(abs(ui["mav_reacq_mhz"] - 5820.0), 8.0)
        self.assertIn(1.0, sleeps)              # transient error used virtual sleep_fn(1), NOT real time.sleep!
        self.assertLess(wall_s, 10.0)           # ran in virtual time without real sleeps
        self.assertGreaterEqual(out["sweeps"], 2)
        modes = {r["mode"] for r in logs}
        self.assertTrue({"scan_sweep", "scan_lock_on", "scan_lock", "scan_lock_off"}.issubset(modes))

    def test_adaptive_lo_side_selector_plus12_vs_minus12_friendly(self):
        """Fix 2 end-to-end: LoSideSelector flips +4 -> -4 MHz on +12 MHz friendly and holds +4 on -12 MHz."""
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.from_measured())
        ang_f = math.radians(-55.0)

        def _run(df_mhz: float, seed: int):
            pose = HelmetPose(exact_3d=True)
            clock = SimClock(0.5)
            tgt = DroneTarget(
                "fpv_500m", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=seed),
                lambda t: (500.0, 0.0, 45.0), tx_power_dbm=26.0, k_db=9.0, speed_mps=15.0,
            )
            friendly = DroneTarget(
                "friendly_1w", "fpv", 5806.0 + df_mhz, PalFmSignal(realistic_pal=True, seed=seed + 1),
                lambda t: (15.0 * math.cos(ang_f), 15.0 * math.sin(ang_f), 3.0),
                tx_power_dbm=30.0, k_db=10.0, speed_mps=5.0,
            )
            rx = VirtualPlutoSnrRx(
                self.dsp, arr, pose, [tgt, friendly], clock, isolation_db=26.0, asymmetric_iso=True,
                geometric=True, ground_bounce=False, iq_image_dbc=-28.0,
                lna_p1db_dbm_at56=-28.0, gain=56, seed=seed + 2,
            )
            agc = head_app.AutoGain(rx, rx, top=56, bottom=10)
            lo_sel = head_app.LoSideSelector(4.0)
            snrs = []
            for _ in range(6):
                g_used = rx.gain
                reps = rx.lock_burst(["az0", "c", "az1"] * 3, "fpv", 5806.0, 20_000, nfft=512,
                                     fpv_offset_mhz=lo_sel.offset_mhz)
                agc.adjust(now=clock.t_s)
                snr_by, _ = head_app.summarize_lock_burst(reps, fpv=True)
                snr_best = max(snr_by.values())
                snrs.append(snr_best)
                lo_sel.observe_burst(reps, snr_best, gain_db=g_used, top_gain=agc.top, now=clock.t_s)
            return lo_sel, snrs

        sel_p12, snrs_p12 = _run(+12.0, seed=910)
        self.assertEqual(sel_p12.offset_mhz, -4.0)
        self.assertEqual(sel_p12.flips, 1)
        self.assertGreater(float(np.median(snrs_p12[2:])), 18.0)

        sel_m12, snrs_m12 = _run(-12.0, seed=920)
        self.assertEqual(sel_m12.offset_mhz, +4.0)
        self.assertEqual(sel_m12.flips, 0)
        self.assertGreater(float(np.median(snrs_m12)), 18.0)

    def test_mavic_hopping_small_hop_and_hop_into_tuned_fc(self):
        """[L-4][M-3][M-5] Mid-capture hops of any size (including hopping INTO tune_fc) + RcUplinkBurstSignal PSD/active_frac."""
        # 1. Small hop (5780 -> 5786 MHz, +6 MHz) mid-capture via sample_at_tuned_offset
        hop_sm = MavicHoppingSignal(fc1_mhz=5780.0, fc2_mhz=5786.0, hop_t_s=1.0005, preload_s=0.1)
        x_sm = hop_sm.sample_at_tuned_offset(1.0, 20_000, lo_offset_mhz=0.0)
        # First half is centered at 0 MHz (symmetric); second half shifted to +6 MHz (upper half louder than lower half)
        f = np.fft.fftfreq(10_000, 1.0 / FS_HZ) / 1e6
        S2 = np.abs(np.fft.fft(x_sm[10_000:])) ** 2
        hi_p = float(np.mean(S2[(f >= 2.0) & (f <= 8.0)]))
        lo_p = float(np.mean(S2[(f >= -8.0) & (f <= -4.0)]))
        self.assertGreater(10.0 * math.log10(hi_p / max(lo_p, 1e-18)), 15.0)

        # 2. Mid-capture hop INTO tune_fc = 5820 MHz (from 5780 -> 5820 at t=1.0005)
        hop_in = MavicHoppingSignal(fc1_mhz=5780.0, fc2_mhz=5820.0, hop_t_s=1.0005, preload_s=0.1)
        # Receiver tuned to 5820 MHz -> lo_offset = tune_fc - current_fc(t0=1.0) = 5820 - 5780 = +40 MHz
        x_in = hop_in.sample_at_tuned_offset(1.0, 20_000, lo_offset_mhz=+40.0)
        self.assertEqual(float(np.max(np.abs(x_in[:9000]))), 0.0)
        self.assertGreater(float(np.sqrt(np.mean(np.abs(x_in[11000:]) ** 2))), 0.2)

        # Also verify VirtualPlutoSnrRx detects a mid-capture hop INTO tune_fc (does not skip target!)
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        pose = HelmetPose()
        clk = SimClock(1.0)
        hop_rx = MavicHoppingSignal(fc1_mhz=5780.0, fc2_mhz=5820.0, hop_t_s=1.003, preload_s=0.2)
        tgt = hop_rx.make_target("mav_in", lambda t: (250.0, 0.0, 20.0), clk, tx_power_dbm=25.0, k_db=20.0)
        rx = VirtualPlutoSnrRx(self.dsp, arr, pose, [tgt], clk, isolation_db=99.0, gain=52, seed=4)
        rep = rx._capture_slot("c", 5820.0, 240_000, 2, 512, slot_dur_s=0.0305)  # CMD_MAVIC: 9 ms of Mavic in 12 ms slot
        self.assertGreater(rep["contrast"], 10.0)

        # 3. RcUplinkBurstSignal active_frac and constant PSD under partial Nyquist clipping
        rc = RcUplinkBurstSignal(burst_ms=2.0, period_ms=20.0, bw_mhz=12.0, phase_offset_s=0.0, seed=9)
        self.assertAlmostEqual(rc.active_frac(0.0, 0.002), 1.0, delta=1e-6)
        self.assertAlmostEqual(rc.active_frac(0.005, 0.002), 0.0, delta=1e-6)
        self.assertAlmostEqual(rc.active_frac(0.001, 0.002), 0.5, delta=1e-6)
        rc_cont = RcUplinkBurstSignal(burst_ms=20.0, period_ms=20.0, bw_mhz=12.0, phase_offset_s=0.0, seed=10)
        n = 65536
        f2 = np.fft.fftfreq(n, 1.0 / FS_HZ) / 1e6
        probe = (f2 >= 1.5) & (f2 <= 4.5)
        x0 = rc_cont.sample(0.0, n, lo_offset_mhz=0.0)
        xc = rc_cont.sample(0.0, n, lo_offset_mhz=-7.0)
        p0 = float(np.mean(np.abs(np.fft.fft(x0))[probe] ** 2))
        pc = float(np.mean(np.abs(np.fft.fft(xc))[probe] ** 2))
        self.assertAlmostEqual(10.0 * math.log10(pc / max(p0, 1e-18)), 0.0, delta=0.5)

    def test_scan_lock_with_real_bmi160_imu_and_live_sleep_hook(self):
        """[L-5][H-3] Exact production head_app.scan_lock() with imu=True + RealBmi160Sim + sleep advancing pilot/IMU/OSD."""
        arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
        cal4, cal_el = arr.build_analytic_cals()
        angs = np.arange(-50.0, 50.1, 2.0)
        ddbs = np.array([arr.gains_db(float(a), 0.0)["az0"] - arr.gains_db(float(a), 0.0)["az1"] for a in angs])
        cal2 = df_live.monotonic(angs, ddbs, "test_imu_2ant")

        pose = HelmetPose(heading_deg=0.0, pitch_deg=0.0, roll_deg=0.0)
        clock = SimClock(0.0)
        imu = RealBmi160Sim(
            pose, clock, mount="-y+x+z", odr_hz=200.0, fifo_drain_s=0.020,
            gyro_bias_dps=(0.0, 0.0, 0.0), gyro_noise_dps=0.05, gscale_err=1.0,
            acc_noise_g=0.01, skew_ms=4.0, seed=401,
        )
        panel = VirtualPanel(clock=clock, hz=50.0, cross_snap=True, b2_init=0)
        pilot = OsdQuantizedPilot(
            pose, lag_s=0.22, kp_az=3.0, max_rate_dps=160.0, max_accel_dps2=800.0,
            el_step_dps=22.0, search_enabled=False, roll_from_turn=6.0, max_roll_deg=12.0,
        )
        # FPV target at +20 deg LEFT, +12 deg UP
        tgt = DroneTarget(
            "fpv", "fpv", 5806.0, PalFmSignal(seed=402),
            lambda t: (400.0, +145.0, 90.0), tx_power_dbm=26.0, k_db=12.0, speed_mps=8.0,
        )
        rx = VirtualPlutoSnrRx(
            self.dsp, arr, pose, [tgt], clock, sweep_ants=("az0", "az1", "c"),
            isolation_db=28.0, gain=56, seed=403,
        )

        # Inject one transient check() error to confirm _sleep drives _on_step (OSD + IMU stay live across sleep!)
        orig_check = rx.check
        tripped = {"v": False}

        def _check_once():
            if not tripped["v"]:
                tripped["v"] = True
                raise RuntimeError("transient test error")
            return orig_check()

        rx.check = _check_once

        osd_dt = 1.0 / 50.0
        st = dict(t_next_osd=0.0, locked=False, t_lock=0.0, done=False, sleep_osd_frames=0)

        def _on_step(t_now: float, dt_s: float):
            t_cur = t_now - dt_s
            while st["t_next_osd"] <= t_now + 1e-9:
                t_tick = st["t_next_osd"]
                st["t_next_osd"] += osd_dt
                sub_dt = t_tick - t_cur
                if sub_dt > 1e-12:
                    pilot.step(t_tick, sub_dt)
                    imu.record(t_tick)
                    t_cur = t_tick
                saved_t = clock.t_s
                clock.t_s = t_tick
                try:
                    st_t = tgt.state_at(t_tick)
                    az_h, el_h = pose.target_angles(st_t["az_world"], st_t["el_world"], t_tick)
                    fr = panel.tick(t_tick, true_az_h=az_h, true_el_h=el_h, record=True)
                    pilot.push_osd_frame(t_tick, fr.text, fr.col, fr.row)
                finally:
                    clock.t_s = saved_t
            rem_dt = t_now - t_cur
            if rem_dt > 1e-12:
                pilot.step(t_now, rem_dt)
                imu.record(t_now)

        rx.on_step = _on_step

        def _sleep(dt: float):
            n_before = len(panel.history)
            clock.advance(dt)
            if dt > 0.0:
                _on_step(clock.t_s, dt)
            st["sleep_osd_frames"] += len(panel.history) - n_before

        def _on_tick(s):
            t = float(s["t"])
            if not st["locked"] and s["sweeps"] >= 1 and s["srcs"]:
                panel.set_b2(1, t)
                st["locked"] = True
                st["t_lock"] = t
            elif st["locked"] and (t - st["t_lock"]) >= 3.2:
                st["done"] = True

        a = make_scan_lock_args(scan_start=5760.0, scan_stop=5856.0, scan_step=16.0, imu=True, imu_tau=0.15)
        with contextlib.redirect_stdout(io.StringIO()):
            head_app.scan_lock(
                a, oled=panel, panel=panel, log=lambda **k: None, curves={0.0: cal2},
                rx=rx, imu_obj=imu, cal4=cal4, el_cal=cal_el, el_ref="c",
                now_fn=lambda: clock.t_s, sleep_fn=_sleep,
                stop_fn=lambda: st["done"] or clock.t_s >= 12.0, on_tick=_on_tick,
            )

        self.assertTrue(st["done"])
        self.assertGreaterEqual(st["sleep_osd_frames"], 45)  # 1.0 s virtual sleep pumped ~50 live OSD ticks!
        # Pilot turned head LEFT (heading -> -20 deg) and IMU tracked heading accurately via RealBmi160Sim
        st_end = tgt.state_at(clock.t_s)
        az_end, _ = pose.target_angles(st_end["az_world"], st_end["el_world"], clock.t_s)
        self.assertLess(abs(az_end), 6.0)
        self.assertAlmostEqual(imu.read(clock.t_s)["heading"], pose.heading_deg, delta=2.0)


class TestFieldCalibrationUpgrades20261206(unittest.TestCase):
    """Unit tests for the 4 Sim-to-Real calibration upgrades derived from the 2026-12-06 GPS flights."""

    @classmethod
    def setUpClass(cls):
        cls.dsp = PlutoDspC()

    def test_plutosky_r2_profile_gain_step_nf_linear_peak_and_ideal_compat(self):
        arr = field_helmet_20261206_array("r1_5658")
        pose = HelmetPose(exact_3d=True)

        class _CwSig:
            half_bw_mhz = 0.0

            def sample(self, t0_s, n_samples, lo_offset_mhz=0.0):
                return cw_tone(n_samples, -lo_offset_mhz)

        self.assertEqual(PLUTOSKY_R2_5658_LINK, {"tx_ant_dbi": 1.0, "rx_ant_dbi": 10.0, "sys_loss_db": 13.1})
        tgt = DroneTarget(
            "cw", "fpv", 5658.0, _CwSig(), lambda t: (220.0, 0.0, 10.0),
            tx_power_dbm=34.0, k_db=50.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0,
            **PLUTOSKY_R2_5658_LINK,
        )

        # 1. Ideal default remains 100% backwards compatible
        rx_ideal = VirtualPlutoSnrRx(self.dsp, arr, pose, [tgt], SimClock(0.0), gain=56, seed=1)
        self.assertEqual(rx_ideal.hw_profile, "ideal")
        self.assertAlmostEqual(rx_ideal.noise_figure_db, 5.0, delta=1e-9)
        self.assertAlmostEqual(rx_ideal.noise_dbfs_at56, -38.0, delta=1e-9)
        self.assertIsNone(rx_ideal.gain_nf_table)
        self.assertAlmostEqual(rx_ideal._noise_dbfs(), -37.993, delta=0.02)

        # 2. plutosky_r2 defaults + explicit override + interpolation + _noise_dbfs consistency
        rx_r2 = VirtualPlutoSnrRx(
            self.dsp, arr, pose, [tgt], SimClock(0.0),
            hw_profile="plutosky_r2", gain=56, seed=2,
        )
        self.assertEqual(rx_r2.hw_profile, "plutosky_r2")
        self.assertAlmostEqual(rx_r2.noise_figure_db, 10.9, delta=1e-9)
        self.assertAlmostEqual(rx_r2.noise_dbfs_at56, -39.5, delta=1e-9)
        self.assertEqual(rx_r2.gain_nf_table, PLUTOSKY_R2_GAIN_NF_TABLE)
        self.assertAlmostEqual(rx_r2._noise_dbfs(), -39.5, delta=1e-9)
        rx_r2.set_gain(51)  # midpoint between 46 (+4.26) and 56 (0.0) -> +2.13 dB
        self.assertAlmostEqual(rx_r2._gain_nf_delta_db(), 2.13, delta=1e-9)
        self.assertAlmostEqual(rx_r2._noise_dbfs(), -39.5 - 5.0 + 2.13, delta=1e-9)

        # Explicit custom NF / noise_dbfs_at56 override on plutosky_r2 must be honored
        rx_custom = VirtualPlutoSnrRx(
            self.dsp, arr, pose, [tgt], SimClock(0.0),
            hw_profile="plutosky_r2", noise_figure_db=8.5, noise_dbfs_at56=-41.0,
            gain_nf_table={36.0: 6.0, 56.0: 0.0}, gain=46, seed=3,
        )
        self.assertAlmostEqual(rx_custom.noise_figure_db, 8.5, delta=1e-9)
        self.assertAlmostEqual(rx_custom._gain_nf_delta_db(), 3.0, delta=1e-9)
        self.assertAlmostEqual(rx_custom._noise_dbfs(), -41.0 - 10.0 + 3.0, delta=1e-9)

        with self.assertRaises(ValueError):
            VirtualPlutoSnrRx(self.dsp, arr, pose, [tgt], SimClock(0.0), hw_profile="unknown_hw")
        with self.assertRaises(ValueError):
            VirtualPlutoSnrRx(self.dsp, arr, pose, [tgt], SimClock(0.0), gain_nf_table={})

        # 3. C DSP check: SNR follows measured AD9363 NF curve while band power & ADC peak scale 1:1 with gain
        snrs, bands, peaks = {}, {}, {}
        for g in (62, 56, 46, 36, 26):
            rx = VirtualPlutoSnrRx(
                self.dsp, arr, pose, [tgt], SimClock(0.1),
                isolation_db=99.0, hw_profile="plutosky_r2", geometric=True,
                ground_bounce=False, gain=g, dc_lsb=0.0j, seed=44,
            )
            reps = [rx.lock_burst(["c"], "fpv", 5658.0, 20_000, nfft=512, fpv_offset_mhz=4.0)[0] for _ in range(10)]
            snrs[g] = float(np.median([r["snr_db"] for r in reps]))
            bands[g] = float(np.median([r["band_db"] for r in reps]))
            peaks[g] = float(np.median([r["peak"] for r in reps]))

        self.assertAlmostEqual(snrs[46] - snrs[56], -4.26, delta=0.35)
        self.assertAlmostEqual(snrs[36] - snrs[46], -4.36, delta=0.35)
        self.assertAlmostEqual(snrs[26] - snrs[36], -8.06, delta=0.45)
        self.assertAlmostEqual(snrs[62] - snrs[56], +3.57, delta=0.35)

        self.assertAlmostEqual(bands[46] - bands[56], -10.0, delta=0.25)
        self.assertAlmostEqual(bands[36] - bands[46], -10.0, delta=0.25)
        self.assertAlmostEqual(bands[62] - bands[56], +6.0, delta=0.25)
        # Signal-dominated ADC peak steps ~10 dB (within small crest-noise margin)
        self.assertAlmostEqual(20.0 * math.log10(peaks[46] / peaks[56]), -10.0, delta=0.8)
        self.assertAlmostEqual(20.0 * math.log10(peaks[62] / peaks[56]), +6.0, delta=0.5)

    def test_port_order_urlc_asymmetric_iso_and_field_helmet_array(self):
        # Default inverted_t_array preserves R,U,C,L
        arr_def = inverted_t_array()
        self.assertEqual(arr_def.port_order, ["az0", "el", "c", "az1"])

        # String & tuple port_order support
        arr_str = inverted_t_array(port_order="U,R,L,C")
        arr_tup = inverted_t_array(port_order=("el", "az0", "az1", "c"))
        self.assertEqual(arr_str.port_order, ["el", "az0", "az1", "c"])
        self.assertEqual(arr_tup.port_order, ["el", "az0", "az1", "c"])

        # Asymmetric HMC7992 QFN pin adjacency for U,R,L,C: (U,R) and (L,C) are -4 dB; (U,C) is +4 dB
        mat = make_hmc7992_isolation_matrix(arr_str.port_order, 28.0, asymmetric=True)
        iso_ur = -20.0 * math.log10(abs(mat[("el", "az0")]))
        iso_lc = -20.0 * math.log10(abs(mat[("az1", "c")]))
        iso_uc = -20.0 * math.log10(abs(mat[("el", "c")]))
        self.assertAlmostEqual(iso_ur, 24.0, delta=0.01)
        self.assertAlmostEqual(iso_lc, 24.0, delta=0.01)
        self.assertAlmostEqual(iso_uc, 32.0, delta=0.01)

        for bad_ord in ("U,R,L", "U,R,R,C", "U,R,X,C"):
            with self.assertRaises(ValueError):
                inverted_t_array(port_order=bad_ord)

        # field_helmet_20261206_array measured offsets & beamwidth scales
        f_r1 = field_helmet_20261206_array("r1_5658")
        self.assertEqual(f_r1.port_order, ["el", "az0", "az1", "c"])
        self.assertAlmostEqual(f_r1.ports["az0"].gain_offset_db, +0.10, delta=1e-9)
        self.assertAlmostEqual(f_r1.ports["c"].gain_offset_db, 0.0, delta=1e-9)
        self.assertAlmostEqual(f_r1.ports["az1"].gain_offset_db, +2.08, delta=1e-9)
        self.assertAlmostEqual(f_r1.ports["el"].gain_offset_db, +3.48, delta=1e-9)
        self.assertAlmostEqual(f_r1.ports["az0"].bw_scale, 0.88, delta=1e-9)
        self.assertAlmostEqual(f_r1.ports["c"].bw_scale, 0.92, delta=1e-9)
        self.assertAlmostEqual(f_r1.ports["az1"].bw_scale, 0.92, delta=1e-9)
        self.assertAlmostEqual(f_r1.ports["el"].bw_scale, 1.00, delta=1e-9)
        self.assertIn("measured_2d", f_r1.pattern.name)

        f_nom = field_helmet_20261206_array("nominal")
        self.assertTrue(all(abs(p.bw_scale - 1.0) < 1e-9 for p in f_nom.ports.values()))

    def test_channel_presets_open_field_road_tripod_2ray_null_and_low_jitter(self):
        self.assertEqual(set(CHANNEL_PRESETS.keys()), {"suburban", "open_field_worn", "open_field_road_tripod"})
        ch_road = GeometricChannel.from_preset("open_field_road_tripod", speed_mps=15.0, seed=11)
        self.assertAlmostEqual(ch_road.rx_height_m, 0.65, delta=1e-9)
        self.assertAlmostEqual(ch_road.ground_eps_r, 5.0, delta=1e-9)
        self.assertAlmostEqual(ch_road.ground_roughness_m, 0.015, delta=1e-9)
        self.assertAlmostEqual(ch_road.bank_deg, 10.0, delta=1e-9)
        self.assertAlmostEqual(ch_road.prop_dip_db, 1.0, delta=1e-9)
        self.assertAlmostEqual(ch_road.k_lin, 10.0 ** 1.8, delta=1e-6)
        with self.assertRaises(ValueError):
            GeometricChannel.from_preset("moon_surface")

        # 2-ray road tripod crossing (matching Pack 2 outbound/inbound climb: galt 20 -> 34 m at d=700 m,
        # grazing angle psi increases 1.7 -> 2.8 deg so U [+85 mm higher] crosses delta_d=lambda BEFORE C!)
        arr = field_helmet_20261206_array("r1_5658")
        pose = HelmetPose(heading_deg=0.0, pitch_deg=6.5, roll_deg=-2.5, exact_3d=True)
        ts_grid = np.linspace(0.0, 6.0, 121)
        u_db, c_db = [], []
        for t in ts_grid:
            x = 700.0
            z_gnd = 20.0 + (14.0 / 6.0) * t
            z_rel = z_gnd - 0.65
            st = dict(x=x, y=0.0, z=z_rel, az_world=0.0, el_world=math.degrees(math.atan2(z_rel, x)))
            vp = ch_road.port_voltages(arr, pose, st, float(t), freq_mhz=5658.0)
            u_db.append(20.0 * math.log10(max(abs(vp["el"]), 1e-9)))
            c_db.append(20.0 * math.log10(max(abs(vp["c"]), 1e-9)))
        t_u_null = float(ts_grid[int(np.argmin(u_db))])
        t_c_null = float(ts_grid[int(np.argmin(c_db))])
        d_el_swing = float(max(u - c for u, c in zip(u_db, c_db)) - min(u - c for u, c in zip(u_db, c_db)))
        self.assertGreater(t_c_null - t_u_null, 0.3)
        self.assertLess(t_c_null - t_u_null, 2.0)
        self.assertGreater(d_el_swing, 10.0)

        # Open-field road preset has much lower consecutive |Δd_rc| / |Δd_lc| jitter than suburban default
        sig = PalFmSignal(realistic_pal=True, seed=71)

        def _measure_jitter(preset_name: str) -> float:
            clk = SimClock(0.0)
            tgt = DroneTarget(
                "fpv", "fpv", 5658.0, sig, lambda t: (380.0 + 15.0 * t, 20.0, 35.0),
                tx_power_dbm=34.0, speed_mps=15.0, **PLUTOSKY_R2_5658_LINK,
            )
            rx = VirtualPlutoSnrRx(
                self.dsp, arr, pose, [tgt], clk, isolation_db=28.0, asymmetric_iso=True,
                hw_profile="plutosky_r2", channel_preset=preset_name, gain=56, seed=72,
            )
            self.assertTrue(rx.geometric)
            drcs, dlcs = [], []
            for _ in range(25):
                reps = rx.lock_burst(["az0", "c", "az1"] * 3, "fpv", 5658.0, 20_000, nfft=512, fpv_offset_mhz=4.0)
                _, lvl = head_app.summarize_lock_burst(reps, fpv=True)
                drcs.append(lvl["az0"] - lvl["c"])
                dlcs.append(lvl["az1"] - lvl["c"])
            return float(np.median(np.abs(np.diff(drcs)) + np.abs(np.diff(dlcs))))

        jit_open = _measure_jitter("open_field_road_tripod")
        jit_sub = _measure_jitter("suburban")
        self.assertLess(jit_open, jit_sub * 0.65)

    def test_scen_field_r2_open_road_and_check6_graceful_skip(self):
        # 1. New runner scenario passes end-to-end
        res = scen_field_r2_open_road(self.dsp)
        self.assertTrue(res.passed, res.summary)
        self.assertGreaterEqual(res.metrics["lock_pct"], 90.0)
        self.assertLess(res.metrics["az_mae"], 3.5)
        self.assertLess(res.metrics["max_peak"], 0.98)
        self.assertLessEqual(res.metrics["gain_min"], 46)
        self.assertEqual(res.metrics["end_gain"], 56)

        # 2. Check 6 gracefully skips 6a/6b when aligned_flights.json is absent while running 6c
        f6_miss = run_field_20261206_check(self.dsp, aligned_path=ROOT / "experiments" / "nonexistent_9999.json")
        self.assertFalse(f6_miss["present"])
        self.assertIsNone(f6_miss["two_ray"])
        self.assertIsNone(f6_miss["openfield"])
        gs = f6_miss["gain_step"]["sim"]
        self.assertAlmostEqual(gs["d_56_46"], -4.26, delta=0.35)
        self.assertAlmostEqual(gs["d_46_36"], -4.36, delta=0.35)
        self.assertAlmostEqual(gs["d_56_62"], +3.57, delta=0.35)

        empty_logs = load_real_field_logs([ROOT / "logs" / "nonexistent_9999.jsonl"])
        dummy = dict(
            elapsed_s=1.0,
            real_logs=empty_logs,
            real_cal=None,
            real_npz={},
            sim_blocks=dict(combined=dict(p50=2.0, p90=5.0, p99=9.0), used_rotA=False),
            sim_ddb=dict(stat=dict(p50=0.9, p90=2.5), move=dict(p50=2.1, p90=5.5)),
            sim_scan=dict(resid_pct=dict(p50=2.5, p90=3.0), spur_humps_before_fix=4.0,
                          spur_humps_after_fix=0.0, listed_false_mean=0.0, n_sweeps=2),
            sim_cal=dict(
                sim_3ant_1p5m=dict(az_slope_db_per_deg=-0.6, el_slope_db_per_deg=0.25,
                                   el_lin_rms_db=1.2, near_field_parallax_deg=2.8, max_tilt_sag_deg=4.5),
                sim_4ant_1p5m=dict(az_slope_db_per_deg=-0.8, el_lin_rms_db=1.4),
            ),
            field_20261206=f6_miss,
        )
        txt = format_scorecard(dummy)
        self.assertIn("SKIPPED (missing aligned_flights.json)", txt)
        self.assertIn("6c. AD9363 dSNR", txt)


if __name__ == "__main__":
    unittest.main()
