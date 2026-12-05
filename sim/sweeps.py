#!/usr/bin/env python3
"""Phase 1 hardware & algorithm sweeps using exact C pluto_snr DSP + 2D measured Maple pattern.

Run all sweeps:
    python3 -m sim.sweeps
Run one sweep:
    python3 -m sim.sweeps --only geometry
    python3 -m sim.sweeps --only isolation
    python3 -m sim.sweeps --only offset
    python3 -m sim.sweeps --only realiq
    python3 -m sim.sweeps --only cal
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

import df_live
import head_app
from sim.antennas import MaplePatch2D, inverted_t_array
from sim.dsp_bridge import PlutoDspC, CMD_FPV, CMD_FPV_OFF, CMD_MAVIC, CMD_SPEC
from sim.frontend import FlightChannel, RfFrontend
from sim.signals import (
    AdjacentFpvInterferer,
    DEFAULT_REAL_A8,
    DEFAULT_REAL_CLUTTER,
    DEFAULT_REAL_FPV,
    DEFAULT_REAL_MAVIC,
    FS_HZ,
    PalFmSignal,
    RealIqReplay,
    WifiBurstInterferer,
)


def flyby_angles(t_s: float, speed_mps: float = 35.0, dist_m: float = 500.0,
                 el_start: float = 2.0, el_end: float = 22.0, dur_s: float = 18.0):
    """500 m, 35 m/s (126 km/h) cross-FOV flyby spanning ~-42..+42 deg az and climbing el."""
    x = -420.0 + speed_mps * t_s
    az = -math.degrees(math.atan2(x, dist_m))
    frac = max(0.0, min(1.0, (t_s - 1.0) / dur_s))
    el = el_start + (el_end - el_start) * frac
    return az, el


def run_fpv_flyby(dsp: PlutoDspC, array, cal4, cal_el, sig,
                  snr_peak_db: float = 16.0, k_db: float = 6.0,
                  isolation_db: float = 99.0, rf_bw_mhz: float = 18.0,
                  lo_offset_mhz: float = 4.0, slot_ms: float = 1.0,
                  step_ms: float = 2.9, reps: int = 3, bank_deg: float = 30.0,
                  interferers: list | None = None, n_updates: int = 75,
                  ema_tau: float = 0.15, seed: int = 101) -> dict:
    """Simulate a full 4-antenna FPV flyby through exact C pluto_snr DSP + head_app estimators."""
    ch = FlightChannel(k_db=k_db, speed_mps=35.0, prop_dip_db=1.5, bank_deg=bank_deg, seed=seed)
    fe = RfFrontend(array, ch, isolation_db=isolation_db, rf_bw_mhz=rf_bw_mhz, seed=seed + 100)
    cmd = CMD_FPV_OFF if lo_offset_mhz > 0.5 else CMD_FPV
    n_samp = int(round(slot_ms * 1e-3 * FS_HZ))

    az_raw_in, az_raw_wide = [], []
    az_ema_in, az_ema_wide = [], []
    el_on, el_off = [], []
    snrs_c = []
    ema_az, t_ema = None, None

    ts_grid = np.linspace(1.0, 19.0, n_updates)
    for upd_i, t_start in enumerate(ts_grid):
        want_el = (upd_i % 2 == 0)
        base_ants = ["az0", "c", "az1"] + (["el"] if want_el else [])
        batch = base_ants * reps
        reps_out = []
        for k_i, nm in enumerate(batch):
            ts = float(t_start + k_i * step_ms * 1e-3)
            az_t, el_t = flyby_angles(ts)
            x = sig.sample(ts, n_samp, lo_offset_mhz=lo_offset_mhz)
            iq = fe.capture_i16(nm, x, az_t, el_t, ts, snr_ref_db=snr_peak_db,
                                lo_offset_mhz=lo_offset_mhz, interferers=interferers)
            rep = dsp.run(iq, cmd, nfft=512)
            rep["ant"] = nm
            reps_out.append(rep)

        t_mid = float(t_start + 0.5 * len(batch) * step_ms * 1e-3)
        az_true, el_true = flyby_angles(t_mid)
        snr_by, lvl_by = head_app.summarize_lock_burst(reps_out, fpv=True)
        s_r, s_c, s_l = snr_by["az0"], snr_by["c"], snr_by["az1"]
        snrs_c.append(s_c)

        est, side = head_app.angle_from_4ant(
            cal4, lvl_by["az0"] - lvl_by["c"], lvl_by["az1"] - lvl_by["c"],
            snr_r=s_r, snr_l=s_l, snr_c=s_c,
        )
        if est is None:
            est = float(cal4[0][-1] if side == "R" else cal4[0][0])

        err = abs(est - az_true)
        if abs(az_true) <= 40.0:
            az_raw_wide.append(err)
        if abs(az_true) <= 25.0:
            az_raw_in.append(err)

        if ema_az is None:
            ema_az = est
        else:
            dt = max(1e-3, t_mid - t_ema)
            alpha = 1.0 - math.exp(-dt / ema_tau)
            ema_az = ema_az + alpha * (est - ema_az)
        t_ema = t_mid
        e_err = abs(ema_az - az_true)
        if abs(az_true) <= 40.0:
            az_ema_wide.append(e_err)
        if abs(az_true) <= 25.0:
            az_ema_in.append(e_err)

        if want_el:
            e_est, e_side = df_live.angle_from(cal_el, lvl_by["el"] - lvl_by["c"])
            if e_est is None:
                e_est = float(cal_el[0][-1] if e_side == "R" else cal_el[0][0])
            if abs(az_true) <= 15.0:
                el_on.append(abs(e_est - el_true))
            elif abs(az_true) <= 35.0:
                el_off.append(abs(e_est - el_true))

    return {
        "fov_lo": float(cal4[0][0]),
        "fov_hi": float(cal4[0][-1]),
        "raw_in_med": float(np.median(az_raw_in)),
        "raw_in_p90": float(np.percentile(az_raw_in, 90)),
        "raw_wide_med": float(np.median(az_raw_wide)),
        "raw_wide_p90": float(np.percentile(az_raw_wide, 90)),
        "ema_in_med": float(np.median(az_ema_in)),
        "ema_in_p90": float(np.percentile(az_ema_in, 90)),
        "ema_wide_med": float(np.median(az_ema_wide)),
        "ema_wide_p90": float(np.percentile(az_ema_wide, 90)),
        "el_on_med": float(np.median(el_on)) if el_on else float("nan"),
        "el_on_p90": float(np.percentile(el_on, 90)) if el_on else float("nan"),
        "el_off_med": float(np.median(el_off)) if el_off else float("nan"),
        "el_off_p90": float(np.percentile(el_off, 90)) if el_off else float("nan"),
        "snr_c_med": float(np.median(snrs_c)),
    }


def sweep_geometry(dsp: PlutoDspC):
    print("\n" + "=" * 96)
    print("SWEEP 1: Inverted-T Antenna Geometry (Splay & U-Tilt) — 500 m, 35 m/s, 16 dB SNR, K=6 dB, 30° bank")
    print("=" * 96)
    for pat_label, pat in [("Canonical Maple 14 dBi", MaplePatch2D.canonical()),
                           ("Measured 2D Helmet Grid", MaplePatch2D.from_measured())]:
        print(f"\n  Pattern: {pat_label} ({pat.name})")
        print("  splay | U-tilt | cal4 FOV      | raw -25..25 | raw -40..40 | EMA -40..40 | el |az|<=15 | el 15..35")
        print("  ------+--------+---------------+-------------+-------------+-------------+-------------+----------")
        for splay in (20.0, 25.0, 30.0, 35.0, 40.0):
            arr = inverted_t_array(splay_deg=splay, el_tilt_deg=25.0, pattern=pat)
            cal4, cal_el = arr.build_analytic_cals()
            sig = PalFmSignal(seed=11)
            r = run_fpv_flyby(dsp, arr, cal4, cal_el, sig, snr_peak_db=16.0, k_db=6.0, n_updates=70)
            print("  +-%2.0f° |  +%2.0f°  | [%+5.1f,%+5.1f] |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  | %4.1f/%4.1f°" % (
                splay, 25.0, r["fov_lo"], r["fov_hi"],
                r["raw_in_med"], r["raw_in_p90"], r["raw_wide_med"], r["raw_wide_p90"],
                r["ema_wide_med"], r["ema_wide_p90"], r["el_on_med"], r["el_on_p90"],
                r["el_off_med"], r["el_off_p90"],
            ))
        print("  --- Elevation U-tilt sweep at splay=+-30° ---")
        for el_t in (15.0, 20.0, 25.0, 30.0, 35.0):
            arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=el_t, pattern=pat)
            cal4, cal_el = arr.build_analytic_cals()
            sig = PalFmSignal(seed=11)
            r = run_fpv_flyby(dsp, arr, cal4, cal_el, sig, snr_peak_db=16.0, k_db=6.0, n_updates=70)
            print("  +-30° |  +%2.0f°  | [%+5.1f,%+5.1f] |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  | %4.1f/%4.1f°" % (
                el_t, r["fov_lo"], r["fov_hi"],
                r["raw_in_med"], r["raw_in_p90"], r["raw_wide_med"], r["raw_wide_p90"],
                r["ema_wide_med"], r["ema_wide_p90"], r["el_on_med"], r["el_on_p90"],
                r["el_off_med"], r["el_off_p90"],
            ))


def sweep_isolation(dsp: PlutoDspC):
    print("\n" + "=" * 96)
    print("SWEEP 2: HMC7992 SP4T Switch Isolation / Coax Leakage Budget (Inverted-T +-30°, +25° el)")
    print("=" * 96)
    pat = MaplePatch2D.canonical()
    arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=pat)
    cal4_clean, cal_el_clean = arr.build_analytic_cals()
    print("  iso_dB | cal_mode   | raw -25..25 | raw -40..40 | EMA -40..40 | el |az|<=15 | el 15..35")
    print("  -------+------------+-------------+-------------+-------------+-------------+----------")
    for iso in (10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 99.0):
        sig = PalFmSignal(seed=11)
        r = run_fpv_flyby(dsp, arr, cal4_clean, cal_el_clean, sig, snr_peak_db=18.0, k_db=8.0,
                          isolation_db=iso, n_updates=70)
        print("  %5.0f  | clean_cal  |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  | %4.1f/%4.1f°" % (
            iso, r["raw_in_med"], r["raw_in_p90"], r["raw_wide_med"], r["raw_wide_p90"],
            r["ema_wide_med"], r["ema_wide_p90"], r["el_on_med"], r["el_on_p90"],
            r["el_off_med"], r["el_off_p90"],
        ))
        if iso in (15.0, 20.0, 25.0):
            cal4_l, cal_el_l = arr.simulate_table_cal(az_step=5.0, snr_noise_db=0.4, pitch_bias_deg=0.0,
                                                      isolation_db=iso, seed=7)
            sig2 = PalFmSignal(seed=11)
            rl = run_fpv_flyby(dsp, arr, cal4_l, cal_el_l, sig2, snr_peak_db=18.0, k_db=8.0,
                               isolation_db=iso, n_updates=70)
            print("  %5.0f  | leaked_cal |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  | %4.1f/%4.1f°" % (
                iso, rl["raw_in_med"], rl["raw_in_p90"], rl["raw_wide_med"], rl["raw_wide_p90"],
                rl["ema_wide_med"], rl["ema_wide_p90"], rl["el_on_med"], rl["el_on_p90"],
                rl["el_off_med"], rl["el_off_p90"],
            ))


def sweep_offset_lo(dsp: PlutoDspC):
    print("\n" + "=" * 96)
    print("SWEEP 3: Offset-LO (+4 MHz) Edge Cases — AD9363 18 MHz Filter, VTX Drift & Adjacent-Channel FPV")
    print("=" * 96)
    pat = MaplePatch2D.canonical()
    arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=pat)
    cal4, cal_el = arr.build_analytic_cals()

    print("\n  3a) VTX / band_scan tuning error df_mhz (with AD9363 18 MHz analog LPF):")
    print("  mode         | df_MHz | med SNR_C | raw -25..25 | raw -40..40 | EMA -40..40")
    print("  -------------+--------+-----------+-------------+-------------+------------")
    for mode_name, lo_off in [("zero-IF (0)", 0.0), ("Offset (+4)", 4.0)]:
        for df in (-2.0, -1.0, 0.0, +1.0, +2.0):
            sig = PalFmSignal(freq_drift_mhz=df, seed=11)
            r = run_fpv_flyby(dsp, arr, cal4, cal_el, sig, snr_peak_db=16.0, k_db=8.0,
                              rf_bw_mhz=18.0, lo_offset_mhz=lo_off, n_updates=60)
            print("  %-12s |  %+4.1f  |  %6.1f dB |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  |  %4.1f/%4.1f°" % (
                mode_name, df, r["snr_c_med"],
                r["raw_in_med"], r["raw_in_p90"], r["raw_wide_med"], r["raw_wide_p90"],
                r["ema_wide_med"], r["ema_wide_p90"],
            ))

    print("\n  3b) Adjacent-channel FPV pilot (0 dB equal power, at az=+20°) at fc + df_adj MHz:")
    print("  mode         | df_adj | med SNR_C | raw -25..25 | raw -40..40 | EMA -40..40")
    print("  -------------+--------+-----------+-------------+-------------+------------")
    for df_adj in (+10.0, +15.0, +20.0, +37.0, -10.0, -15.0):
        for mode_name, lo_off in [("zero-IF (0)", 0.0), ("Offset (+4)", 4.0)]:
            sig = PalFmSignal(seed=11)
            adj = AdjacentFpvInterferer(offset_mhz=df_adj, rel_power_db=0.0, az_deg=+20.0, el_deg=5.0)
            r = run_fpv_flyby(dsp, arr, cal4, cal_el, sig, snr_peak_db=16.0, k_db=8.0,
                              rf_bw_mhz=18.0, lo_offset_mhz=lo_off, interferers=[adj], n_updates=55)
            print("  %-12s | %+5.0f  |  %6.1f dB |  %4.1f/%4.1f°  |  %4.1f/%4.1f°  |  %4.1f/%4.1f°" % (
                mode_name, df_adj, r["snr_c_med"],
                r["raw_in_med"], r["raw_in_p90"], r["raw_wide_med"], r["raw_wide_p90"],
                r["ema_wide_med"], r["ema_wide_p90"],
            ))


def sweep_real_iq(dsp: PlutoDspC):
    print("\n" + "=" * 96)
    print("SWEEP 4: Real 20 MS/s IQ Replay through Exact C pluto_snr DSP (FPV + Mavic O3 + Room Clutter)")
    print("=" * 96)
    pat = MaplePatch2D.from_measured()
    arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=pat)
    cal4, cal_el = arr.build_analytic_cals()

    # 4a) Real FPV video capture E3_500mW_2m_clean17s.cs8
    if DEFAULT_REAL_FPV.exists():
        print("\n  4a) Real FPV IQ replay (E3_500mW_2m_clean17s.cs8, 500 m, 35 m/s, 16 dB SNR, K=6 dB, 2D measured grid):")
        fpv_real = RealIqReplay(DEFAULT_REAL_FPV, preload_s=2.0)
        for label, lo_off, intf in [
            ("Zero-IF (LO=fc)", 0.0, None),
            ("Offset-LO (LO=fc+4)", 4.0, None),
            ("Offset-LO + 5ms bursts", 4.0, [WifiBurstInterferer(rel_power_db=3.0, period_ms=5.0, duty_ms=0.6)]),
        ]:
            r = run_fpv_flyby(dsp, arr, cal4, cal_el, fpv_real, snr_peak_db=16.0, k_db=6.0,
                              lo_offset_mhz=lo_off, interferers=intf, n_updates=65)
            print("    %-24s | SNR_C=%5.1f dB | raw -25..25=%4.1f/%4.1f° | EMA -40..40=%4.1f/%4.1f° | el=%4.1f/%4.1f°" % (
                label, r["snr_c_med"], r["raw_in_med"], r["raw_in_p90"],
                r["ema_wide_med"], r["ema_wide_p90"], r["el_on_med"], r["el_on_p90"],
            ))

    # 4b) Real DJI Mavic 3 O3 OFDM capture via exact C CMD_MAVIC CP detector
    if DEFAULT_REAL_MAVIC.exists():
        print("\n  4b) Real DJI Mavic 3 O3 IQ replay (mavic_5819M5_20Msps.cs8, CMD_MAVIC 12 ms CP detector):")
        mav_real = RealIqReplay(DEFAULT_REAL_MAVIC, preload_s=1.5)
        for snr_db, k_db in [(18.0, 8.0), (10.0, 6.0), (4.0, 6.0)]:
            ch = FlightChannel(k_db=k_db, speed_mps=20.0, prop_dip_db=0.5, bank_deg=15.0, seed=55)
            fe = RfFrontend(arr, ch, isolation_db=30.0, rf_bw_mhz=18.0, seed=155)
            n_samp = int(12e-3 * FS_HZ)  # 240,000 samples (exact Mavic CP dwell)
            az_errs_in, az_errs_wide, contrasts = [], [], []
            ts_grid = np.linspace(1.0, 17.0, 32)
            for t_start in ts_grid:
                snrs, lvls = {}, {}
                for k_i, nm in enumerate(("az0", "c", "az1")):
                    ts = float(t_start + k_i * 0.030)  # 30 ms per antenna on Pluto-side C
                    az_t, el_t = flyby_angles(ts)
                    x = mav_real.sample(ts, n_samp, lo_offset_mhz=0.0)
                    iq = fe.capture_i16(nm, x, az_t, el_t, ts, snr_ref_db=snr_db, sig_bw_cal_db=0.0)
                    rep = dsp.run(iq, CMD_MAVIC)
                    snrs[nm] = rep["snr_db"]
                    lvls[nm] = rep["cp_p1"]
                    if nm == "c":
                        contrasts.append(rep["contrast"])
                az_true, _ = flyby_angles(float(t_start + 0.030))
                est, side = head_app.angle_from_4ant(cal4, lvls["az0"] - lvls["c"], lvls["az1"] - lvls["c"],
                                                     snr_r=snrs["az0"], snr_l=snrs["az1"], snr_c=snrs["c"])
                if est is None:
                    est = float(cal4[0][-1] if side == "R" else cal4[0][0])
                err = abs(est - az_true)
                if abs(az_true) <= 40.0:
                    az_errs_wide.append(err)
                if abs(az_true) <= 25.0:
                    az_errs_in.append(err)
            det_pct = 100.0 * float(np.mean(np.array(contrasts) >= 2.0))
            print("    SNR=%4.0f dB (K=%2.0f dB) | CP contrast med=%5.1f (det>=2: %4.0f%%) | -25..25=%4.1f/%4.1f° | -40..40=%4.1f/%4.1f°" % (
                snr_db, k_db, float(np.median(contrasts)), det_pct,
                float(np.median(az_errs_in)), float(np.percentile(az_errs_in, 90)),
                float(np.median(az_errs_wide)), float(np.percentile(az_errs_wide, 90)),
            ))

    # 4c) Real room clutter vs real A8 FPV through exact C CMD_SPEC (12 ms sweep dwell)
    if DEFAULT_REAL_CLUTTER.exists() and DEFAULT_REAL_A8.exists():
        print("\n  4c) Real Pluto captures through exact C CMD_SPEC (12 ms sweep steady burst rejection):")
        for label, path in [("False-FPV room clutter", DEFAULT_REAL_CLUTTER), ("True A8 FPV ref", DEFAULT_REAL_A8)]:
            z = np.load(path)
            snrs, steadys = [], []
            for k in sorted(z.keys()):
                if path == DEFAULT_REAL_CLUTTER and k.startswith("f5725"):
                    continue  # skip true A8 reference captures inside the clutter archive
                iq = z[k]
                if iq.shape[0] > 400000:
                    iq = iq[:400000]
                rep = dsp.run(iq, CMD_SPEC, nfft=512)
                snrs.append(rep["snr_db"])
                steadys.append(rep["contrast"])
            pass_cnt = sum(1 for s, st in zip(snrs, steadys) if s >= 2.0 and st >= 0.75)
            print("    %-24s (%2d caps) | SNR med=%5.1f (max=%5.1f) dB | steady med=%.2f | pass(>=2dB & >=0.75)=%d/%d" % (
                label, len(snrs), float(np.median(snrs)), float(np.max(snrs)),
                float(np.median(steadys)), pass_cnt, len(snrs),
            ))


def sweep_cal_and_backlobe(dsp: PlutoDspC):
    print("\n" + "=" * 96)
    print("SWEEP 5: Imperfect Table Calibration + Port Mismatch + Rear-Hemisphere Backlobe Behavior")
    print("=" * 96)
    pat = MaplePatch2D.from_measured()
    arr = inverted_t_array(
        splay_deg=30.0, el_tilt_deg=25.0, pattern=pat,
        gain_offsets={"az0": -0.7, "c": 0.0, "az1": +0.6, "el": -0.4},
        squint_errors={"az0": +2.0, "c": -1.5, "az1": -2.0, "el": +1.5},
    )
    cal4_ideal, cal_el_ideal = arr.build_analytic_cals()
    cal4_tbl, cal_el_tbl = arr.simulate_table_cal(az_step=5.0, snr_noise_db=0.6, pitch_bias_deg=1.5,
                                                  isolation_db=28.0, seed=19)
    print("\n  5a) Analytic ideal cal vs simulated noisy 5° table cal (+-0.7 dB gain spread, +-2° squint err):")
    for label, c4, cel in [("Ideal analytic cal", cal4_ideal, cal_el_ideal),
                           ("Noisy 5° table cal", cal4_tbl, cal_el_tbl)]:
        sig = PalFmSignal(seed=11)
        r = run_fpv_flyby(dsp, arr, c4, cel, sig, snr_peak_db=16.0, k_db=6.0, isolation_db=28.0, n_updates=70)
        print("    %-20s | FOV [%+5.1f,%+5.1f] | raw -25..25=%4.1f/%4.1f° | EMA -40..40=%4.1f/%4.1f° | el=%4.1f/%4.1f°" % (
            label, r["fov_lo"], r["fov_hi"],
            r["raw_in_med"], r["raw_in_p90"], r["ema_wide_med"], r["ema_wide_p90"],
            r["el_on_med"], r["el_on_p90"],
        ))

    print("\n  5b) Rear-hemisphere backlobe check (drone at 16 dB front boresight SNR, placed behind helmet):")
    ch = FlightChannel(k_db=8.0, speed_mps=25.0, prop_dip_db=1.0, seed=77)
    fe = RfFrontend(arr, ch, isolation_db=28.0, rf_bw_mhz=18.0, seed=177)
    sig = PalFmSignal(seed=22)
    n_samp = int(1e-3 * FS_HZ)
    print("    true_az | SNR_R  SNR_C  SNR_L | max_SNR | angle_from_4ant | note")
    for az_back in (-165.0, -140.0, -110.0, +110.0, +140.0, +165.0):
        vals = {}
        for nm in ("az0", "c", "az1"):
            x = sig.sample(1.5, n_samp, lo_offset_mhz=4.0)
            iq = fe.capture_i16(nm, x, az_back, 10.0, 1.5, snr_ref_db=16.0, lo_offset_mhz=4.0)
            vals[nm] = dsp.run(iq, CMD_FPV_OFF, nfft=512)["snr_db"]
        est, side = head_app.angle_from_4ant(cal4_tbl, vals["az0"] - vals["c"], vals["az1"] - vals["c"],
                                             snr_r=vals["az0"], snr_l=vals["az1"], snr_c=vals["c"])
        mx = max(vals.values())
        note = "below lock floor" if mx < 1.5 else "WEAK BACKLOBE DETECT!"
        est_s = f"{est:+5.1f}°" if est is not None else f"edge({side})"
        print("    %+6.0f° | %5.1f  %5.1f  %5.1f |  %5.1f  | %-15s | %s" % (
            az_back, vals["az0"], vals["c"], vals["az1"], mx, est_s, note
        ))


def main():
    ap = argparse.ArgumentParser(description="Phase 1 mavic_finder physics + C-DSP sweeps")
    ap.add_argument("--only", choices=["geometry", "isolation", "offset", "realiq", "cal"], default=None)
    args = ap.parse_args()

    dsp = PlutoDspC()
    if args.only in (None, "geometry"):
        sweep_geometry(dsp)
    if args.only in (None, "isolation"):
        sweep_isolation(dsp)
    if args.only in (None, "offset"):
        sweep_offset_lo(dsp)
    if args.only in (None, "realiq"):
        sweep_real_iq(dsp)
    if args.only in (None, "cal"):
        sweep_cal_and_backlobe(dsp)


if __name__ == "__main__":
    main()
