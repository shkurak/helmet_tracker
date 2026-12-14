#!/usr/bin/env python3
"""Phase 2 full-stack mission simulator & automated pass/fail regression gate.

Runs the EXACT production stack:
  - C DSP:       src/pluto_snr/pluto_snr.c via sim.dsp_bridge.PlutoDspC
  - Blind scan:  src/band_scan.py (Bins, analyse, find, steady)
  - Lock/Fusion: src/head_app.py (AutoGain, weak, angle_from_4ant, WorldTracker, df_live.angle_from)
  - World/Pilot: 3D trajectories, moving helmet, BMI160 drift+skew, closed-loop pilot chasing 50 Hz OSD

Run all 8 regression scenarios (returns exit code 0 if all pass, 1 if any fail):
    python3 -m sim.runner
Run a subset:
    python3 -m sim.runner --only closed_loop_head_track close_flyby_autogain
"""
from __future__ import annotations

import argparse
import collections
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

import band_scan as bs
import df_live
import head_app
from sim.antennas import MaplePatch2D, field_helmet_20261206_array, inverted_t_array
from sim.dsp_bridge import PlutoDspC
from sim.frontend import SpecularReflector
from sim.signals import (
    DEFAULT_REAL_FPV,
    DEFAULT_REAL_MAVIC,
    FS_HZ,
    PalFmSignal,
    RealIqReplay,
    WifiBurstInterferer,
    WifiOfdmInterferer,
)
from sim.virtual_rx import DEFAULT_PLUTO_SPURS, VirtualPlutoSnrRx
from sim.world import (
    PLUTOSKY_R2_5658_LINK,
    DroneTarget,
    HelmetPose,
    PilotController,
    RealBmi160Sim,
    SimBmi160,
    SimClock,
    make_close_flyby_trajectory,
    make_flyby_trajectory,
    wrap180,
)


@dataclass
class ScenarioResult:
    name: str
    passed: bool
    summary: str
    metrics: dict


def is_weak(kind: str, band_snr: float | None = None, contrast: float | None = None,
            lock: bool = False, lock_snr: float = 3.0, list_snr: float = 6.0, cp_thr: float = 5.0) -> bool:
    """Exact match to `weak()` inside `head_app.scan_lock` (default --thr 8 --hyst 2 --lock-snr 3 --cp-thr 5)."""
    if kind == "fpv":
        return float(band_snr) < (lock_snr if lock else list_snr)
    return float(contrast) < cp_thr


def run_blind_band_scan(rx: VirtualPlutoSnrRx, agc: head_app.AutoGain | None = None,
                        start: float = 5640.0, stop: float = 5930.0, step: float = 16.0,
                        thr: float = 0.03, peaky: float = 2.5, cp_thr: float = 5.0,
                        max_src: int = 8) -> tuple[list[dict], float]:
    """Run exact production `band_scan.analyse()` + `band_scan.find()` with `head_app.py` defaults."""
    sa = argparse.Namespace(
        gain=rx.gain, fs=FS_HZ, rfbw=rx.rf_bw_mhz * 1e6, n=rx.n_sweep, settle=0.0,
        start=start, step=step, thr=thr, peaky=peaky, cp_thr=cp_thr, max_src=max_src, fc=None,
    )
    steps = start + step / 2.0 + step * np.arange(int(math.ceil((stop - start) / step)))
    bins = bs.Bins(step / 2.0)
    P = [rx.sweep_step(float(fc), bins) for fc in steps]
    f, s, floor, e1, e, _ = bs.analyse(np.array(P), steps, bins)
    found, resid = bs.find(rx, sa, f, s, e1, e, floor, bins)
    if agc is not None:
        agc.adjust(now=rx.clock.t_s)
    return found, resid


def run_lock_mission(
    rx: VirtualPlutoSnrRx,
    imu: SimBmi160,
    pose: HelmetPose,
    clock: SimClock,
    cal4,
    cal_el,
    target_kind: str,
    target_fc_mhz: float,
    primary_tgt: DroneTarget,
    duration_s: float = 14.0,
    agc: head_app.AutoGain | None = None,
    pilot: PilotController | None = None,
    use_world_tracker: bool = True,
    imu_tau_az: float = 0.15,
    imu_tau_el: float = 0.35,
    fpv_lo_offset: float = 4.0,
    lock_ms: float = 1.0,
    lock_reps: int = 3,
    el_every: int = 2,
    osd_hz: float = 50.0,
    search_when_weak: bool = False,
) -> dict:
    """Run exact production `head_app.scan_lock` loop + 50 Hz live OSD + optional closed-loop pilot."""
    fpv = (target_kind == "fpv")
    n_samp = int(round(lock_ms * 1e-3 * FS_HZ)) if fpv else rx.n_sweep
    reps = max(1, lock_reps) if fpv else 1
    edge = max(abs(float(cal4[0][0])), abs(float(cal4[0][-1]))) + 5.0
    tracker = head_app.WorldTracker(tau_az=imu_tau_az if use_world_tracker else 0.0,
                                    tau_el=imu_tau_el if use_world_tracker else 0.0)
    lo_sel = head_app.LoSideSelector(fpv_lo_offset if fpv else 0.0)
    brgs, els = [], []
    last_el = None
    was_weak = True
    gate = head_app.FrontLockGate()
    n_upd = 0

    # Metrics logged at both RF updates and 50 Hz live OSD ticks
    osd_az_errs_in, osd_az_errs_wide, osd_el_errs = [], [], []
    rf_az_errs_in = []
    head_point_errs = []
    weak_flags = []
    gains_seen = [rx.gain]
    max_peak = 0.0
    false_rear_locks = 0
    rear_samples = 0
    timeline = []  # (t_s, true_az_h, shown_az, weak, gain, max_snr)
    burst_log = []  # (t_s, true_az_h, true_el_h, snr_best, res_db, sidelobe_rej, bad)

    # Wire 50 Hz OSD + pilot physics into VirtualPlutoSnrRx's time-advance hook!
    osd_dt = 1.0 / osd_hz
    state = {"t_next_osd": clock.t_s + osd_dt, "shown_az": None, "shown_el": None, "weak": True}

    def _on_step(t_now: float, dt_s: float):
        nonlocal rear_samples, false_rear_locks
        # Sub-step chronologically across every 50 Hz OSD tick so pilot, IMU, pose, and truth stay synchronized
        t_cur = t_now - dt_s
        while state["t_next_osd"] <= t_now + 1e-9:
            t_tick = state["t_next_osd"]
            state["t_next_osd"] += osd_dt
            sub_dt = t_tick - t_cur
            if sub_dt > 1e-12:
                if pilot is not None:
                    pilot.step(t_tick, sub_dt, searching=(search_when_weak and state["weak"]))
                imu.record(t_tick)
                t_cur = t_tick

            saved_t = clock.t_s
            clock.t_s = t_tick
            try:
                h = imu.read(t_tick)
                st_tgt = primary_tgt.state_at(t_tick)
                true_az_h, true_el_h = pose.target_angles(st_tgt["az_world"], st_tgt["el_world"], t_tick)

                if state["weak"]:
                    if pilot is not None:
                        pilot.push_osd(t_tick, None, None)
                    if abs(true_az_h) > 125.0:
                        rear_samples += 1
                else:
                    if use_world_tracker and tracker.world_az is not None:
                        live_az, live_el = tracker.live(h["heading"], h.get("pitch"), h.get("roll"))
                        if cal_el is None:
                            live_el = None
                    else:
                        live_az = state["shown_az"]
                        live_el = state["shown_el"]
                    if pilot is not None:
                        pilot.push_osd(t_tick, live_az, live_el)

                    if abs(true_az_h) > 125.0:
                        rear_samples += 1
                        false_rear_locks += 1

                    if live_az is not None:
                        err = abs(wrap180(live_az - true_az_h))
                        if abs(true_az_h) <= 40.0:
                            osd_az_errs_wide.append(err)
                        if abs(true_az_h) <= 25.0:
                            osd_az_errs_in.append(err)
                        head_point_errs.append(abs(true_az_h))
                    if live_el is not None and abs(true_az_h) <= 25.0:
                        osd_el_errs.append(abs(live_el - true_el_h))
            finally:
                clock.t_s = saved_t

        rem_dt = t_now - t_cur
        if rem_dt > 1e-12:
            if pilot is not None:
                pilot.step(t_now, rem_dt, searching=(search_when_weak and state["weak"]))
            imu.record(t_now)

    prev_hook = rx.on_step
    rx.on_step = _on_step
    t_end = clock.t_s + duration_s

    try:
        while clock.t_s < t_end:
            want_el = bool(cal_el is not None and (n_upd % el_every == 0 or last_el is None))
            base_ants = ["az0", "c", "az1"] + (["el"] if want_el else [])
            batch_ants = base_ants * reps

            cur_lo_off = lo_sel.offset_mhz if fpv else 0.0
            g_used = rx.gain
            reps_out = rx.lock_burst(
                batch_ants, target_kind, target_fc_mhz, n_samp,
                nfft=512, imu_fn=imu.read, fpv_offset_mhz=cur_lo_off,
            )
            n_upd += 1
            for r in reps_out:
                if r["peak"] > max_peak:
                    max_peak = float(r["peak"])
            if agc is not None:
                agc.adjust(now=clock.t_s)
                gains_seen.append(rx.gain)

            snr_by, lvl_by = head_app.summarize_lock_burst(reps_out, fpv)

            if fpv:
                snr_best = max(snr_by.values())
                bad = is_weak("fpv", band_snr=snr_best, lock=True)
                lo_sel.observe_burst(
                    reps_out, snr_best, gain_db=g_used,
                    top_gain=(agc.top if agc is not None else g_used), now=clock.t_s,
                )
            else:
                best_r = max(reps_out, key=lambda r: r["contrast"])
                snr_best = best_r["contrast"]
                bad = is_weak("mav", contrast=best_r["contrast"])

            h_mid, p_mid, r_mid = head_app.burst_imu_pose(reps_out, fpv=fpv)
            if gate.has_front_lock and use_world_tracker and tracker.world_az is not None and head_app.burst_imu_torn(reps_out, fpv=fpv):
                t_now = clock.t_s
                st_tgt = primary_tgt.state_at(t_now)
                true_az_h, _ = pose.target_angles(st_tgt["az_world"], st_tgt["el_world"], t_now)
                timeline.append((t_now, true_az_h, state["shown_az"], False, rx.gain, snr_best))
                continue

            t_now = clock.t_s
            st_tgt = primary_tgt.state_at(t_now)
            true_az_h, true_el_h = pose.target_angles(st_tgt["az_world"], st_tgt["el_world"], t_now)
            coast = False
            sidelobe_rej = False
            overhead_rej = False
            acquiring = False
            res_db = float("nan")
            ang = None
            if not bad:
                d_rc = lvl_by["az0"] - lvl_by["c"]
                d_lc = lvl_by["az1"] - lvl_by["c"]
                ang4, side4, res_db = head_app.angle_from_4ant(
                    cal4, d_rc, d_lc, snr_by["az0"], snr_by["az1"], snr_by["c"], return_res=True
                )

                def _check_ovh():
                    if "el" in lvl_by:
                        return head_app.is_overhead_4ant(lvl_by), lvl_by
                    probe_ants = ["el", "c", "el"] if fpv else ["el", "c"]
                    el_reps = rx.lock_burst(
                        probe_ants, target_kind, target_fc_mhz, n_samp,
                        nfft=512, imu_fn=imu.read, fpv_offset_mhz=cur_lo_off,
                    )
                    _, el_lvl = head_app.summarize_lock_burst(reps_out + el_reps, fpv)
                    return head_app.is_overhead_4ant(el_lvl), el_lvl

                gst = gate.step(ang4, res_db, snr_best, check_ovh_fn=_check_ovh, d_rc=d_rc, d_lc=d_lc, fpv=fpv)
                coast = gst["coast"]
                if not gst["locked"]:
                    bad = True
                    acquiring = gst["acquiring"]
                    overhead_rej = gst["overhead"]
                    sidelobe_rej = gst["sidelobe"]
                ang = ang4 if ang4 is not None else (edge if side4 == "R" else -edge)

            weak_flags.append((t_now, bad))
            burst_log.append((t_now, true_az_h, true_el_h, float(snr_best), float(res_db), bool(sidelobe_rej), bool(bad), bool(overhead_rej)))

            if bad:
                brgs, els, last_el = [], [], None
                if not sidelobe_rej and not overhead_rej and not acquiring:
                    gate.reset()
                tracker.reset()
                was_weak = True
                state["weak"] = True
                state["shown_az"] = None
                state["shown_el"] = None
                timeline.append((t_now, true_az_h, None, True, rx.gain, snr_best))
                continue

            if coast:
                timeline.append((t_now, true_az_h, state["shown_az"], False, rx.gain, snr_best))
                continue

            was_weak = False
            state["weak"] = False
            if abs(true_az_h) <= 25.0:
                rf_az_errs_in.append(abs(wrap180(ang - true_az_h)))

            e_meas = None
            if want_el and "el" in lvl_by and cal_el is not None:
                d_el = lvl_by["el"] - lvl_by["c"]
                e_meas, eside = df_live.angle_from(cal_el, d_el)
                if e_meas is None:
                    e_meas = float(cal_el[0][-1] if eside == "R" else cal_el[0][0])
            use_el = (e_meas is not None and (abs(ang) <= 25.0 or last_el is None))

            if use_world_tracker and h_mid is not None:
                show = tracker.update_az(ang, h_mid, now=t_now, imu_pitch=p_mid, imu_roll=r_mid,
                                         rf_el=(e_meas if use_el else None))
                if use_el and p_mid is not None:
                    last_el = tracker.update_el(e_meas, p_mid, now=t_now, imu_heading=h_mid, imu_roll=r_mid, rf_brg=ang)
                    show = tracker.live_az(h_mid, p_mid, r_mid)
                elif cal_el is not None and p_mid is not None and tracker.world_el is not None:
                    last_el = tracker.live_el(p_mid, imu_heading=h_mid, imu_roll=r_mid)
            else:
                brgs = (brgs + [ang])[-3:]
                show = float(np.median(brgs))
                if e_meas is not None and (abs(show) <= 25.0 or last_el is None):
                    els = (els + [e_meas])[-3:]
                    last_el = float(np.median(els))

            state["shown_az"] = show
            state["shown_el"] = last_el
            timeline.append((t_now, true_az_h, show, False, rx.gain, snr_best))
    finally:
        rx.on_step = prev_hook

    def _med_p90(vals):
        if not vals:
            return (float("nan"), float("nan"))
        return (float(np.median(vals)), float(np.percentile(vals, 90)))

    osd_in_med, osd_in_p90 = _med_p90(osd_az_errs_in)
    osd_wide_med, osd_wide_p90 = _med_p90(osd_az_errs_wide)
    el_med, el_p90 = _med_p90(osd_el_errs)
    rf_in_med, rf_in_p90 = _med_p90(rf_az_errs_in)

    # Count AutoGain direction reversals (e.g. 56 -> 46 -> 56 hunting toggles)
    g_steps = [b - a for a, b in zip(gains_seen, gains_seen[1:]) if b != a]
    gain_toggles = sum(1 for a, b in zip(g_steps, g_steps[1:]) if a * b < 0)

    return dict(
        n_upd=n_upd,
        osd_in_med=osd_in_med, osd_in_p90=osd_in_p90,
        osd_wide_med=osd_wide_med, osd_wide_p90=osd_wide_p90,
        rf_in_med=rf_in_med, rf_in_p90=rf_in_p90,
        el_med=el_med, el_p90=el_p90,
        max_peak=max_peak,
        gain_min=min(gains_seen), gain_max=max(gains_seen),
        gains_seen=gains_seen, gain_changes=len(g_steps), gain_toggles=gain_toggles,
        false_rear_locks=false_rear_locks, rear_samples=rear_samples,
        weak_flags=weak_flags,
        timeline=timeline,
        burst_log=burst_log,
        lo_flips=lo_sel.flips,
        lo_off=lo_sel.offset_mhz,
        head_point_end_med=float(np.median(head_point_errs[-40:])) if len(head_point_errs) >= 10 else float("nan"),
    )


def _make_helmet_array(splay_deg: float = 30.0, el_tilt_deg: float = 25.0, measured: bool = True):
    pat = MaplePatch2D.from_measured() if measured else MaplePatch2D.canonical()
    arr = inverted_t_array(
        splay_deg=splay_deg, el_tilt_deg=el_tilt_deg, pattern=pat,
        gain_offsets={"az0": -0.5, "c": 0.0, "az1": +0.4, "el": -0.3},
        squint_errors={"az0": +1.0, "c": -0.5, "az1": -1.0, "el": +1.0},
    )
    cal4, cal_el = arr.simulate_table_cal(az_step=5.0, snr_noise_db=0.5, pitch_bias_deg=1.0,
                                          isolation_db=28.0, seed=19)
    return arr, cal4, cal_el


# ---- 8 Automated Pass/Fail Regression Scenarios ----

def scen_band_scan_multi(dsp: PlutoDspC) -> ScenarioResult:
    """1. Blind 18-step 5.64-5.95 GHz scan: detect FPV (5806) + real Mavic O3 (5780), reject 5 ms burst (5840)."""
    arr, _, _ = _make_helmet_array(measured=True)
    pose = HelmetPose()
    clock = SimClock(0.0)
    fpv_sig = RealIqReplay(DEFAULT_REAL_FPV, preload_s=1.0) if DEFAULT_REAL_FPV.exists() else PalFmSignal(seed=11)
    fpv_t = DroneTarget("fpv", "fpv", 5806.0, fpv_sig, lambda t: (450.0, 60.0, 40.0), tx_power_dbm=26.0)
    mav_sig = RealIqReplay(DEFAULT_REAL_MAVIC, preload_s=1.0) if DEFAULT_REAL_MAVIC.exists() else PalFmSignal(seed=12)
    mav_t = DroneTarget("mav", "mav", 5780.0, mav_sig, lambda t: (420.0, -50.0, 50.0), tx_power_dbm=25.0)
    burst_t = DroneTarget("burst", "burst", 5840.0, WifiBurstInterferer(period_ms=6.0, duty_ms=0.6, bw_mhz=6.0),
                          lambda t: (300.0, 0.0, 20.0), tx_power_dbm=26.0, k_db=12.0, speed_mps=0.0, prop_dip_db=0.0)
    rx = VirtualPlutoSnrRx(dsp, arr, pose, [fpv_t, mav_t, burst_t], clock, isolation_db=28.0, gain=56, seed=101)
    agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
    found, resid = run_blind_band_scan(rx, agc=agc)

    # Apply exact head_app.scan_lock merge() filter: list only lockable FPV (>=6 dB) and Mavic (contrast >= 2)
    listed = [
        q for q in found
        if (q["kind"] == "fpv" and not is_weak("fpv", band_snr=q.get("band_snr", -99.0)))
        or (q["kind"] == "mav" and not is_weak("mav", contrast=q.get("contrast", 0.0)))
    ]
    fpvs = [q for q in listed if q["kind"] == "fpv"]
    mavs = [q for q in listed if q["kind"] == "mav"]
    has_fpv = any(abs(q["mhz"] - 5806.0) <= 3.5 for q in fpvs)
    has_mav = any(abs(q["mhz"] - 5780.0) <= 8.0 for q in mavs) if DEFAULT_REAL_MAVIC.exists() else True
    false_fpv = [q for q in fpvs if abs(q["mhz"] - 5806.0) > 4.0]
    ok = has_fpv and has_mav and len(false_fpv) == 0
    kinds_s = ", ".join(f"{q['kind']}@{q['mhz']:.1f}" for q in listed) or "none"
    return ScenarioResult(
        "band_scan_multi", ok,
        f"listed=[{kinds_s}] (raw={len(found)}) | fpv={has_fpv} mav={has_mav} false_fpv={len(false_fpv)}",
        dict(found=found, listed=listed, resid=resid),
    )


def scen_fast_flyby_stationary(dsp: PlutoDspC) -> ScenarioResult:
    """2. 500 m, 35 m/s FPV flyby on stationary helmet (2D measured grid, noisy 5° table cal, 25 dB isolation)."""
    arr, cal4, cal_el = _make_helmet_array(measured=True)
    pose = HelmetPose()
    clock = SimClock(1.0)
    imu = SimBmi160(pose, clock, drift_dps=0.0, noise_deg=0.05, skew_ms=5.0)
    fpv_sig = RealIqReplay(DEFAULT_REAL_FPV, preload_s=2.0) if DEFAULT_REAL_FPV.exists() else PalFmSignal(seed=21)
    tgt = DroneTarget("fpv", "fpv", 5806.0, fpv_sig, make_flyby_trajectory(500.0, 35.0, -340.0, 25.0, 4.5),
                      tx_power_dbm=26.0, k_db=6.0, speed_mps=35.0, bank_deg=30.0)
    rx = VirtualPlutoSnrRx(dsp, arr, pose, [tgt], clock, isolation_db=25.0, gain=56, seed=102)
    agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
    m = run_lock_mission(rx, imu, pose, clock, cal4, cal_el, "fpv", 5806.0, tgt, duration_s=16.0, agc=agc)
    ok = (m["osd_wide_med"] < 4.5) and (m["osd_wide_p90"] < 12.0) and (m["el_med"] < 6.5)
    return ScenarioResult(
        "fast_flyby_stationary", ok,
        f"OSD -40..40={m['osd_wide_med']:.1f}/{m['osd_wide_p90']:.1f}° | -25..25={m['osd_in_med']:.1f}/{m['osd_in_p90']:.1f}° | el={m['el_med']:.1f}/{m['el_p90']:.1f}°",
        m,
    )


def scen_closed_loop_head_track(dsp: PlutoDspC) -> ScenarioResult:
    """3. Moving helmet + BMI160 (0.2°/s drift, 8 ms skew, walking bob) chasing 50 Hz WorldTracker OSD."""
    arr, cal4, cal_el = _make_helmet_array(measured=True)
    # Run BOTH WorldTracker ON and OFF on the exact same fast flyby + active head turn
    res_pair = {}
    for label, use_wt in [("wt_on", True), ("wt_off", False)]:
        pose = HelmetPose(heading_deg=+25.0, pitch_deg=0.0, walk_bob_hz=1.8, walk_bob_deg=2.5)
        clock = SimClock(1.0)
        imu = SimBmi160(pose, clock, drift_dps=0.2, noise_deg=0.08, skew_ms=8.0, seed=33)
        pilot = PilotController(pose, lag_s=0.22, kp=2.6, max_rate_dps=90.0, track_el=True)
        tgt = DroneTarget("fpv", "fpv", 5806.0, PalFmSignal(seed=31),
                          make_flyby_trajectory(500.0, 35.0, -320.0, 35.0, 4.0),
                          tx_power_dbm=26.0, k_db=7.0, speed_mps=35.0, bank_deg=25.0)
        rx = VirtualPlutoSnrRx(dsp, arr, pose, [tgt], clock, isolation_db=28.0, gain=56, seed=103)
        agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
        res_pair[label] = run_lock_mission(
            rx, imu, pose, clock, cal4, cal_el, "fpv", 5806.0, tgt,
            duration_s=12.0, agc=agc, pilot=pilot, use_world_tracker=use_wt,
        )
    on, off = res_pair["wt_on"], res_pair["wt_off"]
    ok = (on["osd_in_med"] < 4.5) and (on["osd_in_p90"] < 10.5) and (on["head_point_end_med"] < 8.0)
    return ScenarioResult(
        "closed_loop_head_track", ok,
        f"WT-ON OSD={on['osd_in_med']:.1f}/{on['osd_in_p90']:.1f}° (head err={on['head_point_end_med']:.1f}°) | WT-OFF={off['osd_in_med']:.1f}/{off['osd_in_p90']:.1f}°",
        dict(wt_on=on, wt_off=off),
    )


def scen_close_flyby_autogain(dsp: PlutoDspC) -> ScenarioResult:
    """4. Close flyby 500 m -> 25 m -> 500 m (+26 dB swing) verifying real AutoGain step-down & recovery."""
    arr, cal4, cal_el = _make_helmet_array(measured=True)
    pose = HelmetPose()
    clock = SimClock(0.0)
    imu = SimBmi160(pose, clock, drift_dps=0.1, noise_deg=0.06, skew_ms=6.0)
    pilot = PilotController(pose, lag_s=0.22, kp=2.6, max_rate_dps=90.0, track_el=True)
    tgt = DroneTarget("fpv", "fpv", 5806.0, PalFmSignal(seed=41),
                      make_close_flyby_trajectory(min_dist_m=25.0, start_dist_m=450.0, speed_mps=45.0, pass_t_s=6.0),
                      tx_power_dbm=28.0, k_db=8.0, speed_mps=45.0, bank_deg=20.0)
    rx = VirtualPlutoSnrRx(dsp, arr, pose, [tgt], clock, isolation_db=28.0, gain=56, seed=104)
    agc = head_app.AutoGain(rx, rx, top=56, bottom=10)
    m = run_lock_mission(rx, imu, pose, clock, cal4, cal_el, "fpv", 5806.0, tgt,
                         duration_s=12.0, agc=agc, pilot=pilot)
    gain_stepped = (m["gain_min"] <= 46)
    recovered = (m["timeline"][-1][4] >= m["gain_min"] + 10)
    ok = gain_stepped and recovered and (m["osd_in_med"] < 4.5) and (m["osd_in_p90"] < 11.0)
    return ScenarioResult(
        "close_flyby_autogain", ok,
        f"gain={m['gain_max']}->{m['gain_min']}->{m['timeline'][-1][4]} dB | peak={m['max_peak']:.2f} | OSD={m['osd_in_med']:.1f}/{m['osd_in_p90']:.1f}°",
        m,
    )


def scen_tree_occlusion_reacq(dsp: PlutoDspC) -> ScenarioResult:
    """5. 2.0 s tree blockage (-38 dB) mid-pass: clean WEAK drop + fast (<0.5 s) re-acquisition."""
    arr, cal4, cal_el = _make_helmet_array(measured=True)
    pose = HelmetPose()
    clock = SimClock(1.0)
    imu = SimBmi160(pose, clock, drift_dps=0.1, noise_deg=0.06, skew_ms=6.0)
    pilot = PilotController(pose, lag_s=0.22, kp=2.4, max_rate_dps=80.0, track_el=False)

    def trees(t_s: float) -> float:
        return 38.0 if (4.5 <= t_s <= 6.5) else 0.0

    tgt = DroneTarget("fpv", "fpv", 5806.0, PalFmSignal(seed=51),
                      make_flyby_trajectory(500.0, 30.0, -220.0, 30.0, 2.0),
                      tx_power_dbm=26.0, occlusion_fn=trees, k_db=7.0, speed_mps=30.0)
    rx = VirtualPlutoSnrRx(dsp, arr, pose, [tgt], clock, isolation_db=28.0, gain=56, seed=105)
    agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
    m = run_lock_mission(rx, imu, pose, clock, cal4, cal_el, "fpv", 5806.0, tgt,
                         duration_s=9.0, agc=agc, pilot=pilot)

    # Verify weak during [4.8, 6.4] and re-acquired within 0.5 s after t=6.5
    in_tree = [w for t, w in m["weak_flags"] if 4.8 <= t <= 6.4]
    after_tree = [(t, w) for t, w in m["weak_flags"] if t > 6.5]
    weak_pct = 100.0 * float(np.mean(in_tree)) if in_tree else 0.0
    t_reacq = next((t - 6.5 for t, w in after_tree if not w), 99.0)
    ok = (weak_pct >= 90.0) and (t_reacq <= 0.5) and (m["osd_in_med"] < 4.5)
    return ScenarioResult(
        "tree_occlusion_reacq", ok,
        f"weak_in_trees={weak_pct:.0f}% | reacq={t_reacq*1000:.0f} ms | OSD={m['osd_in_med']:.1f}/{m['osd_in_p90']:.1f}°",
        dict(weak_pct=weak_pct, t_reacq_s=t_reacq, **m),
    )


def scen_rear_hemisphere_acq(dsp: PlutoDspC) -> ScenarioResult:
    """6. Drone starts at +150° behind helmet; pilot pans left to search -> no rear lock, centers <8°."""
    arr, cal4, cal_el = _make_helmet_array(measured=True)
    pose = HelmetPose(heading_deg=0.0, pitch_deg=0.0)
    clock = SimClock(0.0)
    imu = SimBmi160(pose, clock, drift_dps=0.2, noise_deg=0.08, skew_ms=8.0)
    # Pilot pans left (-55 deg/s -> heading decreases -> drone at +150° moves from +150 -> +90 -> +30 -> 0!)
    pilot = PilotController(pose, lag_s=0.22, kp=2.6, max_rate_dps=90.0, search_rate_dps=55.0, search_dir=-1.0)
    # Drone hovers/orbits slowly at 500 m, +150° world azimuth (behind-left)
    ang0 = math.radians(150.0)
    tgt = DroneTarget("fpv", "fpv", 5806.0, PalFmSignal(seed=61),
                      lambda t: (500.0 * math.cos(ang0), 500.0 * math.sin(ang0), 50.0),
                      tx_power_dbm=25.0, k_db=7.0, speed_mps=15.0)
    rx = VirtualPlutoSnrRx(dsp, arr, pose, [tgt], clock, isolation_db=28.0, gain=56, seed=106)
    agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
    m = run_lock_mission(rx, imu, pose, clock, cal4, cal_el, "fpv", 5806.0, tgt,
                         duration_s=8.0, agc=agc, pilot=pilot, search_when_weak=True)

    # Check false locks while strictly behind (>125°) and final centering error
    final_az = abs(m["timeline"][-1][1]) if m["timeline"] else 180.0
    t_center = next((t for t, az, sh, wk, g, s in m["timeline"] if not wk and abs(az) < 8.0), 99.0)
    ok = (m["false_rear_locks"] == 0) and (t_center < 6.0) and (final_az < 8.0)
    return ScenarioResult(
        "rear_hemisphere_acq", ok,
        f"rear_false_locks={m['false_rear_locks']}/{m['rear_samples']} | centered_in={t_center:.2f}s | final_err={final_az:.1f}°",
        dict(t_center_s=t_center, final_az=final_az, **m),
    )


def scen_mavic_o3_full_pipeline(dsp: PlutoDspC) -> ScenarioResult:
    """7. Real Mavic 3 O3 IQ replay through blind band_scan -> CMD_MAVIC 4-ant lock + WorldTracker."""
    if not DEFAULT_REAL_MAVIC.exists():
        return ScenarioResult("mavic_o3_full_pipeline", True, "SKIPPED (no Mavic .cs8 capture)", {})
    arr, cal4, cal_el = _make_helmet_array(measured=True)
    pose = HelmetPose()
    clock = SimClock(0.0)
    imu = SimBmi160(pose, clock, drift_dps=0.15, noise_deg=0.08, skew_ms=8.0)
    pilot = PilotController(pose, lag_s=0.25, kp=2.2, max_rate_dps=70.0, track_el=False)
    mav_sig = RealIqReplay(DEFAULT_REAL_MAVIC, preload_s=1.5)
    tgt = DroneTarget("mav", "mav", 5780.0, mav_sig,
                      make_flyby_trajectory(450.0, 22.0, -180.0, 45.0, 2.0),
                      tx_power_dbm=25.0, k_db=7.0, speed_mps=22.0, prop_dip_db=0.5, bank_deg=15.0)
    rx = VirtualPlutoSnrRx(dsp, arr, pose, [tgt], clock, isolation_db=28.0, gain=56, seed=107)
    agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
    found, _ = run_blind_band_scan(rx, agc=agc, start=5750.0, stop=5810.0, step=18.0)
    mav_hit = next((q for q in found if q["kind"] == "mav"), None)
    fc_lock = float(mav_hit["mhz"]) if mav_hit else 5780.0
    m = run_lock_mission(rx, imu, pose, clock, cal4, cal_el, "mav", fc_lock, tgt,
                         duration_s=7.5, agc=agc, pilot=pilot)
    ok = (mav_hit is not None) and (m["osd_in_med"] < 5.5) and (m["osd_in_p90"] < 14.0)
    hit_s = f"scan_hit={mav_hit['mhz']:.1f}MHz (c={mav_hit['contrast']:.1f})" if mav_hit else "scan_hit=NONE"
    return ScenarioResult(
        "mavic_o3_full_pipeline", ok,
        f"{hit_s} | OSD={m['osd_in_med']:.1f}/{m['osd_in_p90']:.1f}° (head err={m['head_point_end_med']:.1f}°)",
        dict(mav_hit=mav_hit, **m),
    )


def scen_adjacent_fpv_stress(dsp: PlutoDspC) -> ScenarioResult:
    """8. Adjacent FPV pilot (+12 MHz, equal power, az=+20°, with I/Q image + LNA P1dB) during 500 m flyby."""
    arr, cal4, cal_el = _make_helmet_array(measured=True)
    pose = HelmetPose()
    clock = SimClock(1.0)
    imu = SimBmi160(pose, clock, drift_dps=0.1, noise_deg=0.06, skew_ms=6.0)
    tgt = DroneTarget("fpv_main", "fpv", 5806.0, PalFmSignal(seed=81),
                      make_flyby_trajectory(500.0, 35.0, -300.0, 30.0, 3.0),
                      tx_power_dbm=26.0, k_db=7.0, speed_mps=35.0)
    adj = DroneTarget("fpv_adj", "fpv", 5818.0, PalFmSignal(seed=82),
                      lambda t: (480.0, 175.0, 40.0),  # +20 deg left, equal power, +12 MHz away (hits +8 MHz noise win)
                      tx_power_dbm=26.0, k_db=7.0, speed_mps=20.0)
    rx = VirtualPlutoSnrRx(
        dsp, arr, pose, [tgt, adj], clock, isolation_db=28.0,
        iq_image_dbc=-28.0, lna_p1db_dbm_at56=-28.0, gain=56, seed=108,
    )
    agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
    m = run_lock_mission(rx, imu, pose, clock, cal4, cal_el, "fpv", 5806.0, tgt, duration_s=11.0, agc=agc)
    ok = (m["osd_wide_med"] < 4.5) and (m["osd_wide_p90"] < 11.5)
    return ScenarioResult(
        "adjacent_fpv_stress", ok,
        f"adj=+12MHz (lo={m['lo_off']:+.0f}MHz flips={m['lo_flips']}) | OSD -40..40={m['osd_wide_med']:.1f}/{m['osd_wide_p90']:.1f}° | -25..25={m['osd_in_med']:.1f}/{m['osd_in_p90']:.1f}°",
        m,
    )


# ---- Phase 3A: Realistic Physics & Hardware Bug-Hunter Scenarios ----

def scen_high_el_and_360_map(dsp: PlutoDspC) -> ScenarioResult:
    """P3A-1. Full 360° × elevation Monte Carlo (random rear diffraction + high el +45..+55°) + overhead pass."""
    pat = MaplePatch2D.from_measured()
    rear_tested = rear_false = 0
    front_lo_tested = front_lo_drop = front_lo_side = 0
    front_hi_tested = front_hi_up = front_hi_side = 0
    hi_el_res_vals = []

    for h_i in range(3):
        rng_h = np.random.default_rng(700 + h_i)
        arr = inverted_t_array(
            splay_deg=30.0, el_tilt_deg=25.0, pattern=pat,
            gain_offsets={k: float(rng_h.uniform(-0.6, 0.6)) for k in ("az0", "c", "az1", "el")},
            squint_errors={k: float(rng_h.uniform(-1.5, 1.5)) for k in ("az0", "c", "az1", "el")},
            bw_scales={k: float(rng_h.uniform(0.96, 1.04)) for k in ("az0", "c", "az1", "el")},
            freq_slopes={k: float(rng_h.uniform(-0.3, 0.3)) for k in ("az0", "c", "az1", "el")},
            rear_ripple_db=3.5, rear_c_shadow_db=3.0, rear_seed=800 + h_i,
        )
        cal4, _ = arr.simulate_table_cal(az_step=5.0, snr_noise_db=0.5, pitch_bias_deg=1.0,
                                         isolation_db=25.0, seed=900 + h_i)
        pose = HelmetPose(exact_3d=True)
        clock = SimClock(0.5)
        sig = PalFmSignal(realistic_pal=True, seed=710 + h_i)
        cur_pos = [400.0, 0.0, 0.0]
        tgt = DroneTarget("fpv", "fpv", 5806.0, sig, lambda t: tuple(cur_pos),
                          tx_power_dbm=26.0, k_db=7.0, speed_mps=20.0, bank_deg=20.0)
        rx = VirtualPlutoSnrRx(
            dsp, arr, pose, [tgt], clock, isolation_db=25.0, asymmetric_iso=True,
            geometric=True, ground_bounce=False, gain=46, seed=720 + h_i,
        )
        n_samp = int(round(1.0e-3 * FS_HZ))
        for el_deg in (0.0, 25.0, 45.0, 55.0):
            for az_deg in range(-180, 180, 20):
                azr, elr = math.radians(az_deg), math.radians(el_deg)
                cur_pos[0] = 350.0 * math.cos(elr) * math.cos(azr)
                cur_pos[1] = 350.0 * math.cos(elr) * math.sin(azr)
                cur_pos[2] = 350.0 * math.sin(elr)
                # Two consecutive 1 ms x 3 horizontal bursts + on-demand ['el', 'c', 'el'] overhead probe on reject
                pass_both = True
                seen_snr = False
                seen_up = False
                prev_ang = None
                last_res = float("nan")
                for _ in range(2):
                    reps = rx.lock_burst(["az0", "c", "az1"] * 3, "fpv", 5806.0, n_samp, nfft=512)
                    snr_by, lvl_by = head_app.summarize_lock_burst(reps, fpv=True)
                    snr_best = max(snr_by.values())
                    if snr_best < 3.0:
                        pass_both = False
                        continue
                    seen_snr = True
                    d_rc = lvl_by["az0"] - lvl_by["c"]
                    d_lc = lvl_by["az1"] - lvl_by["c"]
                    ang4, _, res = head_app.angle_from_4ant(
                        cal4, d_rc, d_lc,
                        snr_by["az0"], snr_by["az1"], snr_by["c"], return_res=True,
                    )
                    last_res = res
                    fit_ok = head_app.acquire_fit_ok(ang4, res, snr_best, d_rc=d_rc, d_lc=d_lc)
                    if fit_ok and prev_ang is not None and abs(ang4 - prev_ang) > head_app.ACQUIRE_MAX_JUMP_DEG:
                        fit_ok = False
                    if not fit_ok:
                        pass_both = False
                        el_reps = rx.lock_burst(["el", "c", "el"], "fpv", 5806.0, n_samp, nfft=512)
                        _, el_lvl = head_app.summarize_lock_burst(reps + el_reps, fpv=True)
                        if head_app.is_overhead_4ant(el_lvl):
                            seen_up = True
                    else:
                        prev_ang = ang4
                if abs(az_deg) >= 120:
                    rear_tested += 1
                    if pass_both:
                        rear_false += 1
                elif abs(az_deg) <= 25 and seen_snr:
                    if el_deg <= 25.0:
                        front_lo_tested += 1
                        if not pass_both:
                            front_lo_drop += 1
                            if not seen_up:
                                front_lo_side += 1
                    else:
                        front_hi_tested += 1
                        hi_el_res_vals.append(last_res)
                        if not pass_both:
                            if seen_up:
                                front_hi_up += 1
                            else:
                                front_hi_side += 1

    # Part B: Dynamic overhead flyby (el climbing +19 deg -> +60 deg directly in front of stationary helmet)
    arr_b, cal4_b, cal_el_b = _make_helmet_array(measured=True)
    pose_b = HelmetPose(exact_3d=True)
    clock_b = SimClock(0.0)
    imu_b = SimBmi160(pose_b, clock_b, drift_dps=0.0, noise_deg=0.05, skew_ms=5.0)
    tgt_b = DroneTarget(
        "fpv_ovh", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=755),
        lambda t: (max(55.0, 290.0 - 29.0 * t), 18.0 - 4.0 * t, 100.0),  # el: +19 deg -> +61 deg
        tx_power_dbm=26.0, k_db=8.0, speed_mps=29.0, bank_deg=20.0,
    )
    rx_b = VirtualPlutoSnrRx(
        dsp, arr_b, pose_b, [tgt_b], clock_b, isolation_db=25.0, asymmetric_iso=True,
        geometric=True, ground_bounce=True, gain=56, seed=756,
    )
    agc_b = head_app.AutoGain(rx_b, rx_b, top=56, bottom=20)
    mb = run_lock_mission(rx_b, imu_b, pose_b, clock_b, cal4_b, cal_el_b, "fpv", 5806.0, tgt_b,
                          duration_s=8.0, agc=agc_b)
    ovh_30_50 = [b for b in mb["burst_log"] if 30.0 <= b[2] <= 50.0 and abs(b[1]) <= 25.0]
    ovh_50_65 = [b for b in mb["burst_log"] if b[2] > 50.0 and abs(b[1]) <= 25.0]
    side_30_50 = 100.0 * float(np.mean([b[5] for b in ovh_30_50])) if ovh_30_50 else 0.0
    up_30_50 = 100.0 * float(np.mean([b[7] for b in ovh_30_50])) if ovh_30_50 else 0.0
    side_50_65 = 100.0 * float(np.mean([b[5] for b in ovh_50_65])) if ovh_50_65 else 0.0
    up_50_65 = 100.0 * float(np.mean([b[7] for b in ovh_50_65])) if ovh_50_65 else 0.0

    rear_false_pct = 100.0 * rear_false / max(rear_tested, 1)
    front_lo_side_pct = 100.0 * front_lo_side / max(front_lo_tested, 1)
    front_lo_drop_pct = 100.0 * front_lo_drop / max(front_lo_tested, 1)
    front_hi_side_pct = 100.0 * front_hi_side / max(front_hi_tested, 1)
    front_hi_up_pct = 100.0 * front_hi_up / max(front_hi_tested, 1)
    hi_res_med = float(np.median(hi_el_res_vals)) if hi_el_res_vals else float("nan")
    ok = (rear_false_pct <= 2.0) and (front_lo_side_pct <= 10.0) and (front_hi_side_pct <= 20.0) and (side_30_50 <= 15.0)
    return ScenarioResult(
        "high_el_and_360_map", ok,
        f"360 rear_false={rear_false}/{rear_tested} ({rear_false_pct:.1f}%) | front_SIDE(0-25°)={front_lo_side_pct:.1f}% (drop={front_lo_drop_pct:.1f}%) | hi_el(45-55°) UP={front_hi_up_pct:.0f}% SIDE={front_hi_side_pct:.0f}% (res={hi_res_med:.1f}dB) | ovh 30-50° UP={up_30_50:.0f}% SIDE={side_30_50:.0f}% (>50° UP={up_50_65:.0f}% SIDE={side_50_65:.0f}%)",
        dict(rear_false_pct=rear_false_pct, front_lo_side_pct=front_lo_side_pct, front_lo_drop_pct=front_lo_drop_pct,
             front_hi_up_pct=front_hi_up_pct, front_hi_side_pct=front_hi_side_pct,
             hi_res_med=hi_res_med, up_30_50=up_30_50, side_30_50=side_30_50, up_50_65=up_50_65, side_50_65=side_50_65),
    )


def scen_max_range_weak_cliff(dsp: PlutoDspC) -> ScenarioResult:
    """P3A-2. 25 mW A8 FPV flying 600 m -> 3400 m (SNR +16 -> +2 dB): checks SIDELOBE_RES_DB false drops at low SNR."""
    arr, cal4, cal_el = _make_helmet_array(measured=True)
    pose = HelmetPose(exact_3d=True)
    clock = SimClock(0.5)
    imu = SimBmi160(pose, clock, drift_dps=0.05, noise_deg=0.05, skew_ms=6.0)
    # 25 mW (+14 dBm) with realistic 8 dB total link/coax/NF budget -> crosses SNR 15 -> 8 -> 5 -> 3 -> 1 dB
    tgt = DroneTarget(
        "fpv_weak", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=761),
        lambda t: (600.0 + 230.0 * t, 90.0 - 15.0 * t, 90.0 + 12.0 * t),
        tx_power_dbm=14.0, sys_loss_db=8.0, k_db=6.0, speed_mps=25.0, bank_deg=25.0,
    )
    rx = VirtualPlutoSnrRx(
        dsp, arr, pose, [tgt], clock, isolation_db=25.0, asymmetric_iso=True,
        geometric=True, ground_bounce=True, gain=56, seed=762,
    )
    agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
    m = run_lock_mission(rx, imu, pose, clock, cal4, cal_el, "fpv", 5806.0, tgt, duration_s=11.0, agc=agc)

    # Examine bursts in the weak-but-lockable SNR window [4.0, 8.5] dB
    weak_zone = [b for b in m["burst_log"] if 4.0 <= b[3] <= 8.5 and abs(b[1]) <= 20.0]
    side_drop_pct = 100.0 * float(np.mean([b[5] for b in weak_zone])) if weak_zone else float("nan")
    res_med_weak = float(np.nanmedian([b[4] for b in weak_zone])) if weak_zone else float("nan")
    res_p90_weak = float(np.nanpercentile([b[4] for b in weak_zone if np.isfinite(b[4])], 90)) if weak_zone else float("nan")
    # Bearing accuracy while SNR is in [4.0, 9.0] dB
    tl_weak = [abs(wrap180(sh - az)) for _, az, sh, wk, _, s in m["timeline"] if not wk and sh is not None and 4.0 <= s <= 9.0]
    w_med = float(np.median(tl_weak)) if tl_weak else float("nan")
    w_p90 = float(np.percentile(tl_weak, 90)) if tl_weak else float("nan")
    ok = (len(weak_zone) >= 10) and (side_drop_pct <= 15.0) and (w_med < 8.0)
    return ScenarioResult(
        "max_range_weak_cliff", ok,
        f"SNR 4-8.5dB (n={len(weak_zone)}): false_SIDE={side_drop_pct:.1f}% res={res_med_weak:.2f}/{res_p90_weak:.2f}dB | brg={w_med:.1f}/{w_p90:.1f}°",
        dict(n_weak=len(weak_zone), side_drop_pct=side_drop_pct, res_med=res_med_weak, res_p90=res_p90_weak, w_med=w_med, w_p90=w_p90),
    )


def scen_agc_boundary_hunting(dsp: PlutoDspC) -> ScenarioResult:
    """P3A-3. Close-range boundary fading FPV & pulsed Mavic O3: tests for 26 Nov AutoGain 56<->46 dB hunting."""
    arr, cal4, cal_el = _make_helmet_array(measured=True)

    # Case A: 25 mW FPV hovering/orbiting right on the peak ~ 0.50 boundary (~105 m) with real body shadowing + fading
    pose_a = HelmetPose(exact_3d=True)
    clock_a = SimClock(0.0)
    imu_a = SimBmi160(pose_a, clock_a, drift_dps=0.05, noise_deg=0.05, skew_ms=5.0)
    tgt_a = DroneTarget(
        "fpv_hunt", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=771),
        lambda t: (105.0 + 18.0 * math.sin(1.2 * t), 15.0 * math.cos(0.9 * t), 18.0),
        tx_power_dbm=14.0, k_db=4.5, speed_mps=25.0, prop_dip_db=2.0, bank_deg=35.0, body_shadow_db=7.5,
    )
    rx_a = VirtualPlutoSnrRx(
        dsp, arr, pose_a, [tgt_a], clock_a, isolation_db=28.0,
        geometric=True, ground_bounce=True, gain=56, seed=772,
    )
    agc_a = head_app.AutoGain(rx_a, rx_a, top=56, bottom=10)
    ma = run_lock_mission(rx_a, imu_a, pose_a, clock_a, cal4, cal_el, "fpv", 5806.0, tgt_a, duration_s=8.0, agc=agc_a)

    # Case B: Real Mavic O3 at close/medium range (~200 m) where O3 bursts hit peak >= 0.50 and quiet gaps drop < 0.10
    mav_toggles = 0
    mav_changes = 0
    mav_gminmax = (56, 56)
    if DEFAULT_REAL_MAVIC.exists():
        pose_b = HelmetPose(exact_3d=True)
        clock_b = SimClock(0.0)
        imu_b = SimBmi160(pose_b, clock_b, drift_dps=0.05, noise_deg=0.05, skew_ms=5.0)
        mav_sig = RealIqReplay(DEFAULT_REAL_MAVIC, preload_s=1.5)
        tgt_b = DroneTarget(
            "mav_hunt", "mav", 5780.0, mav_sig,
            lambda t: (195.0 + 15.0 * math.sin(0.8 * t), 10.0 * math.cos(0.7 * t), 30.0),
            tx_power_dbm=25.0, k_db=5.5, speed_mps=18.0, prop_dip_db=0.5, bank_deg=20.0,
        )
        rx_b = VirtualPlutoSnrRx(
            dsp, arr, pose_b, [tgt_b], clock_b, isolation_db=28.0,
            geometric=True, ground_bounce=True, gain=56, seed=773,
        )
        agc_b = head_app.AutoGain(rx_b, rx_b, top=56, bottom=10)
        mb = run_lock_mission(rx_b, imu_b, pose_b, clock_b, cal4, cal_el, "mav", 5780.0, tgt_b, duration_s=8.0, agc=agc_b)
        mav_toggles = mb["gain_toggles"]
        mav_changes = mb["gain_changes"]
        mav_gminmax = (mb["gain_min"], mb["gain_max"])

    ok = (ma["gain_toggles"] <= 2) and (mav_toggles <= 2)
    return ScenarioResult(
        "agc_boundary_hunting", ok,
        f"FPV gain={ma['gain_min']}..{ma['gain_max']} changes={ma['gain_changes']} toggles={ma['gain_toggles']} | Mavic gain={mav_gminmax[0]}..{mav_gminmax[1]} changes={mav_changes} toggles={mav_toggles}",
        dict(fpv_changes=ma["gain_changes"], fpv_toggles=ma["gain_toggles"],
             mav_changes=mav_changes, mav_toggles=mav_toggles),
    )


def scen_offset_lo_iq_image_and_spurs(dsp: PlutoDspC) -> ScenarioResult:
    """P3A-4. Pluto 40 MHz XO spurs + 5 GHz Wi-Fi in band_scan, AND AD9363 -28 dBc I/Q image in close Offset-LO lock."""
    arr, cal4, cal_el = _make_helmet_array(measured=True)

    # Part A: Blind band_scan with 6 Pluto spurs + 2 Wi-Fi 20 MHz APs + real FPV (5843) + real Mavic (5805)
    pose_a = HelmetPose(exact_3d=True)
    clock_a = SimClock(0.0)
    fpv_sig = RealIqReplay(DEFAULT_REAL_FPV, preload_s=1.0) if DEFAULT_REAL_FPV.exists() else PalFmSignal(realistic_pal=True, seed=781)
    fpv_t = DroneTarget("fpv_real", "fpv", 5843.0, fpv_sig, lambda t: (700.0, 80.0, 50.0), tx_power_dbm=20.0)
    targets_a = [fpv_t]
    if DEFAULT_REAL_MAVIC.exists():
        mav_sig = RealIqReplay(DEFAULT_REAL_MAVIC, preload_s=1.0)
        targets_a.append(DroneTarget("mav_real", "mav", 5805.0, mav_sig, lambda t: (420.0, -40.0, 50.0),
                                     tx_power_dbm=25.0))
    # Two real 20 MHz UNII-3 Wi-Fi APs on ch 149 (5745) and ch 157 (5785)
    targets_a.append(DroneTarget("wifi149", "wide", 5745.0, WifiOfdmInterferer(duty_frac=0.45, seed=782),
                                 lambda t: (180.0, 30.0, 10.0), tx_power_dbm=20.0, k_db=10.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0))
    targets_a.append(DroneTarget("wifi157", "wide", 5785.0, WifiOfdmInterferer(duty_frac=0.40, seed=783),
                                 lambda t: (220.0, -50.0, 12.0), tx_power_dbm=20.0, k_db=10.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0))
    rx_a = VirtualPlutoSnrRx(
        dsp, arr, pose_a, targets_a, clock_a, isolation_db=26.0, asymmetric_iso=True,
        geometric=True, ground_bounce=False, iq_image_dbc=-30.0,
        pluto_spurs=DEFAULT_PLUTO_SPURS, lo_tilt_db=0.15, gain=56, seed=784,
    )
    found, resid = run_blind_band_scan(rx_a)
    listed = [
        q for q in found
        if (q["kind"] == "fpv" and not is_weak("fpv", band_snr=q.get("band_snr", -99.0)))
        or (q["kind"] == "mav" and not is_weak("mav", contrast=q.get("contrast", 0.0)))
    ]
    has_fpv = any(q["kind"] == "fpv" and abs(q["mhz"] - 5843.0) <= 3.5 for q in listed)
    has_mav = any(q["kind"] == "mav" and abs(q["mhz"] - 5805.0) <= 8.0 for q in listed) if DEFAULT_REAL_MAVIC.exists() else True
    false_listed = [
        q for q in listed
        if not ((q["kind"] == "fpv" and abs(q["mhz"] - 5843.0) <= 4.0)
                or (q["kind"] == "mav" and abs(q["mhz"] - 5805.0) <= 8.0))
    ]
    spur_raw = [q for q in found if q["kind"] == "fpv" and abs(q["mhz"] - 5843.0) > 4.0]

    # Part B: Close-range strong FPV (+34..+38 dB SNR) with AD9363 -28 dBc I/Q image landing at +4 MHz inside Offset-LO noise window!
    pose_b = HelmetPose(exact_3d=True)
    clock_b = SimClock(0.5)
    imu_b = SimBmi160(pose_b, clock_b, drift_dps=0.0, noise_deg=0.05, skew_ms=5.0)
    tgt_b = DroneTarget(
        "fpv_close", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=785),
        make_flyby_trajectory(dist_m=45.0, speed_mps=8.0, x0_m=-30.0, z_start=8.0, vz_mps=0.5),
        tx_power_dbm=26.0, k_db=10.0, speed_mps=8.0, bank_deg=15.0,
    )
    rx_b = VirtualPlutoSnrRx(
        dsp, arr, pose_b, [tgt_b], clock_b, isolation_db=28.0, asymmetric_iso=True,
        geometric=True, ground_bounce=False, iq_image_dbc=-28.0, gain=36, seed=786,
    )
    agc_b = head_app.AutoGain(rx_b, rx_b, top=56, bottom=10)
    mb = run_lock_mission(rx_b, imu_b, pose_b, clock_b, cal4, cal_el, "fpv", 5806.0, tgt_b,
                          duration_s=7.0, agc=agc_b)

    ok = has_fpv and has_mav and (len(false_listed) == 0) and (mb["osd_in_med"] < 4.5) and (mb["osd_in_p90"] < 10.5)
    return ScenarioResult(
        "offset_lo_iq_image_and_spurs", ok,
        f"scan raw={len(found)}/8 (spurs={len(spur_raw)}, resid={100*resid:.0f}%) fpv={has_fpv} mav={has_mav} false={len(false_listed)} | IQ(-28dBc) close OSD={mb['osd_in_med']:.1f}/{mb['osd_in_p90']:.1f}° (wide={mb['osd_wide_med']:.1f}/{mb['osd_wide_p90']:.1f}°)",
        dict(raw_found=len(found), spurs=len(spur_raw), resid=resid, has_fpv=has_fpv, has_mav=has_mav,
             false_listed=len(false_listed), close_med=mb["osd_in_med"], close_p90=mb["osd_in_p90"]),
    )


def scen_head_flick_roll_and_real_imu(dsp: PlutoDspC) -> ScenarioResult:
    """P3A-5. Real imu_pi.Attitude (200 Hz FIFO, neck accel, 1.5% scale err) + 210 dps flicks + 15° roll + 350 ms Pi stalls."""
    arr, cal4, cal_el = _make_helmet_array(measured=True)
    pose = HelmetPose(heading_deg=+20.0, pitch_deg=+5.0, roll_deg=+10.0,
                      walk_bob_hz=1.9, walk_bob_deg=2.5, exact_3d=True)
    clock = SimClock(0.0)
    imu = RealBmi160Sim(
        pose, clock, mount="-y+x+z", odr_hz=200.0, fifo_drain_s=0.020,
        gyro_bias_dps=(0.08, -0.05, 0.25), gyro_noise_dps=0.12, gscale_err=1.015,
        acc_noise_g=0.015, r_neck_m=(0.04, 0.0, 0.14), skew_ms=4.0, seed=791,
    )
    pilot = PilotController(
        pose, lag_s=0.22, kp=2.8, max_rate_dps=220.0, max_accel_dps2=1200.0,
        track_el=True, roll_bias_deg=12.0, roll_from_turn=5.0,
        flick_events=[(3.5, 3.80, +210.0), (7.5, 7.80, -210.0)],
    )
    # Drone at 400 m, high-ish elevation (+22..+35 deg) so roll & spherical pitch coupling genuinely bite
    tgt = DroneTarget(
        "fpv_imu", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=792),
        lambda t: (380.0, 200.0 - 30.0 * t, 155.0 + 9.0 * t),
        tx_power_dbm=26.0, k_db=7.0, speed_mps=31.0, bank_deg=25.0,
    )
    rx = VirtualPlutoSnrRx(
        dsp, arr, pose, [tgt], clock, isolation_db=26.0, asymmetric_iso=True,
        geometric=True, ground_bounce=True, jitter_ms=1.2, stall_prob=0.015, stall_ms=350.0,
        gain=56, seed=793,
    )
    agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
    m = run_lock_mission(rx, imu, pose, clock, cal4, cal_el, "fpv", 5806.0, tgt,
                         duration_s=11.0, agc=agc, pilot=pilot, use_world_tracker=True)
    ok = (m["osd_in_med"] < 4.5) and (m["osd_in_p90"] < 11.0) and (m["el_med"] < 6.0) and (m["head_point_end_med"] < 8.0)
    return ScenarioResult(
        "head_flick_roll_and_real_imu", ok,
        f"RealBMI160+roll15°+210dps+stalls: OSD={m['osd_in_med']:.1f}/{m['osd_in_p90']:.1f}° | el={m['el_med']:.1f}/{m['el_p90']:.1f}° | head={m['head_point_end_med']:.1f}°",
        m,
    )


def scen_ground_bounce_and_front_reflector(dsp: PlutoDspC) -> ScenarioResult:
    """P3A-6. 2-ray Fresnel ground bounce (el 2-7° over grass) AND rear drone + front building specular reflector."""
    arr, cal4, cal_el = _make_helmet_array(measured=True)

    # Part A: 2-ray Fresnel ground bounce at grazing elevation (z=22 m, x=180..620 m -> el 2..7 deg)
    pose_a = HelmetPose(exact_3d=True)
    clock_a = SimClock(0.5)
    imu_a = SimBmi160(pose_a, clock_a, drift_dps=0.05, noise_deg=0.05, skew_ms=5.0)
    tgt_a = DroneTarget(
        "fpv_gnd", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=795),
        lambda t: (180.0 + 44.0 * t, 75.0 - 15.0 * t, 22.0),
        tx_power_dbm=24.0, k_db=9.0, speed_mps=45.0, bank_deg=20.0,
    )
    rx_a = VirtualPlutoSnrRx(
        dsp, arr, pose_a, [tgt_a], clock_a, isolation_db=26.0, asymmetric_iso=True,
        geometric=True, ground_bounce=True, ground_eps_r=15.0, ground_roughness_m=0.025,
        rx_height_m=1.75, gain=56, seed=796,
    )
    agc_a = head_app.AutoGain(rx_a, rx_a, top=56, bottom=20)
    ma = run_lock_mission(rx_a, imu_a, pose_a, clock_a, cal4, cal_el, "fpv", 5806.0, tgt_a, duration_s=10.0, agc=agc_a)

    # Part B: Rear drone (+150 deg behind, 250 m) + front building/hangar reflector (+12 deg ahead, -14 dB)
    pose_b = HelmetPose(heading_deg=0.0, exact_3d=True)
    clock_b = SimClock(0.0)
    imu_b = SimBmi160(pose_b, clock_b, drift_dps=0.1, noise_deg=0.06, skew_ms=6.0)
    ang0 = math.radians(150.0)
    tgt_b = DroneTarget(
        "fpv_rear_bldg", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=797),
        lambda t: (250.0 * math.cos(ang0), 250.0 * math.sin(ang0), 30.0),
        tx_power_dbm=26.0, k_db=9.0, speed_mps=12.0, bank_deg=15.0,
    )
    bldg = SpecularReflector(az_world_deg=+12.0, el_world_deg=3.0, refl_db=-14.0)
    rx_b = VirtualPlutoSnrRx(
        dsp, arr, pose_b, [tgt_b], clock_b, isolation_db=26.0, asymmetric_iso=True,
        geometric=True, ground_bounce=True, reflectors=[bldg], gain=56, seed=798,
    )
    # Pilot sweeps full 360 deg steadily (-60 dps left) regardless of lock to compare ghost lock vs real lock
    pilot_b = PilotController(
        pose_b, lag_s=0.22, kp=0.0, max_rate_dps=90.0, max_accel_dps2=900.0,
        flick_events=[(0.0, 6.0, -60.0)],
    )
    agc_b = head_app.AutoGain(rx_b, rx_b, top=56, bottom=20)
    mb = run_lock_mission(rx_b, imu_b, pose_b, clock_b, cal4, cal_el, "fpv", 5806.0, tgt_b,
                          duration_s=6.0, agc=agc_b, pilot=pilot_b, search_when_weak=False)
    real_snrs = [snr for _, az, sh, wk, _, snr in mb["timeline"] if not wk and sh is not None and abs(az) <= 20.0]
    ghost_snrs = [snr for _, az, sh, wk, _, snr in mb["timeline"] if not wk and sh is not None and abs(az) >= 120.0]
    real_errs = [abs(wrap180(sh - az)) for _, az, sh, wk, _, _ in mb["timeline"] if not wk and sh is not None and abs(az) <= 20.0]
    real_snr_med = float(np.median(real_snrs)) if real_snrs else float("nan")
    ghost_snr_med = float(np.median(ghost_snrs)) if ghost_snrs else float("nan")
    real_vs_ghost_db = (real_snr_med - ghost_snr_med) if (real_snrs and ghost_snrs) else float("nan")
    real_az_med = float(np.median(real_errs)) if real_errs else float("nan")

    # Also measure static facing building (heading=0, drone behind at +150): does front building spoof a clean lock?
    pose_s = HelmetPose(heading_deg=0.0, exact_3d=True)
    clock_s = SimClock(0.0)
    imu_s = SimBmi160(pose_s, clock_s, drift_dps=0.0, noise_deg=0.05, skew_ms=5.0)
    rx_s = VirtualPlutoSnrRx(
        dsp, arr, pose_s, [tgt_b], clock_s, isolation_db=26.0, asymmetric_iso=True,
        geometric=True, ground_bounce=True, reflectors=[bldg], gain=56, seed=799,
    )
    ms = run_lock_mission(rx_s, imu_s, pose_s, clock_s, cal4, cal_el, "fpv", 5806.0, tgt_b, duration_s=1.2)
    bldg_spoof = sum(1 for _, _, sh, wk, _, _ in ms["timeline"] if not wk and sh is not None)
    bldg_tot = len(ms["timeline"])

    # Pass criterion: ground-bounce low-el tracking stays accurate AND 360° sweep beats building ghost cleanly
    sweep_ok = (len(real_snrs) >= 3) and (real_az_med < 6.0) and (
        (real_vs_ghost_db >= 8.0) if ghost_snrs else (real_snr_med >= 15.0)
    )
    ok = (ma["osd_in_med"] < 4.5) and (ma["osd_in_p90"] < 11.0) and (ma["el_med"] < 6.5) and sweep_ok
    return ScenarioResult(
        "ground_bounce_and_front_refl", ok,
        f"2-ray gnd(el 2-7°): az={ma['osd_in_med']:.1f}/{ma['osd_in_p90']:.1f}° el={ma['el_med']:.1f}/{ma['el_p90']:.1f}° | "
        f"360° real={real_snr_med:.1f}dB vs ghost={ghost_snr_med:.1f}dB (az={real_az_med:.1f}°) | spoof={bldg_spoof}/{bldg_tot}",
        dict(gnd_az_med=ma["osd_in_med"], gnd_az_p90=ma["osd_in_p90"], gnd_el_med=ma["el_med"],
             gnd_el_p90=ma["el_p90"], real_snr_med=real_snr_med, ghost_snr_med=ghost_snr_med,
             real_vs_ghost_db=real_vs_ghost_db, real_az_med=real_az_med,
             bldg_spoof=bldg_spoof, bldg_tot=bldg_tot),
    )


def scen_field_r2_open_road(dsp: PlutoDspC) -> ScenarioResult:
    """Field-calibrated 2.5 W R1 5658 MHz open-road tripod pass (100 m -> 950 m, 2-ray crossing, AutoGain 46->56 dB)."""
    arr = field_helmet_20261206_array(freq_band="r1_5658")
    cal4_path = ROOT / "cal" / "head_curve_4ant_field_20261206.json"
    cal_el_path = ROOT / "cal" / "head_el_4ant_field_20261206.json"
    if cal4_path.exists() and cal_el_path.exists():
        cal4 = head_app.load_cal_4ant(str(cal4_path))
        cal_el = df_live.load_el_cal(str(cal_el_path))
    else:
        cal4, cal_el = arr.build_analytic_cals()

    pose = HelmetPose(heading_deg=0.0, pitch_deg=6.5, roll_deg=-2.5, exact_3d=True)
    clock = SimClock(0.0)
    imu = SimBmi160(pose, clock, drift_dps=0.0, noise_deg=0.05, skew_ms=4.0, seed=861)
    sig = (
        RealIqReplay(DEFAULT_REAL_FPV, preload_s=0.5)
        if DEFAULT_REAL_FPV.exists()
        else PalFmSignal(realistic_pal=True, seed=862)
    )

    # Realistic 2.5 W R1 5658 MHz outbound pass from 100 m -> 950 m crossing grazing 2-ray road null (~660 m)
    def pos_fn(t_s: float) -> tuple[float, float, float]:
        x = 100.0 + 202.0 * t_s
        y = -24.0 + 15.5 * t_s
        z = 23.0 + 0.95 * t_s
        return (x, y, z)

    tgt = DroneTarget(
        "fpv_r1_2p5w", "fpv", 5658.0, sig, pos_fn,
        tx_power_dbm=34.0, speed_mps=16.0, **PLUTOSKY_R2_5658_LINK,
    )
    rx = VirtualPlutoSnrRx(
        dsp, arr, pose, [tgt], clock,
        isolation_db=28.0, asymmetric_iso=True,
        hw_profile="plutosky_r2", channel_preset="open_field_road_tripod",
        gain=56, seed=861,
    )
    agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
    m = run_lock_mission(
        rx, imu, pose, clock, cal4, cal_el, "fpv", 5658.0, tgt,
        duration_s=4.2, agc=agc, el_every=2,
    )

    lock_pct = 100.0 * (1.0 - float(np.mean([w for _, w in m["weak_flags"]]))) if m["weak_flags"] else 0.0
    locked_errs = [abs(wrap180(sh - az)) for _, az, sh, wk, _, _ in m["timeline"] if not wk and sh is not None]
    az_mae = float(np.mean(locked_errs)) if locked_errs else float("nan")
    end_gain = int(m["timeline"][-1][4]) if m["timeline"] else int(rx.gain)
    end_snr = float(m["timeline"][-1][5]) if m["timeline"] else float("nan")
    gain_stepped = (m["gain_min"] <= 46)
    recovered_g56 = (end_gain == 56)
    zero_clip = (m["max_peak"] < 0.98)

    ok = (
        (lock_pct >= 90.0)
        and (az_mae < 3.5)
        and zero_clip
        and gain_stepped
        and recovered_g56
    )
    return ScenarioResult(
        "field_r2_open_road", ok,
        f"R1 5658MHz 100->950m: lock={lock_pct:.1f}% az_mae={az_mae:.2f}° (med={m['osd_in_med']:.1f}° el={m['el_med']:.1f}°) | "
        f"gain={m['gain_max']}->{m['gain_min']}->{end_gain}dB peak={m['max_peak']:.3f} end_snr={end_snr:.1f}dB",
        dict(
            lock_pct=lock_pct, az_mae=az_mae, end_gain=end_gain, end_snr=end_snr,
            gain_stepped=gain_stepped, recovered_g56=recovered_g56, zero_clip=zero_clip, **m,
        ),
    )


PHASE2_SCENARIOS = [
    ("band_scan_multi", scen_band_scan_multi),
    ("fast_flyby_stationary", scen_fast_flyby_stationary),
    ("closed_loop_head_track", scen_closed_loop_head_track),
    ("close_flyby_autogain", scen_close_flyby_autogain),
    ("tree_occlusion_reacq", scen_tree_occlusion_reacq),
    ("rear_hemisphere_acq", scen_rear_hemisphere_acq),
    ("mavic_o3_full_pipeline", scen_mavic_o3_full_pipeline),
    ("adjacent_fpv_stress", scen_adjacent_fpv_stress),
]

PHASE3A_SCENARIOS = [
    ("high_el_and_360_map", scen_high_el_and_360_map),
    ("max_range_weak_cliff", scen_max_range_weak_cliff),
    ("agc_boundary_hunting", scen_agc_boundary_hunting),
    ("offset_lo_iq_image_and_spurs", scen_offset_lo_iq_image_and_spurs),
    ("head_flick_roll_and_real_imu", scen_head_flick_roll_and_real_imu),
    ("ground_bounce_and_front_refl", scen_ground_bounce_and_front_reflector),
]

ALL_SCENARIOS = PHASE2_SCENARIOS + PHASE3A_SCENARIOS


def main():
    from sim.missions_p3b import PHASE3B_SCENARIOS

    p3b_scenarios = list(PHASE3B_SCENARIOS) + [("field_r2_open_road", scen_field_r2_open_road)]
    all_scenarios = PHASE2_SCENARIOS + PHASE3A_SCENARIOS + p3b_scenarios
    ap = argparse.ArgumentParser(description="Full-stack mavic_finder regression & physics bug-hunter runner")
    ap.add_argument("--suite", choices=["all", "p2", "p3a", "p3b"], default="all")
    ap.add_argument("--only", nargs="*", choices=[n for n, _ in all_scenarios], default=None)
    args = ap.parse_args()

    dsp = PlutoDspC()
    suite_map = {
        "all": all_scenarios,
        "p2": PHASE2_SCENARIOS,
        "p3a": PHASE3A_SCENARIOS,
        "p3b": p3b_scenarios,
    }
    pool = suite_map[args.suite]
    selected = [(n, fn) for n, fn in pool if not args.only or n in args.only]
    print(f"Running {len(selected)} full-stack simulation scenario(s) (suite={args.suite}, exact C pluto_snr + head_app + band_scan + imu_pi)...\n", flush=True)

    t0 = time.monotonic()
    results = []
    for name, fn in selected:
        ts = time.monotonic()
        r = fn(dsp)
        dt = time.monotonic() - ts
        results.append(r)
        tag = "PASS" if r.passed else "FAIL"
        print(f"  [{tag}] {r.name:<30} ({dt:4.1f}s) | {r.summary}", flush=True)

    n_pass = sum(1 for r in results if r.passed)
    print(f"\nSummary: {n_pass}/{len(results)} passed in {time.monotonic() - t0:.1f}s", flush=True)
    sys.exit(0 if n_pass == len(results) else 1)


if __name__ == "__main__":
    main()
