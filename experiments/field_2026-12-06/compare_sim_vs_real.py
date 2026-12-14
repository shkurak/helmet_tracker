#!/usr/bin/env python3
"""Full-Stack Sim-to-Real Comparison for 2026-12-06 4-Antenna Inverted-T Field Flights.

Feeds the EXACT recorded 3D GPS drone trajectories (true GPS altitude `galt_m`, boresight
`142.20 deg TN`) and helmet BMI160 IMU poses from Pack 1 (18.5 s, 25 mW, 0..133 m) and
Pack 2 (147.4 s, 2.5 W, 0..1,081 m) directly through the unmodified physics + C DSP
simulator (`sim/`):
  - `sim.frontend.GeometricChannel` (3D rays, 2-ray Fresnel RHCP ground bounce, patch phase)
  - `sim.virtual_rx.VirtualPlutoSnrRx` (AD9363 18 MHz LPF, HMC7992 leakage, 12-bit ADC)
  - `sim.dsp_bridge.PlutoDspC` (exact compiled C `src/pluto_snr/pluto_snr.c` `CMD_FPV_OFF`)
  - `src/head_app.py` (`AutoGain`, `summarize_lock_burst`, `angle_from_4ant`, `FrontLockGate`,
    `is_overhead_4ant`, `WorldTracker`)

Runs 3 physics tiers on BOTH Pack 1 and Pack 2 (parallelized across CPU cores with 4.0 s
warm-up overlap for exact AutoGain / FrontLockGate / WorldTracker state convergence):
  1. `sim_canonical`: Idealized textbook `sim/` (`MaplePatch2D.canonical()`, 1.75 m grass,
     5 dB NF, ideal link budget) + Old Model Cal (`head_curve_4ant_model_20261205.json`).
  2. `sim_default`:   Out-of-the-box `sim/runner.py` defaults (`MaplePatch2D.from_measured()`,
     1.75 m grass, 5 dB NF, ideal link budget, zero port offsets) evaluated with BOTH
     Old Model Cal (what ran live today) AND Sim Table Cal (`simulate_table_cal()`).
  3. `sim_matched`:   Hardware- & site-matched `sim/` (`rx_height_m=0.65`, smooth asphalt,
     measured PlutoSky R2 NF 10.9 dB + measured AD9363 gain-step NF + empirical R1 link margin,
     `U,R,L,C` port order, measured port gain offsets + 5658 MHz beamwidth) evaluated with
     BOTH Old Model Cal (vs Real Live) AND New Outdoor Cal (vs Real Replayed New Cal).

Outputs:
  - experiments/field_2026-12-06/sim_vs_real_results.json
  - experiments/field_2026-12-06/sim_vs_real_tracks.json
"""
from __future__ import annotations

import concurrent.futures
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parent.parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import df_live
import head_app
from sim.antennas import AntennaArray, AntennaPort, MaplePatch2D, inverted_t_array
from sim.dsp_bridge import PlutoDspC
from sim.frontend import quantize_pluto_i16
from sim.signals import DEFAULT_REAL_FPV, FS_HZ, PalFmSignal, RealIqReplay, shift_anti_alias_2x
from sim.virtual_rx import VirtualPlutoSnrRx, _signal_drift_mhz, _signal_half_bw_mhz
from sim.world import DroneTarget, HelmetPose, SimClock, wrap180

EXP_DIR = ROOT / "experiments" / "field_2026-12-06"
CAL_DIR = ROOT / "cal"
ALIGNED_PATH = EXP_DIR / "aligned_flights.json"
REPLAY_PATH = EXP_DIR / "replayed_new_cal.json"
ANALYSIS_PATH = EXP_DIR / "analysis_results.json"

OLD_AZ_CAL = CAL_DIR / "head_curve_4ant_model_20261205.json"
OLD_EL_CAL = CAL_DIR / "head_el_4ant_model_20261205.json"
NEW_AZ_CAL = CAL_DIR / "head_curve_4ant_field_20261206.json"
NEW_EL_CAL = CAL_DIR / "head_el_4ant_field_20261206.json"

OUT_RESULTS = EXP_DIR / "sim_vs_real_results.json"
OUT_TRACKS = EXP_DIR / "sim_vs_real_tracks.json"
CHUNK_DIR = EXP_DIR / "sim_chunks"

HDG_OPT_TN = 142.20  # Joint 4-antenna RF-fitted boresight heading (deg TN)


def _r(v: Any, n: int = 3) -> Any:
    if v is None:
        return None
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    if isinstance(v, (int, np.integer)):
        return int(v)
    if isinstance(v, (float, np.floating)):
        if not np.isfinite(v):
            return None
        return round(float(v), n)
    return v


class RecordedPoseTrack(HelmetPose):
    """HelmetPose driven by exact recorded BMI160 (heading, pitch, roll) samples."""

    def __init__(self, ts: np.ndarray, hs: np.ndarray, ps: np.ndarray, rs: np.ndarray):
        super().__init__(heading_deg=0.0, pitch_deg=float(np.median(ps)),
                         roll_deg=float(np.median(rs)), exact_3d=True)
        self._ts = np.asarray(ts, dtype=np.float64)
        self._hs = np.asarray(hs, dtype=np.float64)
        self._ps = np.asarray(ps, dtype=np.float64)
        self._rs = np.asarray(rs, dtype=np.float64)

    def at(self, t_s: float) -> tuple[float, float, float]:
        t = float(t_s)
        h = float(np.interp(t, self._ts, self._hs))
        p = float(np.interp(t, self._ts, self._ps))
        r = float(np.interp(t, self._ts, self._rs))
        return h, p, r


class MeasuredAd9363Rx(VirtualPlutoSnrRx):
    """VirtualPlutoSnrRx with measured PlutoSky R2 AD9363 gain-step noise-figure degradation.

    Default `VirtualPlutoSnrRx` assumes flat NF down to a -66 dBFS ADC floor (only 0.63 dB SNR
    loss from gain 56 -> 36 dB). Real PlutoSky R2 measurements on 2026-12-06 (52 in-flight
    AutoGain transitions + bench logs/snr_test.jsonl) showed:
      - gain 56 -> 46 dB: +4.26 dB NF penalty (SNR drops 4.26 dB)
      - gain 46 -> 36 dB: +4.36 dB NF penalty (cumulative +8.62 dB vs g=56)
      - gain 36 -> 26 dB: +8.06 dB NF penalty (cumulative +16.68 dB vs g=56)
      - gain 56 -> 62 dB: -3.57 dB NF improvement (10.9 -> 7.3 dB)
    Signal ADC amplitude still steps cleanly by exact 10 dB per 10 dB gain step, so AutoGain
    `peak` behavior matches real hardware simultaneously with SNR.
    """
    _GAIN_GRID = np.array([16.0, 26.0, 36.0, 46.0, 56.0, 62.0], dtype=np.float64)
    _DNF_GRID = np.array([25.5, 16.68, 8.62, 4.26, 0.0, -3.57], dtype=np.float64)

    def __init__(self, *args, noise_dbfs_at56: float = -39.5, **kwargs):
        super().__init__(*args, **kwargs)
        self.noise_dbfs_at56 = float(noise_dbfs_at56)

    def _capture_slot(self, port_name: str, tune_fc_mhz: float, n_samples: int,
                      cmd: int, nfft: int, slot_dur_s: float, imu_fn=None) -> dict:
        imu0 = imu_fn() if imu_fn else None
        t0 = self.clock.t_s
        dur_s = n_samples / FS_HZ
        t_mid = t0 + 0.5 * dur_s

        dnf = float(np.interp(float(self.gain), self._GAIN_GRID, self._DNF_GRID))
        lo_tilt = self.lo_tilt_db * ((tune_fc_mhz - 5800.0) / 160.0)
        # Signal scale shifts by exact (gain - 56), while effective noise floor shifts by (gain - 56) + dnf
        eff_noise_dbfs = self.noise_dbfs_at56 + (self.gain - 56.0) + dnf + lo_tilt
        noise_penalty_db = dnf

        y_sig = None
        for tgt in self.targets:
            df_mhz = tgt.fc_mhz - tune_fc_mhz
            if abs(df_mhz) > 18.5:
                continue
            st = tgt.state_at(t_mid)
            v_sel = self._port_voltage(tgt, port_name, st, t_mid)
            snr_20mhz_db = (st["pr_dbm"] - self.noise_dbm) - noise_penalty_db
            half_bw = _signal_half_bw_mhz(tgt.signal, t0)
            if abs(df_mhz) + half_bw > 9.8:
                drift_now = _signal_drift_mhz(tgt.signal, t0) + float(getattr(tgt.signal, "offset_mhz", 0.0))
                x_base = tgt.signal.sample(t0, n_samples, lo_offset_mhz=drift_now)
                x = shift_anti_alias_2x(x_base, df_mhz + drift_now, t0_s=t0) if np.any(x_base) else x_base
            else:
                x = tgt.signal.sample(t0, n_samples, lo_offset_mhz=-df_mhz)
            amp = (10.0 ** (snr_20mhz_db / 20.0)) * v_sel
            term = (amp * x).astype(np.complex64)
            y_sig = term if y_sig is None else (y_sig + term)

        s_ana = np.float32(math.sqrt(0.85 / 2.0))
        s_adc = np.float32(math.sqrt(0.15 / 2.0))
        n_ana = (self.rng.standard_normal(n_samples, dtype=np.float32) * s_ana) + 1j * (
            self.rng.standard_normal(n_samples, dtype=np.float32) * s_ana
        )
        n_adc = (self.rng.standard_normal(n_samples, dtype=np.float32) * s_adc) + 1j * (
            self.rng.standard_normal(n_samples, dtype=np.float32) * s_adc
        )
        y_ana = n_ana if y_sig is None else (y_sig + n_ana)
        if 0.0 < self.rf_bw_mhz < 19.9:
            H = self._lpf_mask(n_samples)
            y_ana = np.fft.ifft(np.fft.fft(y_ana) * H).astype(np.complex64)
        if self._iq_img_coeff != 0.0j:
            y_ana = (y_ana + np.complex64(self._iq_img_coeff) * np.conj(y_ana)).astype(np.complex64)
        y_tot = y_ana + n_adc

        iq = quantize_pluto_i16(y_tot, noise_dbfs=eff_noise_dbfs, dc_lsb=self.dc_lsb)
        rep = self.dsp.run(iq, cmd, nfft=nfft)
        self._advance(float(slot_dur_s))
        imu1 = imu_fn() if imu_fn else None
        if rep["peak"] > self.peak:
            self.peak = float(rep["peak"])
        rep["ant"] = port_name
        rep["t_cap"] = t_mid
        rep["imu0"] = imu0
        rep["imu1"] = imu1
        rep["cap_us"] = int(round(dur_s * 1e6))
        rep["slot_ms"] = round(float(slot_dur_s) * 1e3, 2)
        if "spec" in rep:
            rep["spec"] = np.asarray(rep["spec"], dtype=np.float64)
        return rep


def _build_array(tier: str) -> AntennaArray:
    if tier == "sim_canonical":
        return inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.canonical())
    if tier == "sim_default":
        return inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.from_measured())
    if tier in ("sim_matched", "sim_openfield"):
        # Actual helmet HMC7992 port order U,R,L,C + measured port gain offsets + 5658 MHz beamwidth
        pat = MaplePatch2D.from_measured()
        ports = [
            AntennaPort("el",    0.0, 25.0, +3.48, (0.01,  0.000, 0.085), bw_scale=1.00),
            AntennaPort("az0", -30.0,  0.0, +0.10, (0.00, -0.075, 0.000), bw_scale=0.88),
            AntennaPort("az1", +30.0,  0.0, +2.08, (0.00, +0.075, 0.000), bw_scale=0.92),
            AntennaPort("c",     0.0,  0.0,  0.00, (0.02,  0.000, 0.000), bw_scale=0.92),
        ]
        return AntennaArray(ports, pattern=pat, head_shadow=True, rear_ripple_db=1.5)
    raise ValueError(f"Unknown tier: {tier}")


def _eval_pipelines_init(tier: str, arr: AntennaArray) -> dict[str, dict[str, Any]]:
    """Build one or two (cal4, el_cal, gate, wt, brgs3, els3) estimator pipelines per physics run."""
    old_cal4 = head_app.load_cal_4ant(str(OLD_AZ_CAL))
    old_el = df_live.load_el_cal(str(OLD_EL_CAL))

    def _mk(cal4, el_cal):
        return dict(
            cal4=cal4,
            el_cal=el_cal,
            edge=float(max(abs(cal4[0][0]), abs(cal4[0][-1]))),
            gate=head_app.FrontLockGate(),
            wt=head_app.WorldTracker(tau_az=0.15, tau_el=0.35),
            brgs3=[],
            els3=[],
            last_el_wt=None,
            last_el_m3=None,
        )

    pipes = {"old_cal": _mk(old_cal4, old_el)}
    if tier == "sim_default":
        sim_cal4, sim_el = arr.simulate_table_cal(
            az_step=5.0, snr_noise_db=0.5, pitch_bias_deg=1.0, isolation_db=28.0, seed=19
        )
        pipes["sim_table_cal"] = _mk(sim_cal4, sim_el)
    elif tier in ("sim_matched", "sim_openfield"):
        new_cal4 = head_app.load_cal_4ant(str(NEW_AZ_CAL))
        new_el = df_live.load_el_cal(str(NEW_EL_CAL))
        pipes["new_cal"] = _mk(new_cal4, new_el)
    return pipes


def _step_pipeline(p: dict[str, Any], snr_by: dict[str, float], lvl_by: dict[str, float],
                   h_mid: float, p_mid: float, r_mid: float, t_s: float) -> dict[str, Any]:
    snr_best = max(snr_by.values())
    bad = snr_best < 3.0
    sidelobe = overhead = acquiring = coast = False
    ang_out = shw_wt = shw_m3 = el_raw = el_wt = el_m3 = res_out = None

    d_rc = lvl_by["az0"] - lvl_by["c"]
    d_lc = lvl_by["az1"] - lvl_by["c"]
    d_el = (lvl_by["el"] - lvl_by["c"]) if "el" in lvl_by else None

    if not bad:
        ang4, side4, res_db = head_app.angle_from_4ant(
            p["cal4"], d_rc, d_lc, snr_by["az0"], snr_by["az1"], snr_by["c"], return_res=True
        )
        res_out = float(res_db)

        def _check_ovh():
            if "el" in lvl_by:
                return head_app.is_overhead_4ant(lvl_by), lvl_by
            return False, None

        gst = p["gate"].step(ang4, res_db, snr_best, check_ovh_fn=_check_ovh, d_rc=d_rc, d_lc=d_lc, fpv=True)
        coast = bool(gst["coast"])
        if not gst["locked"]:
            bad = True
            acquiring = bool(gst["acquiring"])
            overhead = bool(gst["overhead"])
            sidelobe = bool(gst["sidelobe"])
        elif not coast:
            ang_out = float(ang4) if ang4 is not None else (p["edge"] if side4 == "R" else -p["edge"])

    if bad:
        p["brgs3"], p["els3"] = [], []
        p["last_el_wt"] = p["last_el_m3"] = None
        if not sidelobe and not overhead and not acquiring:
            p["gate"].reset()
        p["wt"].reset()
    elif not coast and ang_out is not None:
        e_meas = None
        if d_el is not None:
            e_val, eside = df_live.angle_from(p["el_cal"], float(d_el))
            if e_val is None:
                e_val = float(p["el_cal"][0][-1] if eside == "R" else p["el_cal"][0][0])
            e_meas = float(e_val)
            el_raw = e_meas

        use_el = (e_meas is not None and (abs(ang_out) <= 25.0 or p["last_el_wt"] is None))
        shw_wt = float(p["wt"].update_az(ang_out, h_mid, now=t_s, imu_pitch=p_mid, imu_roll=r_mid,
                                         rf_el=(e_meas if use_el else None)))
        if use_el:
            p["last_el_wt"] = float(p["wt"].update_el(e_meas, p_mid, now=t_s, imu_heading=h_mid,
                                                      imu_roll=r_mid, rf_brg=ang_out))
            shw_wt = float(p["wt"].live_az(h_mid, p_mid, r_mid))
        elif p["wt"].world_el is not None:
            p["last_el_wt"] = float(p["wt"].live_el(p_mid, imu_heading=h_mid, imu_roll=r_mid))
        el_wt = p["last_el_wt"]

        p["brgs3"] = (p["brgs3"] + [ang_out])[-3:]
        shw_m3 = float(np.median(p["brgs3"]))
        if e_meas is not None and (abs(shw_m3) <= 25.0 or p["last_el_m3"] is None):
            p["els3"] = (p["els3"] + [e_meas])[-3:]
            p["last_el_m3"] = float(np.median(p["els3"]))
        el_m3 = p["last_el_m3"]

    return dict(
        angle=_r(ang_out, 2),
        shown_wt=_r(shw_wt, 2),
        shown_m3=_r(shw_m3, 2),
        el_deg=_r(el_raw, 2),
        el_wt=_r(el_wt, 2),
        el_m3=_r(el_m3, 2),
        res_db=_r(res_out, 2),
        locked=bool(ang_out is not None),
        coast=bool(coast),
        acquiring=bool(acquiring),
        sidelobe=bool(sidelobe),
        overhead=bool(overhead),
        weak=bool(bad and not sidelobe and not overhead and not acquiring),
    )


def _run_chunk_worker(job: dict[str, Any]) -> dict[str, Any]:
    """Worker simulating [start_idx, end_idx) with warmup from warmup_idx."""
    pack_name = job["pack_name"]
    tier = job["tier"]
    samps = job["samples"]
    warmup_idx = int(job["warmup_idx"])
    start_idx = int(job["start_idx"])
    end_idx = int(job["end_idx"])
    seed = int(job["seed"])

    dsp = PlutoDspC()
    arr = _build_array(tier)

    # Exact trajectory & IMU arrays (world frame: +x = helmet boresight 142.20 deg TN, +y = left, +z = up)
    hdg_rad = math.radians(HDG_OPT_TN)
    sh, ch_ = math.sin(hdg_rad), math.cos(hdg_rad)

    ts = np.array([float(x["t_gps"]) for x in samps], dtype=np.float64)
    es = np.array([float(x["e_m"]) for x in samps], dtype=np.float64)
    ns = np.array([float(x["n_m"]) for x in samps], dtype=np.float64)
    galts = np.array([float(x["galt_m"]) for x in samps], dtype=np.float64)
    spds = np.array([float(x["spd_ms"]) for x in samps], dtype=np.float64)
    hs_raw = np.array([float(x["imu_h"]) for x in samps], dtype=np.float64)
    h_med = float(np.median(hs_raw))
    hs_rel = hs_raw - h_med
    ps = np.array([float(x["imu_p"]) for x in samps], dtype=np.float64)
    rs = np.array([float(x["imu_r"]) for x in samps], dtype=np.float64)

    x_fwds = es * sh + ns * ch_
    y_lefts = -es * ch_ + ns * sh

    if tier in ("sim_canonical", "sim_default"):
        h_rx = 1.75
        ground_eps_r = 12.0
        ground_roughness_m = 0.035
        nf_db = 5.0
        tx_ant_dbi = 2.0
        rx_ant_dbi = 14.0
        sys_loss_db = 4.5
        k_db = 7.0
        bank_deg = 25.0
        prop_dip_db = 1.5
        asymmetric_iso = (tier == "sim_default")
        rx_cls = VirtualPlutoSnrRx
        rx_extra = {}
    else:
        # sim_matched / sim_openfield: real site + measured PlutoSky R2 hardware parameters
        h_rx = 0.65
        ground_eps_r = 5.0
        ground_roughness_m = 0.004
        nf_db = 10.9
        tx_ant_dbi = 1.0
        rx_ant_dbi = 10.0   # C-port boresight reference (R=+0.1, L=+2.08 -> 12.1, U=+3.48 -> 13.5 dBi)
        sys_loss_db = 13.1  # 2.5 dB HMC7992+coax + 2.5 dB pol/tilt + 8.1 dB band-edge R1 VTX/system margin
        k_db = 18.0 if tier == "sim_openfield" else 10.0  # open road LOS vs cluttered suburban diffuse scatter
        bank_deg = 10.0 if tier == "sim_openfield" else 20.0
        prop_dip_db = 1.0 if tier == "sim_openfield" else 1.5
        asymmetric_iso = True
        rx_cls = MeasuredAd9363Rx
        rx_extra = {"noise_dbfs_at56": -39.5}

    z_rels = galts - h_rx

    def pos_fn(t_s: float) -> tuple[float, float, float]:
        t = float(t_s)
        return (
            float(np.interp(t, ts, x_fwds)),
            float(np.interp(t, ts, y_lefts)),
            float(np.interp(t, ts, z_rels)),
        )

    tx_power_dbm = 14.0 if pack_name == "pack1" else 34.0
    mean_spd = float(np.clip(np.median(spds[spds > 2.0]) if np.any(spds > 2.0) else 15.0, 5.0, 30.0))

    sig = RealIqReplay(DEFAULT_REAL_FPV, preload_s=1.0) if DEFAULT_REAL_FPV.exists() else PalFmSignal(realistic_pal=True, seed=seed)
    tgt = DroneTarget(
        name="fpv", kind="fpv", fc_mhz=5658.0, signal=sig, pos_fn=pos_fn,
        tx_power_dbm=tx_power_dbm, tx_ant_dbi=tx_ant_dbi, rx_ant_dbi=rx_ant_dbi,
        sys_loss_db=sys_loss_db, k_db=k_db, speed_mps=mean_spd,
        prop_dip_db=prop_dip_db, bank_deg=bank_deg,
    )

    pose = RecordedPoseTrack(ts, hs_rel, ps, rs)
    clock = SimClock(float(ts[warmup_idx]))

    rx = rx_cls(
        dsp, arr, pose, [tgt], clock,
        sweep_ants=("az0", "az1", "c"),
        gain=56,
        isolation_db=28.0,
        asymmetric_iso=asymmetric_iso,
        rf_bw_mhz=18.0,
        noise_figure_db=nf_db,
        geometric=True,
        ground_bounce=True,
        ground_eps_r=ground_eps_r,
        ground_roughness_m=ground_roughness_m,
        rx_height_m=h_rx,
        seed=seed,
        **rx_extra,
    )
    agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
    pipes = _eval_pipelines_init(tier, arr)

    n_samp = int(round(1.0e-3 * FS_HZ))  # 1 ms = 20,000 samples (matching Pi --lock-ms 1)
    batch_ants = ["az0", "c", "az1", "el"] * 3  # 12 captures (--el-every 1, 3 reps)
    half_burst_s = 0.5 * len(batch_ants) * 0.0031

    def _imu_read() -> dict[str, Any]:
        h_r, p_v, r_v = pose.at(clock.t_s)
        return dict(heading=h_r + h_med, pitch=p_v, roll=r_v, rate=0.0, ok=True)

    rows_out: list[dict[str, Any]] = []
    for i in range(warmup_idx, end_idx):
        x = samps[i]
        t_frame = float(ts[i])
        clock.t_s = max(0.0, t_frame - half_burst_s)
        g_used = int(rx.gain)
        reps_out = rx.lock_burst(
            batch_ants, "fpv", 5658.0, n_samp,
            nfft=512, imu_fn=_imu_read, fpv_offset_mhz=4.0,
        )
        pk_burst = float(max(r["peak"] for r in reps_out))
        agc.adjust(now=t_frame)
        snr_by, lvl_by = head_app.summarize_lock_burst(reps_out, fpv=True)

        h_mid = float(hs_raw[i])
        p_mid = float(ps[i])
        r_mid = float(rs[i])

        pipe_res = {
            pname: _step_pipeline(pobj, snr_by, lvl_by, h_mid, p_mid, r_mid, t_frame)
            for pname, pobj in pipes.items()
        }

        if i >= start_idx:
            # Ground truth using exact same formulas as analyze_field_20261206.py
            taz = float(head_app.wrap180((HDG_OPT_TN + float(hs_rel[i])) - float(x["brg_tn"])))
            el_galt_hor = math.degrees(math.atan2(float(x["galt_m"]), max(float(x["dist_m"]), 0.1)))
            el_galt_bore = el_galt_hor - p_mid

            rows_out.append(dict(
                idx=i,
                t_gps=_r(t_frame, 3),
                dist_m=_r(x["dist_m"], 2),
                galt_m=_r(x["galt_m"], 2),
                true_az=_r(taz, 2),
                true_el_galt_bore=_r(el_galt_bore, 2),
                gain=g_used,
                peak=_r(pk_burst, 4),
                snr_r=_r(snr_by["az0"], 2),
                snr_l=_r(snr_by["az1"], 2),
                snr_c=_r(snr_by["c"], 2),
                snr_u=_r(snr_by["el"], 2),
                snr_best=_r(max(snr_by.values()), 2),
                d_rc=_r(lvl_by["az0"] - lvl_by["c"], 2),
                d_lc=_r(lvl_by["az1"] - lvl_by["c"], 2),
                d_el=_r(lvl_by["el"] - lvl_by["c"], 2),
                pipes=pipe_res,
            ))

    return dict(pack_name=pack_name, tier=tier, start_idx=start_idx, end_idx=end_idx, rows=rows_out)


def _err_stats(est: np.ndarray, truth: np.ndarray) -> dict[str, Any]:
    if len(est) == 0:
        return dict(n=0)
    err = est - truth
    ae = np.abs(err)
    r_val = float(np.corrcoef(truth, est)[0, 1]) if len(est) >= 3 and np.std(truth) > 1e-6 and np.std(est) > 1e-6 else None
    return dict(
        n=int(len(est)),
        mae_deg=_r(float(np.mean(ae)), 2),
        med_abs_deg=_r(float(np.median(ae)), 2),
        p90_abs_deg=_r(float(np.percentile(ae, 90)), 2),
        rmse_deg=_r(float(np.sqrt(np.mean(err ** 2))), 2),
        bias_deg=_r(float(np.mean(err)), 2),
        r=_r(r_val, 4),
    )


def _summarize_track(rows: list[dict[str, Any]], pipe_key: str | None = None,
                     is_real_live: bool = False) -> dict[str, Any]:
    """Compute identical metrics for both Real and Simulated tracks."""
    norm_rows = []
    for r in rows:
        if pipe_key is not None:
            pr = r["pipes"][pipe_key]
            nr = dict(
                t_gps=r["t_gps"], dist_m=r["dist_m"], galt_m=r.get("galt_m"),
                true_az=r["true_az"], true_el=r["true_el_galt_bore"],
                snr_best=r["snr_best"], snr_c=r["snr_c"], snr_u=r["snr_u"],
                snr_r=r["snr_r"], snr_l=r["snr_l"],
                d_rc=r["d_rc"], d_lc=r["d_lc"], d_el=r["d_el"],
                gain=r["gain"], peak=r["peak"],
                angle=pr["angle"], shown_wt=pr["shown_wt"], shown_m3=pr["shown_m3"],
                el_deg=pr["el_deg"], el_wt=pr["el_wt"],
                res_db=pr["res_db"],
                locked=pr["locked"], coast=pr["coast"], acquiring=pr["acquiring"],
                sidelobe=pr["sidelobe"], overhead=pr["overhead"], weak=pr["weak"],
            )
        else:
            nr = dict(
                t_gps=r["t_gps"], dist_m=r["dist_m"], galt_m=r.get("galt_m"),
                true_az=r["true_az"], true_el=r["true_el_galt_bore"],
                snr_best=r["snr_best"], snr_c=r.get("snr_c"), snr_u=r.get("snr_u"),
                snr_r=r.get("snr_r"), snr_l=r.get("snr_l"),
                d_rc=r.get("d_rc"), d_lc=r.get("d_lc"), d_el=r.get("d_el"),
                gain=r.get("gain"), peak=r.get("peak"),
                angle=r["live_angle"] if is_real_live else r["angle"],
                shown_wt=r["live_shown"] if is_real_live else r["shown_wt"],
                shown_m3=r["shown_m3"],
                el_deg=r["live_el_deg"] if is_real_live else r["el_deg"],
                el_wt=r["live_el_shown"] if is_real_live else r["el_wt"],
                res_db=r["res_db"],
                locked=r["locked"], coast=r["coast"], acquiring=r["acquiring"],
                sidelobe=r["sidelobe"], overhead=r["overhead"], weak=r["weak"],
            )
        norm_rows.append(nr)

    def _subset(sub: list[dict[str, Any]]) -> dict[str, Any]:
        n = len(sub)
        if n == 0:
            return dict(n_total=0)
        lk = [x for x in sub if x["locked"] and x["shown_wt"] is not None]
        lk_raw = [x for x in sub if x["locked"] and x["angle"] is not None]
        lk_el = [x for x in sub if x["locked"] and x["el_wt"] is not None and x["el_deg"] is not None]
        lk_el_raw = [x for x in sub if x["locked"] and x["el_deg"] is not None]
        return dict(
            n_total=n,
            n_locked=len(lk),
            lock_pct=_r(100.0 * len(lk) / n, 1),
            sidelobe_pct=_r(100.0 * sum(1 for x in sub if x["sidelobe"]) / n, 1),
            overhead_pct=_r(100.0 * sum(1 for x in sub if x["overhead"]) / n, 1),
            acquiring_pct=_r(100.0 * sum(1 for x in sub if x["acquiring"]) / n, 1),
            weak_pct=_r(100.0 * sum(1 for x in sub if x["weak"]) / n, 1),
            az_wt=_err_stats(np.array([x["shown_wt"] for x in lk]), np.array([x["true_az"] for x in lk])),
            az_raw=_err_stats(np.array([x["angle"] for x in lk_raw]), np.array([x["true_az"] for x in lk_raw])),
            el_wt=_err_stats(np.array([x["el_wt"] for x in lk_el]), np.array([x["true_el"] for x in lk_el])),
            el_raw=_err_stats(np.array([x["el_deg"] for x in lk_el_raw]), np.array([x["true_el"] for x in lk_el_raw])),
            snr_best_med=_r(float(np.median([x["snr_best"] for x in sub])), 2),
            snr_best_p10=_r(float(np.percentile([x["snr_best"] for x in sub], 10)), 2),
            snr_best_p90=_r(float(np.percentile([x["snr_best"] for x in sub], 90)), 2),
        )

    front = [x for x in norm_rows if x["dist_m"] > 25.0 and x["snr_best"] >= 3.0 and abs(x["true_az"]) <= 45.0]
    far = [x for x in front if x["dist_m"] >= 600.0]
    rear = [x for x in norm_rows if x["dist_m"] > 25.0 and x["snr_best"] >= 3.0 and abs(x["true_az"]) >= 100.0]

    sectors = {}
    for lbl, lo, hi in [
        ("neg_25_to_neg_5", -25.0, -5.0),
        ("neg_5_to_pos_5", -5.0, 5.0),
        ("pos_5_to_pos_15", 5.0, 15.0),
        ("pos_15_to_pos_25", 15.0, 25.0),
    ]:
        sectors[lbl] = _subset([x for x in front if lo <= x["true_az"] < hi])

    # AutoGain & RF summary across entire flight
    gains = [int(x["gain"]) for x in norm_rows if x["gain"] is not None]
    gain_counts = {}
    for g in sorted(set(gains)):
        gain_counts[str(g)] = dict(n=gains.count(g), pct=_r(100.0 * gains.count(g) / max(len(gains), 1), 1))
    g_steps = [b - a for a, b in zip(gains, gains[1:]) if b != a]
    gain_toggles = sum(1 for a, b in zip(g_steps, g_steps[1:]) if a * b < 0)

    # Frame-to-frame d_rc / d_lc / d_el jitter on locked front frames
    dd_rc, dd_lc, dd_el = [], [], []
    for a, b in zip(front, front[1:]):
        if (b["t_gps"] - a["t_gps"]) < 0.12:
            if a["d_rc"] is not None and b["d_rc"] is not None:
                dd_rc.append(abs(b["d_rc"] - a["d_rc"]))
            if a["d_lc"] is not None and b["d_lc"] is not None:
                dd_lc.append(abs(b["d_lc"] - a["d_lc"]))
            if a["d_el"] is not None and b["d_el"] is not None:
                dd_el.append(abs(b["d_el"] - a["d_el"]))

    # Peak & 1,081 m SNR
    pks = [x["peak"] for x in norm_rows if x["peak"] is not None]
    max_d = max(x["dist_m"] for x in norm_rows)
    at_max = [x for x in norm_rows if x["dist_m"] >= max_d - 15.0]
    snr_at_max = float(np.median([x["snr_best"] for x in at_max])) if at_max else None

    # 2-ray road null crossings (Pack 2 windows)
    two_ray = {}
    for wlbl, t0, t1 in [("outbound_54_63s", 54.0, 63.0), ("inbound_110_116s", 110.0, 116.0)]:
        sub = [x for x in norm_rows if t0 <= x["t_gps"] <= t1 and x["snr_u"] is not None and x["snr_c"] is not None]
        if len(sub) >= 10:
            iu = int(np.argmin([x["snr_u"] for x in sub]))
            ic = int(np.argmin([x["snr_c"] for x in sub]))
            d_els = [x["d_el"] for x in sub if x["d_el"] is not None]
            two_ray[wlbl] = dict(
                u_null_t_s=_r(sub[iu]["t_gps"], 2),
                c_null_t_s=_r(sub[ic]["t_gps"], 2),
                dt_c_minus_u_s=_r(sub[ic]["t_gps"] - sub[iu]["t_gps"], 2),
                u_null_snr=_r(sub[iu]["snr_u"], 2),
                c_null_snr=_r(sub[ic]["snr_c"], 2),
                d_el_swing_db=_r(max(d_els) - min(d_els), 2) if d_els else None,
                n_overhead=int(sum(1 for x in sub if x["overhead"])),
            )

    # Empirical SNR@100m (Friis n=2.0 on front frames with |az|<=15 deg, raw max & C port)
    front_bore = [x for x in front if abs(x["true_az"]) <= 15.0 and x["dist_m"] >= 40.0]
    snr100_raw_g56 = [
        x["snr_best"] + 20.0 * math.log10(x["dist_m"] / 100.0)
        for x in front_bore if x["gain"] == 56
    ]
    snr100_all_raw = [
        x["snr_best"] + 20.0 * math.log10(x["dist_m"] / 100.0)
        for x in front_bore
    ]

    return dict(
        front=_subset(front),
        far_600_1081m=_subset(far),
        sectors=sectors,
        rear=dict(
            n_total=len(rear),
            n_false_lock=int(sum(1 for x in rear if x["locked"])),
            reject_pct=_r(100.0 * (1.0 - sum(1 for x in rear if x["locked"]) / max(len(rear), 1)), 1) if rear else None,
        ),
        autogain=dict(
            gain_occupancy=gain_counts,
            n_steps=len(g_steps),
            n_toggles=gain_toggles,
            peak_p50=_r(float(np.percentile(pks, 50)), 3) if pks else None,
            peak_p95=_r(float(np.percentile(pks, 95)), 3) if pks else None,
            peak_max=_r(float(np.max(pks)), 3) if pks else None,
            clip_pct=_r(100.0 * sum(1 for v in pks if v >= 0.98) / max(len(pks), 1), 2) if pks else None,
        ),
        link=dict(
            max_dist_m=_r(max_d, 1),
            snr_at_max_dist_db=_r(snr_at_max, 2),
            snr100_g56_med_db=_r(float(np.median(snr100_raw_g56)), 2) if snr100_raw_g56 else None,
            snr100_all_raw_med_db=_r(float(np.median(snr100_all_raw)), 2) if snr100_all_raw else None,
        ),
        jitter_db=dict(
            d_rc_p50=_r(float(np.percentile(dd_rc, 50)), 2) if dd_rc else None,
            d_rc_p90=_r(float(np.percentile(dd_rc, 90)), 2) if dd_rc else None,
            d_lc_p50=_r(float(np.percentile(dd_lc, 50)), 2) if dd_lc else None,
            d_lc_p90=_r(float(np.percentile(dd_lc, 90)), 2) if dd_lc else None,
            d_el_p50=_r(float(np.percentile(dd_el, 50)), 2) if dd_el else None,
            d_el_p90=_r(float(np.percentile(dd_el, 90)), 2) if dd_el else None,
        ),
        two_ray=two_ray,
    )


def _pair_correlation(real_samps: list[dict[str, Any]], sim_rows: list[dict[str, Any]],
                      pipe_key: str) -> dict[str, Any]:
    """Frame-by-frame agreement between Real field log and Simulated flight."""
    # Front frames (dist > 25m, |true_az| <= 45)
    snr_r, snr_s = [], []
    drc_r, drc_s = [], []
    dlc_r, dlc_s = [], []
    del_r, del_s = [], []
    az_r, az_s = [], []
    for xr, xs in zip(real_samps, sim_rows):
        if xr["dist_m"] <= 25.0 or abs(xs["true_az"]) > 45.0:
            continue
        sb_r = max(v for k in ("snr_r", "snr_l", "snr_c", "snr_u") if (v := xr[k]) is not None)
        snr_r.append(sb_r); snr_s.append(xs["snr_best"])
        if xr["d_rc"] is not None:
            drc_r.append(xr["d_rc"]); drc_s.append(xs["d_rc"])
        if xr["d_lc"] is not None:
            dlc_r.append(xr["d_lc"]); dlc_s.append(xs["d_lc"])
        if xr["d_el"] is not None and xs["d_el"] is not None:
            del_r.append(xr["d_el"]); del_s.append(xs["d_el"])
        pr = xs["pipes"][pipe_key]
        if xr["shown"] is not None and pr["shown_wt"] is not None:
            az_r.append(xr["shown"]); az_s.append(pr["shown_wt"])

    def _cmp(a, b):
        if len(a) < 3:
            return dict(n=len(a))
        aa, bb = np.asarray(a, float), np.asarray(b, float)
        diff = bb - aa
        r = float(np.corrcoef(aa, bb)[0, 1]) if np.std(aa) > 1e-6 and np.std(bb) > 1e-6 else None
        return dict(
            n=len(a),
            bias_sim_minus_real=_r(float(np.mean(diff)), 2),
            mae=_r(float(np.mean(np.abs(diff))), 2),
            rmse=_r(float(np.sqrt(np.mean(diff ** 2))), 2),
            r=_r(r, 4),
        )

    return dict(
        snr_best_db=_cmp(snr_r, snr_s),
        d_rc_db=_cmp(drc_r, drc_s),
        d_lc_db=_cmp(dlc_r, dlc_s),
        d_el_db=_cmp(del_r, del_s),
        shown_az_deg=_cmp(az_r, az_s),
    )


def _xcorr_lag_ms(rows: list[dict[str, Any]], pipe_key: str | None = None,
                  use_live: bool = False) -> dict[str, Any]:
    """Cross-correlation lag (ms) between estimated WT azimuth/elevation and GPS truth."""
    def _lag(t, ref, est):
        m = np.isfinite(ref) & np.isfinite(est)
        if np.sum(m) < 40:
            return None
        t0, t1 = float(t[m][0]), float(t[m][-1])
        tg = np.arange(t0, t1, 0.010)
        if len(tg) < 100:
            return None
        # Interpolate only inside contiguous locked regions
        r_g = np.interp(tg, t[m], ref[m])
        e_g = np.interp(tg, t[m], est[m])
        r_g -= np.mean(r_g); e_g -= np.mean(e_g)
        denom = float(np.linalg.norm(r_g) * np.linalg.norm(e_g))
        if denom < 1e-9:
            return None
        best_lag, best_c = 0, -2.0
        for lag_steps in range(-100, 101):  # -1000..+1000 ms in 10 ms steps
            if lag_steps >= 0:
                c = float(np.dot(r_g[:len(tg) - lag_steps], e_g[lag_steps:])) / denom
            else:
                c = float(np.dot(r_g[-lag_steps:], e_g[:len(tg) + lag_steps])) / denom
            if c > best_c:
                best_c = c
                best_lag = lag_steps * 10
        return dict(lag_ms=best_lag, peak_r=_r(best_c, 4))

    ts, taz, az_wt, az_raw, tel, el_wt = [], [], [], [], [], []
    for r in rows:
        if r["dist_m"] <= 25.0 or abs(r["true_az"]) > 45.0:
            continue
        ts.append(float(r["t_gps"]))
        taz.append(float(r["true_az"]))
        tel.append(float(r["true_el_galt_bore"]))
        if pipe_key is not None:
            pr = r["pipes"][pipe_key]
            az_wt.append(float(pr["shown_wt"]) if pr["shown_wt"] is not None else np.nan)
            az_raw.append(float(pr["angle"]) if pr["angle"] is not None else np.nan)
            el_wt.append(float(pr["el_wt"]) if pr["el_wt"] is not None else np.nan)
        else:
            az_wt.append(float(r["live_shown" if use_live else "shown_wt"]) if r["live_shown" if use_live else "shown_wt"] is not None else np.nan)
            az_raw.append(float(r["live_angle" if use_live else "angle"]) if r["live_angle" if use_live else "angle"] is not None else np.nan)
            el_wt.append(float(r["live_el_shown" if use_live else "el_wt"]) if r["live_el_shown" if use_live else "el_wt"] is not None else np.nan)
    ts = np.asarray(ts); taz = np.asarray(taz); tel = np.asarray(tel)
    az_wt = np.asarray(az_wt); az_raw = np.asarray(az_raw); el_wt = np.asarray(el_wt)
    return dict(
        az_wt_vs_truth=_lag(ts, taz, az_wt),
        az_raw_vs_truth=_lag(ts, taz, az_raw),
        az_wt_vs_raw=_lag(ts, az_raw, az_wt),
        el_wt_vs_truth=_lag(ts, tel, el_wt),
    )


def main() -> None:
    reuse_tracks = ("--reuse-tracks" in sys.argv)
    t_start = time.perf_counter()

    aligned = json.loads(ALIGNED_PATH.read_text())
    replayed = json.loads(REPLAY_PATH.read_text())

    tiers = ("sim_canonical", "sim_default", "sim_matched", "sim_openfield")
    n_workers = min(8, max(1, (os.cpu_count() or 4) - 4))
    CHUNK_DIR.mkdir(parents=True, exist_ok=True)

    if reuse_tracks and OUT_TRACKS.exists():
        print(f"Reusing saved simulated tracks from {OUT_TRACKS.name}...", flush=True)
        sim_tracks = json.loads(OUT_TRACKS.read_text())
        # Normalize true_el_galt_bore key if saved compactly
        for pk in ("pack1", "pack2"):
            for tier in tiers:
                for r in sim_tracks[pk][tier]:
                    if "true_el_galt_bore" not in r:
                        r["true_el_galt_bore"] = r["true_el"]
    else:
        # Ensure C DSP library is precompiled once in main process before spawning workers
        _ = PlutoDspC()
        jobs: list[dict[str, Any]] = []

        # Pack 1 (389 frames -> single chunk per tier, zero splitting needed)
        p1_samps = aligned["pack1"]["samples"]
        for t_i, tier in enumerate(tiers):
            jobs.append(dict(
                pack_name="pack1", tier=tier, samples=p1_samps,
                warmup_idx=0, start_idx=0, end_idx=len(p1_samps),
                seed=1001 + 37 * t_i,
            ))

        # Pack 2 (3,045 frames -> 10 parallel chunks per tier, each with ~4.0 s = 85-frame warm-up overlap)
        p2_samps = aligned["pack2"]["samples"]
        n_p2 = len(p2_samps)
        n_chunks = 10
        warmup_frames = 85  # ~4.1 s (>2x AutoGain RAISE_HOLD_S=2.0 s, >11x WorldTracker tau_el=0.35 s)
        bounds = np.linspace(0, n_p2, n_chunks + 1, dtype=int)
        for t_i, tier in enumerate(tiers):
            for c_i in range(n_chunks):
                s_idx = int(bounds[c_i])
                e_idx = int(bounds[c_i + 1])
                w_idx = max(0, s_idx - warmup_frames)
                jobs.append(dict(
                    pack_name="pack2", tier=tier, samples=p2_samps,
                    warmup_idx=w_idx, start_idx=s_idx, end_idx=e_idx,
                    seed=2001 + 100 * t_i + c_i,
                ))

        collected: dict[tuple[str, str], list[dict[str, Any]]] = {(pk, t): [] for pk in ("pack1", "pack2") for t in tiers}
        pending_jobs: list[dict[str, Any]] = []
        for j in jobs:
            ck_path = CHUNK_DIR / f"{j['pack_name']}_{j['tier']}_{j['start_idx']}_{j['end_idx']}.json"
            if ck_path.exists():
                res = json.loads(ck_path.read_text())
                collected[(res["pack_name"], res["tier"])].extend(res["rows"])
            else:
                pending_jobs.append(j)

        n_workers = min(max(len(pending_jobs), 1), n_workers)
        print(f"Sim chunks: {len(jobs) - len(pending_jobs)} cached, {len(pending_jobs)} to run across {n_workers} workers...", flush=True)

        done = len(jobs) - len(pending_jobs)
        if pending_jobs:
            with concurrent.futures.ProcessPoolExecutor(max_workers=n_workers) as ex:
                futs = [ex.submit(_run_chunk_worker, j) for j in pending_jobs]
                for fut in concurrent.futures.as_completed(futs):
                    res = fut.result()
                    ck_path = CHUNK_DIR / f"{res['pack_name']}_{res['tier']}_{res['start_idx']}_{res['end_idx']}.json"
                    ck_path.write_text(json.dumps(res))
                    collected[(res["pack_name"], res["tier"])].extend(res["rows"])
                    done += 1
                    if done % 5 == 0 or done == len(jobs):
                        print(f"  [{done:2d}/{len(jobs)}] elapsed {time.perf_counter() - t_start:.1f}s "
                              f"(finished {res['pack_name']} {res['tier']} [{res['start_idx']}:{res['end_idx']}])", flush=True)

        # Sort each track strictly by frame index and save IMMEDIATELY before post-processing!
        sim_tracks: dict[str, dict[str, list[dict[str, Any]]]] = {"pack1": {}, "pack2": {}}
        for pk in ("pack1", "pack2"):
            exp_n = len(aligned[pk]["samples"])
            for tier in tiers:
                rows = sorted(collected[(pk, tier)], key=lambda r: r["idx"])
                assert len(rows) == exp_n, f"{pk}/{tier}: got {len(rows)} != {exp_n}"
                sim_tracks[pk][tier] = rows

        compact_tracks = {}
        for pk in ("pack1", "pack2"):
            compact_tracks[pk] = {
                tier: [
                    dict(
                        t_gps=r["t_gps"], dist_m=r["dist_m"], galt_m=r["galt_m"],
                        true_az=r["true_az"], true_el=r["true_el_galt_bore"],
                        gain=r["gain"], peak=r["peak"],
                        snr_r=r["snr_r"], snr_l=r["snr_l"], snr_c=r["snr_c"], snr_u=r["snr_u"],
                        snr_best=r["snr_best"], d_rc=r["d_rc"], d_lc=r["d_lc"], d_el=r["d_el"],
                        pipes=r["pipes"],
                    )
                    for r in sim_tracks[pk][tier]
                ]
                for tier in tiers
            }
        OUT_TRACKS.write_text(json.dumps(compact_tracks))
        print(f"Saved checkpoint {OUT_TRACKS.name} at {time.perf_counter() - t_start:.1f}s", flush=True)

    # Build enriched real rows (merging raw RF fields from aligned_flights with replayed tracks)
    real_tracks: dict[str, dict[str, list[dict[str, Any]]]] = {"pack1": {}, "pack2": {}}
    for pk in ("pack1", "pack2"):
        samps = aligned[pk]["samples"]
        for cal_lbl, rkey in [("real_live_oldcal", "old_model"), ("real_replay_newcal", "new_field")]:
            rrows = replayed[pk][rkey]
            merged = []
            for x, rr in zip(samps, rrows):
                m = dict(rr)
                m["galt_m"] = x["galt_m"]
                m["snr_r"] = x["snr_r"]; m["snr_l"] = x["snr_l"]
                m["snr_c"] = x["snr_c"]; m["snr_u"] = x["snr_u"]
                m["d_rc"] = x["d_rc"]; m["d_lc"] = x["d_lc"]; m["d_el"] = x["d_el"]
                m["gain"] = x["gain"]; m["peak"] = x["peak"]
                merged.append(m)
            real_tracks[pk][cal_lbl] = merged

    # Compute comprehensive side-by-side summaries
    results: dict[str, Any] = dict(
        meta=dict(
            date="2026-12-06",
            hdg_opt_tn=HDG_OPT_TN,
            freq_mhz=5658.0,
            runtime_s=_r(time.perf_counter() - t_start, 1),
            n_workers=n_workers,
            signal_source=str(DEFAULT_REAL_FPV.name if DEFAULT_REAL_FPV.exists() else "PalFmSignal"),
        ),
        pack1={},
        pack2={},
    )

    for pk in ("pack1", "pack2"):
        samps = aligned[pk]["samples"]
        summary: dict[str, Any] = {}
        summary["real_live_oldcal"] = _summarize_track(real_tracks[pk]["real_live_oldcal"], is_real_live=True)
        summary["real_live_oldcal"]["xcorr"] = _xcorr_lag_ms(real_tracks[pk]["real_live_oldcal"], use_live=True)

        summary["real_replay_newcal"] = _summarize_track(real_tracks[pk]["real_replay_newcal"], is_real_live=False)
        summary["real_replay_newcal"]["xcorr"] = _xcorr_lag_ms(real_tracks[pk]["real_replay_newcal"], use_live=False)

        for tier, pkeys in [
            ("sim_canonical", ["old_cal"]),
            ("sim_default", ["old_cal", "sim_table_cal"]),
            ("sim_matched", ["old_cal", "new_cal"]),
            ("sim_openfield", ["old_cal", "new_cal"]),
        ]:
            rows = sim_tracks[pk][tier]
            for pkey in pkeys:
                lbl = f"{tier}__{pkey}"
                st = _summarize_track(rows, pipe_key=pkey)
                st["xcorr"] = _xcorr_lag_ms(rows, pipe_key=pkey)
                st["pair_vs_real"] = _pair_correlation(samps, rows, pipe_key=pkey)
                summary[lbl] = st
        results[pk] = summary

    OUT_RESULTS.write_text(json.dumps(results, indent=2))

    # Print crisp console comparison tables
    print(f"\nDone in {time.perf_counter() - t_start:.1f}s! Saved {OUT_RESULTS.name} and {OUT_TRACKS.name}")
    for pk in ("pack1", "pack2"):
        print(f"\n==================== {pk.upper()} (front: dist>25m, |az|<=45 deg) ====================")
        hdr = f"{'Config':28s} | {'Lock%':>5s} {'SIDE%':>5s} {'UP%':>4s} | {'AzMAE':>5s} {'AzP90':>5s} {'AzR':>6s} | {'ElMAE':>5s} {'ElBias':>6s} | {'SNR100':>6s} {'@MaxD':>5s} | {'RearRej':>7s}"
        print(hdr)
        print("-" * len(hdr))
        for lbl, st in results[pk].items():
            f = st["front"]
            az = f.get("az_wt", {})
            el = f.get("el_wt", {})
            lk = st["link"]
            rr = st["rear"]
            def _fmt(v, w=5, d=1, sign=False):
                if v is None:
                    return f"{'--':>{w}s}"
                fmt = f"{v:+{w}.{d}f}" if sign else f"{v:{w}.{d}f}"
                return fmt
            print(
                f"{lbl:28s} | {_fmt(f.get('lock_pct'),5,1)} {_fmt(f.get('sidelobe_pct'),5,1)} {_fmt(f.get('overhead_pct'),4,1)} | "
                f"{_fmt(az.get('mae_deg'),5,2)} {_fmt(az.get('p90_abs_deg'),5,2)} {_fmt(az.get('r'),6,3)} | "
                f"{_fmt(el.get('mae_deg'),5,2)} {_fmt(el.get('bias_deg'),6,2,True)} | "
                f"{_fmt(lk.get('snr100_all_raw_med_db'),6,1)} {_fmt(lk.get('snr_at_max_dist_db'),5,1)} | "
                f"{_fmt(rr.get('reject_pct'),6,1)}%"
            )


if __name__ == "__main__":
    main()
