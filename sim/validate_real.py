#!/usr/bin/env python3
"""Sim-to-Real Validation Scorecard (`python3 -m sim.validate_real`).

Loads real 26 Nov 2026 field logs (`logs/head_scan_20261126_1314/1324/1335.jsonl`),
real indoor upside-down room calibration (`cal/head_grid_20261126_0921.json`), and real IQ
captures (`E3_500mW_2m_rotA.cs8`, `a8_ref/raw_first4.npz`, `false_fpv_2026-11-25/raw_first4.npz`),
runs matched simulated scenarios, and prints a side-by-side Sim vs Real comparison table:
  1. 0.5 ms intra-capture block SNR spread (p50 / p90 / p99, dB)
  2. Consecutive |d(dDB)| distribution (stationary vs moving, p50 / p90, dB)
  3. Blind band-scan residual excess (%) & Pluto internal spur false-hump count
  4. 1.5 m room cal grid vs `cal/head_grid_20261126_0921.json` azimuth slope & elevation residual
  5. Real Pluto NPZ steady() separation (A8 vs burst clutter)
  6. 6 Dec 2026 4-antenna GPS-grounded field benchmark (`experiments/field_2026-12-06/aligned_flights.json`):
     2-ray road null timing & swing, open-field consecutive |Δd_rc/lc/el| jitter & SNR@100m,
     and PlutoSky R2 bare-AD9363 gain-step SNR drop
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

import band_scan as bs
import df_live
import head_app
from sim.antennas import MaplePatch2D, field_helmet_20261206_array, inverted_t_array, legacy_3ant_array
from sim.dsp_bridge import CMD_FPV, CMD_SPEC, PlutoDspC
from sim.frontend import CHANNEL_PRESETS, FlightChannel, GeometricChannel, quantize_pluto_i16
from sim.room_cal import RoomCalConfig, run_real_head_app_cal, simulate_room_cal
from sim.signals import (
    DEFAULT_REAL_A8,
    DEFAULT_REAL_CLUTTER,
    DEFAULT_REAL_FPV,
    DEFAULT_REAL_FPV_ROT,
    FS_HZ,
    PalFmSignal,
    RealIqReplay,
    cw_tone,
)
from sim.virtual_rx import DEFAULT_PLUTO_SPURS, VirtualPlutoSnrRx
from sim.world import PLUTOSKY_R2_5658_LINK, DroneTarget, HelmetPose, SimClock

DEFAULT_FIELD_LOGS: tuple[Path, ...] = (
    ROOT / "logs" / "head_scan_20261126_1314.jsonl",
    ROOT / "logs" / "head_scan_20261126_1324.jsonl",
    ROOT / "logs" / "head_scan_20261126_1335.jsonl",
)
DEFAULT_REAL_GRID = ROOT / "cal" / "head_grid_20261126_0921.json"
DEFAULT_FIELD_20261206 = ROOT / "experiments" / "field_2026-12-06" / "aligned_flights.json"


def _pcts(vals: list[float], qs=(50, 90, 99)) -> dict[str, float]:
    if not vals:
        return {f"p{q}": float("nan") for q in qs}
    arr = np.asarray(vals, dtype=np.float64)
    return {f"p{q}": float(np.percentile(arr, q)) for q in qs}


def _cal_grid_summary(pts: list[dict], cfg: RoomCalConfig | None = None, **cal_kw) -> dict:
    """Extract azimuth slope, monotonic span, elevation slope/linear RMS residual, and tilt sag."""
    _, cal_el, cal2, meta = run_real_head_app_cal(pts, cfg=cfg, quiet=True, **cal_kw)
    az_slope = float("nan")
    az_span = float("nan")
    if cal2 is not None:
        ang, ddb = np.asarray(cal2[0], float), np.asarray(cal2[1], float)
        o = np.argsort(ang)
        ang, ddb = ang[o], ddb[o]
        az_span = float(ang[-1] - ang[0])
        m = np.abs(ang) <= 20.0
        if np.sum(m) >= 3:
            az_slope = float(np.polyfit(ang[m], ddb[m], 1)[0])

    el_slope = float("nan")
    el_lin_rms = float("nan")
    el_doc = meta.get("el_doc")
    if el_doc and len(el_doc.get("angle_deg", [])) >= 2:
        ea = np.asarray(el_doc["angle_deg"], float)
        ed = np.asarray(el_doc["delta_db"], float)
        p_lin = np.polyfit(ea, ed, 1)
        el_slope = float(p_lin[0])
        el_lin_rms = float(np.sqrt(np.mean((ed - np.polyval(p_lin, ea)) ** 2)))

    tilts = sorted({float(p["tilt"]) for p in pts})
    sags = []
    for tl in tilts:
        ps = [float(p["pitch"]) for p in pts if float(p["tilt"]) == tl and p.get("pitch") is not None]
        if ps:
            sags.append(abs(float(np.median(ps)) - tl))
    max_sag = float(max(sags)) if sags else 0.0

    return dict(
        az_slope_db_per_deg=az_slope,
        az_span_deg=az_span,
        el_slope_db_per_deg=el_slope,
        el_lin_rms_db=el_lin_rms,
        max_tilt_sag_deg=max_sag,
        chosen_row=meta.get("chosen_row"),
        chosen_tilt=meta.get("chosen_tilt"),
        el_monotonic=cal_el is not None,
    )


def load_real_field_logs(log_paths: tuple[Path, ...] | list[Path] = DEFAULT_FIELD_LOGS) -> dict:
    """Aggregate Sim-to-Real metrics from the real 26 Nov 2026 field logs."""
    block_spreads: list[float] = []
    ddb_stat: list[float] = []
    ddb_move: list[float] = []
    resids_pct: list[float] = []
    spur_humps_per_sweep: list[int] = []
    listed_false_per_sweep: list[int] = []
    loaded_files: list[str] = []

    for path in log_paths:
        p = Path(path)
        if not p.exists():
            continue
        loaded_files.append(p.name)
        prev_ddb = None
        prev_t = None
        with p.open("r", encoding="utf-8") as fh:
            for line in fh:
                line = line.strip()
                if not line:
                    continue
                r = json.loads(line)
                m = r.get("mode")
                if m == "scan_sweep":
                    resids_pct.append(float(r.get("residual_pct", 0.0)))
                    srcs = r.get("sources") or []
                    weak_fpvs = [
                        s for s in srcs
                        if s.get("kind") == "fpv" and float(s.get("band_snr", 99.0)) < 3.0
                    ]
                    spur_humps_per_sweep.append(len(weak_fpvs))
                    listed = r.get("listed") or []
                    # Real field tests had A8 (5725) or R1 (5658) active; weak spurs never enter listed
                    bad_listed = [q for q in listed if q.get("kind") == "fpv" and float(q.get("level", 99.0)) < 3.0]
                    listed_false_per_sweep.append(len(bad_listed))
                elif m == "scan_lock":
                    cap = r.get("cap")
                    if isinstance(cap, dict) and "blocks" in cap and float(cap.get("snr", -99.0)) >= 8.0:
                        bl = cap["blocks"]
                        if len(bl) >= 4:
                            block_spreads.append(float(max(bl) - min(bl)))
                    if (not r.get("wait")) and (not r.get("weak")) and r.get("ant") in ("az0", "az1") and r.get("ddb") is not None:
                        ddb = float(r["ddb"])
                        t = float(r["t"])
                        imu = r.get("imu") or {}
                        rate = abs(float(imu.get("rate") or 0.0))
                        if prev_ddb is not None and (t - prev_t) < 0.8:
                            dd = abs(ddb - prev_ddb)
                            if rate < 5.0:
                                ddb_stat.append(dd)
                            else:
                                ddb_move.append(dd)
                        prev_ddb, prev_t = ddb, t
                    elif r.get("weak"):
                        prev_ddb = None

    return dict(
        files=loaded_files,
        n_blocks=len(block_spreads),
        block_spread=_pcts(block_spreads, (50, 90, 99)),
        n_ddb_stat=len(ddb_stat),
        ddb_stat=_pcts(ddb_stat, (50, 90)),
        n_ddb_move=len(ddb_move),
        ddb_move=_pcts(ddb_move, (50, 90)),
        n_sweeps=len(resids_pct),
        resid_pct=_pcts(resids_pct, (50, 90)),
        spur_humps_mean=float(np.mean(spur_humps_per_sweep)) if spur_humps_per_sweep else float("nan"),
        spur_humps_max=int(max(spur_humps_per_sweep)) if spur_humps_per_sweep else 0,
        listed_false_mean=float(np.mean(listed_false_per_sweep)) if listed_false_per_sweep else float("nan"),
    )


def load_real_room_cal(grid_path: Path = DEFAULT_REAL_GRID) -> dict | None:
    """Analyze the real 26 Nov indoor upside-down cal grid using exact `head_app` curve builders."""
    p = Path(grid_path)
    if not p.exists():
        return None
    g = json.loads(p.read_text())
    s = _cal_grid_summary(
        g["points"],
        src_az=float(g["src_az"]),
        src_dist=float(g["src_dist"]),
        src_dh=float(g["src_dh"]),
        upside_down=bool(g.get("upside_down", False)),
        fc=float(g.get("fc", 5725.0)),
        tone=float(g.get("tone", 0.25)),
        gain=int(g.get("gain", 40)),
        el_az=10.0,
    )
    s["file"] = p.name
    s["src_dist_m"] = float(g["src_dist"])
    return s


def run_real_npz_steady_check(dsp: PlutoDspC) -> dict:
    """Validate real Pluto A8 FPV vs real room burst clutter `.npz` captures through C `CMD_SPEC`."""
    out: dict = dict(a8_present=DEFAULT_REAL_A8.exists(), clutter_present=DEFAULT_REAL_CLUTTER.exists())
    if DEFAULT_REAL_A8.exists():
        z = np.load(DEFAULT_REAL_A8)
        st_vals, sp_vals = [], []
        for k in z.files:
            iq = z[k]
            rep = dsp.run(iq, CMD_SPEC, nfft=512)
            st_vals.append(float(rep["contrast"]))
            xc = (iq[:120000, 0].astype(np.float32) + 1j * iq[:120000, 1].astype(np.float32)) / 2048.0
            _, blks, _ = df_live.band_detail(xc, FS_HZ, nblk=12)
            sp_vals.append(float(max(blks) - min(blks)))
        out["a8_steady_med"] = float(np.median(st_vals))
        out["a8_spread_p50"] = float(np.percentile(sp_vals, 50))
        out["a8_spread_p90"] = float(np.percentile(sp_vals, 90))
    if DEFAULT_REAL_CLUTTER.exists():
        z = np.load(DEFAULT_REAL_CLUTTER)
        burst_st = []
        for k in z.files:
            if k.startswith("f5725"):
                continue  # skip the A8 reference inside the clutter file
            rep = dsp.run(z[k], CMD_SPEC, nfft=512)
            burst_st.append(float(rep["contrast"]))
        out["clutter_steady_med"] = float(np.median(burst_st)) if burst_st else float("nan")
        out["clutter_steady_max"] = float(np.max(burst_st)) if burst_st else float("nan")
    return out


def run_sim_block_spread(dsp: PlutoDspC, n_caps: int = 36) -> dict:
    """Simulate 6 ms (12 x 0.5 ms block) FPV captures matching 26 Nov open-field A8 walk tests.

    Combines realistic PAL FM scene/VSYNC variation, real `E3_500mW_2m_rotA.cs8` IQ (if present),
    and mild open-field walking Rician fading (`k_db=11`, `speed_mps=3.5`) across 0.5 ms sub-blocks.
    """
    rng = np.random.default_rng(601)
    n_samp = 120_000   # 6 ms at 20 MS/s -> 12 blocks of 0.5 ms
    sub_n = n_samp // 12
    f_mhz = np.abs(np.fft.fftfreq(n_samp, 1.0 / FS_HZ)) / 1e6
    H_lpf = (1.0 / np.sqrt(1.0 + (f_mhz / 9.0) ** 6)).astype(np.float32)
    H_n = np.sqrt(0.85 * H_lpf * H_lpf + 0.15).astype(np.float32)

    sig_pal = PalFmSignal(realistic_pal=True, vtx_ripple_db=1.0, seed=602)
    sig_rot = RealIqReplay(DEFAULT_REAL_FPV_ROT, preload_s=1.5) if DEFAULT_REAL_FPV_ROT.exists() else None
    ch = FlightChannel(k_db=11.0, speed_mps=3.5, prop_dip_db=0.0, bank_deg=8.0, seed=603)

    def _measure_sig(sig, n_run: int) -> list[float]:
        spreads = []
        for i in range(n_run):
            t0 = 0.05 + i * 0.053
            x = sig.sample(t0, n_samp, lo_offset_mhz=0.0)
            # Apply intra-capture time-varying channel envelope across 12 x 0.5 ms blocks
            env = np.empty(n_samp, dtype=np.complex64)
            for b in range(12):
                tb = t0 + (b + 0.5) * 0.5e-3
                env[b * sub_n:(b + 1) * sub_n] = np.complex64(ch.complex_gain(tb, "az0", off_axis_deg=10.0))
            snr_db = 22.0 + float(rng.uniform(-4.0, 5.0))
            amp = np.float32(10.0 ** ((snr_db - 3.4) / 20.0))
            y = amp * env * x
            y = np.fft.ifft(np.fft.fft(y) * H_lpf).astype(np.complex64)
            noise = (rng.standard_normal(n_samp) + 1j * rng.standard_normal(n_samp)).astype(np.complex64) / np.float32(math.sqrt(2.0))
            noise = np.fft.ifft(np.fft.fft(noise) * H_n).astype(np.complex64)
            iq = quantize_pluto_i16(y + noise, noise_dbfs=-38.0)
            xc = (iq[:, 0].astype(np.float32) + 1j * iq[:, 1].astype(np.float32)) / 2048.0
            _, blks, _ = df_live.band_detail(xc, FS_HZ, nblk=12)
            spreads.append(float(max(blks) - min(blks)))
        return spreads

    pal_spreads = _measure_sig(sig_pal, n_caps)
    rot_spreads = _measure_sig(sig_rot, min(24, n_caps)) if sig_rot is not None else []
    combined = pal_spreads + rot_spreads
    return dict(
        pal=_pcts(pal_spreads, (50, 90, 99)),
        rotA=_pcts(rot_spreads, (50, 90, 99)) if rot_spreads else None,
        combined=_pcts(combined, (50, 90, 99)),
        used_rotA=sig_rot is not None,
    )


def run_sim_ddb_steps(dsp: PlutoDspC) -> dict:
    """Matched 3-antenna helmet zero-IF 6 ms lock (26 Nov field walk): alternating 0.16 s single-ant updates."""
    pat = MaplePatch2D.canonical()
    arr = legacy_3ant_array(splay_deg=18.0, el_tilt_deg=20.0, pattern=pat)
    sig = RealIqReplay(DEFAULT_REAL_FPV_ROT, preload_s=1.5) if DEFAULT_REAL_FPV_ROT.exists() else PalFmSignal(realistic_pal=True, seed=611)

    def _run_case(moving: bool, n_steps: int, seed: int) -> list[float]:
        pose = HelmetPose(heading_deg=0.0, pitch_deg=2.0, exact_3d=True)
        clock = SimClock(0.1)
        tgt = DroneTarget(
            "fpv", "fpv", 5725.0, sig,
            lambda t: (220.0 + 1.2 * t, 6.0 * math.sin(0.25 * t), 15.0),
            tx_power_dbm=20.0, k_db=11.0, speed_mps=3.0, prop_dip_db=0.0, bank_deg=8.0,
        )
        rx = VirtualPlutoSnrRx(
            dsp, arr, pose, [tgt], clock, sweep_ants=("az0", "az1"),
            isolation_db=25.0, geometric=True, ground_bounce=True, gain=56, seed=seed,
        )
        out: list[float] = []
        pn: dict[str, tuple[float, float]] = {}
        prev_ddb: float | None = None
        n_samp = 120_000  # 6 ms zero-IF capture matching 26 Nov --lock-ms 6
        ants = ("az0", "az1")
        for i in range(n_steps):
            ant = ants[i % 2]
            t_cap = clock.t_s
            if moving:
                # Head turning at ~15-20 deg/s across alternating 0.16 s single-antenna updates
                pose.heading_deg = 16.0 * math.sin(1.2 * t_cap)
                rate = abs(16.0 * 1.2 * math.cos(1.2 * t_cap))
            else:
                rate = 0.0
            r = rx._capture_slot(ant, 5725.0, n_samp, CMD_FPV, 512, slot_dur_s=0.16)
            pn[ant] = (10.0 ** (float(r["band_db"]) / 10.0), 10.0 ** (float(r["noise_db"]) / 10.0))
            if "az0" in pn and "az1" in pn:
                bp = df_live.band_pair(pn["az0"], pn["az1"])
                if max(bp["snr1"], bp["snr2"]) >= 6.0:
                    ddb = float(bp["ddb"])
                    if prev_ddb is not None:
                        dd = abs(ddb - prev_ddb)
                        if (not moving and rate < 5.0) or (moving and rate >= 5.0):
                            out.append(dd)
                    prev_ddb = ddb
                else:
                    prev_ddb = None
        return out

    stat_d = _run_case(moving=False, n_steps=70, seed=612)
    move_d = _run_case(moving=True, n_steps=90, seed=613)
    return dict(
        stat=_pcts(stat_d, (50, 90)),
        move=_pcts(move_d, (50, 90)),
        n_stat=len(stat_d),
        n_move=len(move_d),
    )


def run_sim_band_scan(dsp: PlutoDspC, n_sweeps: int = 2) -> dict:
    """Matched 18-step 5.64-5.93 GHz band scan with Pluto 40 MHz XO spurs + A8 FPV at 5725 MHz."""
    pat = MaplePatch2D.from_measured()
    arr = legacy_3ant_array(splay_deg=20.0, el_tilt_deg=20.0, pattern=pat)
    pose = HelmetPose(exact_3d=True)
    clock = SimClock(0.0)
    if DEFAULT_REAL_A8.exists():
        sig = RealIqReplay(DEFAULT_REAL_A8, preload_s=1.0)
    else:
        sig = PalFmSignal(realistic_pal=True, seed=621)
    tgt = DroneTarget(
        "a8", "fpv", 5725.0, sig, lambda t: (220.0, 15.0, 20.0),
        tx_power_dbm=18.0, k_db=8.0, speed_mps=10.0,
    )
    rx = VirtualPlutoSnrRx(
        dsp, arr, pose, [tgt], clock, sweep_ants=("az0", "az1"),
        isolation_db=25.0, geometric=True, ground_bounce=False,
        iq_image_dbc=-30.0, pluto_spurs=DEFAULT_PLUTO_SPURS, lo_tilt_db=0.15,
        gain=56, seed=622,
    )
    sa = argparse.Namespace(
        gain=56, fs=FS_HZ, rfbw=18e6, n=rx.n_sweep, settle=0.0,
        start=5640.0, step=16.0, thr=0.03, peaky=2.5, cp_thr=5.0, max_src=8, fc=None,
    )
    steps = sa.start + sa.step / 2.0 + sa.step * np.arange(int(math.ceil((5925.0 - sa.start) / sa.step)))
    bins = bs.Bins(sa.step / 2.0)

    resids_pct = []
    spurs_after_fix = []
    spurs_before_fix = []
    listed_false = []

    for _ in range(n_sweeps):
        P = [rx.sweep_step(float(fc), bins) for fc in steps]
        f, s, floor, e1, e, _ = bs.analyse(np.array(P), steps, bins)
        found, resid = bs.find(rx, sa, f, s, e1, e, floor, bins)
        resids_pct.append(100.0 * float(resid))

        # Count raw CW spur humps that existed in spectrum before is_cw_spur() rejection
        s_tmp = s.copy()
        n_cw = 0
        for _ in range(24):
            idx = int(np.argmax(s_tmp))
            if s_tmp[idx] < sa.thr:
                break
            c0, w = bs.hump(f, s_tmp, idx)
            h = float(s_tmp[idx])
            if w < 3.0:
                s_tmp[np.abs(f - c0) < 2.0] = -1
                continue
            near = np.abs(f - c0) < 5.0
            peaky = float(e1[near].max() / max(e[near].mean(), 1e-9))
            if w < 10.0 and peaky > sa.peaky and peaky > bs.SPUR_PEAKY and h < bs.SPUR_MAX_EXCESS and bs.is_cw_spur(f, e, near):
                n_cw += 1
                ii = np.flatnonzero(near)
                fpk = f[ii[int(np.argmax(e[ii]))]]
                s_tmp[np.abs(f - fpk) < 3.0] = -1
            else:
                s_tmp[np.abs(f - c0) < 10.0] = -1
        spurs_before_fix.append(n_cw)

        weak_fpv = [q for q in found if q["kind"] == "fpv" and float(q.get("band_snr", 99.0)) < 3.0]
        spurs_after_fix.append(len(weak_fpv))
        bad_listed = [
            q for q in found
            if q["kind"] == "fpv" and float(q.get("band_snr", -99.0)) >= 6.0 and abs(float(q["mhz"]) - 5725.0) > 4.0
        ]
        listed_false.append(len(bad_listed))

    return dict(
        resid_pct=_pcts(resids_pct, (50, 90)),
        spur_humps_before_fix=float(np.mean(spurs_before_fix)),
        spur_humps_after_fix=float(np.mean(spurs_after_fix)),
        listed_false_mean=float(np.mean(listed_false)),
        n_sweeps=n_sweeps,
    )


def run_sim_room_cal() -> dict:
    """Simulate reflective room upside-down cal (3-ant matched at 1.0 m + 4-ant Inverted-T at 1.5 m)."""
    arr3 = legacy_3ant_array(splay_deg=18.0, el_tilt_deg=20.0, pattern=MaplePatch2D.canonical())
    cfg3 = RoomCalConfig(
        src_dist_m=1.0, src_dh_m=0.07, upside_down=True,
        tilts=(0.0, 5.0, 10.0, 15.0, 20.0, 25.0),
        pan_span=60.0, pan_step=2.0, fc_mhz=5725.0,
        room_refl_db=-16.0, isolation_db=25.0, asymmetric_iso=False,
        tilt_sag_deg=-5.0, tilt_scale=1.18, tilt_backlash_deg=0.8,
        snr_noise_db=0.45, seed=631,
    )
    pts3, sim3 = simulate_room_cal(arr3, cfg3)
    sum3 = _cal_grid_summary(pts3, cfg=cfg3)
    sum3["near_field_parallax_deg"] = sim3["near_field_parallax_deg"]
    sum3["lever_arm_swing_db"] = sim3["lever_arm_swing_db"]

    arr4 = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.from_measured())
    cfg4 = RoomCalConfig(src_dist_m=1.5, room_refl_db=-16.0, seed=632)
    pts4, sim4 = simulate_room_cal(arr4, cfg4)
    sum4 = _cal_grid_summary(pts4, cfg=cfg4)
    sum4["near_field_parallax_deg"] = sim4["near_field_parallax_deg"]
    sum4["lever_arm_swing_db"] = sim4["lever_arm_swing_db"]

    return dict(sim_3ant_1p5m=sum3, sim_4ant_1p5m=sum4)


class _RecordedPose(HelmetPose):
    """HelmetPose interpolated directly from recorded Pack 2 BMI160 (heading, pitch, roll) samples."""

    def __init__(self, ts: np.ndarray, hs: np.ndarray, ps: np.ndarray, rs: np.ndarray):
        super().__init__(
            heading_deg=0.0,
            pitch_deg=float(np.median(ps)),
            roll_deg=float(np.median(rs)),
            exact_3d=True,
        )
        self._ts = ts
        self._hs = hs
        self._ps = ps
        self._rs = rs

    def at(self, t_s: float) -> tuple[float, float, float]:
        t = float(t_s)
        return (
            float(np.interp(t, self._ts, self._hs)),
            float(np.interp(t, self._ts, self._ps)),
            float(np.interp(t, self._ts, self._rs)),
        )


def run_field_20261206_check(dsp: PlutoDspC, aligned_path: Path = DEFAULT_FIELD_20261206) -> dict:
    """Check 6: 6 Dec 2026 4-antenna GPS-grounded field benchmark (Pack 2 vs matched sim/).

    Compares:
      - (6a) 2-ray road null crossings (`outbound 54-63s` & `inbound 110-116s`: U/C null times, dt=C-U, d_el swing)
      - (6b) Open-field consecutive |Δd_rc|, |Δd_lc|, |Δd_el| jitter (p50/p90) & SNR@100m at g=56 (60-burst slice)
      - (6c) PlutoSky R2 bare-AD9363 gain-step SNR drop (56->46, 46->36, 56->62 dB) vs measured hardware
    """
    arr = field_helmet_20261206_array(freq_band="r1_5658")

    # (6c) AD9363 gain-step SNR drop vs measured 6 Dec hardware (52 in-flight transitions + bench logs/snr_test.jsonl)
    class _CwInBand:
        half_bw_mhz = 0.0

        def sample(self, t0_s: float, n_samples: int, lo_offset_mhz: float = 0.0) -> np.ndarray:
            return cw_tone(n_samples, -lo_offset_mhz)

    tgt_g = DroneTarget(
        "cw_gstep", "fpv", 5658.0, _CwInBand(), lambda t: (220.0, 0.0, 10.0),
        tx_power_dbm=34.0, k_db=50.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0,
        **PLUTOSKY_R2_5658_LINK,
    )
    snrs_g: dict[int, float] = {}
    bands_g: dict[int, float] = {}
    for g in (62, 56, 46, 36):
        rx_g = VirtualPlutoSnrRx(
            dsp, arr, HelmetPose(exact_3d=True), [tgt_g], SimClock(0.1),
            isolation_db=99.0, hw_profile="plutosky_r2", geometric=True,
            ground_bounce=False, gain=g, dc_lsb=0.0j, seed=649,
        )
        reps_g = [rx_g.lock_burst(["c"], "fpv", 5658.0, 20_000, nfft=512, fpv_offset_mhz=4.0)[0] for _ in range(8)]
        snrs_g[g] = float(np.median([r["snr_db"] for r in reps_g]))
        bands_g[g] = float(np.median([r["band_db"] for r in reps_g]))

    gain_step = dict(
        real=dict(d_56_46=-4.26, d_46_36=-4.36, d_56_62=+3.57),
        sim=dict(
            d_56_46=snrs_g[46] - snrs_g[56],
            d_46_36=snrs_g[36] - snrs_g[46],
            d_56_62=snrs_g[62] - snrs_g[56],
            d_band_56_46=bands_g[46] - bands_g[56],
            d_band_46_36=bands_g[36] - bands_g[46],
            d_band_56_62=bands_g[62] - bands_g[56],
        ),
    )

    p = Path(aligned_path)
    if not p.exists():
        return dict(present=False, file=None, two_ray=None, openfield=None, gain_step=gain_step)

    aligned = json.loads(p.read_text())
    samps = aligned["pack2"]["samples"]

    # Pack 2 boresight heading (deg TN, fitted jointly across 4 antennas on 6 Dec 2026)
    hdg_opt_tn = 142.20
    sh, ch_ = math.sin(math.radians(hdg_opt_tn)), math.cos(math.radians(hdg_opt_tn))
    ts = np.array([float(x["t_gps"]) for x in samps], dtype=np.float64)
    es = np.array([float(x["e_m"]) for x in samps], dtype=np.float64)
    ns = np.array([float(x["n_m"]) for x in samps], dtype=np.float64)
    galts = np.array([float(x["galt_m"]) for x in samps], dtype=np.float64)
    hs_raw = np.array([float(x["imu_h"]) for x in samps], dtype=np.float64)
    h_med = float(np.median(hs_raw))
    hs_rel = hs_raw - h_med
    ps = np.array([float(x["imu_p"]) for x in samps], dtype=np.float64)
    rs = np.array([float(x["imu_r"]) for x in samps], dtype=np.float64)
    x_fwds = es * sh + ns * ch_
    y_lefts = -es * ch_ + ns * sh

    h_rx = CHANNEL_PRESETS["open_field_road_tripod"]["rx_height_m"]
    z_rels = galts - h_rx

    def pos_fn(t_s: float) -> tuple[float, float, float]:
        t = float(t_s)
        return (
            float(np.interp(t, ts, x_fwds)),
            float(np.interp(t, ts, y_lefts)),
            float(np.interp(t, ts, z_rels)),
        )

    pose = _RecordedPose(ts, hs_rel, ps, rs)
    sig = (
        RealIqReplay(DEFAULT_REAL_FPV, preload_s=1.0)
        if DEFAULT_REAL_FPV.exists()
        else PalFmSignal(realistic_pal=True, seed=640)
    )
    tgt = DroneTarget(
        "fpv_p2", "fpv", 5658.0, sig, pos_fn,
        tx_power_dbm=34.0, speed_mps=15.0, **PLUTOSKY_R2_5658_LINK,
    )

    # (6a) 2-ray road null crossings (outbound 54-63s & inbound 110-116s)
    ch_geo = GeometricChannel.from_preset("open_field_road_tripod", speed_mps=15.0, seed=641)
    clk_a = SimClock(54.0)
    rx_a = VirtualPlutoSnrRx(
        dsp, arr, pose, [tgt], clk_a,
        isolation_db=28.0, asymmetric_iso=True,
        hw_profile="plutosky_r2", channel_preset="open_field_road_tripod",
        gain=56, seed=641,
    )
    two_ray: dict[str, dict] = {}
    for wlbl, t0, t1, d0, d1 in (
        ("outbound_54_63s", 54.0, 63.0, 56.5, 60.2),
        ("inbound_110_116s", 110.0, 116.0, 111.3, 114.2),
    ):
        sub = [x for x in samps if t0 <= float(x["t_gps"]) <= t1 and x["snr_u"] is not None and x["snr_c"] is not None]
        if len(sub) < 10:
            continue
        # Real crossing stats
        iu_r = int(np.argmin([float(x["snr_u"]) for x in sub]))
        ic_r = int(np.argmin([float(x["snr_c"]) for x in sub]))
        d_els_r = [float(x["d_el"]) for x in sub if x["d_el"] is not None]
        real_w = dict(
            u_null_t_s=float(sub[iu_r]["t_gps"]),
            c_null_t_s=float(sub[ic_r]["t_gps"]),
            dt_c_minus_u_s=float(sub[ic_r]["t_gps"]) - float(sub[iu_r]["t_gps"]),
            d_el_swing_db=float(max(d_els_r) - min(d_els_r)) if d_els_r else float("nan"),
        )
        # Fast direct GeometricChannel over every frame
        gu, gc, gdel, gt = [], [], [], []
        for x in sub:
            t_f = float(x["t_gps"])
            st = tgt.state_at(t_f)
            vp = ch_geo.port_voltages(arr, pose, st, t_f, freq_mhz=5658.0)
            pu = 20.0 * math.log10(max(abs(vp["el"]), 1e-9)) + st["pr_dbm"]
            pc = 20.0 * math.log10(max(abs(vp["c"]), 1e-9)) + st["pr_dbm"]
            gu.append(pu)
            gc.append(pc)
            gdel.append(pu - pc)
            gt.append(t_f)
        iu_g, ic_g = int(np.argmin(gu)), int(np.argmin(gc))
        geo_w = dict(
            u_null_t_s=gt[iu_g],
            c_null_t_s=gt[ic_g],
            dt_c_minus_u_s=gt[ic_g] - gt[iu_g],
            d_el_swing_db=float(max(gdel) - min(gdel)),
        )
        # Matched C DSP check on active crossing window (stride-2 -> < 1.2 s total)
        sub_dsp = [x for x in sub if d0 <= float(x["t_gps"]) <= d1][::2]
        su, sc, sdel, st_t = [], [], [], []
        for x in sub_dsp:
            t_f = float(x["t_gps"])
            clk_a.t_s = max(0.0, t_f - 0.0062)
            reps = rx_a.lock_burst(["c", "el"] * 2, "fpv", 5658.0, 20_000, nfft=512, fpv_offset_mhz=4.0)
            snr_by, lvl_by = head_app.summarize_lock_burst(reps, fpv=True)
            su.append(snr_by["el"])
            sc.append(snr_by["c"])
            sdel.append(lvl_by["el"] - lvl_by["c"])
            st_t.append(t_f)
        iu_s, ic_s = int(np.argmin(su)), int(np.argmin(sc))
        dsp_w = dict(
            u_null_t_s=st_t[iu_s],
            c_null_t_s=st_t[ic_s],
            dt_c_minus_u_s=st_t[ic_s] - st_t[iu_s],
            d_el_swing_db=float(max(sdel) - min(sdel)),
        )
        two_ray[wlbl] = dict(real=real_w, sim_geo=geo_w, sim_dsp=dsp_w)

    # (6b) Open-field consecutive |Δd_rc|, |Δd_lc|, |Δd_el| jitter & SNR@100m at g=56
    real_front = []
    for i, x in enumerate(samps):
        sb = max((float(x[k]) for k in ("snr_r", "snr_l", "snr_c", "snr_u") if x[k] is not None), default=-99.0)
        taz = float(head_app.wrap180((hdg_opt_tn + float(hs_rel[i])) - float(x["brg_tn"])))
        if float(x["dist_m"]) > 25.0 and sb >= 3.0 and abs(taz) <= 45.0:
            real_front.append((float(x["t_gps"]), float(x["dist_m"]), taz, int(x["gain"]), sb, x["d_rc"], x["d_lc"], x["d_el"]))

    r_drc, r_dlc, r_del, r_s100 = [], [], [], []
    for a, b in zip(real_front, real_front[1:]):
        if (b[0] - a[0]) < 0.12:
            if a[5] is not None and b[5] is not None:
                r_drc.append(abs(float(b[5]) - float(a[5])))
            if a[6] is not None and b[6] is not None:
                r_dlc.append(abs(float(b[6]) - float(a[6])))
            if a[7] is not None and b[7] is not None:
                r_del.append(abs(float(b[7]) - float(a[7])))
    for _, dm, taz, gn, sb, _, _, _ in real_front:
        if gn == 56 and abs(taz) <= 15.0 and dm >= 40.0:
            r_s100.append(sb + 20.0 * math.log10(dm / 100.0))

    # ~50-burst matched slice at g=56: 25 frames @ ~330 m (32.0..33.3 s) + 25 frames @ ~785 m (64.0..65.3 s)
    slice_samps = (
        [x for x in samps if 32.0 <= float(x["t_gps"]) <= 33.5][:25]
        + [x for x in samps if 64.0 <= float(x["t_gps"]) <= 65.5][:25]
    )
    clk_b = SimClock(float(slice_samps[0]["t_gps"]) if slice_samps else 32.0)
    rx_b = VirtualPlutoSnrRx(
        dsp, arr, pose, [tgt], clk_b,
        isolation_db=28.0, asymmetric_iso=True,
        hw_profile="plutosky_r2", channel_preset="open_field_road_tripod",
        gain=56, seed=642,
    )
    sim_rows = []
    batch_ants = ["az0", "c", "az1", "el"] * 3
    for x in slice_samps:
        t_f = float(x["t_gps"])
        clk_b.t_s = max(0.0, t_f - 0.0186)
        reps = rx_b.lock_burst(batch_ants, "fpv", 5658.0, 20_000, nfft=512, fpv_offset_mhz=4.0)
        snr_by, lvl_by = head_app.summarize_lock_burst(reps, fpv=True)
        sim_rows.append((
            t_f,
            float(x["dist_m"]),
            float(max(snr_by.values())),
            float(lvl_by["az0"] - lvl_by["c"]),
            float(lvl_by["az1"] - lvl_by["c"]),
            float(lvl_by["el"] - lvl_by["c"]),
        ))
    s_drc, s_dlc, s_del, s_s100 = [], [], [], []
    for a, b in zip(sim_rows, sim_rows[1:]):
        if (b[0] - a[0]) < 0.12:
            s_drc.append(abs(b[3] - a[3]))
            s_dlc.append(abs(b[4] - a[4]))
            s_del.append(abs(b[5] - a[5]))
    for _, dm, sb, _, _, _ in sim_rows:
        s_s100.append(sb + 20.0 * math.log10(dm / 100.0))

    openfield = dict(
        n_sim_bursts=len(sim_rows),
        real=dict(
            d_rc=_pcts(r_drc, (50, 90)),
            d_lc=_pcts(r_dlc, (50, 90)),
            d_el=_pcts(r_del, (50, 90)),
            snr100_g56_med=float(np.median(r_s100)) if r_s100 else float("nan"),
        ),
        sim=dict(
            d_rc=_pcts(s_drc, (50, 90)),
            d_lc=_pcts(s_dlc, (50, 90)),
            d_el=_pcts(s_del, (50, 90)),
            snr100_g56_med=float(np.median(s_s100)) if s_s100 else float("nan"),
        ),
    )

    return dict(
        present=True,
        file=p.name,
        two_ray=two_ray,
        openfield=openfield,
        gain_step=gain_step,
    )


def run_validation(dsp: PlutoDspC | None = None) -> dict:
    """Run the complete Sim-to-Real validation suite and return structured results."""
    t0 = time.monotonic()
    dsp = dsp or PlutoDspC()
    real_logs = load_real_field_logs()
    real_cal = load_real_room_cal()
    real_npz = run_real_npz_steady_check(dsp)
    sim_blocks = run_sim_block_spread(dsp)
    sim_ddb = run_sim_ddb_steps(dsp)
    sim_scan = run_sim_band_scan(dsp)
    sim_cal = run_sim_room_cal()
    field_20261206 = run_field_20261206_check(dsp)
    elapsed_s = time.monotonic() - t0
    return dict(
        elapsed_s=elapsed_s,
        real_logs=real_logs,
        real_cal=real_cal,
        real_npz=real_npz,
        sim_blocks=sim_blocks,
        sim_ddb=sim_ddb,
        sim_scan=sim_scan,
        sim_cal=sim_cal,
        field_20261206=field_20261206,
    )


def _fmt(v: float, fmt: str = ".2f") -> str:
    return "N/A" if (v is None or (isinstance(v, float) and not math.isfinite(v))) else format(v, fmt)


def format_scorecard(rep: dict) -> str:
    """Format a clean side-by-side Sim vs Real validation scorecard table."""
    rl = rep["real_logs"]
    rc = rep["real_cal"]
    rn = rep["real_npz"]
    sb = rep["sim_blocks"]
    sd = rep["sim_ddb"]
    ss = rep["sim_scan"]
    sc3 = rep["sim_cal"]["sim_3ant_1p5m"]
    sc4 = rep["sim_cal"]["sim_4ant_1p5m"]

    rows = [
        (
            "1. 0.5 ms block SNR spread (p50/p90/p99 dB)",
            f"{_fmt(rl['block_spread']['p50'])} / {_fmt(rl['block_spread']['p90'])} / {_fmt(rl['block_spread']['p99'])}",
            f"{_fmt(sb['combined']['p50'])} / {_fmt(sb['combined']['p90'])} / {_fmt(sb['combined']['p99'])}",
            f"n_real={rl['n_blocks']} | rotA={'yes' if sb['used_rotA'] else 'no'}",
        ),
        (
            "2a. Consecutive |d(dDB)| stationary (p50/p90 dB)",
            f"{_fmt(rl['ddb_stat']['p50'])} / {_fmt(rl['ddb_stat']['p90'])}",
            f"{_fmt(sd['stat']['p50'])} / {_fmt(sd['stat']['p90'])}",
            f"n_real={rl['n_ddb_stat']} | rate<5dps",
        ),
        (
            "2b. Consecutive |d(dDB)| moving (p50/p90 dB)",
            f"{_fmt(rl['ddb_move']['p50'])} / {_fmt(rl['ddb_move']['p90'])}",
            f"{_fmt(sd['move']['p50'])} / {_fmt(sd['move']['p90'])}",
            f"n_real={rl['n_ddb_move']} | rate>=5dps",
        ),
        (
            "3a. Band-scan residual excess (p50/p90 %)",
            f"{_fmt(rl['resid_pct']['p50'])}% / {_fmt(rl['resid_pct']['p90'])}%",
            f"{_fmt(ss['resid_pct']['p50'])}% / {_fmt(ss['resid_pct']['p90'])}%",
            f"real_sweeps={rl['n_sweeps']} sim={ss['n_sweeps']}",
        ),
        (
            "3b. Pluto spur humps/sweep (pre->post fix)",
            f"{_fmt(rl['spur_humps_mean'], '.1f')} (max {rl['spur_humps_max']}), listed={_fmt(rl['listed_false_mean'], '.1f')}",
            f"{_fmt(ss['spur_humps_before_fix'], '.1f')} -> {_fmt(ss['spur_humps_after_fix'], '.1f')}, listed={_fmt(ss['listed_false_mean'], '.1f')}",
            "is_cw_spur rejects XO spurs",
        ),
        (
            "4a. Room cal az slope (-20..+20, dB/deg)",
            f"{_fmt(rc['az_slope_db_per_deg'], '+.3f')} (span {_fmt(rc['az_span_deg'], '.0f')}°)" if rc else "N/A",
            f"3a:{_fmt(sc3['az_slope_db_per_deg'], '+.3f')} | 4a:{_fmt(sc4['az_slope_db_per_deg'], '+.3f')}",
            f"parallax={sc3['near_field_parallax_deg']:.2f}°",
        ),
        (
            "4b. Room cal el slope / lin-fit RMS (dB)",
            f"{_fmt(rc['el_slope_db_per_deg'], '+.3f')}/° | RMS {_fmt(rc['el_lin_rms_db'])} dB" if rc else "N/A",
            f"3a:{_fmt(sc3['el_slope_db_per_deg'], '+.3f')}/° RMS {_fmt(sc3['el_lin_rms_db'])} | 4a:{_fmt(sc4['el_lin_rms_db'])}",
            f"sag real={_fmt(rc['max_tilt_sag_deg'], '.1f') if rc else 'N/A'}° sim={sc3['max_tilt_sag_deg']:.1f}°",
        ),
        (
            "5. Real Pluto NPZ steady() (A8 vs bursts)",
            f"A8={_fmt(rn.get('a8_steady_med'))} vs bursts={_fmt(rn.get('clutter_steady_med'))}",
            "C DSP CMD_SPEC (threshold 0.75)",
            f"A8 0.5ms spread={_fmt(rn.get('a8_spread_p50'))}dB",
        ),
    ]

    f6 = rep.get("field_20261206")
    if f6 is not None:
        gs = f6.get("gain_step") or {}
        gs_r = gs.get("real") or {}
        gs_s = gs.get("sim") or {}
        if f6.get("present") and f6.get("two_ray") and f6.get("openfield"):
            tr = f6["two_ray"]
            for tag, wlbl, win_s in (
                ("6a-out", "outbound_54_63s", "54-63s"),
                ("6a-in", "inbound_110_116s", "110-116s"),
            ):
                w = tr.get(wlbl)
                if w:
                    wr, wd, wg = w["real"], w["sim_dsp"], w["sim_geo"]
                    rows.append((
                        f"{tag}. 2-ray road null {win_s} (dt=C-U, d_el)",
                        f"dt={_fmt(wr['dt_c_minus_u_s'], '+.2f')}s (U={_fmt(wr['u_null_t_s'])} C={_fmt(wr['c_null_t_s'])}) | {_fmt(wr['d_el_swing_db'], '.1f')}dB",
                        f"dt={_fmt(wd['dt_c_minus_u_s'], '+.2f')}s (U={_fmt(wd['u_null_t_s'])} C={_fmt(wd['c_null_t_s'])}) | {_fmt(wd['d_el_swing_db'], '.1f')}dB",
                        f"geo dt={_fmt(wg['dt_c_minus_u_s'], '+.2f')}s",
                    ))
            of = f6["openfield"]
            or_, os_ = of["real"], of["sim"]
            rows.append((
                "6b. Open-field |d(rc/lc/el)| p50 (p90) dB",
                f"{_fmt(or_['d_rc']['p50'])}/{_fmt(or_['d_lc']['p50'])}/{_fmt(or_['d_el']['p50'])} ({_fmt(or_['d_rc']['p90'])}/{_fmt(or_['d_lc']['p90'])}/{_fmt(or_['d_el']['p90'])})",
                f"{_fmt(os_['d_rc']['p50'])}/{_fmt(os_['d_lc']['p50'])}/{_fmt(os_['d_el']['p50'])} ({_fmt(os_['d_rc']['p90'])}/{_fmt(os_['d_lc']['p90'])}/{_fmt(os_['d_el']['p90'])})",
                f"Pack2 vs {of['n_sim_bursts']}b open_field_road_tripod",
            ))
            rows.append((
                "6b. Open-field SNR@100m (g=56, R1 5658)",
                f"{_fmt(or_['snr100_g56_med'], '.1f')} dB",
                f"{_fmt(os_['snr100_g56_med'], '.1f')} dB",
                "plutosky_r2 + U,R,L,C + R1 link",
            ))
        else:
            rows.append((
                "6a/b. 6 Dec 4-ant Pack 2 GPS benchmark",
                "SKIPPED (missing aligned_flights.json)",
                "N/A",
                "experiments/field_2026-12-06/",
            ))
        if gs_r and gs_s:
            rows.append((
                "6c. AD9363 dSNR (56->46/46->36/56->62 dB)",
                f"{_fmt(gs_r.get('d_56_46'), '+.2f')} / {_fmt(gs_r.get('d_46_36'), '+.2f')} / {_fmt(gs_r.get('d_56_62'), '+.2f')}",
                f"{_fmt(gs_s.get('d_56_46'), '+.2f')} / {_fmt(gs_s.get('d_46_36'), '+.2f')} / {_fmt(gs_s.get('d_56_62'), '+.2f')}",
                f"dBand 56->46={_fmt(gs_s.get('d_band_56_46'), '+.2f')}dB",
            ))

    w0 = max(len(r[0]) for r in rows)
    w1 = max(len(r[1]) for r in rows + [("", "Real (Field)", "", "")])
    w2 = max(len(r[2]) for r in rows + [("", "", "Sim (Matched)", "")])
    f6_note = f" | 6 Dec GPS: {f6['file']}" if (f6 and f6.get("present")) else ""
    lines = [
        f"Sim-to-Real Validation Scorecard (completed in {rep['elapsed_s']:.1f}s)",
        f"Real logs: {', '.join(rl['files']) or 'NONE'} | Real cal: {rc['file'] if rc else 'NONE'}{f6_note}",
        "",
        f"{'Metric':<{w0}} | {'Real (Field)':<{w1}} | {'Sim (Matched)':<{w2}} | Notes",
        f"{'-'*w0}-+-{'-'*w1}-+-{'-'*w2}-+-{'-'*28}",
    ]
    for m, rv, sv, note in rows:
        lines.append(f"{m:<{w0}} | {rv:<{w1}} | {sv:<{w2}} | {note}")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description="Sim-to-Real validation scorecard against 26 Nov field logs & room cal")
    ap.add_argument("--json", action="store_true", help="Print JSON summary instead of formatted table")
    args = ap.parse_args()
    rep = run_validation()
    if args.json:
        print(json.dumps(rep, indent=2, default=str))
    else:
        print(format_scorecard(rep))


if __name__ == "__main__":
    main()
