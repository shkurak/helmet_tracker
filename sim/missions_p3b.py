#!/usr/bin/env python3
"""Phase 3B mission building blocks & stress scenarios (`python3 -m sim.missions_p3b`).

Building blocks:
  - `MavicHoppingSignal`: wraps real Mavic 3 O3 IQ replay (`DEFAULT_REAL_MAVIC`) with a
    scheduled mid-flight frequency hop (`fc1_mhz -> fc2_mhz` at `hop_t_s`).
  - `RcUplinkBurstSignal`: ground Mavic RC controller transmitting intermittent 1-2 ms
    uplink bursts every 10-20 ms on the same frequency from a different bearing.

Four+1 Phase 3B scenarios (returning `ScenarioResult` compatible with `sim/runner.py`):
  1. `scen_room_cal_to_outdoor_transfer`: 1.5 m indoor reflective room upside-down cal ->
     exact production `head_app.save_cal`/`save_el_cal`/`load_cal_4ant` -> 500 m outdoor
     flight accuracy vs clean 10 m outdoor cal.
  2. `scen_quantized_osd_human_pilot`: `OsdQuantizedPilot` observing ONLY rendered
     `head_app.Osd._format_lock()` output (28 cols, 3 rows `U/- /D`, 1.0 s flash lockout,
     wrong-way initial search) + `OsdUxMetrics` flicker/sign-flip scorecard.
  3. `scen_near_far_lna_desense`: Friendly 1 W FPV drone 15 m away (+20 dB louder) on
     +20 MHz and +12 MHz with AD9363 `lna_p1db_dbm_at56` compression + -28 dBc I/Q image
     while tracking a 500 m target (real `E3_500mW_2m_rotA.cs8` if present).
  4. `scen_udp_protocol_chaos`: Real `PlutoSnrClient` + `PlutoSnrScanRx` over localhost
     UDP loopback with packet drops, reordering, stale packets, and disconnect/reconnect recovery.
  5. `scen_scan_lock_full_ui`: Exact production `head_app.scan_lock()` (zero parallel loop!)
     on a multi-actor mission (2 FPV + hopping Mavic + co-channel RC uplink) with scripted
     CRSF B1/B2 buttons, `VirtualPanel`, `RealBmi160Sim`, and `OsdQuantizedPilot`.
"""
from __future__ import annotations

import argparse
import contextlib
import io
import math
import sys
import time
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

import df_live
import head_app
from sim.antennas import MaplePatch2D, inverted_t_array
from sim.dsp_bridge import PlutoDspC
from sim.osd_pilot import (
    OsdQuantizedPilot,
    VirtualLine,
    VirtualPanel,
    compute_osd_ux_metrics,
)
from sim.room_cal import (
    RoomCalConfig,
    outdoor_clean_cal_config,
    run_real_head_app_cal,
    simulate_room_cal,
)
from sim.runner import ScenarioResult, is_weak, run_blind_band_scan, run_lock_mission
from sim.signals import (
    DEFAULT_REAL_FPV_ROT,
    DEFAULT_REAL_MAVIC,
    FS_HZ,
    PalFmSignal,
    RealIqReplay,
    freq_shift,
)
from sim.udp_loopback import ChaosConfig, UdpLoopbackServer
from sim.virtual_rx import VirtualPlutoSnrRx
from sim.world import (
    DroneTarget,
    HelmetPose,
    RealBmi160Sim,
    SimBmi160,
    SimClock,
    make_flyby_trajectory,
    wrap180,
)


class _SyntheticMavicFallback:
    """Offline fallback OFDM-like signal with 1333-sample CP periodicity if Mavic .cs8 is absent."""

    def __init__(self, seed: int = 19):
        rng = np.random.default_rng(seed)
        slot = 10_000
        cp_n, cp_w = 1333, 94
        sym_len = cp_n + cp_w
        n_slots = 40
        buf = np.zeros(n_slots * slot, dtype=np.complex64)
        for sl in range(n_slots):
            base = sl * slot
            for k in range(7):
                s0 = base + k * sym_len
                if s0 + sym_len > base + slot:
                    break
                sym = (rng.standard_normal(cp_n) + 1j * rng.standard_normal(cp_n)).astype(np.complex64)
                buf[s0:s0 + cp_w] = sym[-cp_w:]
                buf[s0 + cp_w:s0 + sym_len] = sym
        rms = float(np.sqrt(np.mean(np.abs(buf) ** 2)))
        self._buf = (buf / max(rms, 1e-9)).astype(np.complex64)
        self.n_total = len(self._buf)

    def sample(self, t0_s: float, n_samples: int, lo_offset_mhz: float = 0.0) -> np.ndarray:
        start = int(round(t0_s * FS_HZ)) % self.n_total
        if start + n_samples <= self.n_total:
            seg = self._buf[start:start + n_samples]
        else:
            rem = self.n_total - start
            seg = np.concatenate([self._buf[start:], self._buf[:n_samples - rem]])
        return freq_shift(seg, -lo_offset_mhz, t0_s=t0_s)


class _HopTargetSignalAdapter:
    """Adapter for `HoppingDroneTarget` so `VirtualPlutoSnrRx` passes tuned offset without double-shifting."""

    def __init__(self, parent: "MavicHoppingSignal"):
        self._parent = parent

    def sample(self, t0_s: float, n_samples: int, lo_offset_mhz: float = 0.0) -> np.ndarray:
        return self._parent.sample_at_tuned_offset(t0_s, n_samples, lo_offset_mhz=lo_offset_mhz)


class HoppingDroneTarget(DroneTarget):
    """`DroneTarget` whose `fc_mhz` tracks `MavicHoppingSignal.current_fc_mhz(clock.t_s)` dynamically."""

    def __init__(self, name: str, hop_signal: "MavicHoppingSignal", pos_fn, clock: SimClock, **kwargs):
        self._clock = clock
        self._hop_sig = hop_signal
        kwargs.setdefault("sig_bw_cal_db", 0.0)
        kwargs.setdefault("prop_dip_db", 0.5)
        kwargs.setdefault("bank_deg", 15.0)
        super().__init__(
            name=name,
            kind="mav",
            fc_mhz=hop_signal.fc1_mhz,
            signal=_HopTargetSignalAdapter(hop_signal),
            pos_fn=pos_fn,
            **kwargs,
        )

    @property
    def fc_mhz(self) -> float:
        return self._hop_sig.current_fc_mhz(self._clock.t_s)

    @fc_mhz.setter
    def fc_mhz(self, _val: float):
        pass


class MavicHoppingSignal:
    """Wraps real Mavic 3 O3 IQ replay (`DEFAULT_REAL_MAVIC`) with a scheduled mid-flight frequency hop.

    Before `hop_t_s`: transmits on `fc1_mhz`.
    At and after `hop_t_s`: hops cleanly to `fc2_mhz` (causing any receiver locked on `fc1_mhz` to
    drop to `WEAK` and forcing `B2` search -> re-acquire on `fc2_mhz`).
    """

    def __init__(
        self,
        fc1_mhz: float = 5780.0,
        fc2_mhz: float = 5820.0,
        hop_t_s: float = 3.0,
        path: Path | str | None = None,
        preload_s: float = 1.5,
    ):
        self.fc1_mhz = float(fc1_mhz)
        self.fc2_mhz = float(fc2_mhz)
        self.hop_t_s = float(hop_t_s)
        p = Path(path) if path is not None else DEFAULT_REAL_MAVIC
        if p.exists():
            self._replay = RealIqReplay(p, preload_s=preload_s)
            self.using_real_iq = True
        else:
            self._replay = _SyntheticMavicFallback()
            self.using_real_iq = False

    def current_fc_mhz(self, t_s: float) -> float:
        return self.fc1_mhz if float(t_s) < self.hop_t_s else self.fc2_mhz

    def sample_at_tuned_offset(self, t0_s: float, n_samples: int, lo_offset_mhz: float = 0.0) -> np.ndarray:
        """Sample when `lo_offset_mhz = tune_fc - current_fc(t0_s)` (handles mid-capture hop gating)."""
        t_end = t0_s + n_samples / FS_HZ
        if t0_s < self.hop_t_s < t_end and abs(self.fc2_mhz - self.fc1_mhz) > 14.5:
            k = int(round((self.hop_t_s - t0_s) * FS_HZ))
            k = max(0, min(n_samples, k))
            out = np.zeros(n_samples, dtype=np.complex64)
            if k > 0:
                out[:k] = self._replay.sample(t0_s, k, lo_offset_mhz=lo_offset_mhz)
            return out
        return self._replay.sample(t0_s, n_samples, lo_offset_mhz=lo_offset_mhz)

    def sample(self, t0_s: float, n_samples: int, lo_offset_mhz: float = 0.0) -> np.ndarray:
        """Standalone sampling referenced to `fc1_mhz` (`tune_fc = fc1_mhz + lo_offset_mhz`)."""
        tune_fc = self.fc1_mhz + float(lo_offset_mhz)
        t_end = t0_s + n_samples / FS_HZ
        if t0_s < self.hop_t_s < t_end:
            k = max(0, min(n_samples, int(round((self.hop_t_s - t0_s) * FS_HZ))))
            out = np.zeros(n_samples, dtype=np.complex64)
            df1 = self.fc1_mhz - tune_fc
            df2 = self.fc2_mhz - tune_fc
            if k > 0 and abs(df1) <= 14.5:
                out[:k] = self._replay.sample(t0_s, k, lo_offset_mhz=-df1)
            if k < n_samples and abs(df2) <= 14.5:
                out[k:] = self._replay.sample(t0_s + k / FS_HZ, n_samples - k, lo_offset_mhz=-df2)
            return out
        active_fc = self.current_fc_mhz(t0_s)
        df = active_fc - tune_fc
        if abs(df) > 14.5:
            return np.zeros(n_samples, dtype=np.complex64)
        return self._replay.sample(t0_s, n_samples, lo_offset_mhz=-df)

    def make_target(self, name: str, pos_fn, clock: SimClock, **kwargs) -> HoppingDroneTarget:
        """Create a `HoppingDroneTarget` ready for `VirtualPlutoSnrRx`."""
        return HoppingDroneTarget(name, self, pos_fn, clock, **kwargs)


class RcUplinkBurstSignal:
    """Ground Mavic RC controller transmitting intermittent 1-2 ms uplink bursts every 10-20 ms.

    Intended to sit on the SAME frequency as the Mavic drone from a DIFFERENT bearing,
    stressing CP correlation separation and AutoGain peak behavior.
    """

    def __init__(
        self,
        burst_ms: float = 1.5,
        period_ms: float = 15.0,
        bw_mhz: float = 10.0,
        phase_offset_s: float = 0.002,
        seed: int = 55,
    ):
        self.burst_s = float(burst_ms) * 1e-3
        self.period_s = float(period_ms) * 1e-3
        self.bw_mhz = float(bw_mhz)
        self.phase_offset_s = float(phase_offset_s)
        self._rng = np.random.default_rng(seed)

    def sample(self, t0_s: float, n_samples: int, lo_offset_mhz: float = 0.0) -> np.ndarray:
        t = t0_s + np.arange(n_samples, dtype=np.float64) / FS_HZ
        active = np.mod(t + self.phase_offset_s, self.period_s) < self.burst_s
        if not np.any(active):
            return np.zeros(n_samples, dtype=np.complex64)
        w = (
            self._rng.standard_normal(n_samples) + 1j * self._rng.standard_normal(n_samples)
        ).astype(np.complex64) / np.float32(math.sqrt(2.0))
        f = np.fft.fftfreq(n_samples, 1.0 / FS_HZ) / 1e6
        fc_bb = -float(lo_offset_mhz)
        mask = (np.abs(f - fc_bb) <= 0.5 * self.bw_mhz).astype(np.float32)
        n_on = float(np.sum(mask))
        if n_on < 1.0:
            return np.zeros(n_samples, dtype=np.complex64)
        x = np.fft.ifft(np.fft.fft(w) * mask).astype(np.complex64)
        x *= np.float32(math.sqrt(n_samples / n_on))
        x[~active] = 0.0
        return x


def run_mavic_hop_and_rc_uplink(dsp: PlutoDspC) -> dict:
    """Exercise `MavicHoppingSignal` + `RcUplinkBurstSignal` + `VirtualPanel` B2 search/re-acquire."""
    pat = MaplePatch2D.from_measured()
    arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=pat)
    cal4, cal_el = arr.simulate_table_cal(az_step=5.0, snr_noise_db=0.4, seed=840)

    pose = HelmetPose(exact_3d=True)
    clock = SimClock(0.0)
    imu = SimBmi160(pose, clock, drift_dps=0.05, noise_deg=0.05, skew_ms=5.0)
    panel = VirtualPanel(clock=clock, hz=50.0, b2_init=1)
    panel.schedule_b2(1.4, 0)   # user sees WEAK after hop -> switches B2 out to search
    panel.schedule_b2(2.8, 1)   # switches B2 back in to lock new frequency

    hop_sig = MavicHoppingSignal(fc1_mhz=5780.0, fc2_mhz=5820.0, hop_t_s=0.9, preload_s=1.0)
    mav_tgt = hop_sig.make_target("mav_hop", lambda t: (380.0, +85.0, 50.0), clock, tx_power_dbm=25.0)
    # Ground RC controller at different bearing (-45 deg right) on fc1
    rc_sig = RcUplinkBurstSignal(burst_ms=1.5, period_ms=14.0, bw_mhz=10.0, seed=841)
    rc_tgt = DroneTarget(
        "rc_uplink", "burst", 5780.0, rc_sig, lambda t: (80.0, -80.0, 1.5),
        tx_power_dbm=20.0, k_db=10.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0, sig_bw_cal_db=0.0,
    )
    rx = VirtualPlutoSnrRx(
        dsp, arr, pose, [mav_tgt, rc_tgt], clock, isolation_db=28.0,
        geometric=True, ground_bounce=False, gain=56, seed=842,
    )

    # Phase 1: locked on fc1 = 5780 MHz across the hop at t = 0.9 s
    pre_weak, post_weak = [], []
    pre_errs = []
    while clock.t_s < 1.5:
        t_before = clock.t_s
        reps = rx.lock_burst(["az0", "c", "az1"], "mav", 5780.0, rx.n_sweep, nfft=512, imu_fn=imu.read)
        snr_by, lvl_by = head_app.summarize_lock_burst(reps, fpv=False)
        best_c = max(r["contrast"] for r in reps)
        wk = is_weak("mav", contrast=best_c)
        if t_before < hop_sig.hop_t_s - 0.15:
            pre_weak.append(wk)
            if not wk:
                ang, _ = head_app.angle_from_4ant(
                    cal4, lvl_by["az0"] - lvl_by["c"], lvl_by["az1"] - lvl_by["c"],
                    snr_by["az0"], snr_by["az1"], snr_by["c"],
                )
                if ang is not None:
                    st = mav_tgt.state_at(clock.t_s)
                    true_az, _ = pose.target_angles(st["az_world"], st["el_world"], clock.t_s)
                    pre_errs.append(abs(wrap180(ang - true_az)))
        elif t_before > hop_sig.hop_t_s + 0.05:
            post_weak.append(wk)

    # Phase 2: B2 out -> blind band scan around [5760..5840] MHz -> finds hopped Mavic on 5820 MHz
    _, b2_search, _ = panel.buttons()
    found, _ = run_blind_band_scan(rx, start=5760.0, stop=5840.0, step=16.0)
    mav_hit = next((q for q in found if q["kind"] == "mav" and abs(q["mhz"] - 5820.0) <= 8.0), None)

    # Phase 3: B2 in -> re-acquire on fc2 = 5820 MHz
    reacq_errs = []
    if mav_hit is not None:
        clock.t_s = max(clock.t_s, 2.85)
        _, b2_lock, _ = panel.buttons()
        for _ in range(5):
            reps = rx.lock_burst(["az0", "c", "az1"], "mav", float(mav_hit["mhz"]), rx.n_sweep, nfft=512, imu_fn=imu.read)
            snr_by, lvl_by = head_app.summarize_lock_burst(reps, fpv=False)
            best_c = max(r["contrast"] for r in reps)
            if not is_weak("mav", contrast=best_c):
                ang, _ = head_app.angle_from_4ant(
                    cal4, lvl_by["az0"] - lvl_by["c"], lvl_by["az1"] - lvl_by["c"],
                    snr_by["az0"], snr_by["az1"], snr_by["c"],
                )
                if ang is not None:
                    st = mav_tgt.state_at(clock.t_s)
                    true_az, _ = pose.target_angles(st["az_world"], st["el_world"], clock.t_s)
                    reacq_errs.append(abs(wrap180(ang - true_az)))
    else:
        b2_lock = 0

    return dict(
        using_real_iq=hop_sig.using_real_iq,
        b2_search=b2_search,
        b2_lock=b2_lock,
        pre_locked_frac=1.0 - float(np.mean(pre_weak)) if pre_weak else 0.0,
        post_weak_frac=float(np.mean(post_weak)) if post_weak else 0.0,
        pre_err_med=float(np.median(pre_errs)) if pre_errs else float("nan"),
        reacq_hit_mhz=float(mav_hit["mhz"]) if mav_hit else None,
        reacq_err_med=float(np.median(reacq_errs)) if reacq_errs else float("nan"),
    )


# ---- 4 Phase 3B Mission Scenarios ----

def scen_room_cal_to_outdoor_transfer(dsp: PlutoDspC) -> ScenarioResult:
    """P3B-1. 1.5 m indoor reflective upside-down room cal -> real head_app cal -> 500 m outdoor flight vs 10 m clean cal."""
    pat = MaplePatch2D.from_measured()
    arr = inverted_t_array(
        splay_deg=30.0, el_tilt_deg=25.0, pattern=pat,
        gain_offsets={"az0": -0.5, "c": 0.0, "az1": +0.4, "el": -0.3},
        squint_errors={"az0": +1.0, "c": -0.5, "az1": -1.0, "el": +1.0},
    )

    cfg_in = RoomCalConfig(
        src_dist_m=1.5, src_dh_m=0.07, upside_down=True,
        room_refl_db=-16.0, isolation_db=25.0, asymmetric_iso=True,
        tilt_sag_deg=-4.2, tilt_scale=1.08, snr_noise_db=0.45, seed=811,
    )
    pts_in, sim_in = simulate_room_cal(arr, cfg_in)
    cal4_in, cal_el_in, _, meta_in = run_real_head_app_cal(pts_in, cfg_in)

    cfg_out = outdoor_clean_cal_config(seed=812)
    pts_out, sim_out = simulate_room_cal(arr, cfg_out)
    cal4_out, cal_el_out, _, meta_out = run_real_head_app_cal(pts_out, cfg_out)

    def _fly(cal4, cal_el, seed_offset: int) -> dict:
        pose = HelmetPose(exact_3d=True)
        clock = SimClock(0.5)
        imu = SimBmi160(pose, clock, drift_dps=0.05, noise_deg=0.05, skew_ms=5.0, seed=813)
        tgt = DroneTarget(
            "fpv_500m", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=814),
            make_flyby_trajectory(dist_m=500.0, speed_mps=45.0, x0_m=-200.0, z_start=35.0, vz_mps=6.5),
            tx_power_dbm=26.0, k_db=7.0, speed_mps=45.0, bank_deg=25.0,
        )
        rx = VirtualPlutoSnrRx(
            dsp, arr, pose, [tgt], clock, isolation_db=25.0, asymmetric_iso=True,
            geometric=True, ground_bounce=True, gain=56, seed=815 + seed_offset,
        )
        agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
        return run_lock_mission(rx, imu, pose, clock, cal4, cal_el, "fpv", 5806.0, tgt,
                                duration_s=7.5, agc=agc)

    m_in = _fly(cal4_in, cal_el_in, 0)
    m_out = _fly(cal4_out, cal_el_out, 0)

    cal_ok = (cal4_in is not None) and (cal_el_in is not None) and (cal4_out is not None) and (cal_el_out is not None)
    ok = (
        cal_ok
        and (m_in["osd_in_med"] < 6.0)
        and (m_in["el_med"] < 8.5)
        and (m_out["osd_in_med"] < 4.5)
        and (m_out["el_med"] < 6.5)
    )
    return ScenarioResult(
        "room_cal_to_outdoor_transfer",
        ok,
        f"1.5m room cal (plx={sim_in['near_field_parallax_deg']:.1f}° swing={sim_in['lever_arm_swing_db']:.2f}dB): "
        f"az={m_in['osd_in_med']:.1f}/{m_in['osd_in_p90']:.1f}° el={m_in['el_med']:.1f}° | "
        f"10m clean: az={m_out['osd_in_med']:.1f}/{m_out['osd_in_p90']:.1f}° el={m_out['el_med']:.1f}°",
        dict(
            indoor_az_med=m_in["osd_in_med"], indoor_az_p90=m_in["osd_in_p90"],
            indoor_el_med=m_in["el_med"], indoor_el_p90=m_in["el_p90"],
            outdoor_az_med=m_out["osd_in_med"], outdoor_az_p90=m_out["osd_in_p90"],
            outdoor_el_med=m_out["el_med"], outdoor_el_p90=m_out["el_p90"],
            parallax_deg=sim_in["near_field_parallax_deg"],
            lever_arm_swing_db=sim_in["lever_arm_swing_db"],
            chosen_row_in=meta_in.get("chosen_row"),
            chosen_tilt_in=meta_in.get("chosen_tilt"),
        ),
    )


def scen_quantized_osd_human_pilot(dsp: PlutoDspC) -> ScenarioResult:
    """P3B-2. Human pilot chasing ONLY quantized `head_app.Osd._format_lock()` goggles frames + wrong-way initial search."""
    pat = MaplePatch2D.from_measured()
    arr = inverted_t_array(
        splay_deg=30.0, el_tilt_deg=25.0, pattern=pat,
        gain_offsets={"az0": -0.4, "c": 0.0, "az1": +0.3, "el": -0.2},
        squint_errors={"az0": +0.8, "c": -0.4, "az1": -0.8, "el": +0.8},
    )
    cal4, cal_el = arr.simulate_table_cal(az_step=5.0, snr_noise_db=0.45, pitch_bias_deg=1.0, isolation_db=26.0, seed=820)

    pose = HelmetPose(heading_deg=0.0, pitch_deg=0.0, roll_deg=0.0, walk_bob_hz=1.6, walk_bob_deg=1.5, exact_3d=True)
    clock = SimClock(0.0)
    imu = RealBmi160Sim(
        pose, clock, mount="-y+x+z", odr_hz=200.0, fifo_drain_s=0.020,
        gyro_bias_dps=(0.06, -0.04, 0.18), gyro_noise_dps=0.10, gscale_err=1.01,
        acc_noise_g=0.012, skew_ms=4.0, seed=821,
    )
    panel = VirtualPanel(clock=clock, hz=50.0, cross_snap=True, b2_init=1)
    line = VirtualLine(panel, clock)
    # Wrong-direction initial search pan (+1.0 = pans RIGHT first while drone is at +110 deg LEFT!)
    pilot = OsdQuantizedPilot(
        pose, lag_s=0.25, kp_az=3.0, max_rate_dps=200.0, max_accel_dps2=900.0,
        el_step_dps=24.0, search_rate_dps=75.0, initial_search_dir=+1.0,
        reverse_after_deg=70.0, roll_from_turn=9.0, roll_bias_deg=2.0, max_roll_deg=15.0,
    )

    # Drone starts at +110 deg LEFT (behind-left) and +22 deg elevation, orbiting gently at 450 m
    def pos_fn(t_s: float) -> tuple[float, float, float]:
        az = math.radians(110.0 - 2.2 * t_s)
        el = math.radians(22.0 + 0.4 * math.sin(0.4 * t_s))
        r = 450.0
        return (r * math.cos(el) * math.cos(az), r * math.cos(el) * math.sin(az), r * math.sin(el))

    tgt = DroneTarget(
        "fpv_osd", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=822),
        pos_fn, tx_power_dbm=26.0, k_db=7.5, speed_mps=18.0, bank_deg=20.0,
    )
    rx = VirtualPlutoSnrRx(
        dsp, arr, pose, [tgt], clock, isolation_db=26.0, asymmetric_iso=True,
        geometric=True, ground_bounce=True, gain=56, seed=823,
    )
    agc = head_app.AutoGain(rx, rx, top=56, bottom=20)
    tracker = head_app.WorldTracker(tau_az=0.15, tau_el=0.35)

    # Start lock with real 1.0 s `LOCK F 5806` flash lockout!
    line.flash("LOCK F 5806", s=1.0)
    line.row2("")

    edge = max(abs(float(cal4[0][0])), abs(float(cal4[0][-1]))) + 5.0
    n_samp = int(round(1.0e-3 * FS_HZ))
    osd_dt = 1.0 / 50.0
    st_loop = dict(t_next_osd=0.0, was_weak=True, last_el_cue=None)
    side_up = head_app.SideUpHysteresis()
    max_roll_seen = 0.0
    tail_az_errs, tail_el_errs = [], []

    def _live_osd_state():
        if tracker.world_az is None or st_loop["was_weak"] or clock.t_s < line.until - 1e-9:
            return None
        h = imu.read(clock.t_s)
        az, el_val = tracker.live(h["heading"], h.get("pitch"), h.get("roll"))
        if az is None:
            return None
        if el_val is None:
            ew = "F"
        else:
            st_loop["last_el_cue"] = head_app.el_letter(el_val, prev=st_loop["last_el_cue"])
            ew = st_loop["last_el_cue"]
        return (az, ew, None)

    def _on_step(t_now: float, dt_s: float):
        nonlocal max_roll_seen
        pilot.step(t_now, dt_s)
        max_roll_seen = max(max_roll_seen, abs(pose.roll_deg))
        imu.record(t_now)
        while t_now >= st_loop["t_next_osd"] - 1e-9:
            t_tick = st_loop["t_next_osd"]
            st_loop["t_next_osd"] += osd_dt
            st_t = tgt.state_at(t_tick)
            true_az_h, true_el_h = pose.target_angles(st_t["az_world"], st_t["el_world"], t_tick)
            fr = panel.tick(t_tick, true_az_h=true_az_h, true_el_h=true_el_h, record=True)
            pilot.push_osd_frame(t_tick, fr.text, fr.col, fr.row)
            if t_tick >= 10.0:
                tail_az_errs.append(abs(true_az_h))
                tail_el_errs.append(abs(true_el_h))

    rx.on_step = _on_step
    last_el = None
    bad_fit = good_fit = 0
    has_front_lock = False
    prev_acq_ang = None
    n_upd = 0

    duration_s = 13.5
    while clock.t_s < duration_s:
        want_el = bool(n_upd % 2 == 0 or last_el is None)
        base_ants = ["az0", "c", "az1"] + (["el"] if want_el else [])
        reps_out = rx.lock_burst(base_ants * 3, "fpv", 5806.0, n_samp, nfft=512, imu_fn=imu.read, fpv_offset_mhz=4.0)
        n_upd += 1
        agc.adjust(now=clock.t_s)
        snr_by, lvl_by = head_app.summarize_lock_burst(reps_out, fpv=True)
        snr_best = max(snr_by.values())
        bad = is_weak("fpv", band_snr=snr_best, lock=True)

        h_mid, p_mid, r_mid = head_app.burst_imu_pose(reps_out, fpv=True)
        if has_front_lock and tracker.world_az is not None and head_app.burst_imu_torn(reps_out, fpv=True):
            continue

        coast = False
        overhead = False
        sidelobe = False
        acquiring = False
        ang = None
        if not bad:
            d_rc = lvl_by["az0"] - lvl_by["c"]
            d_lc = lvl_by["az1"] - lvl_by["c"]
            ang4, side4, res_db = head_app.angle_from_4ant(
                cal4, d_rc, d_lc, snr_by["az0"], snr_by["az1"], snr_by["c"], return_res=True,
            )
            res_thr = head_app.sidelobe_res_thr(snr_best)

            def _check_ovh():
                if "el" in lvl_by:
                    return head_app.is_overhead_4ant(lvl_by), lvl_by
                el_reps = rx.lock_burst(["el", "c", "el"], "fpv", 5806.0, n_samp, nfft=512, fpv_offset_mhz=4.0)
                _, el_lvl = head_app.summarize_lock_burst(reps_out + el_reps, fpv=True)
                return head_app.is_overhead_4ant(el_lvl), el_lvl

            if not has_front_lock:
                acq_thr = res_thr - head_app.ACQUIRE_RES_MARGIN_DB
                fit_ok = (res_db <= acq_thr and ang4 is not None and abs(ang4) <= head_app.ACQUIRE_MAX_AZ_DEG)
                if fit_ok and good_fit > 0 and prev_acq_ang is not None and abs(ang4 - prev_acq_ang) > head_app.ACQUIRE_MAX_JUMP_DEG:
                    good_fit = 0
                if fit_ok:
                    bad_fit = 0
                    good_fit += 1
                    prev_acq_ang = ang4
                    if good_fit >= 2:
                        has_front_lock = True
                        side_up.reset()
                    else:
                        bad = True
                        acquiring = True
                else:
                    bad_fit += 1
                    good_fit = 0
                    prev_acq_ang = None
                    bad = True
                    ovh_raw, ovh_lvl = _check_ovh()
                    mode_su = side_up.update(ovh_raw, ovh_lvl)
                    overhead, sidelobe = (mode_su == "UP"), (mode_su == "SIDE")
            else:
                if res_db > res_thr:
                    bad_fit += 1
                    good_fit = 0
                    if bad_fit >= head_app.SIDELOBE_STREAK:
                        bad = True
                        ovh_raw, ovh_lvl = _check_ovh()
                        mode_su = side_up.update(ovh_raw, ovh_lvl)
                        overhead, sidelobe = (mode_su == "UP"), (mode_su == "SIDE")
                    else:
                        coast = True
                else:
                    bad_fit = 0
                    good_fit += 1
                    side_up.reset()
            ang = ang4 if ang4 is not None else (edge if side4 == "R" else -edge)

        st_loop["was_weak"] = bad
        if bad:
            panel.live_fn = None
            last_el = None
            st_loop["last_el_cue"] = None
            bad_fit, has_front_lock = 0, False
            if not sidelobe and not overhead and not acquiring:
                good_fit = 0
                prev_acq_ang = None
                side_up.reset()
            tracker.reset()
            if overhead:
                line.show("UP   F 5806", el="U")
            elif sidelobe:
                line.show("SIDE F 5806")
            elif not acquiring:
                line.show("WEAK F 5806")
            continue
        if coast:
            continue

        e_meas = None
        if want_el and "el" in lvl_by:
            d_el = lvl_by["el"] - lvl_by["c"]
            e_meas, eside = df_live.angle_from(cal_el, d_el)
            if e_meas is None:
                e_meas = float(cal_el[0][-1] if eside == "R" else cal_el[0][0])
        use_el = (e_meas is not None and (abs(ang) <= 25.0 or last_el is None))
        show = tracker.update_az(ang, h_mid, now=clock.t_s, imu_pitch=p_mid, imu_roll=r_mid,
                                 rf_el=(e_meas if use_el else None))
        if use_el and p_mid is not None:
            last_el = tracker.update_el(e_meas, p_mid, now=clock.t_s, imu_heading=h_mid, imu_roll=r_mid, rf_brg=ang)
            show = tracker.live_az(h_mid, p_mid, r_mid)
        elif p_mid is not None and tracker.world_el is not None:
            last_el = tracker.live_el(p_mid, imu_heading=h_mid, imu_roll=r_mid)
        panel.live_fn = _live_osd_state
        if last_el is None:
            ew = "F"
        else:
            st_loop["last_el_cue"] = head_app.el_letter(last_el, prev=st_loop["last_el_cue"])
            ew = st_loop["last_el_cue"]
        line.lock(show, f"F 5806 snr {snr_best:.0f}", ew)

    ux = compute_osd_ux_metrics(panel.history)
    final_az = float(np.median(tail_az_errs)) if tail_az_errs else 180.0
    final_el = float(np.median(tail_el_errs)) if tail_el_errs else 90.0
    t_center = next(
        (fr.t_s for fr in panel.history if fr.parsed.mode == "LOCK" and fr.true_az_h is not None and abs(fr.true_az_h) < 10.0),
        99.0,
    )

    ok = (
        pilot._search_reversals >= 1
        and ux.flash_blind_s >= 0.8
        and final_az < 10.0
        and final_el < 10.0
        and ux.sign_flips <= 2
        and ux.flicker_rate_hz < 2.0
    )
    return ScenarioResult(
        "quantized_osd_human_pilot",
        ok,
        f"reversals={pilot._search_reversals} centered={t_center:.1f}s end_err=({final_az:.1f}°az,{final_el:.1f}°el) "
        f"roll_max={max_roll_seen:.1f}° | UX: flicker={ux.flicker_rate_hz:.2f}Hz sign_flips={ux.sign_flips} "
        f"el_chat={ux.el_chatter_hz:.2f}Hz flash={ux.flash_blind_s:.2f}s",
        dict(
            search_reversals=pilot._search_reversals,
            t_center_s=t_center,
            final_az_err=final_az,
            final_el_err=final_el,
            max_roll_deg=max_roll_seen,
            flicker_rate_hz=ux.flicker_rate_hz,
            sign_flips=ux.sign_flips,
            wrong_sign_frames=ux.wrong_sign_frames,
            el_chatter_hz=ux.el_chatter_hz,
            flash_blind_s=ux.flash_blind_s,
            lock_frac=ux.lock_frac,
        ),
    )


def scen_near_far_lna_desense(dsp: PlutoDspC) -> ScenarioResult:
    """P3B-3. Friendly 1 W FPV drone 15 m away (+20 dB louder) on +20 MHz & +12 MHz with LNA P1dB + -28 dBc I/Q image."""
    pat = MaplePatch2D.from_measured()
    arr = inverted_t_array(
        splay_deg=30.0, el_tilt_deg=25.0, pattern=pat,
        gain_offsets={"az0": -0.4, "c": 0.0, "az1": +0.3, "el": -0.2},
    )
    cal4, cal_el = arr.simulate_table_cal(az_step=5.0, snr_noise_db=0.45, isolation_db=26.0, seed=830)
    tgt_sig = (
        RealIqReplay(DEFAULT_REAL_FPV_ROT, preload_s=1.5)
        if DEFAULT_REAL_FPV_ROT.exists()
        else PalFmSignal(realistic_pal=True, seed=831)
    )

    def _run_offset(df_mhz: float, seed: int) -> dict:
        pose = HelmetPose(exact_3d=True)
        clock = SimClock(0.5)
        imu = SimBmi160(pose, clock, drift_dps=0.05, noise_deg=0.05, skew_ms=5.0, seed=seed)
        # 500 m target flying across [-18, +18] deg
        tgt = DroneTarget(
            "fpv_500m", "fpv", 5806.0, tgt_sig,
            make_flyby_trajectory(dist_m=500.0, speed_mps=25.0, x0_m=-150.0, z_start=45.0, vz_mps=2.0),
            tx_power_dbm=26.0, k_db=7.0, speed_mps=25.0, bank_deg=20.0,
        )
        # Friendly 1 W (+30 dBm) FPV drone 15 m away at ~-55 deg off-axis (~+20 dB louder at antenna port)
        ang_f = math.radians(-55.0)
        friendly = DroneTarget(
            "friendly_1w_15m", "fpv", 5806.0 + df_mhz, PalFmSignal(realistic_pal=True, seed=seed + 1),
            lambda t: (15.0 * math.cos(ang_f), 15.0 * math.sin(ang_f), 3.0),
            tx_power_dbm=30.0, k_db=10.0, speed_mps=5.0, prop_dip_db=1.0, bank_deg=10.0,
        )
        rx = VirtualPlutoSnrRx(
            dsp, arr, pose, [tgt, friendly], clock, isolation_db=26.0, asymmetric_iso=True,
            geometric=True, ground_bounce=True, iq_image_dbc=-28.0,
            lna_p1db_dbm_at56=-28.0, gain=56, seed=seed + 2,
        )
        agc = head_app.AutoGain(rx, rx, top=56, bottom=10)
        m = run_lock_mission(rx, imu, pose, clock, cal4, cal_el, "fpv", 5806.0, tgt,
                             duration_s=5.5, agc=agc)
        lock_pct = 100.0 * (1.0 - float(np.mean([w for _, w in m["weak_flags"]]))) if m["weak_flags"] else 0.0
        return dict(
            osd_in_med=m["osd_in_med"], osd_in_p90=m["osd_in_p90"],
            gain_min=m["gain_min"], gain_max=m["gain_max"],
            max_peak=m["max_peak"], lock_pct=lock_pct,
        )

    m20 = _run_offset(+20.0, seed=832)
    m12 = _run_offset(+12.0, seed=835)

    # +20 MHz (standard raceband spacing): must hold strong accurate lock despite 1 W friendly at 15 m.
    # +12 MHz (inside AD9363 18 MHz LPF skirt & hitting +8 MHz Offset-LO noise window): AutoGain protects ADC & tracks.
    ok = (
        (m20["osd_in_med"] < 5.5)
        and (m20["lock_pct"] >= 85.0)
        and (m12["lock_pct"] >= 50.0)
        and (m12["osd_in_med"] < 9.0)
    )
    return ScenarioResult(
        "near_far_lna_desense",
        ok,
        f"+20MHz: az={m20['osd_in_med']:.1f}/{m20['osd_in_p90']:.1f}° lock={m20['lock_pct']:.0f}% g={m20['gain_min']}..{m20['gain_max']} | "
        f"+12MHz: az={m12['osd_in_med']:.1f}/{m12['osd_in_p90']:.1f}° lock={m12['lock_pct']:.0f}% g={m12['gain_min']}..{m12['gain_max']} "
        f"(rotA={'yes' if DEFAULT_REAL_FPV_ROT.exists() else 'no'})",
        dict(off_20=m20, off_12=m12, used_rotA=DEFAULT_REAL_FPV_ROT.exists()),
    )


def scen_udp_protocol_chaos(dsp: PlutoDspC) -> ScenarioResult:
    """P3B-4. Real PlutoSnrClient + PlutoSnrScanRx over localhost UDP loopback with drops, reorder, stale, disconnect."""
    pat = MaplePatch2D.canonical()
    arr = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=pat)
    cal4, _ = arr.build_analytic_cals()

    def _make_rx(seed: int) -> VirtualPlutoSnrRx:
        pose = HelmetPose(exact_3d=True)
        clock = SimClock(0.4)
        tgt = DroneTarget(
            "fpv_udp", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=851),
            lambda t: (400.0, +100.0, 40.0), tx_power_dbm=26.0, k_db=10.0, speed_mps=10.0,
        )
        return VirtualPlutoSnrRx(dsp, arr, pose, [tgt], clock, isolation_db=28.0, gain=52, seed=seed)

    # Part A: Exact parity against direct VirtualPlutoSnrRx
    ants = ["az0", "c", "az1", "el"] * 2
    rx_ref = _make_rx(852)
    ref_reps = rx_ref.lock_burst(ants, "fpv", 5806.0, 20_000, nfft=512)

    max_snr_diff = 0.0
    parity_sw_ok = False
    rx_par = _make_rx(852)
    with UdpLoopbackServer(rx_par, chaos=ChaosConfig(dsp_delay_s=0.002, dma_delay_s=0.0)) as srv:
        cli, srx = srv.make_client_and_scan_rx(timeout=0.5)
        try:
            cli.ping()
            udp_reps = srx.lock_burst(ants, "fpv", 5806.0, 20_000, nfft=512)
            for a, b in zip(ref_reps, udp_reps):
                if a["ant"] != b["ant"]:
                    max_snr_diff = 999.0
                max_snr_diff = max(max_snr_diff, abs(a["snr_db"] - b["snr_db"]), abs(a["band_db"] - b["band_db"]))
            parity_sw_ok, _ = srv.verify_switch_safety()
        finally:
            cli.close()

    # Part B: Full chaos (drops + reorder + stale + disconnect/reconnect recovery)
    rx_ch = _make_rx(853)
    chaos = ChaosConfig(
        dsp_delay_s=0.002, dma_delay_s=0.0002,
        drop_prob=0.10, reorder_prob=0.40, stale_pkt_prob=0.35, seed=854,
    )
    ok_bursts = 0
    to_bursts = 0
    order_errors = 0
    brg_errs = []
    disconnect_caught = False
    recovered = False

    with UdpLoopbackServer(rx_ch, chaos=chaos) as srv:
        cli, srx = srv.make_client_and_scan_rx(timeout=0.09)
        try:
            batch = ["az0", "c", "az1", "el"]
            true_az = math.degrees(math.atan2(100.0, 400.0))
            for _ in range(18):
                try:
                    reps = srx.lock_burst(batch, "fpv", 5806.0, 20_000, nfft=512)
                    if [r["ant"] for r in reps] != batch:
                        order_errors += 1
                    snr_by, lvl_by = head_app.summarize_lock_burst(reps, fpv=True)
                    ang, _ = head_app.angle_from_4ant(
                        cal4, lvl_by["az0"] - lvl_by["c"], lvl_by["az1"] - lvl_by["c"],
                        snr_by["az0"], snr_by["az1"], snr_by["c"],
                    )
                    if ang is not None:
                        brg_errs.append(abs(wrap180(ang - true_az)))
                    ok_bursts += 1
                except TimeoutError:
                    to_bursts += 1

            # Simulate Pluto USB/Ethernet dropout -> TimeoutError -> reconnect recovery
            srv.set_disconnected(True)
            try:
                cli.ping()
            except TimeoutError:
                disconnect_caught = True
            srv.set_disconnected(False)
            srv.chaos.drop_prob = 0.0
            cli.ping()
            reps_post = srx.lock_burst(batch, "fpv", 5806.0, 20_000, nfft=512)
            recovered = ([r["ant"] for r in reps_post] == batch)
            chaos_sw_ok, sw_msg = srv.verify_switch_safety()
            st = dict(srv.stats)
        finally:
            cli.close()

    brg_med = float(np.median(brg_errs)) if brg_errs else 99.0
    ok = (
        (max_snr_diff < 1e-3)
        and parity_sw_ok
        and chaos_sw_ok
        and (order_errors == 0)
        and (ok_bursts >= 8)
        and (st["reordered"] > 0)
        and (st["stale_injected"] > 0)
        and disconnect_caught
        and recovered
        and (brg_med < 5.0)
    )
    return ScenarioResult(
        "udp_protocol_chaos",
        ok,
        f"parity_diff={max_snr_diff:.5f}dB | chaos ok={ok_bursts} to={to_bursts} reord={st['reordered']} "
        f"stale={st['stale_injected']} | disc_rec={disconnect_caught and recovered} | brg={brg_med:.1f}° | {sw_msg}",
        dict(
            max_snr_diff=max_snr_diff,
            ok_bursts=ok_bursts,
            to_bursts=to_bursts,
            order_errors=order_errors,
            brg_med=brg_med,
            disconnect_caught=disconnect_caught,
            recovered=recovered,
            parity_sw_ok=parity_sw_ok,
            chaos_sw_ok=chaos_sw_ok,
            stats=st,
        ),
    )


def make_scan_lock_args(**overrides) -> argparse.Namespace:
    """Build an `argparse.Namespace` matching `head_app.py scan` defaults for injected simulation runs."""
    defaults = dict(
        uri="sim",
        fc=5800.0,
        fs=20.0,
        rfbw=18.0,
        gain=56,
        ms=12.0,
        cal=None,
        el_cal=None,
        fix_tilt=0.0,
        switch_rx1=None,
        switch_az=None,
        el_ctrl=None,
        switch_sp4t=(17, 24),
        sp4t_map="R,L,C,U",
        pluto_snr="virtual",
        lock_ms=1.0,
        lock_reps=3,
        lock_nfft=512,
        fpv_lo_offset=4.0,
        el_every=2,
        agc=True,
        agc_min=10,
        imu=True,
        imu_mount="-y+x+z",
        imu_tau=0.15,
        thr=8.0,
        hyst=2.0,
        lock_snr=3.0,
        cp_thr=5.0,
        brg_avg=3,
        el_avg=3,
        scan_start=5740.0,
        scan_stop=5884.0,
        scan_step=16.0,
        scan_thr=0.03,
        peaky=2.5,
        max_src=8,
        scan_settle=0.0,
        sim=None,
    )
    defaults.update(overrides)
    return argparse.Namespace(**defaults)


def scen_scan_lock_full_ui(dsp: PlutoDspC) -> ScenarioResult:
    """P3B-5. Exact production `head_app.scan_lock()` (zero parallel loop!) multi-actor B1/B2 + Mavic hop + RC uplink."""
    pat = MaplePatch2D.from_measured()
    arr = inverted_t_array(
        splay_deg=30.0, el_tilt_deg=25.0, pattern=pat,
        gain_offsets={"az0": -0.4, "c": 0.0, "az1": +0.3, "el": -0.2},
        squint_errors={"az0": +0.8, "c": -0.4, "az1": -0.8, "el": +0.8},
    )
    cal4, cal_el = arr.simulate_table_cal(az_step=5.0, snr_noise_db=0.4, pitch_bias_deg=1.0, isolation_db=26.0, seed=860)
    # Build matching 2-ant curve for head_app.scan_lock's row-2 zero-degree calibration (d0)
    angs2 = np.arange(-50.0, 50.1, 2.0)
    ddbs2 = np.array([arr.gains_db(float(a), 0.0)["az0"] - arr.gains_db(float(a), 0.0)["az1"] for a in angs2])
    cal2 = df_live.monotonic(angs2, ddbs2, "sim_scan_lock_2ant")

    pose = HelmetPose(heading_deg=0.0, pitch_deg=0.0, roll_deg=0.0, exact_3d=True)
    clock = SimClock(0.0)
    imu = RealBmi160Sim(
        pose, clock, mount="-y+x+z", odr_hz=200.0, fifo_drain_s=0.020,
        gyro_bias_dps=(0.05, -0.04, 0.15), gyro_noise_dps=0.08, gscale_err=1.01,
        acc_noise_g=0.010, skew_ms=4.0, seed=861,
    )
    panel = VirtualPanel(clock=clock, hz=50.0, cross_snap=True, b2_init=0)
    pilot = OsdQuantizedPilot(
        pose, lag_s=0.24, kp_az=2.8, max_rate_dps=180.0, max_accel_dps2=850.0,
        el_step_dps=22.0, search_enabled=False, roll_from_turn=7.0, roll_bias_deg=1.5, max_roll_deg=14.0,
    )

    # Multi-actor world: 2 FPV drones (5806, 5843) + hopping Mavic (5780 -> 5825) + co-channel RC uplink (5780)
    fpv1_tgt = DroneTarget(
        "fpv1", "fpv", 5806.0, PalFmSignal(realistic_pal=True, seed=862),
        lambda t: (420.0, +130.0 - 4.0 * t, 75.0),  # ~+17 deg left, +10 deg el
        tx_power_dbm=26.0, k_db=8.0, speed_mps=15.0, bank_deg=18.0,
    )
    fpv2_tgt = DroneTarget(
        "fpv2", "fpv", 5843.0, PalFmSignal(realistic_pal=True, seed=863),
        lambda t: (480.0, -165.0 + 3.0 * t, 70.0),  # ~-19 deg right, +8 deg el
        tx_power_dbm=25.0, k_db=8.0, speed_mps=12.0, bank_deg=15.0,
    )
    hop_sig = MavicHoppingSignal(fc1_mhz=5780.0, fc2_mhz=5825.0, hop_t_s=999.0, preload_s=1.2)
    mav_tgt = hop_sig.make_target(
        "mav", lambda t: (360.0, -85.0 + 2.0 * t, 85.0), clock,  # ~-13 deg right, +13 deg el
        tx_power_dbm=25.0, k_db=8.0, speed_mps=12.0,
    )
    rc_sig = RcUplinkBurstSignal(burst_ms=1.5, period_ms=15.0, bw_mhz=10.0, seed=864)
    rc_tgt = DroneTarget(
        "rc_uplink", "burst", 5780.0, rc_sig,
        lambda t: (90.0, +130.0, 1.5),  # +55 deg left (different bearing from Mavic!), same fc1
        tx_power_dbm=19.0, k_db=10.0, speed_mps=0.0, prop_dip_db=0.0, bank_deg=0.0, sig_bw_cal_db=0.0,
    )

    rx = VirtualPlutoSnrRx(
        dsp, arr, pose, [fpv1_tgt, fpv2_tgt, mav_tgt, rc_tgt], clock,
        sweep_ants=("az0", "az1", "c"), isolation_db=26.0, asymmetric_iso=True,
        geometric=True, ground_bounce=True, gain=56, seed=865,
    )

    # Track active target truth for 50 Hz OSD & pilot logging
    records: list[dict] = []

    def _log(**kw):
        kw["t_sim"] = round(clock.t_s, 3)
        records.append(kw)

    st_ui: dict = dict(
        phase="wait_sweep1",
        done=False,
        t_next_osd=0.0,
        active_tgt=None,
        listed_sweep1=[],
        b1_visited=[],
        b1_presses=0,
        t_phase=0.0,
        fpv1_locked_ok=False,
        fpv1_track_errs=[],
        mav1_locked_ok=False,
        mav1_weak_seen=False,
        t_weak_start=None,
        mav1_dropped=False,
        mav2_found_mhz=None,
        mav2_locked_ok=False,
        mav2_track_errs=[],
    )

    def _tgt_obj_for(tgt_dict):
        if not tgt_dict:
            return None
        if tgt_dict["kind"] == "mav":
            return mav_tgt
        return fpv1_tgt if abs(float(tgt_dict["mhz"]) - 5806.0) < 15.0 else fpv2_tgt

    osd_dt = 1.0 / 50.0

    def _on_step(t_now: float, dt_s: float):
        pilot.step(t_now, dt_s)
        imu.record(t_now)
        while t_now >= st_ui["t_next_osd"] - 1e-9:
            t_tick = st_ui["t_next_osd"]
            st_ui["t_next_osd"] += osd_dt
            t_obj = _tgt_obj_for(st_ui["active_tgt"])
            true_az = true_el = None
            if t_obj is not None:
                st_t = t_obj.state_at(t_tick)
                true_az, true_el = pose.target_angles(st_t["az_world"], st_t["el_world"], t_tick)
            fr = panel.tick(t_tick, true_az_h=true_az, true_el_h=true_el, record=True)
            pilot.push_osd_frame(t_tick, fr.text, fr.col, fr.row)
            if st_ui["phase"] == "lock_fpv1" and fr.parsed.mode == "LOCK" and true_az is not None:
                st_ui["fpv1_track_errs"].append(abs(true_az))
            elif st_ui["phase"] == "relock_mav2" and fr.parsed.mode == "LOCK" and true_az is not None:
                st_ui["mav2_track_errs"].append(abs(true_az))

    rx.on_step = _on_step

    def _on_tick(s: dict):
        t_now = float(s["t"])
        st_ui["active_tgt"] = s["tgt"]
        ph = st_ui["phase"]

        if ph == "wait_sweep1":
            if s["sweeps"] >= 1 and len(s["srcs"]) >= 3:
                st_ui["listed_sweep1"] = [(q["kind"], round(float(q["mhz"]), 1)) for q in s["srcs"]]
                st_ui["b1_visited"].append((s["sel"]["kind"], round(float(s["sel"]["mhz"]), 1)))
                st_ui["phase"] = "step_b1_to_fpv1"
                st_ui["t_phase"] = t_now
                # Press B1 to verify stepping through the listed sources
                panel.press_b1(t_now)
                st_ui["b1_presses"] += 1

        elif ph == "step_b1_to_fpv1":
            if s["sel"] is not None:
                cur = (s["sel"]["kind"], round(float(s["sel"]["mhz"]), 1))
                if not st_ui["b1_visited"] or st_ui["b1_visited"][-1] != cur:
                    st_ui["b1_visited"].append(cur)
                if cur[0] == "fpv" and abs(cur[1] - 5806.0) <= 4.0 and st_ui["b1_presses"] >= 1:
                    panel.set_b2(1, t_now)
                    st_ui["phase"] = "lock_fpv1"
                    st_ui["t_phase"] = t_now
                elif st_ui["b1_presses"] < 6:
                    panel.press_b1(t_now)
                    st_ui["b1_presses"] += 1

        elif ph == "lock_fpv1":
            if s["tgt"] is not None and s["tgt"]["kind"] == "fpv" and abs(float(s["tgt"]["mhz"]) - 5806.0) <= 4.0:
                if s["has_front_lock"] and not s["was_weak"]:
                    st_ui["fpv1_locked_ok"] = True
                if (t_now - st_ui["t_phase"]) >= 2.8:
                    # Press B1 while locked to step to Mavic (5780 MHz)
                    st_ui["phase"] = "jump_to_mav1"
                    st_ui["t_phase"] = t_now
                    panel.press_b1(t_now)
                    st_ui["b1_presses"] += 1

        elif ph == "jump_to_mav1":
            if s["tgt"] is not None:
                if s["tgt"]["kind"] == "mav" and abs(float(s["tgt"]["mhz"]) - 5780.0) <= 8.0:
                    # Trigger mid-lock Mavic hop 1.1 s from now!
                    hop_sig.hop_t_s = t_now + 1.1
                    st_ui["phase"] = "lock_mav1_and_hop"
                    st_ui["t_phase"] = t_now
                elif (t_now - st_ui["t_phase"]) >= 0.15 and st_ui["b1_presses"] < 12:
                    st_ui["t_phase"] = t_now
                    panel.press_b1(t_now)
                    st_ui["b1_presses"] += 1

        elif ph == "lock_mav1_and_hop":
            if s["tgt"] is not None and s["tgt"]["kind"] == "mav":
                if t_now < hop_sig.hop_t_s and s["has_front_lock"] and not s["was_weak"]:
                    st_ui["mav1_locked_ok"] = True
                if t_now > hop_sig.hop_t_s + 0.15 and s["was_weak"]:
                    if st_ui["t_weak_start"] is None:
                        st_ui["t_weak_start"] = t_now
                    if (t_now - st_ui["t_weak_start"]) >= 0.25 or "WEAK" in panel.text:
                        st_ui["mav1_weak_seen"] = True
                        panel.set_b2(0, t_now)
                        st_ui["phase"] = "resweep_after_hop"
                        st_ui["t_phase"] = t_now
                        st_ui["sweeps_at_drop"] = s["sweeps"]

        elif ph == "resweep_after_hop":
            if s["tgt"] is None:
                # Confirm stale 5780 Mavic was dropped on B2-out while weak
                if not any(q["kind"] == "mav" and abs(float(q["mhz"]) - 5780.0) <= 8.0 for q in s["srcs"]):
                    st_ui["mav1_dropped"] = True
                if s["sweeps"] > st_ui.get("sweeps_at_drop", 0):
                    mav2 = next(
                        (q for q in s["srcs"] if q["kind"] == "mav" and abs(float(q["mhz"]) - 5825.0) <= 8.0),
                        None,
                    )
                    if mav2 is not None:
                        st_ui["mav2_found_mhz"] = float(mav2["mhz"])
                        if s["sel"] is mav2:
                            panel.set_b2(1, t_now)
                            st_ui["phase"] = "relock_mav2"
                            st_ui["t_phase"] = t_now
                        else:
                            panel.press_b1(t_now)
                            st_ui["b1_presses"] += 1

        elif ph == "relock_mav2":
            if s["tgt"] is not None and s["tgt"]["kind"] == "mav" and abs(float(s["tgt"]["mhz"]) - 5825.0) <= 8.0:
                if s["has_front_lock"] and not s["was_weak"]:
                    st_ui["mav2_locked_ok"] = True
                if (t_now - st_ui["t_phase"]) >= 2.2:
                    st_ui["done"] = True

    a = make_scan_lock_args(scan_start=5740.0, scan_stop=5884.0, scan_step=16.0)
    with contextlib.redirect_stdout(io.StringIO()):
        head_app.scan_lock(
            a, oled=panel, panel=panel, log=_log, curves={0.0: cal2},
            rx=rx, imu_obj=imu, cal4=cal4, el_cal=cal_el, el_ref="c",
            now_fn=lambda: clock.t_s,
            sleep_fn=lambda dt: clock.advance(dt),
            stop_fn=lambda: st_ui["done"] or clock.t_s >= 26.0,
            on_tick=_on_tick,
        )

    ux = compute_osd_ux_metrics(panel.history)
    has_fpv1_list = any(k == "fpv" and abs(m - 5806.0) <= 4.0 for k, m in st_ui["listed_sweep1"])
    has_fpv2_list = any(k == "fpv" and abs(m - 5843.0) <= 4.0 for k, m in st_ui["listed_sweep1"])
    has_mav1_list = any(k == "mav" and abs(m - 5780.0) <= 8.0 for k, m in st_ui["listed_sweep1"])
    fpv1_end_err = float(np.median(st_ui["fpv1_track_errs"][-25:])) if len(st_ui["fpv1_track_errs"]) >= 5 else 99.0
    mav2_end_err = float(np.median(st_ui["mav2_track_errs"][-20:])) if len(st_ui["mav2_track_errs"]) >= 5 else 99.0
    weak_osd_seen = any(fr.parsed.mode == "WEAK" for fr in panel.history)
    flash_seen = ux.flash_blind_s >= 1.5   # at least 2 LOCK flashes (FPV1 + Mavic1 + Mavic2)

    ok = (
        has_fpv1_list
        and has_fpv2_list
        and has_mav1_list
        and len(st_ui["b1_visited"]) >= 2
        and st_ui["fpv1_locked_ok"]
        and (fpv1_end_err < 10.0)
        and st_ui["mav1_locked_ok"]
        and st_ui["mav1_weak_seen"]
        and weak_osd_seen
        and st_ui["mav1_dropped"]
        and (st_ui["mav2_found_mhz"] is not None)
        and st_ui["mav2_locked_ok"]
        and (mav2_end_err < 12.0)
        and flash_seen
    )
    list_s = ",".join(f"{k[0].upper()}{m:.0f}" for k, m in st_ui["listed_sweep1"]) or "none"
    return ScenarioResult(
        "scan_lock_full_ui",
        ok,
        f"sweep1=[{list_s}] B1={st_ui['b1_presses']} | FPV1={fpv1_end_err:.1f}° | "
        f"Mav5780->WEAK={st_ui['mav1_weak_seen']}->drop={st_ui['mav1_dropped']}->reacq@{st_ui['mav2_found_mhz'] or 0:.0f} "
        f"({mav2_end_err:.1f}°) | flash={ux.flash_blind_s:.1f}s t={clock.t_s:.1f}s",
        dict(
            listed_sweep1=st_ui["listed_sweep1"],
            b1_visited=st_ui["b1_visited"],
            b1_presses=st_ui["b1_presses"],
            fpv1_locked_ok=st_ui["fpv1_locked_ok"],
            fpv1_end_err=fpv1_end_err,
            mav1_locked_ok=st_ui["mav1_locked_ok"],
            mav1_weak_seen=st_ui["mav1_weak_seen"],
            weak_osd_seen=weak_osd_seen,
            mav1_dropped=st_ui["mav1_dropped"],
            mav2_found_mhz=st_ui["mav2_found_mhz"],
            mav2_locked_ok=st_ui["mav2_locked_ok"],
            mav2_end_err=mav2_end_err,
            flash_blind_s=ux.flash_blind_s,
            n_log_records=len(records),
            sim_t_s=clock.t_s,
        ),
    )


PHASE3B_SCENARIOS = [
    ("room_cal_to_outdoor_transfer", scen_room_cal_to_outdoor_transfer),
    ("quantized_osd_human_pilot", scen_quantized_osd_human_pilot),
    ("near_far_lna_desense", scen_near_far_lna_desense),
    ("udp_protocol_chaos", scen_udp_protocol_chaos),
    ("scan_lock_full_ui", scen_scan_lock_full_ui),
]


def main():
    ap = argparse.ArgumentParser(description="Phase 3B full-stack simulator stress scenarios")
    ap.add_argument("--only", nargs="*", choices=[n for n, _ in PHASE3B_SCENARIOS], default=None)
    args = ap.parse_args()

    dsp = PlutoDspC()
    selected = [(n, fn) for n, fn in PHASE3B_SCENARIOS if not args.only or n in args.only]
    print(f"Running {len(selected)} Phase 3B simulation scenario(s)...\n", flush=True)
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
