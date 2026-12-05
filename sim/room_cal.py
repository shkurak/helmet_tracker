"""1.5 m indoor upside-down calibration table simulator + real head_app.py cal pipeline.

Models the physical C3 pan/tilt calibration table (`head_app.py cal --upside-down --no-imu`):
  - Exact 3D patch coordinates (`pos_m`: az0, c, az1, el) rotated upside down around the table
    pan/tilt pivot at range `src_dist_m = 1.5 m`, producing authentic 2.9 deg near-field
    parallax and +-0.8 dB lever-arm spherical distance swing across tilt & pan rows.
  - 3D method-of-images room multipath reflections (whiteboard, side walls, ceiling, floor).
  - Realistic servo tilt linkage deadband/sag (`pitch != tilt` by 2-6 deg), exercising
    `head_app.row_keys(..., measured=True)`.
  - HMC7992 complex port-to-port switch leakage (`make_hmc7992_isolation_matrix`) + SNR noise.
  - Runs the EXACT production `head_app.save_cal` / `save_el_cal` / `load_cal_4ant` /
    `df_live.load_cal` in an isolated temp directory (never polluting repo `cal/`).

Canonical sign conventions (matching AGENTS.md & src/head_app.py):
  - Table world frame: +X = pan-0 forward, +Y = left (+pan), +Z = up (+pitch).
  - Upside-down helmet: rolled 180 deg around +X -> R_ph = diag(1, -1, -1).
  - Source azimuth `src_az_deg`: + = left in table frame (`pan == src_az` points at source).
  - Upside-down `grid_row`: `angle = pan - src_az` (+ = source to helmet LEFT).
  - Upside-down `save_el_cal`: `el = -(elev - pitch) = pitch - elev` (+ = source above helmet front).
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import math
import os
import sys
import tempfile
import threading
import time
from dataclasses import dataclass
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

import df_live
import head_app
from sim.antennas import AntennaArray, MaplePatch2D, inverted_t_array
from sim.frontend import make_hmc7992_isolation_matrix

_CHDIR_LOCK = threading.Lock()


@dataclass
class RoomWall:
    """Axis-aligned planar specular reflector in table-pivot world coordinates."""
    name: str
    axis: int          # 0 = X, 1 = Y, 2 = Z
    coord_m: float     # plane equation: p[axis] == coord_m
    refl_offset_db: float = 0.0   # offset added to RoomCalConfig.room_refl_db
    phase_rad: float = math.pi    # reflection phase shift


DEFAULT_ROOM_WALLS: tuple[RoomWall, ...] = (
    RoomWall("whiteboard_left", axis=1, coord_m=+1.15, refl_offset_db=+0.0, phase_rad=math.pi),
    RoomWall("wall_right",      axis=1, coord_m=-1.65, refl_offset_db=-2.5, phase_rad=2.4),
    RoomWall("ceiling",         axis=2, coord_m=+1.35, refl_offset_db=-1.5, phase_rad=2.9),
    RoomWall("floor_desk",      axis=2, coord_m=-0.95, refl_offset_db=-1.0, phase_rad=3.0),
    RoomWall("wall_back",       axis=0, coord_m=-1.10, refl_offset_db=-3.5, phase_rad=1.8),
)


@dataclass
class RoomCalConfig:
    """Physical and measurement parameters of a calibration table sweep."""
    src_dist_m: float = 1.5
    src_dh_m: float = 0.07
    src_az_deg: float = 0.0
    upside_down: bool = True
    tilts: tuple[float, ...] = (-5.0, 0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0)
    pan_span: float = 60.0
    pan_step: float = 2.0
    fc_mhz: float = 5800.0
    tone_mhz: float = 0.25
    gain_db: int = 44
    snr_ref_db: float = 28.0
    snr_noise_db: float = 0.45
    isolation_db: float = 25.0
    asymmetric_iso: bool = True
    room_refl_db: float = -16.0          # <= -80 disables room reflections (outdoor clean cal)
    walls: tuple[RoomWall, ...] = DEFAULT_ROOM_WALLS
    pivot_to_helmet_m: tuple[float, float, float] = (0.06, 0.0, 0.08)
    # Realistic servo tilt linkage deadband/sag (measured pitch differs from commanded tilt by 2-6 deg)
    tilt_sag_deg: float = -4.2           # static gravity sag of upside-down helmet on servo linkage
    tilt_scale: float = 1.08             # linkage ratio mismatch (cf. real 26 Nov grid)
    tilt_backlash_deg: float = 0.8       # serpentine/reversing hysteresis
    pitch_noise_deg: float = 0.18        # per-point IMU pitch measurement jitter
    record_pitch: bool = True            # False -> pitch=None (legacy pre-25-Nov grid)
    el_az: float = 10.0
    seed: int = 42


def outdoor_clean_cal_config(**overrides) -> RoomCalConfig:
    """Clean 10 m outdoor far-field calibration config (minimal parallax, no room walls, zero sag)."""
    params = dict(
        src_dist_m=10.0,
        src_dh_m=0.0,
        src_az_deg=0.0,
        upside_down=True,
        tilts=(-10.0, -5.0, 0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0),
        pan_span=60.0,
        pan_step=2.0,
        room_refl_db=-100.0,
        isolation_db=99.0,
        asymmetric_iso=False,
        snr_noise_db=0.15,
        tilt_sag_deg=0.0,
        tilt_scale=1.0,
        tilt_backlash_deg=0.0,
        pitch_noise_deg=0.05,
        pivot_to_helmet_m=(0.0, 0.0, 0.0),
        seed=142,
    )
    params.update(overrides)
    return RoomCalConfig(**params)


def _rot_table(pan_deg: float, pitch_deg: float) -> np.ndarray:
    """Platform-to-world rotation R_wp = R_z(+pan) @ R_y(-pitch).

    +pan turns platform nose LEFT (+Y_w); +pitch pitches platform nose UP (+Z_w).
    """
    ca, sa = math.cos(math.radians(pan_deg)), math.sin(math.radians(pan_deg))
    cp, sp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    rz = np.array([[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    ry = np.array([[cp, 0.0, -sp], [0.0, 1.0, 0.0], [sp, 0.0, cp]], dtype=np.float64)
    return rz @ ry


def _patch_gain_for_unit_vec(array: AntennaArray, port_name: str, u_h: np.ndarray, freq_mhz: float) -> float:
    """Evaluate a single patch's 3D gain (dB) for an arbitrary ray unit vector `u_h` in helmet frame."""
    port = array.ports[port_name]
    az_h = math.degrees(math.atan2(float(u_h[1]), float(u_h[0])))
    az_wrap = ((az_h + 180.0) % 360.0) - 180.0
    rear_ang = math.degrees(math.acos(max(-1.0, min(1.0, float(u_h[0])))))
    rear_frac = 0.0
    if array.head_shadow and rear_ang > 100.0:
        rear_frac = min(1.0, (rear_ang - 100.0) / 40.0)

    f_scale = float(freq_mhz) / 5800.0
    df_100 = (float(freq_mhz) - 5800.0) / 100.0
    az_loc, el_loc, theta = port.local_angles(u_h)
    sc = f_scale * port.bw_scale
    g = array.pattern.gain_db(az_loc * sc, el_loc * sc, min(180.0, theta * sc))
    g += port.gain_offset_db + port.freq_slope_db_per_100mhz * df_100
    if rear_frac > 0.0:
        rear_loss = -8.0 * rear_frac
        if port_name in array._rear_harmonics:
            freqs, amps, phases = array._rear_harmonics[port_name]
            rad = math.radians(az_wrap)
            asym = float(np.sum(amps * np.sin(freqs * rad + phases)))
        else:
            asym = array.rear_ripple_db * math.sin(math.radians(az_wrap * 2.0 + port.az_squint_deg * 3.0))
        c_extra = -array.rear_c_shadow_db * rear_frac if port_name == "c" else 0.0
        g += rear_loss + c_extra + asym * rear_frac
    return float(g)


def _image_point(p_src: np.ndarray, wall: RoomWall) -> np.ndarray:
    p_img = p_src.copy()
    p_img[wall.axis] = 2.0 * wall.coord_m - p_src[wall.axis]
    return p_img


def simulate_room_cal(array: AntennaArray, cfg: RoomCalConfig | None = None) -> tuple[list[dict], dict]:
    """Simulate a full pan x tilt calibration table sweep and return `(pts, sim_meta)`.

    `pts` uses the exact `head_app.py` `cal/head_grid_*.json` point schema:
        tilt, pan, pitch, snr1, snr2, ddb, [snr_c, d_rc, d_lc], [snr_el, d_el, d_el_c],
        shake_yaw, shake_pitch.
    """
    cfg = cfg or RoomCalConfig()
    rng = np.random.default_rng(cfg.seed)
    lam = 299.792458 / max(float(cfg.fc_mhz), 100.0)

    az_s = math.radians(cfg.src_az_deg)
    p_src_w = np.array([
        cfg.src_dist_m * math.cos(az_s),
        cfg.src_dist_m * math.sin(az_s),
        cfg.src_dh_m,
    ], dtype=np.float64)
    d_ref = float(np.linalg.norm(p_src_w))
    pivot_off = np.array(cfg.pivot_to_helmet_m, dtype=np.float64)
    r_ph = np.diag([1.0, -1.0, -1.0]) if cfg.upside_down else np.eye(3, dtype=np.float64)

    # Precompute room image sources if reflections enabled
    images: list[tuple[np.ndarray, float, float, float]] = []
    if cfg.room_refl_db > -80.0 and cfg.walls:
        for wall in cfg.walls:
            p_img = _image_point(p_src_w, wall)
            d_img_ref = float(np.linalg.norm(p_img))
            amp_refl = 10.0 ** ((cfg.room_refl_db + wall.refl_offset_db) / 20.0)
            images.append((p_img, d_img_ref, amp_refl, wall.phase_rad))

    leak_mat = make_hmc7992_isolation_matrix(
        array.port_order, cfg.isolation_db, asymmetric=cfg.asymmetric_iso, rng=rng,
    )

    pans = cfg.src_az_deg + np.arange(-cfg.pan_span, cfg.pan_span + 1e-6, cfg.pan_step)
    pts: list[dict] = []
    parallax_samples: list[float] = []
    dist_gain_db_vals: list[float] = []
    tilt_sag_by_row: dict[float, float] = {}

    for row_i, tl in enumerate(cfg.tilts):
        # Realistic servo tilt linkage deadband/sag (different from commanded tilt by 2-6 deg)
        backlash = cfg.tilt_backlash_deg * (1.0 if (row_i % 2 == 0) else -1.0)
        pitch_row_true = float(tl) * cfg.tilt_scale + cfg.tilt_sag_deg + backlash
        row_pitches: list[float] = []

        for pan in pans:
            pitch_true = pitch_row_true + float(rng.normal(0.0, 0.08))
            pitch_meas = pitch_true + float(rng.normal(0.0, cfg.pitch_noise_deg))
            row_pitches.append(pitch_meas)

            r_wp = _rot_table(float(pan), pitch_true)
            r_wh = r_wp @ r_ph
            p_center_w = r_wp @ pivot_off
            u_center_h = r_wh.T @ ((p_src_w - p_center_w) / max(float(np.linalg.norm(p_src_w - p_center_w)), 1e-6))

            # Compute exact complex RF voltage at every patch port (3D spherical LOS + room image reflections)
            v_ports: dict[str, complex] = {}
            for nm, port in array.ports.items():
                p_ant_w = p_center_w + r_wh @ port._pos
                r_los = p_src_w - p_ant_w
                d_los = max(float(np.linalg.norm(r_los)), 1e-3)
                u_los_h = r_wh.T @ (r_los / d_los)

                # Track near-field parallax and lever-arm distance gain swing
                if abs(float(pan) - cfg.src_az_deg) <= 0.5 * cfg.pan_step and nm in ("az0", "az1"):
                    dot = max(-1.0, min(1.0, float(np.dot(u_los_h, u_center_h))))
                    parallax_samples.append(math.degrees(math.acos(dot)))
                dist_gain_db_vals.append(20.0 * math.log10(d_ref / d_los))

                g_los_db = _patch_gain_for_unit_vec(array, nm, u_los_h, cfg.fc_mhz)
                ph_los = -2.0 * math.pi * d_los / lam
                v = (d_ref / d_los) * (10.0 ** (g_los_db / 20.0)) * complex(math.cos(ph_los), math.sin(ph_los))

                for p_img, d_img_ref, amp_refl, ph_wall in images:
                    r_im = p_img - p_ant_w
                    d_im = max(float(np.linalg.norm(r_im)), 1e-3)
                    u_im_h = r_wh.T @ (r_im / d_im)
                    g_im_db = _patch_gain_for_unit_vec(array, nm, u_im_h, cfg.fc_mhz)
                    ph_im = -2.0 * math.pi * d_im / lam + ph_wall
                    v += (
                        amp_refl
                        * (d_img_ref / d_im)
                        * (10.0 ** (g_im_db / 20.0))
                        * complex(math.cos(ph_im), math.sin(ph_im))
                    )
                v_ports[nm] = v

            # Apply HMC7992 switch leakage into selected port + measurement SNR noise
            snr_meas: dict[str, float] = {}
            for nm in array.port_order:
                v_sel = v_ports[nm]
                if leak_mat:
                    for onm in array.port_order:
                        if onm != nm:
                            coeff = leak_mat.get((nm, onm))
                            if coeff:
                                v_sel = v_sel + coeff * v_ports[onm]
                snr_meas[nm] = (
                    cfg.snr_ref_db
                    + 20.0 * math.log10(max(abs(v_sel), 1e-6))
                    + float(rng.normal(0.0, cfg.snr_noise_db))
                )

            pt: dict = dict(
                tilt=float(tl),
                pan=float(pan),
                pitch=float(pitch_meas) if cfg.record_pitch else None,
                snr1=float(snr_meas["az0"]),
                snr2=float(snr_meas["az1"]),
                ddb=float(snr_meas["az0"] - snr_meas["az1"]),
                shake_yaw=round(abs(float(rng.normal(0.004, 0.002))), 3),
                shake_pitch=round(abs(float(rng.normal(0.015, 0.006))), 3),
            )
            if "c" in snr_meas:
                pt["snr_c"] = round(float(snr_meas["c"]), 2)
                pt["d_rc"] = round(float(snr_meas["az0"] - snr_meas["c"]), 2)
                pt["d_lc"] = round(float(snr_meas["az1"] - snr_meas["c"]), 2)
            if "el" in snr_meas:
                pt["snr_el"] = round(float(snr_meas["el"]), 2)
                pt["d_el"] = round(float(snr_meas["el"] - 0.5 * (snr_meas["az0"] + snr_meas["az1"])), 2)
                if "c" in snr_meas:
                    pt["d_el_c"] = round(float(snr_meas["el"] - snr_meas["c"]), 2)
            pts.append(pt)

        tilt_sag_by_row[float(tl)] = float(np.median(row_pitches) - float(tl))

    sim_meta = dict(
        src_dist_m=cfg.src_dist_m,
        src_dh_m=cfg.src_dh_m,
        src_az_deg=cfg.src_az_deg,
        src_elev_deg=math.degrees(math.atan2(cfg.src_dh_m, cfg.src_dist_m)),
        upside_down=cfg.upside_down,
        room_refl_db=cfg.room_refl_db,
        isolation_db=cfg.isolation_db,
        near_field_parallax_deg=float(np.mean(parallax_samples)) if parallax_samples else 0.0,
        lever_arm_min_db=float(np.min(dist_gain_db_vals)) if dist_gain_db_vals else 0.0,
        lever_arm_max_db=float(np.max(dist_gain_db_vals)) if dist_gain_db_vals else 0.0,
        lever_arm_swing_db=(
            float(np.max(dist_gain_db_vals) - np.min(dist_gain_db_vals)) if dist_gain_db_vals else 0.0
        ),
        tilt_sag_by_row=tilt_sag_by_row,
        n_points=len(pts),
    )
    return pts, sim_meta


class _NullOled:
    def show(self, *args, **kwargs):
        pass


def run_real_head_app_cal(
    pts: list[dict],
    cfg: RoomCalConfig | None = None,
    *,
    src_az: float | None = None,
    src_dist: float | None = None,
    src_dh: float | None = None,
    upside_down: bool | None = None,
    fc: float | None = None,
    tone: float | None = None,
    gain: int | None = None,
    el_az: float | None = None,
    quiet: bool = True,
):
    """Run EXACT production `head_app.save_cal` / `save_el_cal` / `load_cal_4ant` / `df_live.load_cal`.

    Executes inside a temporary working directory so repository `cal/` is never modified.
    Returns `(cal4, cal_el, cal2, meta)`.
    """
    base = cfg or RoomCalConfig()
    a = argparse.Namespace(
        src_az=base.src_az_deg if src_az is None else float(src_az),
        src_dist=base.src_dist_m if src_dist is None else float(src_dist),
        src_dh=base.src_dh_m if src_dh is None else float(src_dh),
        upside_down=base.upside_down if upside_down is None else bool(upside_down),
        fc=base.fc_mhz if fc is None else float(fc),
        tone=base.tone_mhz if tone is None else float(tone),
        gain=base.gain_db if gain is None else int(gain),
        el_az=base.el_az if el_az is None else float(el_az),
    )
    tilts = sorted({float(p["tilt"]) for p in pts})
    ts = "sim_room_cal"
    elev = math.degrees(math.atan2(a.src_dh, a.src_dist))

    cal4 = None
    cal_el = None
    cal2 = None
    meta: dict = {}

    with _CHDIR_LOCK:
        prev_cwd = os.getcwd()
        with tempfile.TemporaryDirectory(prefix="mavic_room_cal_") as tmpdir:
            try:
                os.chdir(tmpdir)
                out_buf = io.StringIO()
                cm = contextlib.redirect_stdout(out_buf) if quiet else contextlib.nullcontext()
                with cm:
                    head_app.save_cal(a, tilts, pts, ts, time.time(), _NullOled())
                    if any(p.get("d_el") is not None or p.get("d_el_c") is not None for p in pts):
                        head_app.save_el_cal(a, pts, ts)

                grid_path = Path(f"cal/head_grid_{ts}.json")
                curve_path = Path(f"cal/head_curve_{ts}.json")
                el_path = Path(f"cal/head_el_{ts}.json")

                if grid_path.exists():
                    meta["grid_doc"] = json.loads(grid_path.read_text())
                if curve_path.exists():
                    meta["curve_doc"] = json.loads(curve_path.read_text())
                    cal4 = head_app.load_cal_4ant(curve_path)
                    try:
                        cal2 = df_live.load_cal(curve_path)
                    except SystemExit as ex:
                        meta["cal2_error"] = str(ex)
                if el_path.exists():
                    meta["el_doc"] = json.loads(el_path.read_text())
                    try:
                        cal_el = df_live.load_el_cal(el_path)
                    except SystemExit as ex:
                        meta["cal_el_error"] = str(ex)

                meta["row_keys_measured"] = head_app.row_keys(pts, a.upside_down, elev, measured=True)
                meta["row_keys_cmd"] = head_app.row_keys(pts, a.upside_down, elev, measured=False)
                meta["src_elev"] = elev
                if "curve_doc" in meta:
                    meta["chosen_row"] = meta["curve_doc"].get("row")
                    meta["chosen_tilt"] = meta["curve_doc"].get("tilt")
                meta["stdout"] = out_buf.getvalue()
            finally:
                os.chdir(prev_cwd)

    return cal4, cal_el, cal2, meta


def evaluate_cal_against_farfield(array: AntennaArray, cal4, cal_el, cal2=None,
                                  az_eval_span: float = 35.0,
                                  el_eval_span: tuple[float, float] = (-10.0, 30.0),
                                  freq_mhz: float = 5800.0) -> dict:
    """Measure pure far-field calibration transfer error (no flight noise) of `(cal4, cal_el, cal2)`."""
    az_angs = np.arange(-az_eval_span, az_eval_span + 1e-6, 1.0)
    az_errs = []
    az_bias = []
    for a in az_angs:
        gs = array.gains_db(float(a), 0.0, freq_mhz=freq_mhz)
        if cal4 is not None and "c" in gs:
            est, _ = head_app.angle_from_4ant(cal4, gs["az0"] - gs["c"], gs["az1"] - gs["c"])
        elif cal2 is not None:
            est, _ = df_live.angle_from(cal2, gs["az0"] - gs["az1"])
        else:
            est = None
        if est is not None:
            az_errs.append(abs(est - float(a)))
            az_bias.append(est - float(a))

    el_errs = []
    el_bias = []
    if cal_el is not None and "el" in array.ports:
        el_angs = np.arange(el_eval_span[0], el_eval_span[1] + 1e-6, 2.0)
        for e in el_angs:
            gs = array.gains_db(0.0, float(e), freq_mhz=freq_mhz)
            d_el = (gs["el"] - gs["c"]) if "c" in gs else (gs["el"] - 0.5 * (gs["az0"] + gs["az1"]))
            est_e, _ = df_live.angle_from(cal_el, d_el)
            if est_e is not None:
                el_errs.append(abs(est_e - float(e)))
                el_bias.append(est_e - float(e))

    return dict(
        az_rms_deg=float(np.sqrt(np.mean(np.square(az_errs)))) if az_errs else float("nan"),
        az_max_deg=float(np.max(az_errs)) if az_errs else float("nan"),
        az_bias_deg=float(np.mean(az_bias)) if az_bias else float("nan"),
        el_rms_deg=float(np.sqrt(np.mean(np.square(el_errs)))) if el_errs else float("nan"),
        el_max_deg=float(np.max(el_errs)) if el_errs else float("nan"),
        el_bias_deg=float(np.mean(el_bias)) if el_bias else float("nan"),
    )


def compare_indoor_vs_outdoor_cal(
    array: AntennaArray | None = None,
    indoor_cfg: RoomCalConfig | None = None,
    outdoor_cfg: RoomCalConfig | None = None,
) -> dict:
    """Compare a 1.5 m reflective indoor upside-down cal against a clean 10 m outdoor cal."""
    if array is None:
        array = inverted_t_array(splay_deg=30.0, el_tilt_deg=25.0, pattern=MaplePatch2D.from_measured())
    cfg_in = indoor_cfg or RoomCalConfig()
    cfg_out = outdoor_cfg or outdoor_clean_cal_config()

    pts_in, sim_in = simulate_room_cal(array, cfg_in)
    cal4_in, cal_el_in, cal2_in, meta_in = run_real_head_app_cal(pts_in, cfg_in)
    eval_in = evaluate_cal_against_farfield(array, cal4_in, cal_el_in, cal2_in, freq_mhz=cfg_in.fc_mhz)

    pts_out, sim_out = simulate_room_cal(array, cfg_out)
    cal4_out, cal_el_out, cal2_out, meta_out = run_real_head_app_cal(pts_out, cfg_out)
    eval_out = evaluate_cal_against_farfield(array, cal4_out, cal_el_out, cal2_out, freq_mhz=cfg_out.fc_mhz)

    return dict(
        indoor=dict(cal4=cal4_in, cal_el=cal_el_in, cal2=cal2_in, pts=pts_in, sim=sim_in, meta=meta_in, eval=eval_in),
        outdoor=dict(cal4=cal4_out, cal_el=cal_el_out, cal2=cal2_out, pts=pts_out, sim=sim_out, meta=meta_out, eval=eval_out),
        delta_az_rms_deg=eval_in["az_rms_deg"] - eval_out["az_rms_deg"],
        delta_el_rms_deg=eval_in["el_rms_deg"] - eval_out["el_rms_deg"],
    )
