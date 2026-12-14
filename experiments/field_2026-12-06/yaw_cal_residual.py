#!/usr/bin/env python3
"""Offline IMU + 10 Hz GPS yaw-calibration residual & roll/pitch accuracy analysis.

Analyzes real compass-less 10-inch quad flights from Field Test 4 (2026-12-06):
  - logs/field_2026-12-06/LOG00020.BFL (Pack 2, 147.4 s, 1.08 km, 1,447 G-frames)
  - logs/field_2026-12-06/LOG00019.BFL (Pack 1, 18.5 s, 134 m, 140 G-frames)

Reuses the exact BFL v2 decoder (_BFLReader / _dec_bfl_fields) from
analyze_field_20261206.py and WGS-84 ENU constants / +110 ms GPS lag convention
from plot_gps_quality.py.

Produces:
  - experiments/field_2026-12-06/figs/fig_yaw_cal_residual.png (200 DPI, 6-panel)
"""
from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec, GridSpecFromSubplotSpec
import numpy as np
from scipy.optimize import least_squares
from scipy.signal import savgol_filter

ROOT = Path(__file__).resolve().parent.parent.parent
EXP_DIR = Path(__file__).resolve().parent
LOG_DIR = ROOT / "logs" / "field_2026-12-06"
FIG_DIR = EXP_DIR / "figs"
FIG_DIR.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(EXP_DIR))
import analyze_field_20261206 as af  # noqa: E402
import plot_gps_quality as pgq  # noqa: E402

G_NOM = 9.80665
GPS_LAG_S = 0.110  # Verified +110 ms GPS lag (t_gps - t_imu)


def wrap180(deg: np.ndarray | float) -> np.ndarray | float:
    return (deg + 180.0) % 360.0 - 180.0


def load_bfl_full(path: Path) -> dict[str, Any]:
    """Decode all G-frames and full-rate IMU (imuQuaternion, accSmooth, gyroADC) from a BFL v2 log."""
    data = path.read_bytes()
    end = len(data)
    while end > 0 and data[end - 1] == 0xFF:
        end -= 1
    pos = 0
    hdr: dict[str, str] = {}
    while pos < end:
        nl = data.find(b"\n", pos)
        line = data[pos:nl]
        if line.startswith(b"H "):
            st = line[2:].decode("ascii", errors="replace").strip()
            if ":" in st:
                k, v = st.split(":", 1)
                hdr[k.strip()] = v.strip()
            pos = nl + 1
        else:
            break

    i_names = hdr["Field I name"].split(",")
    i_pred = [int(x) for x in hdr["Field I predictor"].split(",")]
    i_enc = [int(x) for x in hdr["Field I encoding"].split(",")]
    p_pred = [int(x) for x in hdr["Field P predictor"].split(",")]
    p_enc = [int(x) for x in hdr["Field P encoding"].split(",")]
    g_names = hdr["Field G name"].split(",")
    g_pred = [int(x) for x in hdr["Field G predictor"].split(",")]
    g_enc = [int(x) for x in hdr["Field G encoding"].split(",")]
    h_enc = [int(x) for x in hdr["Field H encoding"].split(",")]
    s_enc = [int(x) for x in hdr["Field S encoding"].split(",")]
    vbatref = int(hdr.get("vbatref", "0"))
    minmotor = int(hdr.get("motorOutput", "0,2047").split(",")[0])
    p_inc = int(hdr.get("P interval", "1"))
    acc_1g = float(hdr.get("acc_1G", "2048"))

    idx_t = i_names.index("time")
    idx_m0 = i_names.index("motor[0]")
    idx_q = [i_names.index(f"imuQuaternion[{k}]") for k in range(3)]
    idx_acc = [i_names.index(f"accSmooth[{k}]") for k in range(3)]
    idx_gyr = [i_names.index(f"gyroADC[{k}]") for k in range(3)]
    n_main = len(i_names)

    r = af._BFLReader(data[:end])
    r.pos = pos
    prev = [0] * n_main
    prev2 = [0] * n_main
    have_i = False
    last_t = 0
    home = [0, 0, 0]
    t0: int | None = None
    g_rows: list[list[int]] = []
    m_rows: list[tuple[int, ...]] = []

    while r.pos < r.n:
        sp = r.pos
        ft = r.read_byte()
        try:
            if ft == ord("I"):
                raw = af._dec_bfl_fields(r, i_enc)
                cur = [0] * n_main
                for k in range(n_main):
                    pr = i_pred[k]
                    cur[k] = raw[k] + (
                        cur[idx_m0] if pr == 5 else vbatref if pr == 9 else minmotor if pr == 11 else 0
                    )
                if have_i and (cur[idx_t] < last_t - 100000 or cur[idx_t] > last_t + 60_000_000):
                    raise ValueError("t")
                if t0 is None:
                    t0 = cur[idx_t]
                prev2 = prev = cur
                last_t = cur[idx_t]
                have_i = True
                m_rows.append((
                    cur[idx_t],
                    cur[idx_q[0]], cur[idx_q[1]], cur[idx_q[2]],
                    cur[idx_acc[0]], cur[idx_acc[1]], cur[idx_acc[2]],
                    cur[idx_gyr[0]], cur[idx_gyr[1]], cur[idx_gyr[2]],
                ))
            elif ft == ord("P"):
                if not have_i:
                    raise ValueError("P")
                raw = af._dec_bfl_fields(r, p_enc)
                cur = [0] * n_main
                for k in range(n_main):
                    pr = p_pred[k]
                    if pr == 0:
                        cur[k] = raw[k]
                    elif pr == 1:
                        cur[k] = raw[k] + prev[k]
                    elif pr == 2:
                        cur[k] = raw[k] + (2 * prev[k] - prev2[k])
                    elif pr == 3:
                        cur[k] = raw[k] + int((prev[k] + prev2[k]) / 2)
                    elif pr == 6:
                        cur[k] = prev[k] + p_inc
                    else:
                        raise ValueError(pr)
                if cur[idx_t] < last_t or cur[idx_t] > last_t + 5_000_000:
                    raise ValueError("t")
                prev2 = prev
                prev = cur
                last_t = cur[idx_t]
                m_rows.append((
                    cur[idx_t],
                    cur[idx_q[0]], cur[idx_q[1]], cur[idx_q[2]],
                    cur[idx_acc[0]], cur[idx_acc[1]], cur[idx_acc[2]],
                    cur[idx_gyr[0]], cur[idx_gyr[1]], cur[idx_gyr[2]],
                ))
            elif ft == ord("H"):
                home = af._dec_bfl_fields(r, h_enc)
            elif ft == ord("G"):
                raw = af._dec_bfl_fields(r, g_enc)
                cur = [0] * len(g_names)
                for k in range(len(g_names)):
                    pr = g_pred[k]
                    cur[k] = raw[k] + (
                        home[0] if pr == 7 and g_names[k] == "GPS_coord[0]" else
                        home[1] if pr == 7 and g_names[k] == "GPS_coord[1]" else
                        last_t if pr == 10 else 0
                    )
                g_rows.append(cur)
            elif ft == ord("S"):
                _ = af._dec_bfl_fields(r, s_enc)
            elif ft == ord("E"):
                ev = r.read_byte()
                if ev == 0:
                    _ = r.read_uvarint()
                elif ev == 13:
                    fn = r.read_byte()
                    if fn & 128:
                        r.pos += 4
                    else:
                        _ = r.read_svarint()
                elif ev in (14, 30, 40):
                    _ = r.read_uvarint()
                    _ = r.read_uvarint()
                elif ev == 15:
                    _ = r.read_uvarint()
                elif ev == 255:
                    if r.data[r.pos:r.pos + 11] == b"End of log\x00":
                        break
                    raise ValueError("end")
                else:
                    raise ValueError(ev)
            else:
                raise ValueError(ft)
        except Exception:
            r.pos = sp + 1
            while r.pos < r.n and r.data[r.pos] != ord("I"):
                r.pos += 1

    assert t0 is not None
    m = np.array(m_rows, dtype=np.float64)
    g = np.array(g_rows, dtype=np.int64)

    mt_raw = (m[:, 0] - t0) / 1e6
    qraw = m[:, 1:4]
    acc_raw = m[:, 4:7] * (G_NOM / acc_1g)
    gyr_raw = m[:, 7:10]  # deg/s (gyro_scale = 1.0)

    # Filter corrupted single BFL P-frames immediately preceding SD-card resyncs
    good = (
        (np.max(np.abs(acc_raw), axis=1) < 60.0)
        & (np.max(np.abs(qraw), axis=1) <= 32768.0)
        & (np.max(np.abs(gyr_raw), axis=1) < 500.0)
    )
    mt = mt_raw[good]
    qraw = qraw[good]
    acc = acc_raw[good]
    gyr = gyr_raw[good]

    # Betaflight imuQuaternion[0..2] = Q15 int16 (/ 32767.0) for (qx, qy, qz), qw >= 0
    qx = np.clip(qraw[:, 0] / 32767.0, -1.0, 1.0)
    qy = np.clip(qraw[:, 1] / 32767.0, -1.0, 1.0)
    qz = np.clip(qraw[:, 2] / 32767.0, -1.0, 1.0)
    qw = np.sqrt(np.clip(1.0 - (qx * qx + qy * qy + qz * qz), 0.0, 1.0))
    Q_bf = np.column_stack([qw, qx, qy, qz])

    # GPS arrays (WGS-84 ENU from plot_gps_quality)
    gt = (g[:, 0] - t0) / 1e6
    lat = g[:, 2] / 1e7
    lon = g[:, 3] / 1e7
    N = (lat - pgq.HELMET_LAT) * pgq.M_PER_DEG_LAT
    E = (lon - pgq.HELMET_LON) * pgq.M_PER_DEG_LON
    alt_rel = g[:, 4] / 10.0 - g[0, 4] / 10.0
    spd = g[:, 5] / 100.0
    crs = g[:, 6] / 10.0
    vN = g[:, 7] / 100.0
    vE = g[:, 8] / 100.0
    vD = g[:, 9] / 100.0

    # Uniform 10 Hz GPS grid for Savitzky-Golay (0.5 s quadratic) velocity differentiation
    t_g = np.arange(math.ceil(gt[0] * 10.0) / 10.0, gt[-1], 0.100)
    vE_u = np.interp(t_g, gt, vE)
    vN_u = np.interp(t_g, gt, vN)
    vU_u = np.interp(t_g, gt, -vD)
    spd_u = np.hypot(vE_u, vN_u)
    crs_u = np.degrees(np.arctan2(vE_u, vN_u)) % 360.0
    dt_near = np.min(np.abs(t_g[:, None] - gt[None, :]), axis=1)

    aE_g = savgol_filter(vE_u, 5, 2, deriv=1, delta=0.100)
    aN_g = savgol_filter(vN_u, 5, 2, deriv=1, delta=0.100)
    aU_g = savgol_filter(vU_u, 5, 2, deriv=1, delta=0.100)
    f_gps = np.column_stack([aE_g, aN_g, aU_g + G_NOM])

    # Uniform 100 Hz IMU grid (linearly interpolates across brief 45-190 ms SD-card flush drops)
    t_imu = np.arange(0.0, mt[-1], 0.01)
    gyr_100 = np.column_stack([np.interp(t_imu, mt, gyr[:, c]) for c in range(3)])
    acc_100 = np.column_stack([np.interp(t_imu, mt, acc[:, c]) for c in range(3)])

    return dict(
        name=path.name, hdr=hdr, acc_1g=acc_1g,
        n_imu_raw=len(mt_raw), n_imu_dropped=int((~good).sum()),
        mt=mt, qraw=qraw, Q_bf=Q_bf, acc=acc, gyr=gyr,
        t_imu=t_imu, gyr_100=gyr_100, acc_100=acc_100,
        gt=gt, E=E, N=N, alt_rel=alt_rel, spd=spd, crs=crs, vE=vE, vN=vN, vD=vD,
        t_g=t_g, vE_u=vE_u, vN_u=vN_u, vU_u=vU_u, spd_u=spd_u, crs_u=crs_u,
        dt_near=dt_near, aE_g=aE_g, aN_g=aN_g, aU_g=aU_g, f_gps=f_gps,
        ah_g=np.hypot(aE_g, aN_g),
    )


def quat_to_R(Q: np.ndarray) -> np.ndarray:
    """Body-to-world rotation matrix R(q) for (N, 4) quaternions [qw, qx, qy, qz]."""
    w, x, y, z = Q[:, 0], Q[:, 1], Q[:, 2], Q[:, 3]
    R = np.empty((len(w), 3, 3), dtype=np.float64)
    R[:, 0, 0] = 1.0 - 2.0 * (y * y + z * z)
    R[:, 0, 1] = 2.0 * (x * y - w * z)
    R[:, 0, 2] = 2.0 * (x * z + w * y)
    R[:, 1, 0] = 2.0 * (x * y + w * z)
    R[:, 1, 1] = 1.0 - 2.0 * (x * x + z * z)
    R[:, 1, 2] = 2.0 * (y * z - w * x)
    R[:, 2, 0] = 2.0 * (x * z - w * y)
    R[:, 2, 1] = 2.0 * (y * z + w * x)
    R[:, 2, 2] = 1.0 - 2.0 * (x * x + y * y)
    return R


def euler_to_R(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ], dtype=np.float64)


def integrate_gyro_rodrigues(
    t: np.ndarray, gyr_deg: np.ndarray, q_init: tuple[float, float, float, float],
    bias: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> np.ndarray:
    """Pure 6-DOF compass-less quaternion propagation via trapezoidal Rodrigues steps."""
    n = len(t)
    Q = np.empty((n, 4), dtype=np.float64)
    w, x, y, z = q_init
    Q[0] = q_init
    d2r = math.pi / 180.0
    bx, by, bz = bias
    for i in range(1, n):
        dti = t[i] - t[i - 1]
        if dti <= 0.0 or dti > 1.0:
            Q[i] = (w, x, y, z)
            continue
        gx = (0.5 * (gyr_deg[i - 1, 0] + gyr_deg[i, 0]) - bx) * d2r
        gy = (0.5 * (gyr_deg[i - 1, 1] + gyr_deg[i, 1]) - by) * d2r
        gz = (0.5 * (gyr_deg[i - 1, 2] + gyr_deg[i, 2]) - bz) * d2r
        om = math.sqrt(gx * gx + gy * gy + gz * gz)
        ang = 0.5 * om * dti
        if ang > 1e-12:
            s = math.sin(ang) / om
            c = math.cos(ang)
            dqw, dqx, dqy, dqz = c, gx * s, gy * s, gz * s
            nw = w * dqw - x * dqx - y * dqy - z * dqz
            nx = w * dqx + x * dqw + y * dqz - z * dqy
            ny = w * dqy - x * dqz + y * dqw + z * dqx
            nz = w * dqz + x * dqy - y * dqx + z * dqw
            inv = 1.0 / math.sqrt(nw * nw + nx * nx + ny * ny + nz * nz)
            w, x, y, z = nw * inv, nx * inv, ny * inv, nz * inv
        Q[i] = (w, x, y, z)
    return Q


def smooth_and_sample_world(
    t_imu: np.ndarray, aw_100: np.ndarray, t_g: np.ndarray, lag_s: float = GPS_LAG_S, win_s: float = 0.30,
) -> np.ndarray:
    """Boxcar-smooth 100 Hz world specific force to match SG5 GPS derivative and sample at t_g - lag_s."""
    n_k = max(1, int(round(win_s / 0.01)))
    kern = np.ones(n_k, dtype=np.float64) / n_k
    aw_s = np.column_stack([np.convolve(aw_100[:, c], kern, mode="same") for c in range(3)])
    return np.column_stack([np.interp(t_g - lag_s, t_imu, aw_s[:, c]) for c in range(3)])


def solve_yaw_2d(ax: np.ndarray, ay: np.ndarray, aE: np.ndarray, aN: np.ndarray) -> tuple[float, float, float]:
    """Closed-form 2D Kabsch proper rotation (det=+1) psi_deg minimizing ||R_z(psi)[ax,ay] - [aE,aN]||^2."""
    c = float(np.sum(ax * aE + ay * aN))
    s = float(np.sum(ax * aN - ay * aE))
    return math.degrees(math.atan2(s, c)), c, s


def err_stats(vals_deg: np.ndarray) -> dict[str, float]:
    v = np.asarray(vals_deg, dtype=np.float64)
    av = np.abs(v)
    return dict(
        n=int(len(v)),
        rms=float(np.sqrt(np.mean(v * v))),
        median_abs=float(np.median(av)),
        iqr=float(np.percentile(v, 75) - np.percentile(v, 25)),
        p90_abs=float(np.percentile(av, 90)),
        max_abs=float(np.max(av)),
        mean=float(np.mean(v)),
    )


def evaluate_windows(
    t_g: np.ndarray, valid: np.ndarray, ah_g: np.ndarray,
    ax_i: np.ndarray, ay_i: np.ndarray, aE_g: np.ndarray, aN_g: np.ndarray,
    win_s: float = 15.0, thr: float = 2.0, min_pts: int = 5,
) -> dict[str, Any]:
    """Compute independent local window yaw solutions, constant/linear fits, and LOWO-CV."""
    wt, wpsi, wn, wc, ws, wbounds = [], [], [], [], [], []
    for t0 in np.arange(0.0, t_g[-1], win_s):
        mc = valid & (t_g >= t0) & (t_g < t0 + win_s) & (ah_g > thr)
        if int(mc.sum()) < min_pts:
            continue
        ps, c, s = solve_yaw_2d(ax_i[mc], ay_i[mc], aE_g[mc], aN_g[mc])
        wt.append(float(np.mean(t_g[mc])))
        wpsi.append(ps)
        wn.append(int(mc.sum()))
        wc.append(c)
        ws.append(s)
        wbounds.append((float(t0), float(min(t0 + win_s, t_g[-1]))))

    wt_a = np.array(wt, dtype=np.float64)
    wp_a = np.degrees(np.unwrap(np.radians(wpsi))) if len(wpsi) else np.array([], dtype=np.float64)
    wc_a = np.array(wc, dtype=np.float64)
    ws_a = np.array(ws, dtype=np.float64)
    wn_a = np.array(wn, dtype=int)

    if len(wt_a) == 0:
        return dict(n_win=0)

    # Global constant (vector-weighted)
    psi_const = math.degrees(math.atan2(float(np.sum(ws_a)), float(np.sum(wc_a))))
    res_const = wrap180(wp_a - psi_const)

    out: dict[str, Any] = dict(
        n_win=int(len(wt_a)),
        total_pts=int(np.sum(wn_a)),
        t=wt_a, psi=wp_a, n_pts=wn_a, bounds=wbounds,
        psi_const_deg=psi_const,
        res_const=res_const,
        stats_const=err_stats(res_const),
    )

    if len(wt_a) >= 3:
        sl, ic = np.polyfit(wt_a, wp_a, 1)
        res_lin = wrap180(wp_a - (ic + sl * wt_a))
        # Leave-One-Window-Out CV
        lowo_c = np.empty(len(wt_a))
        lowo_l = np.empty(len(wt_a))
        for i in range(len(wt_a)):
            tr = np.arange(len(wt_a)) != i
            pc_i = math.degrees(math.atan2(float(np.sum(ws_a[tr])), float(np.sum(wc_a[tr]))))
            lowo_c[i] = wrap180(wp_a[i] - pc_i)
            sl_i, ic_i = np.polyfit(wt_a[tr], wp_a[tr], 1)
            lowo_l[i] = wrap180(wp_a[i] - (ic_i + sl_i * wt_a[i]))
        out.update(
            lin_intercept_deg=float(ic),
            lin_slope_deg_s=float(sl),
            lin_slope_deg_min=float(sl * 60.0),
            res_lin=res_lin,
            stats_lin=err_stats(res_lin),
            lowo_const=lowo_c,
            stats_lowo_const=err_stats(lowo_c),
            lowo_lin=lowo_l,
            stats_lowo_lin=err_stats(lowo_l),
        )
    return out


def find_discrete_events(
    t_g: np.ndarray, valid: np.ndarray, ah_g: np.ndarray,
    ax_i: np.ndarray, ay_i: np.ndarray, aE_g: np.ndarray, aN_g: np.ndarray,
    thr: float = 3.0, min_pts: int = 5, merge_gap_s: float = 1.0,
) -> list[dict[str, Any]]:
    """Extract discrete high-acceleration maneuver events (contiguous |a_h| > thr runs)."""
    m = valid & (ah_g > thr)
    idx = np.where(m)[0]
    if len(idx) == 0:
        return []
    runs: list[list[int]] = [[int(idx[0])]]
    for k in idx[1:]:
        if t_g[k] - t_g[runs[-1][-1]] <= merge_gap_s:
            runs[-1].append(int(k))
        else:
            runs.append([int(k)])
    events = []
    for run in runs:
        if len(run) < min_pts:
            continue
        sel = np.array(run, dtype=int)
        ps, c, s = solve_yaw_2d(ax_i[sel], ay_i[sel], aE_g[sel], aN_g[sel])
        events.append(dict(
            t_start=float(t_g[sel[0]]), t_end=float(t_g[sel[-1]]),
            t_mid=float(np.mean(t_g[sel])), n=int(len(sel)),
            max_ah=float(np.max(ah_g[sel])), psi=ps, c=c, s=s,
        ))
    return events


def fit_6param_pure_gyro(
    d: dict[str, Any], valid_mask: np.ndarray, psi_init_rad: float,
) -> dict[str, Any]:
    """Fit 6-parameter strictly compass-less gyro model (bx, by, bz, d_roll, d_pitch, psi0) against 3D f_gps."""
    t_imu = d["t_imu"]
    gyr_100 = d["gyr_100"]
    acc_100 = d["acc_100"]
    q0 = tuple(float(v) for v in d["Q_bf"][0])
    t_g = d["t_g"]
    f_gps = d["f_gps"]
    idx_g = np.where(valid_mask)[0]

    def residuals(params: np.ndarray) -> np.ndarray:
        bx, by, bz, dr, dp, psi0 = params
        Q = integrate_gyro_rodrigues(t_imu, gyr_100, q0, (bx, by, bz))
        aw = np.einsum("ijk,ik->ij", quat_to_R(Q), acc_100) @ euler_to_R(dr, dp, psi0).T
        pred = smooth_and_sample_world(t_imu, aw, t_g[idx_g])
        return (pred - f_gps[idx_g]).ravel()

    x0 = np.array([0.0, 0.0, 0.0, 0.0, 0.0, psi_init_rad], dtype=np.float64)
    res = least_squares(
        residuals, x0,
        bounds=([-1.0, -1.0, -1.0, -0.35, -0.35, -math.pi], [1.0, 1.0, 1.0, 0.35, 0.35, math.pi]),
        x_scale="jac",
    )
    bx, by, bz, dr, dp, psi0 = [float(v) for v in res.x]
    Q = integrate_gyro_rodrigues(t_imu, gyr_100, q0, (bx, by, bz))
    R_body_to_bf = quat_to_R(Q)
    Rw_level = euler_to_R(dr, dp, 0.0)
    Rw_enu = euler_to_R(dr, dp, psi0)
    aw_level = np.einsum("ijk,ik->ij", R_body_to_bf, acc_100) @ Rw_level.T
    aw_enu = np.einsum("ijk,ik->ij", R_body_to_bf, acc_100) @ Rw_enu.T
    R_body_to_enu = np.einsum("ab,nbc->nac", Rw_enu, R_body_to_bf)
    return dict(
        bx=bx, by=by, bz=bz, dr=dr, dp=dp, psi0=psi0,
        Q=Q, R_body_to_enu=R_body_to_enu,
        aw_level_g=smooth_and_sample_world(t_imu, aw_level, t_g),
        aw_enu_g=smooth_and_sample_world(t_imu, aw_enu, t_g),
    )


def compute_tilt_residual(f_imu_enu: np.ndarray, f_gps: np.ndarray, mask: np.ndarray) -> dict[str, Any]:
    """Compute 3D specific-force direction error (deg) and decomposed tilt error (roll/pitch approx)."""
    fi = f_imu_enu[mask]
    fg = f_gps[mask]
    ni = np.linalg.norm(fi, axis=1)
    ng = np.linalg.norm(fg, axis=1)
    cos_a = np.sum(fi * fg, axis=1) / np.maximum(ni * ng, 1e-9)
    ang3d = np.degrees(np.arccos(np.clip(cos_a, -1.0, 1.0)))
    # Decomposed East-tilt and North-tilt angle residuals (orthogonal horizontal tilt components):
    # Tilt of unit vector f_hat projected on E and N:
    fi_hat = fi / np.maximum(ni[:, None], 1e-9)
    fg_hat = fg / np.maximum(ng[:, None], 1e-9)
    # Small-angle cross-product f_hat_imu x f_hat_gps gives exact 3D rotation vector error (rad)
    rot_err = np.degrees(np.cross(fi_hat, fg_hat))
    tilt_E = rot_err[:, 0]  # rotation around E axis (~pitch/roll)
    tilt_N = rot_err[:, 1]  # rotation around N axis (~roll/pitch)
    err_vec = fi - fg
    return dict(
        ang3d=ang3d,
        rms_3d=float(np.sqrt(np.mean(ang3d ** 2))),
        med_3d=float(np.median(ang3d)),
        p90_3d=float(np.percentile(ang3d, 90)),
        rms_axis_E=float(np.sqrt(np.mean(tilt_E ** 2))),
        rms_axis_N=float(np.sqrt(np.mean(tilt_N ** 2))),
        rms_aE=float(np.sqrt(np.mean(err_vec[:, 0] ** 2))),
        rms_aN=float(np.sqrt(np.mean(err_vec[:, 1] ** 2))),
        rms_aU=float(np.sqrt(np.mean(err_vec[:, 2] ** 2))),
        rms_2d_H=float(np.sqrt(np.mean(err_vec[:, 0] ** 2 + err_vec[:, 1] ** 2))),
    )


def analyze_flight(d: dict[str, Any], static_t_max: float, active_t_min: float, do_lowo6: bool = True) -> dict[str, Any]:
    mt = d["mt"]
    t_imu = d["t_imu"]
    t_g = d["t_g"]
    valid = (d["dt_near"] < 0.08) & (t_g > active_t_min) & (t_g < mt[-1] - 0.5)

    # 1. Verify Betaflight imuQuaternion (Q15 /32767, body->world NWU)
    R_bf = quat_to_R(d["Q_bf"])
    aw_bf_raw = np.einsum("ijk,ik->ij", R_bf, d["acc"])
    aw_bf_T = np.einsum("ikj,ik->ij", R_bf, d["acc"])  # R^T check
    st = mt < static_t_max
    static_check = dict(
        n=int(st.sum()),
        acc_body_mean=d["acc"][st].mean(axis=0),
        aw_R_mean=aw_bf_raw[st].mean(axis=0),
        aw_R_std=aw_bf_raw[st].std(axis=0),
        aw_RT_mean=aw_bf_T[st].mean(axis=0),
        max_q_norm=float(np.max(np.linalg.norm(d["qraw"] / 32767.0, axis=1))),
    )

    aw_bf_100 = np.column_stack([np.interp(t_imu, mt, aw_bf_raw[:, c]) for c in range(3)])
    aw_bf_g = smooth_and_sample_world(t_imu, aw_bf_100, t_g)
    r_Z_bf = float(np.corrcoef(d["aU_g"][valid], aw_bf_g[valid, 2] - G_NOM)[0, 1])
    ah_bf_g = np.hypot(aw_bf_g[:, 0], aw_bf_g[:, 1])
    r_ah_bf = float(np.corrcoef(d["ah_g"][valid], ah_bf_g[valid])[0, 1])
    f_imu_norm = np.linalg.norm(aw_bf_g, axis=1)
    f_gps_norm = np.linalg.norm(d["f_gps"], axis=1)
    r_fnorm = float(np.corrcoef(f_imu_norm[valid], f_gps_norm[valid])[0, 1])
    fnorm_bias = float(np.mean(f_imu_norm[valid] - f_gps_norm[valid]))
    fnorm_rms = float(np.sqrt(np.mean((f_imu_norm[valid] - f_gps_norm[valid]) ** 2)))

    # Yaw slew of Betaflight imuQuaternion
    yaw_bf_deg = np.degrees(np.unwrap(np.arctan2(R_bf[:, 1, 0], R_bf[:, 0, 0])))

    # Raw BF windows (full flight & post-slew t > 15 s)
    win_bf_all = evaluate_windows(t_g, valid, d["ah_g"], aw_bf_g[:, 0], aw_bf_g[:, 1], d["aE_g"], d["aN_g"], 15.0, 2.0)
    win_bf_post = evaluate_windows(t_g, valid & (t_g > 15.0), d["ah_g"], aw_bf_g[:, 0], aw_bf_g[:, 1], d["aE_g"], d["aN_g"], 15.0, 2.0)
    # BF raw tilt residual (using BF's NWU->ENU +90 deg rotation, post-slew t > 15 s)
    aw_bf_enu_90 = np.column_stack([-aw_bf_g[:, 1], aw_bf_g[:, 0], aw_bf_g[:, 2]])
    tilt_bf_post = compute_tilt_residual(aw_bf_enu_90, d["f_gps"], valid & (t_g > 15.0)) if (valid & (t_g > 15.0)).sum() > 10 else None

    # 2. Pure 6-DOF Gyro (0 bias, initialized from static Q_bf[0], ZERO GPS-COG yaw hack!)
    q0 = tuple(float(v) for v in d["Q_bf"][0])
    Q_pg0 = integrate_gyro_rodrigues(t_imu, d["gyr_100"], q0, (0.0, 0.0, 0.0))
    R_pg0 = quat_to_R(Q_pg0)
    aw_pg0_100 = np.einsum("ijk,ik->ij", R_pg0, d["acc_100"])
    aw_pg0_g = smooth_and_sample_world(t_imu, aw_pg0_100, t_g)
    r_Z_pg0 = float(np.corrcoef(d["aU_g"][valid], aw_pg0_g[valid, 2] - G_NOM)[0, 1])
    r_ah_pg0 = float(np.corrcoef(d["ah_g"][valid], np.hypot(aw_pg0_g[valid, 0], aw_pg0_g[valid, 1]))[0, 1])

    hi2 = valid & (d["ah_g"] > 2.0)
    psi_pg0_deg, _, _ = solve_yaw_2d(aw_pg0_g[hi2, 0], aw_pg0_g[hi2, 1], d["aE_g"][hi2], d["aN_g"][hi2])
    aw_pg0_enu = aw_pg0_g @ euler_to_R(0.0, 0.0, math.radians(psi_pg0_deg)).T
    tilt_pg0 = compute_tilt_residual(aw_pg0_enu, d["f_gps"], valid)

    win_pg0_2 = evaluate_windows(t_g, valid, d["ah_g"], aw_pg0_g[:, 0], aw_pg0_g[:, 1], d["aE_g"], d["aN_g"], 15.0, 2.0)
    win_pg0_3 = evaluate_windows(t_g, valid, d["ah_g"], aw_pg0_g[:, 0], aw_pg0_g[:, 1], d["aE_g"], d["aN_g"], 15.0, 3.0)
    events_pg0_3 = find_discrete_events(t_g, valid, d["ah_g"], aw_pg0_g[:, 0], aw_pg0_g[:, 1], d["aE_g"], d["aN_g"], 3.0, 5)

    # Aerodynamic drag check on R(q)*accSmooth vs a_gps
    resE0 = d["aE_g"][valid] - aw_pg0_enu[valid, 0]
    resN0 = d["aN_g"][valid] - aw_pg0_enu[valid, 1]
    vE_v, vN_v = d["vE_u"][valid], d["vN_u"][valid]
    k_drag_acc = -float(np.sum(resE0 * vE_v + resN0 * vN_v) / np.maximum(np.sum(vE_v ** 2 + vN_v ** 2), 1e-6))
    rms2d_no_drag = float(np.sqrt(np.mean(resE0 ** 2 + resN0 ** 2)))
    rms2d_w_drag = float(np.sqrt(np.mean((resE0 + k_drag_acc * vE_v) ** 2 + (resN0 + k_drag_acc * vN_v) ** 2)))

    # 3. 6-parameter offline compass-less IMU + GPS-accel fit (bx, by, bz, d_roll, d_pitch, psi0)
    fit6 = fit_6param_pure_gyro(d, valid, math.radians(psi_pg0_deg))
    tilt_fit6 = compute_tilt_residual(fit6["aw_enu_g"], d["f_gps"], valid)
    win_fit6_2 = evaluate_windows(t_g, valid, d["ah_g"], fit6["aw_level_g"][:, 0], fit6["aw_level_g"][:, 1], d["aE_g"], d["aN_g"], 15.0, 2.0)
    win_fit6_3 = evaluate_windows(t_g, valid, d["ah_g"], fit6["aw_level_g"][:, 0], fit6["aw_level_g"][:, 1], d["aE_g"], d["aN_g"], 15.0, 3.0)
    events_fit6_3 = find_discrete_events(t_g, valid, d["ah_g"], fit6["aw_level_g"][:, 0], fit6["aw_level_g"][:, 1], d["aE_g"], d["aN_g"], 3.0, 5)

    # True out-of-sample LOWO-CV for the 6-parameter model (hold out each 15 s window from the 6-param fit!)
    lowo6_err = None
    stats_lowo6 = None
    if do_lowo6 and win_fit6_2["n_win"] >= 4:
        errs = []
        for t_lo, t_hi in win_fit6_2["bounds"]:
            m_tr = valid & ~((t_g >= t_lo) & (t_g < t_hi))
            m_te = valid & (t_g >= t_lo) & (t_g < t_hi) & (d["ah_g"] > 2.0)
            f_tr = fit_6param_pure_gyro(d, m_tr, fit6["psi0"])
            # Evaluate held-out window yaw residual relative to f_tr's predicted psi0
            ps_te, _, _ = solve_yaw_2d(
                f_tr["aw_level_g"][m_te, 0], f_tr["aw_level_g"][m_te, 1],
                d["aE_g"][m_te], d["aN_g"][m_te],
            )
            errs.append(float(wrap180(ps_te - math.degrees(f_tr["psi0"]))))
        lowo6_err = np.array(errs, dtype=np.float64)
        stats_lowo6 = err_stats(lowo6_err)

    # 4. Tilt-only thrust accel (g*tan(tilt)) vs a_gps -> aero drag & ambient wind separation!
    R6 = fit6["R_body_to_enu"]
    tE = np.interp(t_g - GPS_LAG_S, t_imu, R6[:, 0, 2])
    tN = np.interp(t_g - GPS_LAG_S, t_imu, R6[:, 1, 2])
    tU = np.interp(t_g - GPS_LAG_S, t_imu, R6[:, 2, 2])
    aE_thr = G_NOM * tE / np.maximum(tU, 0.2)
    aN_thr = G_NOM * tN / np.maximum(tU, 0.2)
    n_v = int(valid.sum())
    A_mat = np.vstack([
        np.column_stack([vE_v, -np.ones(n_v), np.zeros(n_v)]),
        np.column_stack([vN_v, np.zeros(n_v), -np.ones(n_v)]),
    ])
    b_vec = np.concatenate([aE_thr[valid] - d["aE_g"][valid], aN_thr[valid] - d["aN_g"][valid]])
    sol = np.linalg.lstsq(A_mat, b_vec, rcond=None)[0]
    k_aero = float(sol[0])
    wE = float(sol[1] / k_aero) if abs(k_aero) > 1e-4 else 0.0
    wN = float(sol[2] / k_aero) if abs(k_aero) > 1e-4 else 0.0
    wind = dict(
        k_aero_s_inv=k_aero, wE=wE, wN=wN,
        speed_ms=float(math.hypot(wE, wN)),
        from_deg_tn=float(math.degrees(math.atan2(-wE, -wN)) % 360.0),
        rms_tilt_raw=float(np.sqrt(np.mean((aE_thr[valid] - d["aE_g"][valid]) ** 2 + (aN_thr[valid] - d["aN_g"][valid]) ** 2))),
        rms_tilt_drag=float(np.sqrt(np.mean((b_vec - A_mat @ sol) ** 2) * 2.0)),
    )

    # 5. Calibrated True Nose Heading vs GPS Ground Course on straight high-speed legs
    nose_E = np.interp(t_g - GPS_LAG_S, t_imu, R6[:, 0, 0])
    nose_N = np.interp(t_g - GPS_LAG_S, t_imu, R6[:, 1, 0])
    nose_hdg = np.degrees(np.arctan2(nose_E, nose_N)) % 360.0
    bf_nose_E = np.interp(t_g - GPS_LAG_S, mt, -R_bf[:, 1, 0])
    bf_nose_N = np.interp(t_g - GPS_LAG_S, mt, R_bf[:, 0, 0])
    bf_hdg = np.degrees(np.arctan2(bf_nose_E, bf_nose_N)) % 360.0
    roll_enu = np.degrees(np.arctan2(R6[:, 2, 1], R6[:, 2, 2]))
    pitch_enu = np.degrees(np.arcsin(np.clip(-R6[:, 2, 0], -1.0, 1.0)))
    roll_g = np.interp(t_g - GPS_LAG_S, t_imu, roll_enu)
    pitch_g = np.interp(t_g - GPS_LAG_S, t_imu, pitch_enu)
    crab_cal = wrap180(nose_hdg - d["crs_u"])
    crab_bf = wrap180(bf_hdg - d["crs_u"])

    # Takeoff pad nose azimuth (True North, 0=N, 90=E)
    takeoff_nose_tn = float(math.degrees(math.atan2(R6[0, 0, 0], R6[0, 1, 0])) % 360.0)

    return dict(
        d=d, valid=valid, static_check=static_check,
        r_Z_bf=r_Z_bf, r_ah_bf=r_ah_bf, r_fnorm=r_fnorm, fnorm_bias=fnorm_bias, fnorm_rms=fnorm_rms,
        yaw_bf_deg=yaw_bf_deg, aw_bf_g=aw_bf_g, aw_bf_enu_90=aw_bf_enu_90,
        win_bf_all=win_bf_all, win_bf_post=win_bf_post, tilt_bf_post=tilt_bf_post,
        aw_pg0_g=aw_pg0_g, aw_pg0_enu=aw_pg0_enu, r_Z_pg0=r_Z_pg0, r_ah_pg0=r_ah_pg0,
        psi_pg0_deg=psi_pg0_deg, tilt_pg0=tilt_pg0,
        win_pg0_2=win_pg0_2, win_pg0_3=win_pg0_3, events_pg0_3=events_pg0_3,
        k_drag_acc=k_drag_acc, rms2d_no_drag=rms2d_no_drag, rms2d_w_drag=rms2d_w_drag,
        fit6=fit6, tilt_fit6=tilt_fit6, win_fit6_2=win_fit6_2, win_fit6_3=win_fit6_3,
        events_fit6_3=events_fit6_3, lowo6_err=lowo6_err, stats_lowo6=stats_lowo6,
        wind=wind, nose_hdg=nose_hdg, bf_hdg=bf_hdg, roll_g=roll_g, pitch_g=pitch_g,
        crab_cal=crab_cal, crab_bf=crab_bf, takeoff_nose_tn=takeoff_nose_tn,
    )


def print_report(res2: dict[str, Any], res1: dict[str, Any]) -> None:
    def fmt_st(s: dict[str, float]) -> str:
        return (
            f"RMS={s['rms']:.2f}°, med|e|={s['median_abs']:.2f}°, "
            f"IQR={s['iqr']:.2f}°, p90={s['p90_abs']:.2f}°, max={s['max_abs']:.2f}° (n={s['n']})"
        )

    for tag, res in [("LOG00020.BFL (Pack 2, 147.4 s, 1.08 km)", res2), ("LOG00019.BFL (Pack 1, 18.5 s, 134 m)", res1)]:
        d = res["d"]
        sc = res["static_check"]
        print(f"\n==================== {tag} ====================")
        print(f"Header: {d['hdr'].get('Firmware revision')}, acc_1G={d['acc_1g']:.0f}, "
              f"mag_hardware={d['hdr'].get('mag_hardware')}, gps_rescue_imu_yaw_gain={d['hdr'].get('gps_rescue_imu_yaw_gain')}")
        print(f"Frames: G={len(d['gt'])}, IMU={d['n_imu_raw']} (dropped {d['n_imu_dropped']} corrupt P-frames)")
        print(f"Quaternion check: Q15 /32767.0, max|q|={sc['max_q_norm']:.6f}, R(q) body->world NWU")
        print(f"  Static (n={sc['n']}): body acc = [{sc['acc_body_mean'][0]:+.3f}, {sc['acc_body_mean'][1]:+.3f}, {sc['acc_body_mean'][2]:+.3f}] m/s²")
        print(f"  Static R(q)*acc = [{sc['aw_R_mean'][0]:+.3f}, {sc['aw_R_mean'][1]:+.3f}, {sc['aw_R_mean'][2]:+.3f}] m/s² "
              f"(vs R(q)^T*acc = [{sc['aw_RT_mean'][0]:+.3f}, {sc['aw_RT_mean'][1]:+.3f}, {sc['aw_RT_mean'][2]:+.3f}])")
        print(f"  Vertical & 3D specific force (+110 ms lag): r_Z(BF)={res['r_Z_bf']:.4f}, r_|ah|(BF)={res['r_ah_bf']:.4f}, "
              f"r_|f|={res['r_fnorm']:.4f} (bias={res['fnorm_bias']:+.3f}, RMS={res['fnorm_rms']:.3f} m/s²)")
        print(f"  Pure 6-DOF Gyro (0 bias): r_Z={res['r_Z_pg0']:.4f}, r_|ah|={res['r_ah_pg0']:.4f}, "
              f"takeoff nose={res['takeoff_nose_tn']:.1f}° TN (road=141.5° TN)")
        print(f"  Drag check on R(q)*accSmooth: k={res['k_drag_acc']:+.5f} s^-1 "
              f"(2D RMS {res['rms2d_no_drag']:.3f} -> {res['rms2d_w_drag']:.3f} m/s²; drag already inside specific force)")
        w = res["wind"]
        print(f"  Tilt-only (g*tan(tilt)) drag & wind: 2D RMS {w['rms_tilt_raw']:.2f} -> {w['rms_tilt_drag']:.2f} m/s², "
              f"k={w['k_aero_s_inv']:.3f} s^-1, wind={w['speed_ms']:.2f} m/s from {w['from_deg_tn']:.0f}° TN")

        if res["win_bf_all"]["n_win"] >= 3:
            wb = res["win_bf_all"]
            wp = res["win_bf_post"]
            print(f"\n  [1] Raw Betaflight imuQuaternion (corrupted by gps_rescue_imu_yaw_gain=10):")
            print(f"      All windows (n={wb['n_win']}):      const {fmt_st(wb['stats_const'])}")
            print(f"      Post-slew t>15s (n={wp['n_win']}):  const {fmt_st(wp['stats_const'])} "
                  f"(swing {wp['psi'].min():+.1f}° to {wp['psi'].max():+.1f}° = {wp['psi'].max()-wp['psi'].min():.1f}° p-p)")

        for thr, wk in [(2.0, "win_pg0_2"), (3.0, "win_pg0_3")]:
            w0 = res[wk]
            if w0["n_win"] >= 3:
                print(f"\n  [2] Pure 6-DOF Gyro (0 bias, 15 s windows, |a_h|>{thr} m/s², n_pts={w0['total_pts']}):")
                print(f"      Const (psi0={w0['psi_const_deg']:+.2f}°): in-sample {fmt_st(w0['stats_const'])}")
                print(f"      Const LOWO-CV:          {fmt_st(w0['stats_lowo_const'])}")
                print(f"      Linear (b_z={w0['lin_slope_deg_s']:+.4f} °/s = {w0['lin_slope_deg_min']:+.2f} °/min): "
                      f"in-sample {fmt_st(w0['stats_lin'])}")
                print(f"      Linear LOWO-CV:         {fmt_st(w0['stats_lowo_lin'])}")

        f6 = res["fit6"]
        print(f"\n  [3] 6-Param Pure 6-DOF Gyro + 3-Axis Bias (offline IMU+GPS):")
        print(f"      Gyro bias: bx={f6['bx']:+.4f}, by={f6['by']:+.4f}, bz={f6['bz']:+.4f} °/s ({f6['bz']*60:+.2f} °/min)")
        print(f"      Align: d_roll={math.degrees(f6['dr']):+.2f}°, d_pitch={math.degrees(f6['dp']):+.2f}°, psi0={math.degrees(f6['psi0']):+.2f}°")
        for thr, wk in [(2.0, "win_fit6_2"), (3.0, "win_fit6_3")]:
            wf = res[wk]
            if wf["n_win"] >= 3:
                res_vs_fit = wrap180(wf["psi"] - math.degrees(f6["psi0"]))
                print(f"      15 s windows |a_h|>{thr} (n_pts={wf['total_pts']}): in-sample {fmt_st(err_stats(res_vs_fit))}")
        if res["stats_lowo6"] is not None:
            print(f"      6-param TRUE LOWO-CV (|a_h|>2.0): {fmt_st(res['stats_lowo6'])}")

        # Discrete maneuver events (|a_h| > 3.0 m/s^2)
        ev0 = res["events_pg0_3"]
        ev6 = res["events_fit6_3"]
        if len(ev0) >= 3:
            e0_arr = np.array([wrap180(e["psi"] - res["psi_pg0_deg"]) for e in ev0])
            e6_arr = np.array([wrap180(e["psi"] - math.degrees(f6["psi0"])) for e in ev6])
            print(f"      Discrete events |a_h|>3.0 m/s² (n={len(ev0)}): "
                  f"0-bias {fmt_st(err_stats(e0_arr))} | 6-param {fmt_st(err_stats(e6_arr))}")

        # 3D tilt (roll/pitch) residuals
        print(f"\n  [4] 3D Specific-Force & Implied Roll/Pitch Tilt Residual:")
        for lbl, tr in [
            ("Raw BF imuQuaternion (t>15s)", res["tilt_bf_post"]),
            ("Pure 6-DOF Gyro (0 bias)", res["tilt_pg0"]),
            ("Pure 6-DOF Gyro + 3-axis bias", res["tilt_fit6"]),
        ]:
            if tr is None:
                continue
            print(f"      {lbl:31s}: 3D angle RMS={tr['rms_3d']:.2f}° (med={tr['med_3d']:.2f}°, p90={tr['p90_3d']:.2f}°), "
                  f"per-axis E/N={tr['rms_axis_E']:.2f}°/{tr['rms_axis_N']:.2f}°, "
                  f"accel RMS (E,N,U)=({tr['rms_aE']:.3f},{tr['rms_aN']:.3f},{tr['rms_aU']:.3f}) m/s²")

        # Straight-leg crab angle table (for Pack 2)
        if d["t_g"][-1] > 60.0:
            print("\n  [5] High-Speed Straight Legs (v > 8 m/s, |a_h| < 2.0): Calibrated Nose vs GPS Course:")
            legs = [
                ("Outbound SE  (15–65 s)", 15.0, 65.0),
                ("Outbound ESE (72–80 s)", 72.0, 80.0),
                ("Inbound W   (102–120 s)", 102.0, 120.0),
                ("Inbound N   (128–144 s)", 128.0, 144.0),
            ]
            for lbl, t1, t2 in legs:
                sel = res["valid"] & (d["t_g"] >= t1) & (d["t_g"] <= t2) & (d["spd_u"] > 8.0) & (d["ah_g"] < 2.0)
                c_crs = math.degrees(math.atan2(np.mean(np.sin(np.radians(d["crs_u"][sel]))), np.mean(np.cos(np.radians(d["crs_u"][sel]))))) % 360.0
                c_nos = math.degrees(math.atan2(np.mean(np.sin(np.radians(res["nose_hdg"][sel]))), np.mean(np.cos(np.radians(res["nose_hdg"][sel]))))) % 360.0
                print(f"      {lbl:25s} (n={sel.sum():3d}, v={d['spd_u'][sel].mean():4.1f} m/s): "
                      f"crs={c_crs:5.1f}°, nose={c_nos:5.1f}°, crab(nose-crs)={np.median(res['crab_cal'][sel]):+5.1f}° "
                      f"(IQR={np.percentile(res['crab_cal'][sel],75)-np.percentile(res['crab_cal'][sel],25):4.1f}°), "
                      f"BF-crs={np.median(res['crab_bf'][sel]):+5.1f}°, roll={np.mean(res['roll_g'][sel]):+5.1f}°, pitch={np.mean(res['pitch_g'][sel]):+5.1f}°")


def make_figure(res2: dict[str, Any], res1: dict[str, Any]) -> Path:
    pgq.style_matplotlib()
    fig = plt.figure(figsize=(17.8, 10.8), dpi=200)
    fig.suptitle(
        "Compass-Less 10-inch Quad Offline IMU + 10 Hz GPS Yaw Calibration Residual & Attitude Accuracy (LOG00020, 147 s / 1.08 km)",
        fontsize=13.2, fontweight="bold", y=0.985,
    )
    gs = GridSpec(2, 3, figure=fig, left=0.048, right=0.982, top=0.922, bottom=0.068, hspace=0.35, wspace=0.25)

    d2 = res2["d"]
    v2 = res2["valid"]
    t_g = d2["t_g"]
    f6 = res2["fit6"]

    # ------------------------------------------------------------------
    # Panel A: imuQuaternion Verification — |a_horiz| & a_U Specific Force Match
    # ------------------------------------------------------------------
    axA = fig.add_subplot(gs[0, 0])
    ah_imu = np.hypot(res2["aw_pg0_g"][v2, 0], res2["aw_pg0_g"][v2, 1])
    ah_gps = d2["ah_g"][v2]
    aU_imu = res2["aw_pg0_g"][v2, 2] - G_NOM
    aU_gps = d2["aU_g"][v2]

    axA.scatter(ah_gps, ah_imu, s=11, alpha=0.45, color="#2563eb", edgecolors="none",
                label=f"Horizontal |a_h| (r = {res2['r_ah_pg0']:.3f})")
    axA.scatter(aU_gps, aU_imu, s=11, alpha=0.45, color="#dc2626", edgecolors="none",
                label=f"Vertical a_U − g (r = {res2['r_Z_pg0']:.3f})")
    axA.plot([-4.5, 8.0], [-4.5, 8.0], "--", color="#334155", lw=1.2, label="1:1 ideal (lag = +110 ms)")
    axA.set_xlim(-4.5, 8.0)
    axA.set_ylim(-4.5, 8.0)
    axA.set_xlabel("10 Hz GPS acceleration (m/s², SG5 0.5 s)")
    axA.set_ylabel("6-DOF IMU world specific force (m/s²)")
    axA.set_title("A. IMU Specific Force vs 10 Hz GPS (+110 ms Lag)")
    axA.legend(loc="upper left", framealpha=0.94, fontsize=7.6)

    sc2 = res2["static_check"]
    sc1 = res1["static_check"]
    axA.text(
        0.97, 0.04,
        f"Q15 /32767 R(q) verified (NWU):\n"
        f"• P2 static: ({sc2['aw_R_mean'][0]:+.2f}, {sc2['aw_R_mean'][1]:+.2f}, {sc2['aw_R_mean'][2]:.2f}) m/s²\n"
        f"• P1 static: ({sc1['aw_R_mean'][0]:+.2f}, {sc1['aw_R_mean'][1]:+.2f}, {sc1['aw_R_mean'][2]:.2f}) m/s²\n"
        f"• |f_imu| vs |f_gps|: r={res2['r_fnorm']:.3f}, RMS={res2['fnorm_rms']:.2f}\n"
        f"• Drag inside accSmooth: k={res2['k_drag_acc']:+.4f} s⁻¹\n"
        f"  (vs tilt-only g·tan θ: k={res2['wind']['k_aero_s_inv']:.2f} s⁻¹)",
        transform=axA.transAxes, ha="right", va="bottom", fontsize=7.2,
        bbox=dict(boxstyle="round,pad=0.28", fc="#f8fafc", ec="#94a3b8", alpha=0.95),
    )

    # ------------------------------------------------------------------
    # Panel B: Raw Betaflight imuQuaternion Yaw Corruption vs Pure 6-DOF Gyro
    # ------------------------------------------------------------------
    axB = fig.add_subplot(gs[0, 1])
    wb = res2["win_bf_all"]
    w0 = res2["win_pg0_2"]
    wf = res2["win_fit6_2"]

    # Plot yaw alignment offset psi_local(t) minus its post-slew/global reference so curves compare cleanly
    bf_ref = 90.0  # Nominal NWU -> ENU rotation
    bf_err = wrap180(wb["psi"] - bf_ref)
    pg0_err = wrap180(w0["psi"] - w0["psi_const_deg"])
    f6_err = wrap180(wf["psi"] - math.degrees(f6["psi0"]))

    axB.axvspan(4.5, 10.5, color="#fee2e2", alpha=0.65, label="BF GPS-COG −130° slew (v > 5 m/s)")
    axB.axhline(0.0, color="#64748b", ls=":", lw=1.0)
    axB.plot(wb["t"], bf_err, "-s", color="#dc2626", lw=1.7, ms=5.2,
             label=f"Raw BF imuQuaternion − 90° (post-slew RMS {res2['win_bf_post']['stats_const']['rms']:.1f}°)")
    axB.plot(w0["t"], pg0_err, "-o", color="#2563eb", lw=1.6, ms=4.8,
             label=f"Pure 6-DOF Gyro, 0 bias (RMS {w0['stats_const']['rms']:.2f}°)")
    axB.plot(wf["t"], f6_err, "-^", color="#059669", lw=1.6, ms=4.8,
             label=f"Pure 6-DOF + 3-axis bias (RMS {err_stats(f6_err)['rms']:.2f}°)")

    axB.annotate(
        "gps_rescue_imu_yaw_gain=10\nslews −130° at takeoff,\nthen pulls +20° out / −18° in",
        xy=(wb["t"][0], bf_err[0]), xytext=(26, -64),
        arrowprops=dict(arrowstyle="->", color="#991b1b", lw=1.1),
        fontsize=7.2, color="#991b1b", fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.22", fc="#fef2f2", ec="#fca5a5"),
    )
    axB.annotate(
        "+20° outbound\n(right bank)",
        xy=(wb["t"][3], bf_err[3]), xytext=(36, 33),
        arrowprops=dict(arrowstyle="->", color="#dc2626", lw=0.9),
        fontsize=7.1, color="#991b1b",
    )
    axB.annotate(
        "−18° inbound",
        xy=(wb["t"][7], bf_err[7]), xytext=(100, -43),
        arrowprops=dict(arrowstyle="->", color="#dc2626", lw=0.9),
        fontsize=7.1, color="#991b1b",
    )
    axB.set_xlim(0, 148)
    axB.set_ylim(-118, 52)
    axB.set_xlabel("Pack 2 flight time t (s)")
    axB.set_ylabel("Local 15 s window yaw offset Δψ (deg)")
    axB.set_title("B. Raw BF GPS-COG Yaw Corruption vs Pure 6-DOF IMU")
    axB.legend(loc="lower right", framealpha=0.94, fontsize=7.2)

    # ------------------------------------------------------------------
    # Panel C: Zoomed Compass-Less Yaw Calibration Residual (15 s Windows & Events)
    # ------------------------------------------------------------------
    axC = fig.add_subplot(gs[0, 2])
    t_line = np.linspace(0.0, 148.0, 200)
    psi_lin = w0["lin_intercept_deg"] + w0["lin_slope_deg_s"] * t_line

    # Reference both models to their respective global constant psi0 so residual is centered around 0
    axC.axhline(0.0, color="#334155", ls="--", lw=1.1, label=f"Const ψ₀ = {w0['psi_const_deg']:+.1f}° (LOWO {w0['stats_lowo_const']['rms']:.2f}°)")
    axC.plot(t_line, psi_lin - w0["psi_const_deg"], "-", color="#2563eb", lw=1.5, alpha=0.85,
             label=f"Linear drift b_z = {w0['lin_slope_deg_min']:+.2f} °/min (LOWO {w0['stats_lowo_lin']['rms']:.2f}°)")
    axC.plot(w0["t"], pg0_err, "o", color="#2563eb", ms=5.6, zorder=4)
    axC.plot(wf["t"], f6_err, "-^", color="#059669", lw=1.5, ms=5.2, zorder=5,
             label=f"6-param gyro+bias (RMS {err_stats(f6_err)['rms']:.2f}°, LOWO {res2['stats_lowo6']['rms']:.2f}°)")

    # Plot discrete |a_h| > 3.0 m/s^2 maneuver events (6-param) as hollow diamonds
    ev6 = res2["events_fit6_3"]
    ev_t = [e["t_mid"] for e in ev6]
    ev_r = [float(wrap180(e["psi"] - math.degrees(f6["psi0"]))) for e in ev6]
    axC.scatter(ev_t, ev_r, marker="D", s=30, facecolors="none", edgecolors="#0f766e", lw=1.2, zorder=6,
                label=f"Discrete events |a_h|>3 (n={len(ev6)}, RMS {err_stats(np.array(ev_r))['rms']:.2f}°)")

    axC.set_xlim(0, 148)
    axC.set_ylim(-10.5, 11.8)
    axC.set_xlabel("Pack 2 flight time t (s)")
    axC.set_ylabel("Yaw calibration residual Δψ (deg)")
    axC.set_title("C. Zoomed Compass-Less Yaw Residual (15 s Windows)")
    axC.legend(loc="lower left", framealpha=0.94, fontsize=7.1)
    axC.text(
        0.98, 0.96,
        f"BMI270 3-axis gyro bias:\n"
        f"  b_z = {f6['bz']:+.4f} °/s ({f6['bz']*60:+.2f} °/min)\n"
        f"  b_x, b_y = {f6['bx']:+.3f}, {f6['by']:+.3f} °/s\n"
        f"Takeoff nose: {res2['takeoff_nose_tn']:.1f}° (P1: {res1['takeoff_nose_tn']:.1f}°)\n"
        f"  vs road axis 141.5° TN",
        transform=axC.transAxes, ha="right", va="top", fontsize=7.1,
        bbox=dict(boxstyle="round,pad=0.25", fc="#ecfdf5", ec="#6ee7b7", alpha=0.95),
    )

    # ------------------------------------------------------------------
    # Panel D: Horizontal ENU Specific Force Match Across 180° Hairpin Turn
    # ------------------------------------------------------------------
    gsD = GridSpecFromSubplotSpec(2, 1, subplot_spec=gs[1, 0], hspace=0.14)
    axD1 = fig.add_subplot(gsD[0])
    axD2 = fig.add_subplot(gsD[1], sharex=axD1)

    sel_hp = (t_g >= 76.0) & (t_g <= 106.0)
    axD1.plot(t_g[sel_hp], d2["aE_g"][sel_hp], "-", color="#dc2626", lw=1.6, label="10 Hz GPS a_E (d v_E / dt)")
    axD1.plot(t_g[sel_hp], f6["aw_enu_g"][sel_hp, 0], "--", color="#1d4ed8", lw=1.5,
              label=f"Calibrated IMU a_E (full RMS {res2['tilt_fit6']['rms_aE']:.2f} m/s²)")
    axD1.axhline(0.0, color="#94a3b8", ls=":", lw=0.8)
    axD1.set_ylim(-6.5, 3.6)
    axD1.set_ylabel("a_East (m/s²)")
    axD1.set_title("D. True-North ENU Accel Match During 180° Hairpin Turn")
    axD1.legend(loc="upper right", framealpha=0.94, fontsize=7.2)
    plt.setp(axD1.get_xticklabels(), visible=False)

    axD2.plot(t_g[sel_hp], d2["aN_g"][sel_hp], "-", color="#dc2626", lw=1.6, label="10 Hz GPS a_N (d v_N / dt)")
    axD2.plot(t_g[sel_hp], f6["aw_enu_g"][sel_hp, 1], "--", color="#059669", lw=1.5,
              label=f"Calibrated IMU a_N (full RMS {res2['tilt_fit6']['rms_aN']:.2f} m/s²)")
    axD2.axhline(0.0, color="#94a3b8", ls=":", lw=0.8)
    axD2.set_xlim(76.0, 106.0)
    axD2.set_ylim(-4.5, 6.2)
    axD2.set_xlabel("Pack 2 flight time t (s)")
    axD2.set_ylabel("a_North (m/s²)")
    axD2.legend(loc="lower right", framealpha=0.94, fontsize=7.2)

    # ------------------------------------------------------------------
    # Panel E: Calibrated Nose Heading vs GPS Course (Sideslip / Bank & Wind)
    # ------------------------------------------------------------------
    axE = fig.add_subplot(gs[1, 1])
    fast = v2 & (d2["spd_u"] > 8.0) & (d2["ah_g"] < 2.0)
    # Shade the 4 straight cruise legs
    leg_spans = [
        (15, 65, "SE 14 m/s\ncrab −12°", "#eff6ff"),
        (72, 80, "ESE\n+10°", "#f0fdf4"),
        (102, 120, "W 23 m/s\n+1°", "#fffbeb"),
        (128, 144, "N 23 m/s\n−19°", "#fef2f2"),
    ]
    for t1, t2, lbl, col in leg_spans:
        axE.axvspan(t1, t2, color=col, alpha=0.85, zorder=0)
        axE.text(0.5 * (t1 + t2), 36.5, lbl, ha="center", va="top", fontsize=6.9, color="#334155", fontweight="bold")

    axE.axhline(0.0, color="#64748b", ls=":", lw=0.9)
    roll_masked = np.where(fast, res2["roll_g"], np.nan)
    axE.plot(t_g, roll_masked, "-", color="#059669", lw=1.2, alpha=0.80,
             label="Quad roll bank φ (+right)")
    axE.plot(t_g[fast], res2["crab_cal"][fast], ".", color="#1d4ed8", ms=3.2, alpha=0.78,
             label="Calibrated nose − GPS crs")
    axE.plot(t_g[fast], res2["crab_bf"][fast], ".", color="#dc2626", ms=2.6, alpha=0.52,
             label="Raw BF yaw − GPS crs")

    axE.set_xlim(10, 148)
    axE.set_ylim(-39, 39)
    axE.set_xlabel("Pack 2 flight time t (s)")
    axE.set_ylabel("Angle (deg)")
    axE.set_title("E. Nose−Course Crab vs Bank Angle (Straight Legs v > 8 m/s)")
    axE.legend(loc="lower left", framealpha=0.95, fontsize=6.9)
    axE.text(
        0.985, 0.03,
        f"Wind ≈ {res2['wind']['speed_ms']:.1f} m/s ({res2['wind']['from_deg_tn']:.0f}° TN)\n"
        f"Right bank (+9°..+18°) →\n"
        f"nose 12°..19° left of track",
        transform=axE.transAxes, ha="right", va="bottom", fontsize=6.9,
        bbox=dict(boxstyle="round,pad=0.22", fc="white", ec="#cbd5e1", alpha=0.95),
    )

    # ------------------------------------------------------------------
    # Panel F: Implied 3D Roll/Pitch Tilt Residual Distribution
    # ------------------------------------------------------------------
    axF = fig.add_subplot(gs[1, 2])
    bins = np.linspace(0.0, 14.0, 36)
    tb = res2["tilt_bf_post"]
    t0_st = res2["tilt_pg0"]
    t6_st = res2["tilt_fit6"]

    axF.hist(tb["ang3d"], bins=bins, density=True, alpha=0.35, color="#dc2626",
             label=f"Raw BF quat t>15s (RMS {tb['rms_3d']:.2f}°, med {tb['med_3d']:.2f}°)")
    axF.hist(t0_st["ang3d"], bins=bins, density=True, alpha=0.45, color="#2563eb",
             label=f"Pure 6-DOF 0-bias (RMS {t0_st['rms_3d']:.2f}°, med {t0_st['med_3d']:.2f}°)")
    axF.hist(t6_st["ang3d"], bins=bins, density=True, alpha=0.60, color="#059669",
             label=f"6-param gyro+bias (RMS {t6_st['rms_3d']:.2f}°, med {t6_st['med_3d']:.2f}°)")

    # GPS 10 Hz differentiation noise floor: 0.352 m/s^2 / 9.81 m/s^2 = 2.05 deg
    gps_floor_deg = math.degrees(res2["fnorm_rms"] / G_NOM)
    axF.axvline(gps_floor_deg, color="#334155", ls="--", lw=1.3,
                label=f"GPS |f| noise floor ({res2['fnorm_rms']:.2f} m/s² ≈ {gps_floor_deg:.1f}°)")

    axF.set_xlim(0.0, 14.0)
    axF.set_xlabel("3D specific-force angle error arccos(f̂_imu · f̂_gps) (deg)")
    axF.set_ylabel("Probability density (deg⁻¹)")
    axF.set_title("F. Implied 3D Attitude / Roll-Pitch Tilt Residual")
    axF.legend(loc="upper right", framealpha=0.94, fontsize=7.1)
    axF.text(
        0.97, 0.48,
        f"6-param per-axis tilt RMS:\n"
        f"  E-tilt = {t6_st['rms_axis_E']:.2f}°, N-tilt = {t6_st['rms_axis_N']:.2f}°\n"
        f"  p90 3D = {t6_st['p90_3d']:.2f}° (Pack 1: {res1['tilt_fit6']['rms_3d']:.2f}°)\n"
        f"De-noised true roll/pitch:\n"
        f"  √(3.09² − {gps_floor_deg:.2f}²) ≈ {math.sqrt(max(0.0, t6_st['rms_3d']**2 - gps_floor_deg**2)):.1f}° 2D\n"
        f"  (≈ {math.sqrt(max(0.0, t6_st['rms_3d']**2 - gps_floor_deg**2))/math.sqrt(2):.1f}° per axis)",
        transform=axF.transAxes, ha="right", va="top", fontsize=7.1,
        bbox=dict(boxstyle="round,pad=0.25", fc="#f8fafc", ec="#94a3b8", alpha=0.95),
    )

    out = FIG_DIR / "fig_yaw_cal_residual.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


def main() -> None:
    print("Decoding LOG00020.BFL (Pack 2)...")
    d2 = load_bfl_full(LOG_DIR / "LOG00020.BFL")
    print("Decoding LOG00019.BFL (Pack 1)...")
    d1 = load_bfl_full(LOG_DIR / "LOG00019.BFL")

    print("Running offline yaw-calibration & attitude residual analysis...")
    res2 = analyze_flight(d2, static_t_max=1.5, active_t_min=1.5, do_lowo6=True)
    res1 = analyze_flight(d1, static_t_max=3.0, active_t_min=3.0, do_lowo6=False)

    print_report(res2, res1)
    out = make_figure(res2, res1)
    print(f"\nSaved figure: {out}")


if __name__ == "__main__":
    main()
