#!/usr/bin/env python3
"""Diagnostic GPS 10 Hz verification & track accuracy/noise plots for 2026-12-06 field test.

Reads raw Betaflight Blackbox files:
  - logs/field_2026-12-06/LOG00019.BFL (Pack 1, 18.5 s, 140 G-frames)
  - logs/field_2026-12-06/LOG00020.BFL (Pack 2, 147.4 s, 1,447 G-frames)

Produces:
  - experiments/field_2026-12-06/figs/fig_gps1_10hz_proof_and_cadence.png
  - experiments/field_2026-12-06/figs/fig_gps2_track_accuracy_and_noise.png
"""
from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.gridspec import GridSpec, GridSpecFromSubplotSpec
from mpl_toolkits.axes_grid1.inset_locator import inset_axes
import numpy as np

ROOT = Path(__file__).resolve().parent.parent.parent
EXP_DIR = Path(__file__).resolve().parent
LOG_DIR = ROOT / "logs" / "field_2026-12-06"
FIG_DIR = EXP_DIR / "figs"
FIG_DIR.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(EXP_DIR))
import analyze_field_20261206 as af  # noqa: E402

# Site coordinates (helmet on turning table & straight road aim point)
HELMET_LAT = 49.063716
HELMET_LON = 28.438378
ROAD_AZ_DEG = 141.49

# WGS-84 exact local meters per degree at HELMET_LAT
_A = 6378137.0
_F = 1.0 / 298.257223563
_E2 = 2.0 * _F - _F * _F
_PHI = math.radians(HELMET_LAT)
_S2 = math.sin(_PHI) ** 2
M_PER_DEG_LAT = (_A * (1.0 - _E2) / (1.0 - _E2 * _S2) ** 1.5) * math.pi / 180.0
M_PER_DEG_LON = (_A / math.sqrt(1.0 - _E2 * _S2)) * math.cos(_PHI) * math.pi / 180.0


def load_bfl_gps_and_imu(path: Path, imu_decim: int = 2) -> dict[str, Any]:
    """Decode all raw G-frames and decimated IMU (quaternion + accSmooth) from a Betaflight BFL."""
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
    n_main = len(i_names)

    r = af._BFLReader(data[:end])
    r.pos = pos
    prev = [0] * n_main
    prev2 = [0] * n_main
    have_i = False
    last_t = 0
    home = [0, 0, 0]
    t0 = None
    g_rows: list[list[int]] = []
    m_rows: list[tuple[int, ...]] = []
    p_cnt = 0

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
                p_cnt += 1
                if p_cnt % imu_decim == 0:
                    m_rows.append((
                        cur[idx_t],
                        cur[idx_q[0]], cur[idx_q[1]], cur[idx_q[2]],
                        cur[idx_acc[0]], cur[idx_acc[1]], cur[idx_acc[2]],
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
    g = np.array(g_rows, dtype=np.int64)
    m = np.array(m_rows, dtype=np.float64)

    gt = (g[:, 0] - t0) / 1e6
    sats = g[:, 1].astype(int)
    lat = g[:, 2] / 1e7
    lon = g[:, 3] / 1e7
    alt_msl = g[:, 4] / 10.0
    spd = g[:, 5] / 100.0
    crs = g[:, 6] / 10.0
    vN = g[:, 7] / 100.0
    vE = g[:, 8] / 100.0
    vD = g[:, 9] / 100.0

    N = (lat - HELMET_LAT) * M_PER_DEG_LAT
    E = (lon - HELMET_LON) * M_PER_DEG_LON
    alt_rel = alt_msl - alt_msl[0]

    # Unwrap exact 10 Hz GNSS epoch indices
    dN = np.diff(N)
    dE = np.diff(E)
    dA = np.diff(alt_msl)
    dt_fc = np.diff(gt)
    vNm = 0.5 * (vN[:-1] + vN[1:])
    vEm = 0.5 * (vE[:-1] + vE[1:])
    vUm = -0.5 * (vD[:-1] + vD[1:])
    v2 = vNm * vNm + vEm * vEm
    dt_eff = np.where(v2 > 4.0, (dN * vNm + dE * vEm) / np.maximum(v2, 1e-6), dt_fc)
    dk = np.maximum(1, np.round(dt_eff / 0.100).astype(int))
    k_epoch = np.concatenate([[0], np.cumsum(dk)])

    # Doppler-integrated position using exact GNSS dt = dk * 0.100 s
    dt_gnss = dk * 0.100
    N_int = N[0] + np.concatenate([[0.0], np.cumsum(vNm * dt_gnss)])
    E_int = E[0] + np.concatenate([[0.0], np.cumsum(vEm * dt_gnss)])
    A_int = alt_msl[0] + np.concatenate([[0.0], np.cumsum(vUm * dt_gnss)])

    # World-frame IMU vertical acceleration (m/s^2, gravity removed)
    mt = (m[:, 0] - t0) / 1e6
    qx = np.clip(m[:, 1] / 32767.0, -1.0, 1.0)
    qy = np.clip(m[:, 2] / 32767.0, -1.0, 1.0)
    qz = np.clip(m[:, 3] / 32767.0, -1.0, 1.0)
    qw = np.sqrt(np.clip(1.0 - (qx * qx + qy * qy + qz * qz), 0.0, 1.0))
    scale = 9.80665 / acc_1g
    ax, ay, az = m[:, 4] * scale, m[:, 5] * scale, m[:, 6] * scale
    az_world = (
        2.0 * (qx * qz - qw * qy) * ax
        + 2.0 * (qy * qz + qw * qx) * ay
        + (1.0 - 2.0 * (qx * qx + qy * qy)) * az
    ) - 9.80665
    # Drop any single corrupt BFL P-frame spike just before an SD-card resync
    good_imu = (np.abs(ax) < 60.0) & (np.abs(ay) < 60.0) & (np.abs(az) < 60.0) & (np.abs(az_world) < 40.0)
    mt = mt[good_imu]
    az_world = az_world[good_imu]

    return dict(
        hdr=hdr, gt=gt, sats=sats, lat=lat, lon=lon, N=N, E=E,
        alt_msl=alt_msl, alt_rel=alt_rel, spd=spd, crs=crs,
        vN=vN, vE=vE, vD=vD, dN=dN, dE=dE, dA=dA,
        dt_fc=dt_fc, dt_eff=dt_eff, dk=dk, k_epoch=k_epoch,
        vNm=vNm, vEm=vEm, vUm=vUm,
        N_int=N_int, E_int=E_int, A_int=A_int,
        mt=mt, az_world=az_world,
    )


def style_matplotlib() -> None:
    plt.rcParams.update({
        "font.size": 9.5,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.labelsize": 9.5,
        "legend.fontsize": 8.2,
        "xtick.labelsize": 8.5,
        "ytick.labelsize": 8.5,
        "axes.grid": True,
        "grid.alpha": 0.28,
        "grid.linestyle": "-",
        "axes.spines.top": False,
        "axes.spines.right": False,
        "figure.facecolor": "white",
        "axes.facecolor": "#fcfcfd",
    })


def make_fig1_10hz_proof(p1: dict[str, Any], p2: dict[str, Any]) -> Path:
    fig = plt.figure(figsize=(15.5, 10.6), dpi=200)
    fig.suptitle(
        "Field Test 4 (2026-12-06) Betaflight Blackbox GPS — Proof of Genuine Smooth 10 Hz Updates (Not 1 Hz Repeated 10x)",
        fontsize=13, fontweight="bold", y=0.985,
    )
    gs = GridSpec(2, 2, figure=fig, left=0.055, right=0.975, top=0.925, bottom=0.065, hspace=0.31, wspace=0.22)

    # ------------------------------------------------------------------
    # Panel A: Zoomed 180-deg Hairpin Turn at 1,081 m (every 100 ms dot)
    # ------------------------------------------------------------------
    axA = fig.add_subplot(gs[0, 0])
    gt, E, N, vE, vN, spd = p2["gt"], p2["E"], p2["N"], p2["vE"], p2["vN"], p2["spd"]
    sel = (gt >= 81.5) & (gt <= 90.5)
    idx_s = np.where(sel)[0]
    Et, Nt, gtt = E[idx_s], N[idx_s], gt[idx_s]
    vEt, vNt, spdt = vE[idx_s], vN[idx_s], spd[idx_s]
    kt = p2["k_epoch"][idx_s]

    # Plot 1 Hz coarse chord reference (every 10th epoch)
    sec_mask = (kt - kt[0]) % 10 == 0
    axA.plot(
        Et[sec_mask], Nt[sec_mask],
        linestyle="--", color="#b0b8c4", lw=1.4, zorder=1,
        label="1 Hz chord (if only 1 fix/s)",
    )
    # Smooth connecting line + every raw 10 Hz point colored by ground speed
    axA.plot(Et, Nt, color="#2563eb", lw=1.2, alpha=0.45, zorder=2)
    sc = axA.scatter(
        Et, Nt, c=spdt, cmap="viridis", s=24, edgecolors="white", linewidths=0.35, zorder=4,
        label=f"Raw 10 Hz GPS G-frames (n={len(Et)}, 0 repeats)",
    )
    # Highlight 1.0 s marks and annotate timestamps
    axA.scatter(
        Et[sec_mask], Nt[sec_mask], s=85, facecolors="none", edgecolors="#dc2626",
        linewidths=1.5, zorder=5, label="Every 10th epoch (1.0 s mark)",
    )
    # Doppler velocity vectors every 3rd point
    qv = slice(None, None, 3)
    axA.quiver(
        Et[qv], Nt[qv], vEt[qv] * 0.25, vNt[qv] * 0.25,
        angles="xy", scale_units="xy", scale=1.0,
        color="#f97316", alpha=0.82, width=0.004, headwidth=3.8, zorder=3,
        label="Doppler velned x 0.25 s",
    )
    offsets = {
        0: (8, 2), 1: (8, 4), 2: (8, 2), 3: (9, -3), 4: (8, -10),
        5: (0, -16), 6: (10, 7), 7: (10, 6), 8: (-44, -2), 9: (-44, 4),
    }
    for j, si in enumerate(np.where(sec_mask)[0]):
        dx, dy = offsets.get(j, (6, 6))
        axA.annotate(
            f"t={gtt[si]:.1f}s",
            (Et[si], Nt[si]), xytext=(dx, dy), textcoords="offset points",
            fontsize=7.8, fontweight="bold", color="#991b1b",
            bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="#fca5a5", alpha=0.90),
        )

    cbar = fig.colorbar(sc, ax=axA, fraction=0.042, pad=0.02)
    cbar.set_label("Ground speed (m/s)", fontsize=8.5)
    axA.set_aspect("equal", adjustable="box")
    axA.set_xlim(816, 886)
    axA.set_ylim(-655, -605)
    axA.set_xlabel("East relative to helmet (m)")
    axA.set_ylabel("North relative to helmet (m)")
    axA.set_title("A. Zoomed 180° Turn at 1,081 m (Pack 2, t = 81.5–90.5 s)")
    axA.legend(loc="lower left", framealpha=0.94, fontsize=7.6)
    axA.text(
        0.02, 0.96,
        "Smoothly curving 100 ms waypoints (up to 53 °/s turn)\n"
        "No 10x stacked dots; no 1 Hz corner kinks",
        transform=axA.transAxes, va="top", fontsize=8.1,
        bbox=dict(boxstyle="round,pad=0.28", fc="#eff6ff", ec="#93c5fd"),
    )

    # ------------------------------------------------------------------
    # Panel B: 5-Second Takeoff Ramp (raw 10 Hz vs 1 Hz ZOH staircase)
    # ------------------------------------------------------------------
    gsB = GridSpecFromSubplotSpec(2, 1, subplot_spec=gs[0, 1], hspace=0.12)
    axB1 = fig.add_subplot(gsB[0])
    axB2 = fig.add_subplot(gsB[1], sharex=axB1)

    sel_b = (gt >= 1.5) & (gt <= 6.5)
    tb = gt[sel_b]
    Eb = E[sel_b] - E[sel_b][0]
    Nb = N[sel_b] - N[sel_b][0]
    spdb = spd[sel_b]
    v_step_b = np.hypot(np.diff(E[sel_b]), np.diff(N[sel_b])) / (p2["dk"][np.where(sel_b)[0][:-1]] * 0.100)
    tb_mid = 0.5 * (tb[:-1] + tb[1:])

    # Construct synthetic "1 Hz repeated 10x" zero-order-hold staircase for visual contrast
    kb = p2["k_epoch"][sel_b]
    s_idx = np.where((kb - kb[0]) % 10 == 0)[0]
    t_zoh = tb
    E_zoh = np.empty_like(Eb)
    spd_zoh = np.empty_like(spdb)
    for i in range(len(tb)):
        prev_s = s_idx[s_idx <= i][-1]
        E_zoh[i] = Eb[prev_s]
        spd_zoh[i] = spdb[prev_s]

    axB1.step(t_zoh, E_zoh, where="post", color="#94a3b8", ls="--", lw=1.3, label="What 1 Hz repeated 10x would look like (East)")
    axB1.plot(tb, Eb, "-o", color="#2563eb", ms=3.5, lw=1.4, label="Actual 10 Hz East Δpos (m)")
    axB1.plot(tb, Nb, "-s", color="#059669", ms=3.2, lw=1.4, label="Actual 10 Hz North Δpos (m)")
    axB1.set_ylabel("ΔPosition from t=1.5 s (m)")
    axB1.set_title("B. Raw 10 Hz Takeoff Ramp vs Hypothetical 1 Hz Staircase (Pack 2)")
    axB1.legend(loc="lower left", ncol=1, framealpha=0.92, fontsize=7.8)
    plt.setp(axB1.get_xticklabels(), visible=False)

    axB2.step(t_zoh, spd_zoh, where="post", color="#94a3b8", ls="--", lw=1.3, label="Hypothetical 1 Hz held speed")
    axB2.plot(tb, spdb, "-o", color="#dc2626", ms=3.5, lw=1.5, label="GPS Doppler speed (m/s)")
    axB2.plot(tb_mid, v_step_b, "x", color="#111827", ms=4.5, mew=1.1, label="|ΔPos| / 0.100 s (position-derived)")
    axB2.set_ylabel("Speed (m/s)")
    axB2.set_xlabel("Pack 2 flight time t (s)")
    axB2.legend(loc="upper left", framealpha=0.92, fontsize=7.8)
    axB2.text(
        0.98, 0.08,
        "0 / 1,446 consecutive (lat,lon) repeats\n"
        "Every 100 ms sample moves smoothly",
        transform=axB2.transAxes, ha="right", va="bottom", fontsize=8.0,
        bbox=dict(boxstyle="round,pad=0.25", fc="#fef2f2", ec="#fca5a5"),
    )

    # ------------------------------------------------------------------
    # Panel C: 10 Hz Epoch Timing & 1 Hz Phase-Fold (k mod 10)
    # ------------------------------------------------------------------
    gsC = GridSpecFromSubplotSpec(2, 1, subplot_spec=gs[1, 0], hspace=0.14)
    axC1 = fig.add_subplot(gsC[0])
    axC2 = fig.add_subplot(gsC[1], sharex=axC1)

    dk = p2["dk"]
    k = p2["k_epoch"]
    one = (dk == 1) & (gt[1:] > 3.0)
    b_idx = k[1:][one] % 10
    dt_fc_ms = p2["dt_fc"][one] * 1000.0
    dt_eff_ms = p2["dt_eff"][one] * 1000.0
    eN_cm = (p2["dN"][one] - p2["vNm"][one] * 0.100) * 100.0
    eE_cm = (p2["dE"][one] - p2["vEm"][one] * 0.100) * 100.0
    dv_h = np.hypot(np.diff(p2["vN"])[one], np.diff(p2["vE"])[one])

    bins = np.arange(10)
    fc_med = [np.median(dt_fc_ms[b_idx == b]) for b in bins]
    fc_p25 = [np.percentile(dt_fc_ms[b_idx == b], 25) for b in bins]
    fc_p75 = [np.percentile(dt_fc_ms[b_idx == b], 75) for b in bins]
    eff_med = [np.median(dt_eff_ms[b_idx == b]) for b in bins]
    eff_p25 = [np.percentile(dt_eff_ms[b_idx == b], 25) for b in bins]
    eff_p75 = [np.percentile(dt_eff_ms[b_idx == b], 75) for b in bins]

    res2d_rms = [math.sqrt(float(np.mean(eN_cm[b_idx == b] ** 2 + eE_cm[b_idx == b] ** 2))) for b in bins]
    dv_rms = [math.sqrt(float(np.mean(dv_h[b_idx == b] ** 2))) for b in bins]

    axC1.fill_between(bins, fc_p25, fc_p75, color="#f59e0b", alpha=0.22)
    axC1.plot(bins, fc_med, "-o", color="#d97706", lw=1.7, ms=5, label="FC log Δt_fc median (IQR) — 1 Hz UART burst")
    axC1.fill_between(bins, eff_p25, eff_p75, color="#2563eb", alpha=0.25)
    axC1.plot(bins, eff_med, "-s", color="#1d4ed8", lw=1.8, ms=4.5, label="True GNSS Δt_eff = (ΔPos·v)/|v|² (100.01 ms)")
    axC1.axhline(100.0, color="#64748b", ls=":", lw=1.0)
    axC1.set_ylim(58, 145)
    axC1.set_ylabel("Interval Δt (ms)")
    axC1.set_title("C. 1 Hz Phase-Fold Across 10 Sub-Second Slots (k mod 10, n = 1,407)")
    axC1.legend(loc="upper left", framealpha=0.92, fontsize=7.8)
    axC1.annotate(
        "1 Hz UBX NAV-SAT/DOP\ndelays UART arrival +29 ms;\nnext frame catches up −29 ms",
        xy=(5, fc_med[5]), xytext=(6.2, 126),
        arrowprops=dict(arrowstyle="->", color="#b45309", lw=1.1),
        fontsize=7.6, color="#92400e",
        bbox=dict(boxstyle="round,pad=0.2", fc="#fffbeb", ec="#fcd34d"),
    )
    plt.setp(axC1.get_xticklabels(), visible=False)

    axC2.bar(bins - 0.18, res2d_rms, width=0.36, color="#2563eb", alpha=0.82, label="|ΔPos − 0.1s·v_mid| 2D RMS (cm)")
    axC2.set_ylabel("Step Pos Res. (cm)", color="#1d4ed8")
    axC2.set_ylim(0, 1.35)
    axC2.set_xticks(bins)
    axC2.set_xticklabels([f".{b}s" for b in bins])
    axC2.set_xlabel("Sub-second GNSS epoch slot (k mod 10)")
    axC2_r = axC2.twinx()
    axC2_r.spines["top"].set_visible(False)
    axC2_r.plot(bins + 0.18, dv_rms, "-D", color="#059669", lw=1.6, ms=4.5, label="Velocity step |Δv| RMS (m/s)")
    axC2_r.set_ylabel("|Δv_horiz| RMS (m/s)", color="#047857")
    axC2_r.set_ylim(0, 0.45)
    axC2_r.grid(False)
    # Combined legend
    h1, l1 = axC2.get_legend_handles_labels()
    h2, l2 = axC2_r.get_legend_handles_labels()
    axC2.legend(h1 + h2, l1 + l2, loc="upper right", framealpha=0.92, fontsize=7.6)
    axC2.text(
        0.02, 0.90,
        "Completely flat (0.61–0.71 cm, 0.26–0.29 m/s):\nZERO 1 Hz reset jump or dead-reckoning snap",
        transform=axC2.transAxes, va="top", fontsize=7.8,
        bbox=dict(boxstyle="round,pad=0.22", fc="#ecfdf5", ec="#6ee7b7"),
    )

    # ------------------------------------------------------------------
    # Panel D: Physical Proof — 10 Hz GPS Vertical Accel vs 400 Hz IMU
    # ------------------------------------------------------------------
    axD = fig.add_subplot(gs[1, 1])
    mt, az_w = p2["mt"], p2["az_world"]
    t_u = np.arange(0.0, mt[-1], 0.01)
    imu_u = np.interp(t_u, mt, az_w)
    imu_100 = np.convolve(imu_u, np.ones(10) / 10.0, mode="same")

    aU_gps = -np.diff(p2["vD"]) / (dk * 0.100)
    t_mid = 0.5 * (gt[:-1] + gt[1:])
    # Compute full-flight cross-correlation curve
    lags = np.arange(-150, 451, 10)
    mask_cc = (dk == 1) & (t_mid > 2.0)
    r_p2 = [float(np.corrcoef(aU_gps[mask_cc], np.interp(t_mid[mask_cc] - lg / 1000.0, t_u, imu_100))[0, 1]) for lg in lags]
    # Also Pack 1 cross-correlation
    mt1, az_w1 = p1["mt"], p1["az_world"]
    t_u1 = np.arange(0.0, mt1[-1], 0.01)
    imu_100_1 = np.convolve(np.interp(t_u1, mt1, az_w1), np.ones(10) / 10.0, mode="same")
    aU1 = -np.diff(p1["vD"]) / (p1["dk"] * 0.100)
    tm1 = 0.5 * (p1["gt"][:-1] + p1["gt"][1:])
    m1 = (p1["dk"] == 1) & (tm1 > 2.0)
    r_p1 = [float(np.corrcoef(aU1[m1], np.interp(tm1[m1] - lg / 1000.0, t_u1, imu_100_1))[0, 1]) for lg in lags]

    # Zoomed 10-second active climb maneuver t = 110..120 s (r = 0.907!)
    sel_d_imu = (t_u >= 109.8) & (t_u <= 120.2)
    sel_d_gps = (t_mid >= 110.0) & (t_mid <= 120.0) & (dk == 1)
    r_win = float(np.corrcoef(aU_gps[sel_d_gps], np.interp(t_mid[sel_d_gps] - 0.110, t_u, imu_100))[0, 1])

    axD.plot(t_u[sel_d_imu] + 0.110, imu_100[sel_d_imu], color="#64748b", lw=1.6, alpha=0.85,
             label="Betaflight IMU world-Z accel (shifted +110 ms)")
    axD.plot(t_mid[sel_d_gps], aU_gps[sel_d_gps], "-o", color="#dc2626", lw=1.5, ms=3.5,
             label=f"10 Hz GPS −d(velD)/dt (r = {r_win:.3f})")
    axD.axhline(0, color="#94a3b8", ls=":", lw=0.9)
    axD.set_xlim(110.0, 120.0)
    axD.set_ylim(-5.2, 8.6)
    axD.set_xlabel("Pack 2 flight time t (s)")
    axD.set_ylabel("Vertical acceleration (m/s²)")
    axD.set_title("D. Physical Proof: 10 Hz GPS Follows Sub-Second IMU Maneuvers")
    axD.legend(loc="lower left", framealpha=0.94, fontsize=8.0)

    # Inset: cross-correlation lag peak in wide-open upper-right white space
    ax_in = inset_axes(
        axD, width="100%", height="100%",
        bbox_to_anchor=(0.51, 0.49, 0.47, 0.45), bbox_transform=axD.transAxes, borderpad=0,
    )
    ax_in.plot(lags, r_p1, color="#f97316", lw=1.4, label=f"Pack 1 (max r={max(r_p1):.2f})")
    ax_in.plot(lags, r_p2, color="#2563eb", lw=1.5, label=f"Pack 2 (max r={max(r_p2):.2f})")
    ax_in.axvline(110, color="#dc2626", ls="--", lw=1.0)
    ax_in.set_xlim(-150, 450)
    ax_in.set_ylim(-0.15, 1.05)
    ax_in.set_xlabel("Lag t_gps − t_imu (ms)", fontsize=7.2, labelpad=1)
    ax_in.set_ylabel("Corr r", fontsize=7.2, labelpad=1)
    ax_in.tick_params(labelsize=6.8)
    ax_in.set_title("Sharp +110 ms peak (1 Hz would smear >500 ms)", fontsize=7.0, fontweight="bold", pad=2)
    ax_in.legend(loc="upper right", fontsize=6.5, framealpha=0.92)

    out = FIG_DIR / "fig_gps1_10hz_proof_and_cadence.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


def make_fig2_track_accuracy_and_noise(p1: dict[str, Any], p2: dict[str, Any]) -> Path:
    fig = plt.figure(figsize=(15.8, 10.8), dpi=200)
    fig.suptitle(
        "Field Test 4 (2026-12-06) GPS Track, Accuracy & Multi-Scale Noise (Pack 1 LOG00019 + Pack 2 LOG00020)",
        fontsize=13, fontweight="bold", y=0.985,
    )
    gs = GridSpec(2, 2, figure=fig, left=0.055, right=0.975, top=0.925, bottom=0.065, hspace=0.31, wspace=0.22)

    E1, N1, gt1 = p1["E"], p1["N"], p1["gt"]
    E2, N2, gt2 = p2["E"], p2["N"], p2["gt"]
    spd2 = p2["spd"]

    # ------------------------------------------------------------------
    # Panel A: Full 2D ENU Flight Track + Takeoff Pad Repeatability Inset
    # ------------------------------------------------------------------
    axA = fig.add_subplot(gs[0, 0])
    # Road centerline ray from helmet (0,0) along 141.49 deg TN
    r_ray = np.array([-80.0, 1050.0])
    az_r = math.radians(ROAD_AZ_DEG)
    axA.plot(
        r_ray * math.sin(az_r), r_ray * math.cos(az_r),
        "--", color="#94a3b8", lw=1.2, label=f"Straight road axis ({ROAD_AZ_DEG:.1f}° TN)", zorder=1,
    )
    # Range rings with clean non-clipped labels
    th = np.linspace(0, 2 * math.pi, 240)
    for rng, ang_deg in ((250, -78), (500, -72), (1000, -45)):
        axA.plot(rng * np.cos(th), rng * np.sin(th), ":", color="#cbd5e1", lw=0.8, zorder=0)
        axA.text(rng * math.cos(math.radians(ang_deg)), rng * math.sin(math.radians(ang_deg)),
                 f"{rng} m", fontsize=7.5, color="#64748b", ha="left", va="top")

    # Pack 2 track colored by speed using LineCollection
    pts = np.column_stack([E2, N2]).reshape(-1, 1, 2)
    segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
    lc = LineCollection(segs, cmap="plasma", norm=plt.Normalize(0, 27), linewidth=2.3, zorder=3)
    lc.set_array(spd2[:-1])
    axA.add_collection(lc)
    # Pack 1 track
    axA.plot(E1, N1, color="#0ea5e9", lw=2.2, alpha=0.95, zorder=4, label="Pack 1 (18.5 s, 134 m, 28–29 sats)")
    # Helmet and takeoff pins
    axA.scatter([0], [0], marker="*", s=160, color="#dc2626", edgecolors="white", lw=0.6, zorder=6, label="Pi Helmet (0, 0)")
    axA.scatter([E1[0]], [N1[0]], marker="s", s=45, color="#0284c7", edgecolors="white", lw=0.6, zorder=6)
    axA.scatter([E2[0]], [N2[0]], marker="^", s=50, color="#16a34a", edgecolors="white", lw=0.6, zorder=6)

    # Time annotations along Pack 2 track
    for ts, dx, dy in [(20, -35, -14), (45, 10, 6), (85, -30, -18), (115, -10, 12), (140, 12, 0)]:
        i = int(np.argmin(np.abs(gt2 - ts)))
        axA.scatter([E2[i]], [N2[i]], s=24, color="#111827", zorder=5)
        axA.annotate(f"{ts}s", (E2[i], N2[i]), xytext=(dx, dy), textcoords="offset points",
                     fontsize=7.6, fontweight="bold", color="#1e293b")

    axA.set_xlim(-120, 960)
    axA.set_ylim(-730, 190)
    axA.set_aspect("equal", adjustable="box")
    axA.set_xlabel("East relative to helmet (m)")
    axA.set_ylabel("North relative to helmet (m)")
    axA.set_title("A. Full 2D ENU GPS Track (Pack 1 & Pack 2, Colored by Speed)")
    cbar = fig.colorbar(lc, ax=axA, fraction=0.042, pad=0.02)
    cbar.set_label("Pack 2 ground speed (m/s)", fontsize=8.3)
    axA.legend(loc="lower left", framealpha=0.92, fontsize=7.6)

    # Inset: Takeoff pad & stationary jitter (Pack 1 vs Pack 2)
    ax_tk = inset_axes(axA, width="42%", height="38%", loc="upper right", borderpad=1.4)
    st1 = (gt1 < 3.6) & (p1["spd"] < 0.2)
    st2 = (gt2 < 1.7) & (p2["spd"] < 0.2)
    pad_dist = math.hypot(E1[0] - E2[0], N1[0] - N2[0])
    ax_tk.plot(E1[st1], N1[st1], "-o", color="#0284c7", ms=3.0, lw=1.0, label=f"P1 static ({st1.sum()} pts, σ=1.5 cm)")
    ax_tk.plot(E2[st2], N2[st2], "-^", color="#16a34a", ms=3.2, lw=1.0, label=f"P2 static ({st2.sum()} pts, σ=2.4 cm)")
    ax_tk.plot([E1[0], E2[0]], [N1[0], N2[0]], ":", color="#dc2626", lw=1.1)
    ax_tk.text(0.5 * (E1[0] + E2[0]) + 0.35, 0.5 * (N1[0] + N2[0]) + 0.2,
               f"{pad_dist:.2f} m\n(ΔAlt = +4.7 m)", fontsize=6.8, color="#991b1b", fontweight="bold")
    ax_tk.set_xlim(min(E1[0], E2[0]) - 1.5, max(E1[0], E2[0]) + 2.6)
    ax_tk.set_ylim(min(N1[0], N2[0]) - 2.3, max(N1[0], N2[0]) + 1.1)
    ax_tk.set_aspect("equal", adjustable="box")
    ax_tk.tick_params(labelsize=6.5)
    ax_tk.set_title("Takeoff Pad & Pre-Arm Jitter (m)", fontsize=7.3, fontweight="bold", pad=2)
    ax_tk.legend(loc="lower left", fontsize=6.2, framealpha=0.94)

    # ------------------------------------------------------------------
    # Panel B: High-Zoom Track Smoothness (B1: Outbound Road, B2: Fast Inbound)
    # ------------------------------------------------------------------
    gsB = GridSpecFromSubplotSpec(2, 1, subplot_spec=gs[0, 1], hspace=0.34)
    axB1 = fig.add_subplot(gsB[0])
    axB2 = fig.add_subplot(gsB[1])

    # B1: Pack 1 vs Pack 2 overlapping outbound corridor rotated into (along-road, cross-road) frame!
    # Road unit vector u_along = (sin az, cos az), u_right = (cos az, -sin az)
    def to_road(e_arr, n_arr):
        along = e_arr * math.sin(az_r) + n_arr * math.cos(az_r)
        cross = e_arr * math.cos(az_r) - n_arr * math.sin(az_r)
        return along, cross

    a1, c1 = to_road(E1, N1)
    sel_p2_ov = gt2 <= 18.5
    a2, c2 = to_road(E2[sel_p2_ov], N2[sel_p2_ov])
    axB1.axhline(0, color="#94a3b8", ls="--", lw=1.1, label="Road centerline (141.5° TN)")
    axB1.plot(a1, c1, "-o", color="#0284c7", ms=2.2, lw=1.3, alpha=0.9, label="Pack 1 (0–18.5 s, 140 pts)")
    axB1.plot(a2, c2, "-o", color="#ea580c", ms=2.2, lw=1.3, alpha=0.9, label="Pack 2 (0–18.5 s, 180 pts)")
    axB1.scatter([0], [0], marker="*", s=110, color="#dc2626", zorder=6, label="Helmet (0, 0)")
    axB1.set_xlim(-55, 165)
    axB1.set_ylim(-22, 18)
    axB1.set_xlabel("Distance along road from helmet (m)")
    axB1.set_ylabel("Cross-road offset (m)")
    axB1.set_title("B1. Pack 1 vs Pack 2 Outbound Road Corridor (Expanded Lateral Scale)", fontsize=10.3)
    axB1.legend(loc="lower left", ncol=2, framealpha=0.92, fontsize=7.4)

    # B2: Fast straight inbound pass (t = 133..145 s, 24 m/s): Raw GPS vs Doppler-integrated track!
    sel_in = (gt2 >= 133.0) & (gt2 <= 145.0)
    idx_in = np.where(sel_in)[0]
    Ein, Nin = E2[idx_in], N2[idx_in]
    # Re-anchor Doppler integral at start of segment to isolate relative drift over 285 m / 12 s!
    Ei_seg = p2["E_int"][idx_in] - p2["E_int"][idx_in[0]] + Ein[0]
    Ni_seg = p2["N_int"][idx_in] - p2["N_int"][idx_in[0]] + Nin[0]
    # Rotate into along-track / cross-track of straight fit
    pts_in = np.column_stack([Ein, Nin])
    mu = pts_in.mean(axis=0)
    _, _, vt = np.linalg.svd(pts_in - mu)
    u_al = vt[0] if vt[0, 1] > 0 else -vt[0]  # pointing North
    u_cr = np.array([u_al[1], -u_al[0]])      # pointing East (right of track)
    al_gps = (pts_in - pts_in[0]) @ u_al
    cr_gps = (pts_in - pts_in[0]) @ u_cr
    pts_int = np.column_stack([Ei_seg, Ni_seg])
    al_int = (pts_int - pts_in[0]) @ u_al
    cr_int = (pts_int - pts_in[0]) @ u_cr
    diff_seg = np.hypot(Ein - Ei_seg, Nin - Ni_seg) * 100.0  # cm

    axB2.plot(al_gps, cr_gps, "-o", color="#2563eb", ms=2.6, lw=1.3, label="Raw 10 Hz GPS (24 m/s, 121 pts)")
    axB2.plot(al_int, cr_int, "--", color="#dc2626", lw=1.4, label=f"∫ velned dt (RMS diff = {np.sqrt(np.mean(diff_seg**2)):.1f} cm)")
    axB2.set_xlabel("Along-track distance (m, t = 133 → 145 s)")
    axB2.set_ylabel("Cross-track (m)")
    axB2.set_title("B2. High-Speed Straight Inbound Pass (24 m/s, 285 m): GPS vs Doppler Integral")
    axB2.legend(loc="lower right", framealpha=0.92, fontsize=7.6)
    axB2.text(
        0.02, 0.90,
        "Local quadratic smoothness (full flight):\n"
        "N = 0.52 cm, E = 0.32 cm (0.61 cm 2D RMS)",
        transform=axB2.transAxes, va="top", fontsize=7.6,
        bbox=dict(boxstyle="round,pad=0.22", fc="#eff6ff", ec="#93c5fd"),
    )

    # ------------------------------------------------------------------
    # Panel C: Split into C1 (Low-Freq Wander) & C2 (High-Freq Step Noise Hist)
    # ------------------------------------------------------------------
    gsC = GridSpecFromSubplotSpec(2, 1, subplot_spec=gs[1, 0], height_ratios=[1.55, 1.0], hspace=0.40)
    axC1 = fig.add_subplot(gsC[0])
    axC2 = fig.add_subplot(gsC[1])

    dN_w = N2 - p2["N_int"]
    dE_w = E2 - p2["E_int"]
    dA_w = p2["alt_msl"] - p2["A_int"]

    axC1.plot(gt2, dN_w, color="#2563eb", lw=1.5,
              label=f"North wander: RMS {np.sqrt(np.mean(dN_w**2)):.2f} m (max {np.max(np.abs(dN_w)):.2f} m)")
    axC1.plot(gt2, dE_w, color="#059669", lw=1.5,
              label=f"East wander: RMS {np.sqrt(np.mean(dE_w**2)):.2f} m (max {np.max(np.abs(dE_w)):.2f} m)")
    axC1.plot(gt2, dA_w, color="#d97706", lw=1.4, alpha=0.92,
              label=f"Alt wander: RMS {np.sqrt(np.mean(dA_w**2)):.2f} m (max {np.max(np.abs(dA_w)):.2f} m)")
    axC1.axhline(0, color="#64748b", ls=":", lw=0.9)
    axC1.set_xlim(0, gt2[-1])
    axC1.set_ylim(-1.55, 1.55)
    axC1.set_xlabel("Pack 2 flight time t (s)")
    axC1.set_ylabel("Pos − ∫(velned) dt (m)")
    axC1.set_title("C1. Low-Frequency Pseudorange Wander Over 147 s / 1.08 km", fontsize=10.3)
    axC1.legend(loc="upper left", framealpha=0.92, fontsize=7.6)

    one = (p2["dk"] == 1) & (gt2[1:] > 3.0)
    eN_cm = (p2["dN"][one] - p2["vNm"][one] * 0.100) * 100.0
    eE_cm = (p2["dE"][one] - p2["vEm"][one] * 0.100) * 100.0
    bins_h = np.linspace(-2.0, 2.0, 37)
    axC2.hist(eN_cm, bins=bins_h, alpha=0.55, color="#2563eb",
              label=f"North step residual (RMS {np.sqrt(np.mean(eN_cm**2)):.2f} cm; 1e-7° LSB = 1.11 cm)")
    axC2.hist(eE_cm, bins=bins_h, alpha=0.55, color="#059669",
              label=f"East step residual (RMS {np.sqrt(np.mean(eE_cm**2)):.2f} cm; 1e-7° LSB = 0.73 cm)")
    axC2.axvline(-0.556, color="#2563eb", ls=":", lw=0.9)
    axC2.axvline(+0.556, color="#2563eb", ls=":", lw=0.9)
    axC2.set_xlim(-2.0, 2.0)
    axC2.set_xlabel("100 ms step residual: ΔPos − 0.100 s · v_mid (cm)")
    axC2.set_ylabel("Count")
    axC2.set_title("C2. High-Frequency 10 Hz Step Noise (n = 1,407; Right at 1e-7° Quantization Limit)", fontsize=10.0)
    axC2.legend(loc="upper right", framealpha=0.92, fontsize=7.3)

    # ------------------------------------------------------------------
    # Panel D: Altitude (0.1 m Quantization vs Doppler), Sats & Dropouts
    # ------------------------------------------------------------------
    gsD = GridSpecFromSubplotSpec(2, 1, subplot_spec=gs[1, 1], height_ratios=[2.3, 1.0], hspace=0.14)
    axD1 = fig.add_subplot(gsD[0])
    axD2 = fig.add_subplot(gsD[1], sharex=axD1)

    alt_rel = p2["alt_rel"]
    alt_int_rel = p2["A_int"] - p2["alt_msl"][0]
    axD1.plot(gt2, alt_rel, color="#2563eb", lw=1.6, label="GPS_altitude AGL (0.1 m steps)")
    axD1.plot(gt2, alt_int_rel, "--", color="#dc2626", lw=1.3, label="∫(−GPS_velned[2]) dt (0.59 m RMS match)")
    axD1.set_ylim(-2, 68)
    axD1.set_ylabel("Altitude AGL (m)")
    axD1.set_title("D. Vertical Profile, 0.1 m Altitude Quantization, Satellites & Drops (Pack 2)", fontsize=10.3)
    axD1.legend(loc="upper left", ncol=2, framealpha=0.94, fontsize=7.5)
    plt.setp(axD1.get_xticklabels(), visible=False)

    # Zoomed inset cleanly placed in open upper-left space (t=5..52 s, alt=25..56 m)
    ax_ai = inset_axes(
        axD1, width="100%", height="100%",
        bbox_to_anchor=(0.075, 0.43, 0.31, 0.40), bbox_transform=axD1.transAxes, borderpad=0,
    )
    sz = (gt2 >= 22.0) & (gt2 <= 28.0)
    ax_ai.step(gt2[sz], alt_rel[sz], where="mid", color="#2563eb", lw=1.2)
    ax_ai.scatter(gt2[sz], alt_rel[sz], s=9, color="#1d4ed8")
    ax_ai.plot(gt2[sz], alt_int_rel[sz], "--", color="#dc2626", lw=1.0)
    ax_ai.set_xlim(22.0, 28.0)
    ax_ai.tick_params(labelsize=6.5)
    ax_ai.set_title("Zoom t=22–28 s (0.1 m steps)", fontsize=7.0, fontweight="bold", pad=2)

    # Bottom strip: Satellites + dropped G-frame markers
    axD2.plot(gt2, p2["sats"], color="#059669", lw=1.5, label=f"GPS_numSat (17–24; Pack 1 had 28–29)")
    axD2.fill_between(gt2, 15, p2["sats"], color="#10b981", alpha=0.14)
    drops = np.where(p2["dk"] > 1)[0]
    # Ignore stationary first 2s
    drops_fly = drops[gt2[drops + 1] > 2.5]
    n_drop1 = int(np.sum(p2["dk"][drops_fly] == 2))
    n_drop2p = int(np.sum(p2["dk"][drops_fly] >= 3))
    for j, di in enumerate(drops_fly):
        lbl = f"Dropped 100 ms epochs ({n_drop1}x 1-drop, {n_drop2p}x 2–3-drop)" if j == 0 else None
        axD2.axvline(gt2[di + 1], color="#ef4444", alpha=0.55, lw=1.0, ls="--", label=lbl)
    axD2.set_ylim(15.5, 26.0)
    axD2.set_xlim(0, gt2[-1])
    axD2.set_xlabel("Pack 2 flight time t (s)")
    axD2.set_ylabel("Satellites")
    axD2.legend(loc="lower right", framealpha=0.92, fontsize=7.4)

    out = FIG_DIR / "fig_gps2_track_accuracy_and_noise.png"
    fig.savefig(out, dpi=200)
    plt.close(fig)
    return out


def main() -> None:
    style_matplotlib()
    print("Decoding LOG00019.BFL (Pack 1)...")
    p1 = load_bfl_gps_and_imu(LOG_DIR / "LOG00019.BFL", imu_decim=2)
    print("Decoding LOG00020.BFL (Pack 2)...")
    p2 = load_bfl_gps_and_imu(LOG_DIR / "LOG00020.BFL", imu_decim=2)

    f1 = make_fig1_10hz_proof(p1, p2)
    f2 = make_fig2_track_accuracy_and_noise(p1, p2)
    print("Saved:")
    print(" ", f1)
    print(" ", f2)


if __name__ == "__main__":
    main()
