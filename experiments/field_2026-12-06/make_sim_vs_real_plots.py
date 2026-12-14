#!/usr/bin/env python3
"""Generate publication-quality 200-DPI Sim-vs-Real comparison diagrams for 2026-12-06 flights."""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent.parent
EXP_DIR = ROOT / "experiments" / "field_2026-12-06"
FIG_DIR = EXP_DIR / "figs"
FIG_DIR.mkdir(parents=True, exist_ok=True)

ALIGNED_PATH = EXP_DIR / "aligned_flights.json"
REPLAY_PATH = EXP_DIR / "replayed_new_cal.json"
SIM_RES_PATH = EXP_DIR / "sim_vs_real_results.json"
SIM_TRK_PATH = EXP_DIR / "sim_vs_real_tracks.json"

plt.rcParams.update({
    "font.size": 9.5,
    "axes.titlesize": 10.5,
    "axes.titleweight": "bold",
    "axes.labelsize": 9.5,
    "axes.grid": True,
    "grid.alpha": 0.25,
    "grid.linestyle": "--",
    "legend.framealpha": 0.92,
    "legend.fontsize": 8.0,
    "figure.facecolor": "white",
    "axes.facecolor": "#fbfcfe",
})

C_TRUTH = "#111827"
C_REAL_OLD = "#dc2626"
C_REAL_NEW = "#059669"
C_SIM_CANON = "#9ca3af"
C_SIM_DEF = "#d97706"
C_SIM_MAT = "#2563eb"
C_SIM_OPEN_OLD = "#7c3aed"
C_SIM_OPEN_NEW = "#0891b2"


def _arr(rows, key, pipe=None):
    out = []
    for r in rows:
        v = r["pipes"][pipe][key] if pipe else r.get(key)
        out.append(np.nan if v is None else float(v))
    return np.asarray(out, dtype=float)


def _smooth(y, w=5):
    out = np.copy(y)
    hw = w // 2
    for i in range(len(y)):
        sl = y[max(0, i - hw):min(len(y), i + hw + 1)]
        sl = sl[np.isfinite(sl)]
        if len(sl):
            out[i] = np.median(sl)
    return out


def plot_fig1_snr_autogain_2ray(aligned, tracks, res):
    s2 = aligned["pack2"]["samples"]
    t = np.array([x["t_gps"] for x in s2])
    dist = np.array([x["dist_m"] for x in s2])
    real_snr = np.array([max(v for k in ("snr_r", "snr_l", "snr_c", "snr_u") if (v := x[k]) is not None) for x in s2])
    real_gain = np.array([x["gain"] for x in s2], dtype=float)
    real_c = np.array([np.nan if x["snr_c"] is None else x["snr_c"] for x in s2])
    real_u = np.array([np.nan if x["snr_u"] is None else x["snr_u"] for x in s2])

    def_r = tracks["pack2"]["sim_default"]
    op_r = tracks["pack2"]["sim_openfield"]
    def_snr = _arr(def_r, "snr_best")
    op_snr = _arr(op_r, "snr_best")
    def_gain = _arr(def_r, "gain")
    op_gain = _arr(op_r, "gain")
    op_c, op_u = _arr(op_r, "snr_c"), _arr(op_r, "snr_u")

    fig = plt.figure(figsize=(13.6, 10.0), dpi=200)
    gs = fig.add_gridspec(3, 2, height_ratios=[1.25, 0.85, 1.18], hspace=0.38, wspace=0.22)

    # Panel A: Full Pack 2 SNR
    ax0 = fig.add_subplot(gs[0, :])
    ax0.plot(t, _smooth(def_snr), color=C_SIM_DEF, lw=1.5, ls="--", alpha=0.9,
             label=f"Sim Default (5 dB NF, 1.75m grass, K=7) — @1081m={res['pack2']['sim_default__old_cal']['link']['snr_at_max_dist_db']:.1f} dB")
    ax0.plot(t, _smooth(op_snr), color=C_SIM_OPEN_NEW, lw=1.6, alpha=0.92,
             label=f"Sim Matched Open-Field (10.9 dB NF, 0.65m road, K=18) — @1081m={res['pack2']['sim_openfield__old_cal']['link']['snr_at_max_dist_db']:.1f} dB")
    ax0.plot(t, _smooth(real_snr), color=C_TRUTH, lw=1.9, alpha=0.94,
             label=f"Real Field Live (Pack 2, 2.5 W R1) — @1081m={res['pack2']['real_live_oldcal']['link']['snr_at_max_dist_db']:.1f} dB")
    ax0.axhline(6.0, color="#6b7280", ls=":", lw=1.0, label="Sweep/Lock threshold (6 dB)")
    ax0.axvspan(54, 63, color="#fef08a", alpha=0.35)
    ax0.axvspan(110, 116, color="#fef08a", alpha=0.35)
    ax0.text(58.5, 50.5, "Outbound\n2-ray null", ha="center", va="top", fontsize=7.8, color="#854d0e")
    ax0.text(113.0, 50.5, "Inbound\n2-ray null", ha="center", va="top", fontsize=7.8, color="#854d0e")
    ax0.set_xlim(0, 148)
    ax0.set_ylim(-2, 55)
    ax0.set_ylabel("Best-Ant SNR (dB)")
    ax0.set_title("A. Pack 2 Full-Flight SNR vs Time (0 → 1,081 m → 60 m): Real vs Default Sim vs Hardware-Matched Sim", pad=28)
    ax0.legend(loc="lower left", ncol=2, fontsize=7.6)

    ax0_top = ax0.twiny()
    ax0_top.set_xlim(ax0.get_xlim())
    tick_t = [10, 30, 50, 70, 90, 110, 130, 145]
    tick_lbl = [f"{int(np.interp(tt, t, dist))} m" for tt in tick_t]
    ax0_top.set_xticks(tick_t)
    ax0_top.set_xticklabels(tick_lbl, fontsize=8, color="#4b5563")
    ax0_top.set_xlabel("Horizontal Distance from Helmet (m)", fontsize=8.3, color="#4b5563", labelpad=4)

    # Panel B: AutoGain Steps
    ax1 = fig.add_subplot(gs[1, :], sharex=ax0)
    ax1.step(t, def_gain + 0.8, where="post", color=C_SIM_DEF, lw=1.6, ls="--", label="Sim Default AutoGain (+0.8 offset)")
    ax1.step(t, op_gain - 0.8, where="post", color=C_SIM_OPEN_NEW, lw=1.7, label="Sim Matched AutoGain (-0.8 offset)")
    ax1.step(t, real_gain, where="post", color=C_TRUTH, lw=2.0, label="Real Field AutoGain")
    ax1.set_yticks([20, 26, 36, 46, 56])
    ax1.set_ylim(14, 62)
    ax1.set_ylabel("Pluto RX Gain (dB)")
    ax1.set_xlabel("Flight Time t_gps (s)")
    ax1.set_title("B. AutoGain Timeline (Default Sim stays crushed at 20–46 dB; Matched Sim mirrors real 36 → 46 → 56 dB recovery)")
    ax1.legend(loc="lower right", ncol=3)

    # Panel C1 & C2: Outbound & Inbound 2-Ray Road Null Zooms
    for col, (t0, t1, ttl, wkey) in enumerate([
        (54.0, 63.0, "C1. Outbound 2-Ray Road Null Crossing (54–63 s)", "outbound_54_63s"),
        (110.0, 116.0, "C2. Inbound 2-Ray Road Null Crossing (110–116 s)", "inbound_110_116s"),
    ]):
        ax = fig.add_subplot(gs[2, col])
        m = (t >= t0) & (t <= t1)
        ax.plot(t[m], real_c[m], color=C_TRUTH, lw=2.0, label="Real C")
        ax.plot(t[m], real_u[m], color=C_REAL_OLD, lw=1.8, ls="-.", label="Real U (+8.5 cm)")
        ax.plot(t[m], op_c[m], color=C_SIM_MAT, lw=1.5, alpha=0.9, label="Sim Matched C (0.65m)")
        ax.plot(t[m], op_u[m], color=C_SIM_OPEN_NEW, lw=1.5, ls="--", alpha=0.9, label="Sim Matched U (0.65m)")
        tr_def = res["pack2"]["sim_default__old_cal"]["two_ray"].get(wkey, {})
        tr_op = res["pack2"]["sim_openfield__old_cal"]["two_ray"].get(wkey, {})
        tr_real = res["pack2"]["real_live_oldcal"]["two_ray"].get(wkey, {})
        if tr_def.get("c_null_t_s"):
            ax.axvline(tr_def["c_null_t_s"], color=C_SIM_DEF, lw=1.5, ls=":",
                       label=f"Sim Default (1.75m) C null ({tr_def['c_null_t_s']:.1f}s)")
        txt = (
            f"Real:  U={tr_real.get('u_null_t_s')}s, C={tr_real.get('c_null_t_s')}s (Δt={tr_real.get('dt_c_minus_u_s'):+.2f}s)\n"
            f"Match: U={tr_op.get('u_null_t_s')}s, C={tr_op.get('c_null_t_s')}s (Δt={tr_op.get('dt_c_minus_u_s'):+.2f}s)\n"
            f"Deflt: U={tr_def.get('u_null_t_s')}s, C={tr_def.get('c_null_t_s')}s (Δt={tr_def.get('dt_c_minus_u_s'):+.2f}s)"
        )
        ax.text(0.02, 0.04, txt, transform=ax.transAxes, fontsize=7.5, family="monospace",
                bbox=dict(boxstyle="round,pad=0.35", facecolor="white", edgecolor="#cbd5e1", alpha=0.93))
        ax.set_xlim(t0, t1)
        ax.set_ylim(-2, 34)
        ax.set_xlabel("Flight Time t_gps (s)")
        ax.set_ylabel("Port SNR (dB)")
        ax.set_title(ttl)
        ax.legend(loc="upper right", fontsize=7.3, ncol=2)

    fig.suptitle("Sim-to-Real Comparison (1/3): Link Budget, AutoGain & 2-Ray Fresnel Ground Bounce",
                 fontsize=12.5, fontweight="bold", y=0.985)
    out = FIG_DIR / "fig_sim1_snr_autogain_2ray.png"
    fig.savefig(out, bbox_inches="tight")
    plt.close(fig)
    return out


def plot_fig2_az_el_tracks_and_gates(replayed, tracks, res):
    fig, axes = plt.subplots(2, 2, figsize=(13.8, 9.4), dpi=200)
    plt.subplots_adjust(hspace=0.36, wspace=0.22)

    # Panel A: Pack 1 Azimuth
    ax = axes[0, 0]
    p1_old = replayed["pack1"]["old_model"]
    p1_new = replayed["pack1"]["new_field"]
    t1 = np.array([r["t_gps"] for r in p1_old])
    taz1 = np.array([r["true_az"] for r in p1_old])
    m1 = (np.array([r["dist_m"] for r in p1_old]) > 20.0) & (np.abs(taz1) <= 50.0)
    t_lo = float(t1[m1][0]) - 0.5 if np.any(m1) else 10.0

    ax.plot(t1, taz1, color=C_TRUTH, lw=2.2, label="True GPS Azimuth", zorder=4)
    ax.plot(t1, [np.nan if r["live_shown"] is None else r["live_shown"] for r in p1_old],
            "o", ms=4.2, color=C_REAL_OLD, zorder=6, label=f"Real Live OldCal (Lock {res['pack1']['real_live_oldcal']['front']['lock_pct']:.0f}%)")
    ax.plot(t1, _arr(tracks["pack1"]["sim_default"], "shown_wt", "old_cal"),
            "^", ms=3.4, color=C_SIM_DEF, alpha=0.88, zorder=5,
            label=f"Sim Default OldCal (Lock {res['pack1']['sim_default__old_cal']['front']['lock_pct']:.0f}%)")
    ax.plot(t1, _arr(tracks["pack1"]["sim_openfield"], "shown_wt", "old_cal"),
            "s", ms=3.8, color=C_SIM_OPEN_OLD, alpha=0.9, zorder=6,
            label=f"Sim OpenField OldCal (Lock {res['pack1']['sim_openfield__old_cal']['front']['lock_pct']:.0f}%)")
    ax.plot(t1, [np.nan if r["shown_wt"] is None else r["shown_wt"] for r in p1_new],
            color=C_REAL_NEW, lw=1.8, zorder=3, label=f"Real NewCal (Lock {res['pack1']['real_replay_newcal']['front']['lock_pct']:.0f}%)")
    ax.plot(t1, _arr(tracks["pack1"]["sim_openfield"], "shown_wt", "new_cal"),
            color=C_SIM_OPEN_NEW, lw=1.6, ls="--", zorder=3, label=f"Sim OpenField NewCal (Lock {res['pack1']['sim_openfield__new_cal']['front']['lock_pct']:.0f}%)")
    ax.set_xlim(max(10.0, t_lo), float(t1[-1]) + 0.3)
    ax.set_ylim(-32, 12)
    ax.set_xlabel("Flight Time t_gps (s)")
    ax.set_ylabel("Helmet-Frame Azimuth (+ = Left, deg)")
    ax.set_title("A. Pack 1 Right-Side Pass (25 mW): Old-Cal False SIDE Collapse vs New Cal")
    ax.legend(loc="upper left", fontsize=7.3)

    # Panel B: Pack 2 Azimuth
    ax = axes[0, 1]
    p2_old = replayed["pack2"]["old_model"]
    p2_new = replayed["pack2"]["new_field"]
    t2 = np.array([r["t_gps"] for r in p2_old])
    taz2 = np.array([r["true_az"] for r in p2_old])
    ax.plot(t2, taz2, color=C_TRUTH, lw=2.0, label="True GPS Azimuth")
    ax.plot(t2, [np.nan if r["live_shown"] is None else r["live_shown"] for r in p2_old],
            color=C_REAL_OLD, lw=1.2, alpha=0.85,
            label=f"Real Live OldCal (MAE {res['pack2']['real_live_oldcal']['front']['az_wt']['mae_deg']:.2f}°, Lock {res['pack2']['real_live_oldcal']['front']['lock_pct']:.1f}%)")
    ax.plot(t2, _arr(tracks["pack2"]["sim_default"], "shown_wt", "old_cal"),
            color=C_SIM_DEF, lw=1.1, ls=":", alpha=0.85,
            label=f"Sim Default OldCal (MAE {res['pack2']['sim_default__old_cal']['front']['az_wt']['mae_deg']:.2f}°, Lock {res['pack2']['sim_default__old_cal']['front']['lock_pct']:.1f}%)")
    ax.plot(t2, [np.nan if r["shown_wt"] is None else r["shown_wt"] for r in p2_new],
            color=C_REAL_NEW, lw=1.3, alpha=0.9,
            label=f"Real NewCal (MAE {res['pack2']['real_replay_newcal']['front']['az_wt']['mae_deg']:.2f}°, Lock {res['pack2']['real_replay_newcal']['front']['lock_pct']:.1f}%)")
    ax.plot(t2, _arr(tracks["pack2"]["sim_openfield"], "shown_wt", "new_cal"),
            color=C_SIM_OPEN_NEW, lw=1.3, ls="--", alpha=0.92,
            label=f"Sim OpenField NewCal (MAE {res['pack2']['sim_openfield__new_cal']['front']['az_wt']['mae_deg']:.2f}°, Lock {res['pack2']['sim_openfield__new_cal']['front']['lock_pct']:.1f}%)")
    ax.set_xlim(8, 148)
    ax.set_ylim(-28, 34)
    ax.set_xlabel("Flight Time t_gps (s)")
    ax.set_ylabel("Helmet-Frame Azimuth (+ = Left, deg)")
    ax.set_title("B. Pack 2 Full-Flight Azimuth Tracking (2.5 W, 0 → 1,081 m)")
    ax.legend(loc="upper right", fontsize=7.2)

    # Panel C: Pack 2 Elevation
    ax = axes[1, 0]
    tel2 = np.array([r["true_el_galt_bore"] for r in p2_old])
    ax.plot(t2, tel2, color=C_TRUTH, lw=2.0, label="True GPS Elevation (galt - pitch)")
    ax.plot(t2, [np.nan if r["live_el_shown"] is None else r["live_el_shown"] for r in p2_old],
            color=C_REAL_OLD, lw=1.2, alpha=0.85,
            label=f"Real Live OldCal (Bias {res['pack2']['real_live_oldcal']['front']['el_wt']['bias_deg']:+.1f}°)")
    ax.plot(t2, _arr(tracks["pack2"]["sim_default"], "el_wt", "old_cal"),
            color=C_SIM_DEF, lw=1.1, ls=":", alpha=0.85,
            label=f"Sim Default OldCal (Bias {res['pack2']['sim_default__old_cal']['front']['el_wt']['bias_deg']:+.1f}°)")
    ax.plot(t2, _arr(tracks["pack2"]["sim_openfield"], "el_wt", "old_cal"),
            color=C_SIM_OPEN_OLD, lw=1.2, alpha=0.85,
            label=f"Sim OpenField OldCal (Bias {res['pack2']['sim_openfield__old_cal']['front']['el_wt']['bias_deg']:+.1f}°)")
    ax.plot(t2, [np.nan if r["el_wt"] is None else r["el_wt"] for r in p2_new],
            color=C_REAL_NEW, lw=1.3, alpha=0.88,
            label=f"Real NewCal (MAE {res['pack2']['real_replay_newcal']['front']['el_wt']['mae_deg']:.1f}°)")
    ax.plot(t2, _arr(tracks["pack2"]["sim_openfield"], "el_wt", "new_cal"),
            color=C_SIM_OPEN_NEW, lw=1.3, ls="--", alpha=0.92,
            label=f"Sim OpenField NewCal (MAE {res['pack2']['sim_openfield__new_cal']['front']['el_wt']['mae_deg']:.1f}°)")
    ax.set_xlim(8, 148)
    ax.set_ylim(-14, 27)
    ax.set_xlabel("Flight Time t_gps (s)")
    ax.set_ylabel("Boresight-Relative Elevation (deg)")
    ax.set_title("C. Pack 2 Elevation: Real +9.4° C-Port Bias vs Sim Tiers")
    ax.legend(loc="upper right", fontsize=7.0, ncol=2)

    # Panel D: Sector-by-Sector Lock % (Pack 2 + Rear Rejection)
    ax = axes[1, 1]
    sec_keys = ["neg_25_to_neg_5", "neg_5_to_pos_5", "pos_5_to_pos_15", "pos_15_to_pos_25"]
    sec_lbls = ["[-25°, -5°)\n(Right)", "[-5°, +5°)\n(Ahead)", "[+5°, +15°)\n(Left)", "[+15°, +25°)\n(Far Left)", "Rear ≥100°\n(Reject %)"]
    cfgs = [
        ("real_live_oldcal", "Real Live (OldCal)", C_REAL_OLD),
        ("sim_default__old_cal", "Sim Default (OldCal)", C_SIM_DEF),
        ("sim_openfield__old_cal", "Sim OpenField (OldCal)", C_SIM_OPEN_OLD),
        ("real_replay_newcal", "Real Replay (NewCal)", C_REAL_NEW),
        ("sim_openfield__new_cal", "Sim OpenField (NewCal)", C_SIM_OPEN_NEW),
    ]
    x = np.arange(len(sec_lbls))
    w = 0.155
    for i, (ck, clbl, col) in enumerate(cfgs):
        vals = [res["pack2"][ck]["sectors"][sk].get("lock_pct", 0.0) or 0.0 for sk in sec_keys]
        vals.append(res["pack2"][ck]["rear"].get("reject_pct", 0.0) or 0.0)
        ax.bar(x + (i - 2.0) * w, vals, width=w, color=col, label=clbl, edgecolor="white", lw=0.4)
    ax.set_xticks(x)
    ax.set_xticklabels(sec_lbls, fontsize=8.3)
    ax.set_ylim(0, 113)
    ax.set_ylabel("Lock Rate / Rear Rejection (%)")
    ax.set_title("D. Pack 2 Sector Lock % & Rear Rejection: Real vs Simulator Tiers")
    ax.legend(loc="lower center", ncol=2, fontsize=7.2)

    fig.suptitle("Sim-to-Real Comparison (2/3): Azimuth, Elevation & FrontLockGate Across Pack 1 & Pack 2",
                 fontsize=12.5, fontweight="bold", y=0.985)
    out = FIG_DIR / "fig_sim2_az_el_tracks_and_gates.png"
    fig.savefig(out, bbox_inches="tight")
    plt.close(fig)
    return out


def plot_fig3_scorecard_and_gaps(res):
    fig = plt.figure(figsize=(13.8, 9.0), dpi=200)
    gs = fig.add_gridspec(2, 2, width_ratios=[1.28, 1.0], hspace=0.40, wspace=0.25)

    # Panel A (left full height): Pack 2 Accuracy Scorecard (Az MAE, Az p90, El MAE)
    ax_sc = fig.add_subplot(gs[:, 0])
    cfgs = [
        ("real_live_oldcal", "Real Field Live\n(Old Model Cal)"),
        ("sim_canonical__old_cal", "Sim Canonical\n(Ideal, K=7 + Old Cal)"),
        ("sim_default__old_cal", "Sim Default\n(Measured, K=7 + Old Cal)"),
        ("sim_default__sim_table_cal", "Sim Default\n(Measured, K=7 + Table Cal)"),
        ("sim_matched__old_cal", "Sim Matched (K=10)\n(Site+HW + Old Cal)"),
        ("sim_openfield__old_cal", "Sim OpenField (K=18)\n(Site+HW + Old Cal)"),
        ("real_replay_newcal", "Real Field Replay\n(New Outdoor Cal)"),
        ("sim_matched__new_cal", "Sim Matched (K=10)\n(Site+HW + New Cal)"),
        ("sim_openfield__new_cal", "Sim OpenField (K=18)\n(Site+HW + New Cal)"),
    ]
    y = np.arange(len(cfgs))
    h = 0.25
    az_mae = [res["pack2"][k]["front"]["az_wt"]["mae_deg"] for k, _ in cfgs]
    az_p90 = [res["pack2"][k]["front"]["az_wt"]["p90_abs_deg"] for k, _ in cfgs]
    el_mae = [res["pack2"][k]["front"]["el_wt"]["mae_deg"] for k, _ in cfgs]

    b1 = ax_sc.barh(y - h, az_mae, height=h, color="#2563eb", label="WT Azimuth MAE (°)")
    b2 = ax_sc.barh(y, az_p90, height=h, color="#60a5fa", label="WT Azimuth p90 (°)")
    b3 = ax_sc.barh(y + h, el_mae, height=h, color="#ea580c", label="WT Elevation MAE (°)")

    for bars in (b1, b2, b3):
        for bar in bars:
            v = bar.get_width()
            ax_sc.text(v + 0.14, bar.get_y() + bar.get_height() / 2, f"{v:.2f}°",
                       va="center", ha="left", fontsize=7.3)

    ax_sc.axhline(5.5, color="#94a3b8", ls="--", lw=1.0)
    ax_sc.set_yticks(y)
    ax_sc.set_yticklabels([lbl for _, lbl in cfgs], fontsize=8.1)
    ax_sc.invert_yaxis()
    ax_sc.set_xlim(0, max(max(az_p90), max(el_mae)) + 2.4)
    ax_sc.set_xlabel("Absolute Error vs GPS Truth (degrees)")
    ax_sc.set_title("A. Pack 2 Tracking Error Scorecard (dist > 25 m, |az| ≤ 45°)")
    ax_sc.legend(loc="lower right")

    # Panel B (top-right): Frame-to-Frame RF Differential Jitter
    ax_j = fig.add_subplot(gs[0, 1])
    j_cfgs = [
        ("real_live_oldcal", "Real Field", C_TRUTH),
        ("sim_default__old_cal", "Sim Default (K=7)", C_SIM_DEF),
        ("sim_matched__old_cal", "Sim Matched (K=10)", C_SIM_MAT),
        ("sim_openfield__old_cal", "Sim OpenField (K=18)", C_SIM_OPEN_NEW),
    ]
    xj = np.arange(3)
    wj = 0.19
    for idx, (ck, lbl, col) in enumerate(j_cfgs):
        j = res["pack2"][ck]["jitter_db"]
        p50s = [j["d_rc_p50"], j["d_lc_p50"], j["d_el_p50"]]
        p90s = [j["d_rc_p90"], j["d_lc_p90"], j["d_el_p90"]]
        ax_j.bar(xj + (idx - 1.5) * wj, p50s, width=wj, color=col, alpha=0.92, label=f"{lbl} (p50)")
        ax_j.scatter(xj + (idx - 1.5) * wj, p90s, color=col, marker="D", s=26, edgecolor="black", lw=0.5, zorder=5)
    ax_j.scatter([], [], color="white", marker="D", s=26, edgecolor="black", lw=0.7, label="Diamond = p90")
    ax_j.set_xticks(xj)
    ax_j.set_xticklabels(["|Δ(R − C)|", "|Δ(L − C)|", "|Δ(U − C)|"])
    ax_j.set_ylim(0, 8.8)
    ax_j.set_ylabel("Consecutive Frame Step (dB)")
    ax_j.set_title("B. Consecutive RF Jitter: Why K=7 Sim Was 5× Noisier Than Real Field")
    ax_j.legend(loc="upper right", fontsize=7.2, ncol=2)

    # Panel C (bottom-right): Default Sim -> Real Link Budget Gap Waterfall (g=56)
    ax_w = fig.add_subplot(gs[1, 1])
    s_real = res["pack2"]["real_live_oldcal"]["link"]["snr100_g56_med_db"]
    s_open = res["pack2"]["sim_openfield__old_cal"]["link"]["snr100_g56_med_db"]
    labels = ["Default Sim\n(5 dB NF,\nideal Friis)", "PlutoSky R2\nbare NF\n(5→10.9 dB)", "Ant Gain\n(R1 edge +\nC deficit)", "VTX R1 / Pol /\nCoax / 2-ray\nMargin", "Real Field\nPack 2\n(g=56 med)", "Sim OpenFld\nPack 2\n(g=56 med)"]
    top0 = 57.6
    d_nf = -5.9
    d_ant = -5.0
    d_sys = s_real - (top0 + d_nf + d_ant)
    bottoms = [0.0, top0 + d_nf, top0 + d_nf + d_ant, s_real, 0.0, 0.0]
    heights = [top0, -d_nf, -d_ant, -d_sys, s_real, s_open]
    colors = [C_SIM_DEF, "#ef4444", "#f97316", "#eab308", C_TRUTH, C_SIM_OPEN_NEW]
    xw = np.arange(len(labels))
    ax_w.bar(xw, heights, bottom=bottoms, color=colors, width=0.62, edgecolor="#1f2937", lw=0.6)
    val_lbls = [f"{top0:.1f}", f"{d_nf:+.1f}", f"{d_ant:+.1f}", f"{d_sys:+.1f}", f"{s_real:.1f}", f"{s_open:.1f}"]
    for i, (b, h_, txt) in enumerate(zip(bottoms, heights, val_lbls)):
        ax_w.text(i, b + h_ + 1.0, f"{txt} dB", ha="center", va="bottom", fontsize=7.5, fontweight="bold")
    ax_w.set_xticks(xw)
    ax_w.set_xticklabels(labels, fontsize=7.2)
    ax_w.set_ylim(0, 66)
    ax_w.set_ylabel("SNR @ 100 m, 2.5 W, g=56 (dB)")
    ax_w.set_title("C. Why Default Sim Over-Predicts SNR by ~18.5 dB (and Matched Sim Fixes It)")

    fig.suptitle("Sim-to-Real Comparison (3/3): Accuracy Scorecard, RF Jitter & Link-Budget Gap Breakdown",
                 fontsize=12.5, fontweight="bold", y=0.985)
    out = FIG_DIR / "fig_sim3_scorecard_and_gaps.png"
    fig.savefig(out, bbox_inches="tight")
    plt.close(fig)
    return out


def main():
    aligned = json.loads(ALIGNED_PATH.read_text())
    replayed = json.loads(REPLAY_PATH.read_text())
    res = json.loads(SIM_RES_PATH.read_text())
    tracks = json.loads(SIM_TRK_PATH.read_text())

    f1 = plot_fig1_snr_autogain_2ray(aligned, tracks, res)
    f2 = plot_fig2_az_el_tracks_and_gates(replayed, tracks, res)
    f3 = plot_fig3_scorecard_and_gaps(res)
    print("Generated plots:", f1, f2, f3)


if __name__ == "__main__":
    main()
