#!/usr/bin/env python3
"""Generate the 5 engineering figures for the 2026-12-06 4-antenna Inverted-T field test.

Reads verified outputs from:
  - experiments/field_2026-12-06/analysis_results.json
  - experiments/field_2026-12-06/aligned_flights.json
  - experiments/field_2026-12-06/replayed_new_cal.json
  - cal/head_curve_4ant_model_20261205.json, cal/head_el_4ant_model_20261205.json
  - cal/head_curve_4ant_field_20261206.json, cal/head_el_4ant_field_20261206.json

Writes 200-DPI PNGs into experiments/field_2026-12-06/figs/.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import matplotlib.ticker as mticker
from matplotlib.patches import Wedge
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
EXP = ROOT / "experiments" / "field_2026-12-06"
FIGS = EXP / "figs"

sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "sim"))
sys.path.insert(0, str(EXP))
from antennas import _CANON_GAIN_DB, _CANON_THETA  # noqa: E402
from analyze_field_20261206 import patch_pattern_v6  # noqa: E402

# Consistent publication palette
C_NAVY = "#1D4ED8"      # New Outdoor Cal / primary
C_DARK = "#0F172A"      # GPS ground truth / dark ink
C_RED = "#DC2626"       # Live old model / trough / baro drift
C_GREEN = "#059669"     # Gain=62 / constructive lobe / L ant
C_TEAL = "#0D9488"      # Inbound / El new cal
C_AMBER = "#D97706"     # Pack 1 / Med3 / hold threshold
C_ORANGE = "#EA580C"    # Accent / R ant
C_PURPLE = "#7C3AED"    # Theoretical Friis / U ant
C_SLATE = "#475569"     # Secondary neutral
C_GRID = "#E2E8F0"


def setup_style() -> None:
    plt.rcParams.update({
        "figure.facecolor": "white",
        "axes.facecolor": "white",
        "axes.edgecolor": "#94A3B8",
        "axes.linewidth": 0.9,
        "axes.labelcolor": C_DARK,
        "axes.titlecolor": C_DARK,
        "axes.titlesize": 11.5,
        "axes.titleweight": "bold",
        "axes.labelsize": 10.0,
        "axes.grid": True,
        "grid.color": C_GRID,
        "grid.linewidth": 0.7,
        "grid.alpha": 0.85,
        "xtick.color": "#334155",
        "ytick.color": "#334155",
        "xtick.labelsize": 9.0,
        "ytick.labelsize": 9.0,
        "legend.fontsize": 8.4,
        "legend.framealpha": 0.95,
        "legend.edgecolor": "#CBD5E1",
        "font.family": "DejaVu Sans",
        "savefig.dpi": 200,
        "savefig.facecolor": "white",
    })


def wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def compute_enriched_pack2(af: dict[str, Any], ar: dict[str, Any]) -> list[dict[str, Any]]:
    """Recompute exact boresight-corrected SNR@g56 and norm@100m matching analyze_field_20261206.py."""
    p2 = af["pack2"]["samples"]
    offsets = {int(k): float(v) for k, v in ar["task1_gain_vtx_link_budget"]["ad9363_gain_calibration"]["to_gain56_offset_db"].items()}
    az_fit = ar["task2_patterns_calibration_and_replay"]["calibration_and_patterns"]["az_fit_params"]
    el_fit = ar["task2_patterns_calibration_and_replay"]["calibration_and_patterns"]["el_fit_params"]
    hdg_opt = float(ar["meta"]["opt_hdg_tn"])

    bw_p, bw_n = az_fit["bw_pos"], az_fit["bw_neg"]
    sh, g30 = az_fit["sh_blend"], az_fit["g30_drop_db"]
    sp_r, sp_l = az_fit["splay_r_deg"], az_fit["splay_l_deg"]
    bw_el, tilt_u = el_fit["bw_el"], el_fit["tilt_u_deg"]

    h_vals = [x["imu_h"] for x in p2 if x.get("imu_h") is not None]
    h_med = float(np.median(h_vals))

    def _pat(ant: str, az: float, el_bore: float) -> float:
        if ant == "c":
            return float(patch_pattern_v6(az, bw_p, bw_n, sh, g30) + np.interp(abs(el_bore) * bw_el, _CANON_THETA, _CANON_GAIN_DB))
        if ant == "r":
            return float(patch_pattern_v6(az + sp_r, bw_p, bw_n, sh, g30) + np.interp(abs(el_bore) * bw_el, _CANON_THETA, _CANON_GAIN_DB))
        if ant == "l":
            return float(patch_pattern_v6(az - sp_l, bw_p, bw_n, sh, g30) + np.interp(abs(el_bore) * bw_el, _CANON_THETA, _CANON_GAIN_DB))
        return float(patch_pattern_v6(az, bw_p, bw_n, sh, g30) + np.interp(abs(el_bore - tilt_u) * bw_el, _CANON_THETA, _CANON_GAIN_DB))

    out = []
    for x in p2:
        d_m = float(x["dist_m"])
        if d_m < 1.0:
            continue
        t = float(x["t_gps"])
        h_rel = (x["imu_h"] - h_med) if x.get("imu_h") is not None else 0.0
        taz = wrap180((hdg_opt + h_rel) - float(x["brg_tn"]))
        el_galt_hor = math.degrees(math.atan2(float(x["galt_m"]), d_m))
        el_galt_bore = el_galt_hor - float(x["imu_p"])
        g = int(x["gain"])
        g_shift = offsets.get(g, 0.0)
        fsl100 = 20.0 * math.log10(d_m / 100.0)

        rec: dict[str, Any] = dict(
            t_gps=t, dist_m=d_m, galt_m=float(x["galt_m"]), baro_m=float(x["baro_m"]),
            taz=taz, el_galt_hor=el_galt_hor, el_galt_bore=el_galt_bore,
            gain=g, d_el=x.get("d_el"),
        )
        best_corr = -999.0
        best_raw = -999.0
        for ant, key in (("c", "snr_c"), ("r", "snr_r"), ("l", "snr_l"), ("u", "snr_u")):
            sv = x.get(key)
            if sv is None:
                rec[f"snr_{ant}_g56"] = None
                rec[f"n100_{ant}"] = None
                rec[f"n100_{ant}_all"] = None
                continue
            s56 = float(sv) + g_shift
            pat = _pat(ant, taz, el_galt_bore)
            thr = -10.0 if ant == "u" else -6.0
            s56_corr = s56 - pat if pat >= thr else None
            rec[f"snr_{ant}_g56"] = s56
            rec[f"n100_{ant}"] = (s56_corr + fsl100) if s56_corr is not None else None
            rec[f"n100_{ant}_all"] = (s56 - pat + fsl100)
            if s56 > best_raw:
                best_raw = s56
            if ant in ("c", "r", "l") and s56_corr is not None and s56_corr > best_corr:
                best_corr = s56_corr
        rec["snr_best_g56"] = best_raw if best_raw > -900 else None
        rec["snr_best_corr_g56"] = best_corr if best_corr > -900 else None
        rec["n100_best"] = (best_corr + fsl100) if best_corr > -900 else None
        rec["n100_raw_max"] = (best_raw + fsl100) if best_raw > -900 else None
        out.append(rec)
    return out


def compute_enriched_pack1(af: dict[str, Any], ar: dict[str, Any]) -> list[dict[str, Any]]:
    p1 = af["pack1"]["samples"]
    az_fit = ar["task2_patterns_calibration_and_replay"]["calibration_and_patterns"]["az_fit_params"]
    el_fit = ar["task2_patterns_calibration_and_replay"]["calibration_and_patterns"]["el_fit_params"]
    hdg_opt = float(ar["meta"]["opt_hdg_tn"])
    bw_p, bw_n = az_fit["bw_pos"], az_fit["bw_neg"]
    sh, g30 = az_fit["sh_blend"], az_fit["g30_drop_db"]
    sp_r, sp_l = az_fit["splay_r_deg"], az_fit["splay_l_deg"]
    bw_el = el_fit["bw_el"]
    h_vals = [x["imu_h"] for x in p1 if x.get("imu_h") is not None]
    h_med = float(np.median(h_vals))

    out = []
    for x in p1:
        d_m = float(x["dist_m"])
        if d_m < 25.0:
            continue
        h_rel = (x["imu_h"] - h_med) if x.get("imu_h") is not None else 0.0
        taz = wrap180((hdg_opt + h_rel) - float(x["brg_tn"]))
        if abs(taz) > 45.0:
            continue
        el_bore = math.degrees(math.atan2(float(x["galt_m"]), d_m)) - float(x["imu_p"])
        el_loss = float(np.interp(abs(el_bore) * bw_el, _CANON_THETA, _CANON_GAIN_DB))
        best_corr = -999.0
        for ant, key, sp in (("c", "snr_c", 0.0), ("r", "snr_r", sp_r), ("l", "snr_l", -sp_l)):
            sv = x.get(key)
            if sv is None:
                continue
            pat = float(patch_pattern_v6(taz + sp, bw_p, bw_n, sh, g30)) + el_loss
            if pat >= -6.0:
                best_corr = max(best_corr, float(sv) - pat)
        if best_corr > -900:
            out.append(dict(dist_m=d_m, snr_best_corr_g56=best_corr))
    return out


# ---------------------------------------------------------------------------
# Figure 1: Flight Map and Timeline
# ---------------------------------------------------------------------------
def make_fig1(af: dict[str, Any], ar: dict[str, Any]) -> None:
    fig = plt.figure(figsize=(15.4, 7.6))
    gs = gridspec.GridSpec(2, 2, width_ratios=[1.10, 1.20], height_ratios=[1.0, 1.0],
                           wspace=0.25, hspace=0.28, left=0.055, right=0.935, top=0.90, bottom=0.08)

    ax_map = fig.add_subplot(gs[:, 0])
    ax_alt = fig.add_subplot(gs[0, 1])
    ax_snr = fig.add_subplot(gs[1, 1], sharex=ax_alt)

    g = af["geometry"]
    road_brg = float(g["road_brg_tn"])
    opt_hdg = float(ar["meta"]["opt_hdg_tn"])

    def ll_to_en(lat: float, lon: float) -> tuple[float, float]:
        n = math.radians(lat - g["pi_lat"]) * 6371000.0
        e = math.radians(lon - g["pi_lon"]) * 6371000.0 * math.cos(math.radians(g["pi_lat"]))
        return e, n

    def brg_to_math(brg_deg: float) -> float:
        return 90.0 - brg_deg

    # Main lobe shaded cones centered on opt_hdg
    th_c = brg_to_math(opt_hdg)
    w45 = Wedge((0, 0), 1180, th_c - 45, th_c + 45, facecolor="#DBEAFE", edgecolor="#93C5FD",
                lw=0.8, ls="--", alpha=0.40, zorder=1, label="±45° FOV cone")
    w30 = Wedge((0, 0), 1180, th_c - 30, th_c + 30, facecolor="#93C5FD", edgecolor="#60A5FA",
                lw=0.8, ls=":", alpha=0.32, zorder=2, label="±30° L/R splay cone")
    ax_map.add_patch(w45)
    ax_map.add_patch(w30)

    # Range rings (labeled neatly inside map along upper-right cone edge, clip_on=True)
    ang_ring = np.linspace(math.radians(th_c - 52), math.radians(th_c + 52), 120)
    for r_m, lbl_a_deg, ha_l in [(200, th_c + 44, "left"), (500, th_c + 43, "left"), (1000, th_c + 34, "right")]:
        ax_map.plot(r_m * np.cos(ang_ring), r_m * np.sin(ang_ring),
                    color="#94A3B8", lw=0.75, ls=":", zorder=2)
        lbl_a = math.radians(lbl_a_deg)
        dx = -8 if ha_l == "right" else 8
        ax_map.text(r_m * math.cos(lbl_a) + dx, r_m * math.sin(lbl_a) + 8, f"{r_m} m",
                    fontsize=7.8, color="#475569", ha=ha_l, va="bottom", clip_on=True, zorder=3)

    # Road aim line and fitted boresight
    for brg, col, ls, lw, lbl in [
        (road_brg, "#64748B", "--", 1.3, f"Road aim ({road_brg:.1f}° TN)"),
        (opt_hdg, C_NAVY, "-.", 1.5, f"Fitted boresight ({opt_hdg:.1f}° TN)"),
    ]:
        rad = math.radians(brg)
        ax_map.plot([0, 1180 * math.sin(rad)], [0, 1180 * math.cos(rad)],
                    color=col, ls=ls, lw=lw, zorder=3, label=lbl)

    p1 = af["pack1"]["samples"]
    p2 = af["pack2"]["samples"]
    e1 = np.array([x["e_m"] for x in p1])
    n1 = np.array([x["n_m"] for x in p1])
    e2 = np.array([x["e_m"] for x in p2])
    n2 = np.array([x["n_m"] for x in p2])
    t2 = np.array([x["t_gps"] for x in p2])
    d2 = np.array([x["dist_m"] for x in p2])

    i_max2 = int(np.argmax(d2))
    ax_map.plot(e2[:i_max2 + 1], n2[:i_max2 + 1], color=C_NAVY, lw=2.2, zorder=5,
                label="Pack 2 outbound (0–85 s)")
    ax_map.plot(e2[i_max2:], n2[i_max2:], color=C_TEAL, lw=2.0, ls="-", zorder=5,
                label="Pack 2 inbound (85–147 s)")
    ax_map.plot(e1, n1, color=C_ORANGE, lw=2.4, zorder=6, label="Pack 1 (25 mW, 134 m)")

    # Direction arrows
    for idx_a, col_a in [(950, C_NAVY), (2150, C_TEAL)]:
        ax_map.annotate("", xy=(e2[idx_a + 18], n2[idx_a + 18]), xytext=(e2[idx_a], n2[idx_a]),
                        arrowprops=dict(arrowstyle="-|>", color=col_a, lw=1.8, mutation_scale=13), zorder=7)

    # Pi and GPS_home markers
    ax_map.scatter([0], [0], marker="*", s=210, color=C_RED, edgecolor="white", linewidth=0.9,
                   zorder=9, label="Pi Helmet (0, 0)")
    gh_e, gh_n = ll_to_en(*af["pack2"]["meta"]["gps_home"][:2])
    ax_map.scatter([gh_e], [gh_n], marker="s", s=65, color=C_GREEN, edgecolor="white", linewidth=0.8,
                   zorder=8, label="GPS Home (~45 m NW)")

    i_500 = min([i for i in range(i_max2) if t2[i] > 15], key=lambda i: abs(d2[i] - 500.0))
    i_max1 = int(np.argmax([x["dist_m"] for x in p1]))
    ax_map.scatter([e2[i_500], e2[i_max2], e1[i_max1]], [n2[i_500], n2[i_max2], n1[i_max1]],
                   s=42, color=[C_NAVY, C_RED, C_ORANGE], edgecolor="white", linewidth=0.9, zorder=9)

    pill = dict(boxstyle="round,pad=0.28", facecolor="white", edgecolor="#CBD5E1", alpha=0.95, lw=0.8)
    ax_map.annotate("Pi Helmet (0, 0)\n4-ant Inverted-T", xy=(0, 0), xytext=(240, 105),
                    fontsize=8.3, fontweight="bold", color=C_DARK, bbox=pill,
                    arrowprops=dict(arrowstyle="->", color=C_RED, lw=1.0), zorder=10)
    ax_map.annotate("GPS Home\n(~45 m NW)", xy=(gh_e, gh_n), xytext=(-155, 130),
                    fontsize=8.0, color="#065F46", bbox=pill,
                    arrowprops=dict(arrowstyle="->", color=C_GREEN, lw=1.0), zorder=10)
    ax_map.annotate("Pack 1 max\n134 m (25 mW)", xy=(e1[i_max1], n1[i_max1]), xytext=(-150, -255),
                    fontsize=8.0, color="#9A3412", bbox=pill,
                    arrowprops=dict(arrowstyle="->", color=C_ORANGE, lw=1.0), zorder=10)
    ax_map.annotate("500 m (t=45 s)", xy=(e2[i_500], n2[i_500]), xytext=(495, -245),
                    fontsize=8.2, color=C_NAVY, bbox=pill,
                    arrowprops=dict(arrowstyle="->", color=C_NAVY, lw=1.0), zorder=10)
    ax_map.annotate("Max range: 1,081 m\nt=84.8 s, +12.8 dB raw SNR",
                    xy=(e2[i_max2], n2[i_max2]), xytext=(470, -785),
                    fontsize=8.3, fontweight="bold", color=C_RED, bbox=pill,
                    arrowprops=dict(arrowstyle="->", color=C_RED, lw=1.1), zorder=10)

    ax_map.annotate("N", xy=(930, 165), xytext=(930, 65),
                    ha="center", va="bottom", fontsize=10, fontweight="bold", color=C_DARK,
                    arrowprops=dict(arrowstyle="-|>", color=C_DARK, lw=1.5))

    ax_map.set_aspect("equal", adjustable="box")
    ax_map.set_xlim(-175, 1005)
    ax_map.set_ylim(-845, 225)
    ax_map.set_xlabel("East relative to Pi Helmet (m)")
    ax_map.set_ylabel("North relative to Pi Helmet (m)")
    ax_map.set_title("A. Top-Down 2D ENU Flight Tracks & Antenna FOV")
    ax_map.legend(loc="lower left", fontsize=7.8, ncol=1, framealpha=0.96)

    # Right-top panel: Altitude (galt vs baro) + slant range
    galt2 = np.array([x["galt_m"] for x in p2])
    baro2 = np.array([x["baro_m"] for x in p2])

    ax_alt.fill_between(t2, galt2, baro2, where=baro2 > galt2, color=C_RED, alpha=0.12)
    l1, = ax_alt.plot(t2, galt2, color=C_NAVY, lw=2.0, label="True GPS altitude (galt_m, max 56.6 m)")
    l2, = ax_alt.plot(t2, baro2, color=C_RED, lw=1.6, ls="--", label="Drifted baroAlt (max 104.8 m)")
    ax_alt.set_ylabel("Altitude AGL (m)")
    ax_alt.set_ylim(-6, 134)
    ax_alt.set_xlim(0, 148)
    ax_alt.set_title("B. Pack 2 Altitude (GPS vs Baro Drift) & Slant Range")

    ax_rng = ax_alt.twinx()
    l3, = ax_rng.plot(t2, d2, color=C_TEAL, lw=1.5, ls="-.", alpha=0.85, label="Slant range dist_m (max 1,081 m)")
    ax_rng.set_ylabel("Slant Range (m)", color=C_TEAL)
    ax_rng.tick_params(axis="y", colors=C_TEAL)
    ax_rng.set_ylim(0, 1360)
    ax_rng.grid(False)

    # Place baro drift callout cleanly in pure white space above slant range curve
    ax_alt.annotate("+49.9 m baro drift (t=121 s)\nbaro_hardware=0; galt matches\n∫(−velD)dt to 0.63 m RMS",
                    xy=(121.2, 104.5), xytext=(6.0, 62.0),
                    fontsize=7.8, color="#991B1B", bbox=pill,
                    arrowprops=dict(arrowstyle="->", color=C_RED, lw=1.0, connectionstyle="arc3,rad=-0.12"),
                    zorder=10)

    lines_alt = [l1, l2, l3]
    ax_alt.legend(lines_alt, [l.get_label() for l in lines_alt], loc="upper left", fontsize=7.8)
    plt.setp(ax_alt.get_xticklabels(), visible=False)

    # Right-bottom panel: Raw 4-antenna SNR + AutoGain
    snr_r = np.array([x["snr_r"] if x["snr_r"] is not None else np.nan for x in p2], float)
    snr_c = np.array([x["snr_c"] if x["snr_c"] is not None else np.nan for x in p2], float)
    snr_l = np.array([x["snr_l"] if x["snr_l"] is not None else np.nan for x in p2], float)
    snr_u = np.array([x["snr_u"] if x["snr_u"] is not None else np.nan for x in p2], float)
    gain2 = np.array([x["gain"] for x in p2], float)

    s1, = ax_snr.plot(t2, snr_c, color=C_NAVY, lw=1.1, alpha=0.90, label="C (0°)")
    s2, = ax_snr.plot(t2, snr_l, color=C_GREEN, lw=1.0, alpha=0.85, label="L (+30°)")
    s3, = ax_snr.plot(t2, snr_r, color=C_ORANGE, lw=1.0, alpha=0.80, label="R (−30°)")
    s4, = ax_snr.plot(t2, snr_u, color=C_PURPLE, lw=1.0, alpha=0.80, label="U (+25° el)")
    ax_snr.axhline(6.0, color="#991B1B", lw=0.95, ls="--", alpha=0.8)
    ax_snr.axhline(3.0, color=C_AMBER, lw=0.95, ls=":", alpha=0.9)
    tag_bg = dict(boxstyle="round,pad=0.14", facecolor="white", edgecolor="none", alpha=0.85)
    ax_snr.text(32.0, 6.8, "6 dB sweep/lock", fontsize=7.5, color="#991B1B", ha="left", va="bottom", bbox=tag_bg)
    ax_snr.text(32.0, 0.8, "3 dB hold", fontsize=7.5, color="#B45309", ha="left", va="bottom", bbox=tag_bg)
    ax_snr.set_ylabel("Raw Antenna SNR (dB)")
    ax_snr.set_xlabel("Pack 2 Flight Time t_gps (s)")
    ax_snr.set_ylim(-1, 46)
    ax_snr.set_title("C. Pack 2 Raw 4-Antenna SNR (L/C/R/U) & AutoGain Steps")

    ax_g = ax_snr.twinx()
    sg, = ax_g.plot(t2, gain2, color=C_DARK, lw=1.5, ls="-", drawstyle="steps-post",
                    alpha=0.78, label="AutoGain (dB)")
    ax_g.set_ylabel("Pluto RX Gain (dB)", color=C_DARK)
    ax_g.set_ylim(26, 64)
    ax_g.set_yticks([36, 46, 56])
    ax_g.grid(False)

    ax_snr.legend([s1, s2, s3, s4, sg], [l.get_label() for l in (s1, s2, s3, s4, sg)],
                  loc="upper right", ncol=3, fontsize=7.6)

    fig.suptitle("2026-12-06 Outdoor Field Test (5658 MHz R1): Flight Geometry, Baro Drift & 4-Antenna RF Telemetry",
                 fontsize=13.2, fontweight="bold", y=0.968)
    out = FIGS / "fig1_flight_map_and_timeline.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"Saved {out}")


# ---------------------------------------------------------------------------
# Figure 2: SNR vs Range Link Budget & 2-Ray Ground-Bounce Proof
# ---------------------------------------------------------------------------
def make_fig2(af: dict[str, Any], ar: dict[str, Any]) -> None:
    p2e = compute_enriched_pack2(af, ar)
    p1e = compute_enriched_pack1(af, ar)

    fig = plt.figure(figsize=(16.0, 8.0))
    gs_outer = gridspec.GridSpec(1, 2, width_ratios=[1.12, 1.08], wspace=0.21,
                                 left=0.052, right=0.942, top=0.895, bottom=0.08)
    ax_rng = fig.add_subplot(gs_outer[0, 0])

    gs_right = gridspec.GridSpecFromSubplotSpec(2, 1, subplot_spec=gs_outer[0, 1],
                                                height_ratios=[1.15, 1.0], hspace=0.38)
    ax_n100 = fig.add_subplot(gs_right[0, 0])
    gs_zoom = gridspec.GridSpecFromSubplotSpec(1, 2, subplot_spec=gs_right[1, 0], wspace=0.30)
    ax_z1 = fig.add_subplot(gs_zoom[0, 0])
    ax_z2 = fig.add_subplot(gs_zoom[0, 1])

    pill = dict(boxstyle="round,pad=0.25", facecolor="white", edgecolor="#CBD5E1", alpha=0.96, lw=0.8)

    # --- LEFT PANEL: Log-distance SNR vs Range ---
    p2_front = [r for r in p2e if r["dist_m"] >= 50.0 and abs(r["taz"]) <= 45.0 and r["snr_best_corr_g56"] is not None]

    def _cat(r: dict[str, Any]) -> str:
        t = r["t_gps"]
        if (40.0 <= t <= 58.0) or (94.0 <= t <= 112.0):
            return "const"
        if (24.0 <= t <= 39.0) or (60.0 <= t <= 92.0):
            return "trough"
        if 114.0 <= t <= 138.0:
            return "freespace"
        return "other"

    g56_const = [r for r in p2_front if r["gain"] == 56 and _cat(r) == "const"]
    g56_trough = [r for r in p2_front if r["gain"] == 56 and _cat(r) == "trough"]
    g56_free = [r for r in p2_front if r["gain"] == 56 and _cat(r) == "freespace"]
    g36_46 = [r for r in p2_front if r["gain"] != 56]

    ax_rng.scatter([r["dist_m"] for r in g36_46], [r["snr_best_corr_g56"] for r in g36_46],
                   s=12, color="#94A3B8", alpha=0.45, edgecolors="none", zorder=2,
                   label="Pack 2 near (g=36/46 → g56)")
    ax_rng.scatter([r["dist_m"] for r in g56_trough], [r["snr_best_corr_g56"] for r in g56_trough],
                   s=14, color=C_RED, alpha=0.48, edgecolors="none", zorder=3,
                   label="Pack 2 g=56: 2-ray trough (36.2 dB@100m)")
    ax_rng.scatter([r["dist_m"] for r in g56_const], [r["snr_best_corr_g56"] for r in g56_const],
                   s=14, color=C_GREEN, alpha=0.52, edgecolors="none", zorder=4,
                   label="Pack 2 g=56: 2-ray constructive (43.8 dB@100m)")
    ax_rng.scatter([r["dist_m"] for r in g56_free], [r["snr_best_corr_g56"] for r in g56_free],
                   s=14, color=C_NAVY, alpha=0.52, edgecolors="none", zorder=4,
                   label="Pack 2 g=56: free-space high-el (38.1 dB@100m)")
    ax_rng.scatter([r["dist_m"] for r in p1e], [r["snr_best_corr_g56"] for r in p1e],
                   s=18, color=C_AMBER, alpha=0.72, marker="^", edgecolors="none", zorder=5,
                   label="Pack 1: verified 25 mW (18.6 dB@100m)")

    d_grid = np.geomspace(25.0, 22000.0, 300)
    fsl = 20.0 * np.log10(d_grid / 100.0)
    snr_emp_corr = 39.17 - fsl
    snr_emp_raw = 37.27 - fsl
    snr_g62_bench = 39.17 + 3.57 - fsl
    snr_g62_cons = 39.17 + 2.00 - fsl
    snr_theory = 48.65 - fsl
    snr_p1 = 18.56 - fsl

    ax_rng.fill_between(d_grid, snr_g62_cons, snr_g62_bench, color=C_GREEN, alpha=0.14, zorder=2,
                        label="Gain=62 band (+2.0 to +3.57 dB)")
    ax_rng.plot(d_grid, snr_emp_corr, color=C_NAVY, lw=2.3, zorder=6,
                label="Empirical Friis n=2.0 corr (39.2 dB@100m)")
    ax_rng.plot(d_grid, snr_emp_raw, color=C_SLATE, lw=1.6, ls="--", zorder=5,
                label="Empirical Friis n=2.0 raw max (37.3 dB@100m)")
    ax_rng.plot(d_grid, snr_g62_bench, color=C_GREEN, lw=2.2, zorder=6,
                label="Gain=62 projection (+3.57 dB → 42.7 dB@100m)")
    ax_rng.plot(d_grid, snr_theory, color=C_PURPLE, lw=1.9, ls=":", zorder=5,
                label="Theoretical 5.658 GHz Friis (48.65 dB@100m)")
    ax_rng.plot(d_grid, snr_p1, color=C_AMBER, lw=1.3, ls="--", alpha=0.85, zorder=4)

    ax_rng.axhline(6.0, color="#991B1B", lw=1.3, ls="--", zorder=4)
    ax_rng.axhline(3.0, color="#B45309", lw=1.2, ls=":", zorder=4)
    ax_rng.text(28, 6.6, "6 dB sweep & lock acquire", fontsize=7.9, fontweight="bold", color="#991B1B")
    ax_rng.text(28, 3.6, "3 dB lock hold", fontsize=7.9, fontweight="bold", color="#B45309")

    ax_rng.scatter([4560, 6870, 9710], [6.0, 6.0, 3.0], s=48,
                   color=[C_NAVY, C_GREEN, C_GREEN], edgecolor="white", lw=0.9, zorder=8)
    ax_rng.annotate("4.56 km @ g56\n(6 dB corr; 3.66 km raw)", xy=(4560, 6.0), xytext=(1150, -0.7),
                    fontsize=7.7, color=C_NAVY, fontweight="bold", bbox=pill,
                    arrowprops=dict(arrowstyle="->", color=C_NAVY, lw=1.0), zorder=10)
    ax_rng.annotate("6.87 km @ g62\n(6 dB sweep/lock)", xy=(6870, 6.0), xytext=(3900, 17.5),
                    fontsize=7.9, color="#065F46", fontweight="bold", bbox=pill,
                    arrowprops=dict(arrowstyle="->", color=C_GREEN, lw=1.0), zorder=10)
    ax_rng.annotate("9.71 km @ g62\n(3 dB hold)", xy=(9710, 3.0), xytext=(5300, 10.0),
                    fontsize=7.9, color="#065F46", fontweight="bold", bbox=pill,
                    arrowprops=dict(arrowstyle="->", color=C_GREEN, lw=1.0), zorder=10)

    ax_rng.annotate("", xy=(1400, 16.3), xytext=(1400, 25.7),
                    arrowprops=dict(arrowstyle="<->", color=C_PURPLE, lw=1.4), zorder=9)
    ax_rng.text(1550, 22.8, "~9.5 dB field gap\n(VTX ~1–1.5 W at R1\n+ real ant/coax loss)",
                fontsize=7.5, color="#5B21B6", va="center", bbox=pill, zorder=10)

    ax_rng.scatter([1081], [14.11], s=55, color=C_DARK, marker="D", edgecolor="white", lw=0.8, zorder=9)
    ax_rng.annotate("1,081 m measured\n(+14.1 dB corr / +12.8 dB raw)",
                    xy=(1081, 14.11), xytext=(95, 11.2),
                    fontsize=7.7, color=C_DARK, bbox=pill,
                    arrowprops=dict(arrowstyle="->", color=C_DARK, lw=0.9), zorder=10)

    ax_rng.set_xscale("log")
    ax_rng.set_xlim(25, 16000)
    ax_rng.set_ylim(-2.8, 56)
    ax_rng.xaxis.set_major_formatter(mticker.FuncFormatter(
        lambda v, _: f"{int(v/1000)} km" if v >= 1000 else f"{int(v)} m"))
    ax_rng.set_xticks([30, 100, 300, 1000, 3000, 10000])
    ax_rng.set_xlabel("Slant Range (log scale)")
    ax_rng.set_ylabel("Boresight-Corrected SNR @ gain=56 dB (dB)")
    ax_rng.set_title("A. Empirical vs Theoretical 5.658 GHz Link Budget & Range Extrapolation")
    ax_rng.legend(loc="upper right", fontsize=7.2, ncol=1, framealpha=0.96)

    # --- RIGHT-TOP PANEL: Normalized SNR@100m vs Time ---
    tl2 = ar["task1_gain_vtx_link_budget"]["pack2_timeline_2s"]
    t_tl = np.array([r["t_mid_s"] for r in tl2], float)
    n100_b = np.array([r["n100_best_db"] if r["n100_best_db"] is not None else np.nan for r in tl2], float)
    n100_c = np.array([r["n100_c_db"] if r["n100_c_db"] is not None else np.nan for r in tl2], float)
    n100_u = np.array([r["n100_u_db"] if r["n100_u_db"] is not None else np.nan for r in tl2], float)

    for (t0, t1, lbl) in [(40, 58, "1st 2-ray constructive"), (94, 112, None)]:
        ax_n100.axvspan(t0, t1, color=C_GREEN, alpha=0.13, label=lbl)
    for (t0, t1, lbl) in [(24, 39, "2-ray trough"), (60, 92, None)]:
        ax_n100.axvspan(t0, t1, color=C_RED, alpha=0.10, label=lbl)
    ax_n100.axvspan(114, 138, color=C_NAVY, alpha=0.08, label="High-el free space")

    ax_n100.plot(t_tl, n100_b, color=C_NAVY, lw=2.1, label="Best horiz n100")
    ax_n100.plot(t_tl, n100_c, color=C_SLATE, lw=1.3, ls="--", label="Centre C n100")
    ax_n100.plot(t_tl, n100_u, color=C_PURPLE, lw=1.3, ls=":", alpha=0.9, label="Upper U n100")
    ax_n100.axhline(39.17, color=C_NAVY, lw=0.9, ls="-.", alpha=0.55)

    # Banner neatly above data curves (ylim top = 53.5)
    ax_n100.text(77.5, 52.3,
                 "DEBUG_VTX_TRAMP constant (4,118,1157,19) t=20.6–147.4 s  |  Outbound vs inbound = 0.06 dB",
                 fontsize=7.5, ha="center", va="top", color=C_DARK, bbox=pill)

    tag_r = dict(boxstyle="round,pad=0.16", facecolor="white", edgecolor="#FCA5A5", alpha=0.94, lw=0.7)
    ax_n100.axvline(58.5, color=C_RED, lw=1.1, ls="--", alpha=0.8)
    ax_n100.axvline(113.0, color=C_RED, lw=1.1, ls="--", alpha=0.8)
    ax_n100.text(59.8, 30.8, "Null 1\n(Zoom C)", fontsize=7.3, color="#991B1B", fontweight="bold", bbox=tag_r)
    ax_n100.text(114.2, 30.8, "Null 2\n(Zoom D)", fontsize=7.3, color="#991B1B", fontweight="bold", bbox=tag_r)

    ax_n100.set_xlim(10, 145)
    ax_n100.set_ylim(23.5, 53.6)
    ax_n100.set_ylabel("Norm SNR @ 100 m (dB)")
    ax_n100.set_xlabel("Pack 2 Flight Time t_gps (s)")
    ax_n100.set_title("B. Normalized SNR@100m vs Time (2-Ray Lobes, Constant VTX)")
    ax_n100.legend(loc="lower center", fontsize=6.9, ncol=3, columnspacing=1.0, handlelength=1.8)

    # --- RIGHT-BOTTOM PANELS: 2-Ray Null Proof Zooms (unclipped U curve!) ---
    proof = ar["task1_gain_vtx_link_budget"]["two_ray_ground_bounce_proof"]
    for ax_z, (t0, t1, key, title) in [
        (ax_z1, (55.0, 62.0, "outbound_crossing", "C. Outbound 2-Ray Null (t=55–62 s)")),
        (ax_z2, (110.0, 116.0, "inbound_crossing", "D. Inbound 2-Ray Null (t=110–116 s)")),
    ]:
        sub = [r for r in p2e if t0 <= r["t_gps"] <= t1]
        tz = np.array([r["t_gps"] for r in sub], float)
        nc = np.array([r["n100_c_all"] if r["n100_c_all"] is not None else np.nan for r in sub], float)
        nu = np.array([r["n100_u_all"] if r["n100_u_all"] is not None else np.nan for r in sub], float)
        de = np.array([r["d_el"] if r["d_el"] is not None else np.nan for r in sub], float)

        pr = proof[key]
        tu_null = pr["u_null_t_s"]
        tc_null = pr["c_null_t_s"]
        dt_null = pr["dt_c_minus_u_s"]
        swing = pr["d_el_swing_db"]

        lc, = ax_z.plot(tz, nc, color=C_NAVY, lw=1.7, label="C n100")
        lu, = ax_z.plot(tz, nu, color=C_PURPLE, lw=1.7, label="U n100 (+8.5 cm)")
        ax_z.axvline(tu_null, color=C_PURPLE, lw=1.1, ls="--", alpha=0.85)
        ax_z.axvline(tc_null, color=C_NAVY, lw=1.1, ls="--", alpha=0.85)
        ax_z.set_xlim(t0, t1)
        ax_z.set_ylim(20, 56.5)
        ax_z.set_xlabel("t_gps (s)")
        ax_z.set_ylabel("Boresight-corr n100 (dB)" if ax_z is ax_z1 else "")
        ax_z.set_title(title, fontsize=9.8)

        ax_de = ax_z.twinx()
        ld, = ax_de.plot(tz, de, color=C_ORANGE, lw=1.35, ls="-.", alpha=0.92, label="d_el = U−C")
        ax_de.set_ylim(-17.0, 11.0)
        if ax_z is ax_z2:
            ax_de.set_ylabel("d_el = U − C (dB)", color=C_ORANGE)
        ax_de.tick_params(axis="y", colors=C_ORANGE, labelsize=8.0)
        ax_de.grid(False)

        # Put clean stats pill in lower-right open area (never touching null dip!)
        ax_z.text(0.97, 0.04,
                  f"U nulls {dt_null:.2f} s BEFORE C\n"
                  f"el(U)={pr['u_null_el_galt_deg']:.2f}°, el(C)={pr['c_null_el_galt_deg']:.2f}°\n"
                  f"d_el swing: {swing:.1f} dB (h_C≈{pr['implied_h_c_m']:.2f} m)",
                  transform=ax_z.transAxes, fontsize=7.0, va="bottom", ha="right",
                  color=C_DARK, bbox=pill)
        if ax_z is ax_z1:
            ax_z.legend([lc, lu, ld], ["C n100", "U n100 (+8.5 cm)", "d_el (U−C)"],
                        loc="upper center", ncol=2, fontsize=6.8, columnspacing=0.8, handlelength=1.6)

    fig.suptitle("5.658 GHz Link Budget, Range Projection (2.5 W / g=56 vs g=62) & Definitive 2-Ray Ground-Bounce Proof",
                 fontsize=13.0, fontweight="bold", y=0.965)
    out = FIGS / "fig2_snr_range_link_budget.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"Saved {out}")


# ---------------------------------------------------------------------------
# Figure 3: Azimuth & Elevation Tracking, Error CDFs & Range-Binned Accuracy
# ---------------------------------------------------------------------------
def make_fig3(rp: dict[str, Any], ar: dict[str, Any]) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(15.6, 10.0))
    fig.subplots_adjust(left=0.055, right=0.955, top=0.905, bottom=0.072, wspace=0.22, hspace=0.31)
    ax_az, ax_el = axes[0, 0], axes[0, 1]
    ax_cdf, ax_bar = axes[1, 0], axes[1, 1]

    p2_old = rp["pack2"]["old_model"]
    p2_new = rp["pack2"]["new_field"]
    p1_old = rp["pack1"]["old_model"]
    p1_new = rp["pack1"]["new_field"]

    pill = dict(boxstyle="round,pad=0.26", facecolor="white", edgecolor="#CBD5E1", alpha=0.95, lw=0.8)

    # --- TOP-LEFT: Pack 2 Azimuth time-series ---
    sub_o = [r for r in p2_old if 10.0 <= r["t_gps"] <= 147.0]
    sub_n = [r for r in p2_new if 10.0 <= r["t_gps"] <= 147.0]
    t = np.array([r["t_gps"] for r in sub_n], float)
    taz = np.array([r["true_az"] for r in sub_n], float)
    az_old = np.array([r["shown_wt"] if r["locked"] else np.nan for r in sub_o], float)
    az_new = np.array([r["shown_wt"] if r["locked"] else np.nan for r in sub_n], float)
    side_old = np.array([bool(r["sidelobe"] and abs(r["true_az"]) <= 45.0) for r in sub_o], bool)

    ax_az.fill_between(t, -25, 62, where=side_old, color=C_RED, alpha=0.14,
                       label="Old model false SIDE drop (16.3% → 0.1%)")
    ax_az.plot(t, taz, color=C_DARK, lw=2.0, label="True GPS azimuth (opt_hdg 142.2° TN)", zorder=5)
    ax_az.plot(t, az_old, color=C_RED, lw=1.15, alpha=0.82, label="Live 5820 MHz model (WT)", zorder=4)
    ax_az.plot(t, az_new, color=C_NAVY, lw=1.55, alpha=0.95, label="New outdoor field cal (WT)", zorder=6)

    ax_az.text(0.02, 0.96,
               "Pack 2 Front (|az|≤45°):\n"
               "Lock: 78.9% → 96.9%  |  False SIDE: 16.3% → 0.1%\n"
               "WT Az MAE: 2.51° → 2.14°  |  p90: 6.25° → 4.47°",
               transform=ax_az.transAxes, fontsize=7.9, va="top", ha="left",
               color=C_DARK, bbox=pill)
    ax_az.set_xlim(10, 146)
    ax_az.set_ylim(-23, 56)
    ax_az.set_xlabel("Pack 2 Flight Time t_gps (s)")
    ax_az.set_ylabel("Azimuth (+ = left of boresight, deg)")
    ax_az.set_title("A. Pack 2 Azimuth Tracking: Live Model vs New Outdoor Cal")
    # Place legend cleanly in lower-center white space (t=35..105, y=-22..-2)
    ax_az.legend(loc="lower center", bbox_to_anchor=(0.47, 0.015), fontsize=7.7)

    # --- TOP-RIGHT: Pack 2 Elevation time-series ---
    el_true = np.array([r["true_el_galt_bore"] for r in sub_n], float)
    el_old = np.array([r["el_wt"] if (r["locked"] and r["el_deg"] is not None) else np.nan for r in sub_o], float)
    el_new = np.array([r["el_wt"] if (r["locked"] and r["el_deg"] is not None) else np.nan for r in sub_n], float)

    ax_el.plot(t, el_true, color=C_DARK, lw=2.0, label="True elevation (GPS galt_m, bore-ref)", zorder=5)
    ax_el.plot(t, el_old, color=C_RED, lw=1.2, alpha=0.82, label="Live model el_wt (+9.4° bias, 9.5° MAE)", zorder=4)
    ax_el.plot(t, el_new, color=C_NAVY, lw=1.55, alpha=0.95, label="New outdoor cal el_wt (3.6° MAE, 2.1° med)", zorder=6)

    for tx, lbl_n in [(58.5, "2-ray null 1"), (113.0, "2-ray null 2")]:
        ax_el.axvline(tx, color=C_PURPLE, lw=1.0, ls=":", alpha=0.8)
    ax_el.annotate("2-ray null 1\n(U before C)", xy=(58.5, 16.5), xytext=(32.0, 21.5),
                   fontsize=7.5, color="#5B21B6", bbox=pill,
                   arrowprops=dict(arrowstyle="->", color=C_PURPLE, lw=0.95))
    ax_el.annotate("2-ray null 2", xy=(113.0, 14.5), xytext=(116.5, 22.0),
                   fontsize=7.5, color="#5B21B6", bbox=pill,
                   arrowprops=dict(arrowstyle="->", color=C_PURPLE, lw=0.95))

    ax_el.text(0.02, 0.96,
               "Pack 2 Elevation vs True GPS galt_m:\n"
               "Raw bias: +10.0° → +1.7°  |  WT MAE: 9.53° → 3.63°\n"
               "WT median |err|: 7.64° → 2.14°  |  p90: 19.96° → 8.26°",
               transform=ax_el.transAxes, fontsize=7.9, va="top", ha="left",
               color=C_DARK, bbox=pill)
    ax_el.set_xlim(10, 146)
    ax_el.set_ylim(-16, 44)
    ax_el.set_xlabel("Pack 2 Flight Time t_gps (s)")
    ax_el.set_ylabel("Elevation vs Helmet Boresight (deg)")
    ax_el.set_title("B. Pack 2 Elevation Tracking: Eliminating the +10° Bias")
    # Place legend cleanly in upper-right empty space (y=29..43, t=95..145)
    ax_el.legend(loc="upper right", fontsize=7.6)

    # --- BOTTOM-LEFT: Combined Pack 1 + Pack 2 Error CDFs ---
    def _errs(rows: list[dict[str, Any]]) -> tuple[np.ndarray, np.ndarray]:
        front = [r for r in rows if r["dist_m"] > 25.0 and r["snr_best"] >= 3.0 and abs(r["true_az"]) <= 45.0 and r["locked"]]
        az_e = np.sort(np.abs([r["shown_wt"] - r["true_az"] for r in front]))
        el_sub = [r for r in front if r["el_deg"] is not None and r["el_wt"] is not None]
        el_e = np.sort(np.abs([r["el_wt"] - r["true_el_galt_bore"] for r in el_sub]))
        return az_e, el_e

    az_o, el_o = _errs(p1_old + p2_old)
    az_n, el_n = _errs(p1_new + p2_new)

    def _plot_cdf(arr: np.ndarray, col: str, ls: str, lw: float, lbl: str) -> None:
        y = 100.0 * np.arange(1, len(arr) + 1) / len(arr)
        ax_cdf.plot(arr, y, color=col, ls=ls, lw=lw, label=lbl)

    _plot_cdf(az_o, C_RED, "--", 1.8, f"Azimuth — Live Model (n={len(az_o)}, med {np.median(az_o):.2f}°, p90 {np.percentile(az_o, 90):.2f}°)")
    _plot_cdf(az_n, C_NAVY, "-", 2.3, f"Azimuth — New Outdoor Cal (n={len(az_n)}, med {np.median(az_n):.2f}°, p90 {np.percentile(az_n, 90):.2f}°)")
    _plot_cdf(el_o, C_ORANGE, ":", 2.0, f"Elevation — Live Model (n={len(el_o)}, med {np.median(el_o):.2f}°, p90 {np.percentile(el_o, 90):.2f}°)")
    _plot_cdf(el_n, C_TEAL, "-", 2.2, f"Elevation — New Outdoor Cal (n={len(el_n)}, med {np.median(el_n):.2f}°, p90 {np.percentile(el_n, 90):.2f}°)")

    ax_cdf.axhline(50, color="#64748B", lw=0.9, ls="--", alpha=0.7)
    ax_cdf.axhline(90, color="#64748B", lw=0.9, ls="--", alpha=0.7)
    tag_g = dict(boxstyle="round,pad=0.14", facecolor="white", edgecolor="none", alpha=0.88)
    ax_cdf.text(24.5, 51.5, "50% (Median)", fontsize=7.8, color="#475569", ha="right", bbox=tag_g)
    ax_cdf.text(24.5, 84.5, "90% (P90)", fontsize=7.8, color="#475569", ha="right", bbox=tag_g)

    ax_cdf.set_xlim(0, 25)
    ax_cdf.set_ylim(0, 102)
    ax_cdf.set_xlabel("Absolute Tracking Error |WT − GPS Truth| (deg)")
    ax_cdf.set_ylabel("Cumulative Distribution (%)")
    ax_cdf.set_title("C. Azimuth & Elevation |Error| CDFs (Pack 1 + Pack 2 Combined)")
    ax_cdf.legend(loc="lower right", fontsize=7.6)

    # --- BOTTOM-RIGHT: Range-binned MAE & Lock Availability ---
    ra = ar["task2_patterns_calibration_and_replay"]["replay_accuracy"]
    cats = ["Pack 1\n(<134 m)", "Pack 2\n<200 m", "Pack 2\n200–600 m", "Pack 2\n600–1,081 m"]
    old_objs = [
        ra["pack1_old_model"]["overall_front_45deg"],
        ra["pack2_old_model"]["by_range"]["<200m"],
        ra["pack2_old_model"]["by_range"]["200-600m"],
        ra["pack2_old_model"]["by_range"]["600-1081m"],
    ]
    new_objs = [
        ra["pack1_new_field"]["overall_front_45deg"],
        ra["pack2_new_field"]["by_range"]["<200m"],
        ra["pack2_new_field"]["by_range"]["200-600m"],
        ra["pack2_new_field"]["by_range"]["600-1081m"],
    ]

    az_mae_o = [o["az_world_tracker"]["mae_deg"] for o in old_objs]
    az_mae_n = [o["az_world_tracker"]["mae_deg"] for o in new_objs]
    el_mae_o = [o["el_wt_vs_galt"]["mae_deg"] for o in old_objs]
    el_mae_n = [o["el_wt_vs_galt"]["mae_deg"] for o in new_objs]
    lk_o = [o["lock_pct"] for o in old_objs]
    lk_n = [o["lock_pct"] for o in new_objs]

    x = np.arange(len(cats))
    w = 0.19
    b1 = ax_bar.bar(x - 1.5 * w, az_mae_o, w, color="#FCA5A5", edgecolor=C_RED, lw=0.9, label="Az MAE — Old Model")
    b2 = ax_bar.bar(x - 0.5 * w, az_mae_n, w, color=C_NAVY, edgecolor="#1E3A8A", lw=0.9, label="Az MAE — New Cal")
    b3 = ax_bar.bar(x + 0.5 * w, el_mae_o, w, color="#FDBA74", edgecolor=C_ORANGE, lw=0.9, label="El MAE — Old Model")
    b4 = ax_bar.bar(x + 1.5 * w, el_mae_n, w, color=C_TEAL, edgecolor="#115E59", lw=0.9, label="El MAE — New Cal")

    for bars in (b1, b2, b3, b4):
        for bar in bars:
            h = bar.get_height()
            ax_bar.text(bar.get_x() + bar.get_width() / 2.0, h + 0.25, f"{h:.1f}°",
                        ha="center", va="bottom", fontsize=7.3, color=C_DARK)

    ax_bar.set_xticks(x)
    ax_bar.set_xticklabels(cats, fontsize=8.8)
    ax_bar.set_ylim(0, 17.8)
    ax_bar.set_ylabel("WorldTracker MAE (deg)")
    ax_bar.set_title("D. Range-Binned MAE & Front-Hemisphere Lock Availability")

    ax_lk = ax_bar.twinx()
    pl1, = ax_lk.plot(x - 0.12, lk_o, "o--", color=C_RED, ms=6.5, lw=1.4, label="Lock % — Old Model")
    pl2, = ax_lk.plot(x + 0.12, lk_n, "s-", color=C_GREEN, ms=6.8, lw=1.8, label="Lock % — New Cal")
    for xi, lo, ln in zip(x, lk_o, lk_n):
        if lo < 20:
            ax_lk.text(xi - 0.12, lo + 4.0, f"{lo:.0f}%",
                       ha="center", va="bottom", fontsize=7.6, fontweight="bold", color=C_RED, bbox=tag_g)
        else:
            ax_lk.text(xi - 0.12, lo - 4.5, f"{lo:.0f}%",
                       ha="center", va="top", fontsize=7.6, fontweight="bold", color=C_RED, bbox=tag_g)
        ax_lk.text(xi + 0.12, ln + 3.5, f"{ln:.1f}%",
                   ha="center", va="bottom", fontsize=7.7, fontweight="bold", color="#065F46")
    ax_lk.set_ylabel("Front Lock Availability (%)", color="#065F46")
    ax_lk.tick_params(axis="y", colors="#065F46")
    ax_lk.set_ylim(0, 134)
    ax_lk.set_yticks([0, 25, 50, 75, 100])
    ax_lk.grid(False)

    # Clean 3-column legend across the open top band (112..134%)
    handles_bar = [b1, b2, pl1, b3, b4, pl2]
    ax_bar.legend(handles_bar, [h.get_label() for h in handles_bar],
                  loc="upper center", bbox_to_anchor=(0.5, 0.995), ncol=3, fontsize=7.1,
                  columnspacing=0.9, handletextpad=0.5, framealpha=0.96)

    fig.suptitle("Azimuth & Elevation Tracking Accuracy: Before (5820 MHz Model) vs After (2026-12-06 Outdoor Calibration)",
                 fontsize=13.0, fontweight="bold", y=0.968)
    out = FIGS / "fig3_az_el_tracking_and_error.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"Saved {out}")


# ---------------------------------------------------------------------------
# Figure 4: Real Outdoor vs Simulated Patterns (d_rc, d_lc, d_rl, d_el)
# ---------------------------------------------------------------------------
def make_fig4(af: dict[str, Any], ar: dict[str, Any],
              cal_old_az: dict[str, Any], cal_old_el: dict[str, Any],
              cal_new_az: dict[str, Any], cal_new_el: dict[str, Any]) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(15.0, 9.4))
    fig.subplots_adjust(left=0.06, right=0.97, top=0.90, bottom=0.075, wspace=0.22, hspace=0.30)

    cp = ar["task2_patterns_calibration_and_replay"]["calibration_and_patterns"]
    hdg_opt = float(ar["meta"]["opt_hdg_tn"])
    pill = dict(boxstyle="round,pad=0.28", facecolor="white", edgecolor="#CBD5E1", alpha=0.96, lw=0.8)

    raw_az, raw_rc, raw_lc, raw_rl = [], [], [], []
    raw_el, raw_del = [], []
    for pk in ("pack1", "pack2"):
        s = af[pk]["samples"]
        h_med = float(np.median([x["imu_h"] for x in s if x.get("imu_h") is not None]))
        for x in s:
            if x["dist_m"] <= 25.0:
                continue
            snr_b = max(v for v in (x["snr_r"], x["snr_l"], x["snr_c"]) if v is not None)
            if snr_b < 5.0:
                continue
            h_rel = (x["imu_h"] - h_med) if x.get("imu_h") is not None else 0.0
            taz = wrap180((hdg_opt + h_rel) - float(x["brg_tn"]))
            if -32.0 <= taz <= 52.0:
                raw_az.append(taz)
                raw_rc.append(float(x["d_rc"]))
                raw_lc.append(float(x["d_lc"]))
                raw_rl.append(float(x["ddb"]))
            if x.get("d_el") is not None and abs(taz) <= 25.0:
                el_gb = math.degrees(math.atan2(float(x["galt_m"]), float(x["dist_m"]))) - float(x["imu_p"])
                raw_el.append(el_gb)
                raw_del.append(float(x["d_el"]))

    b_az = cp["binned_az_2p5deg"]
    baz = np.array([b["az_deg"] for b in b_az], float)

    ang_old = np.array(cal_old_az["angle_deg"], float)
    ang_new = np.array(cal_new_az["angle_deg"], float)

    az_panels = [
        (axes[0, 0], "d_rc", "d_rc_emp", "d_rc_iqr", raw_rc,
         np.array(cal_old_az["d_rc"], float), np.array(cal_new_az["d_rc"], float),
         "A. Right − Centre Pattern: d_rc = R − C (dB)", "d_rc = R − C (dB)",
         "RMSE: 2.60 → 1.05 dB\nMax |err|: 8.01 → 3.02 dB", (-20.5, 14.0),
         (0.03, 0.05, "left", "bottom"), "upper right"),
        (axes[0, 1], "d_lc", "d_lc_emp", "d_lc_iqr", raw_lc,
         np.array(cal_old_az["d_lc"], float), np.array(cal_new_az["d_lc"], float),
         "B. Left − Centre Pattern: d_lc = L − C (dB)", "d_lc = L − C (dB)",
         "RMSE: 4.46 → 1.44 dB\nMax |err|: 10.26 → 4.50 dB\nL−C port gain: +2.08 dB", (-20.5, 20.5),
         (0.03, 0.05, "left", "bottom"), "lower right"),
        (axes[1, 0], "d_rl", "d_rl_emp", None, raw_rl,
         np.array(cal_old_az["delta_db"], float), np.array(cal_new_az["delta_db"], float),
         "C. Right − Left Differential: d_rl = R − L (dB)", "d_rl = R − L (dB)",
         "RMSE: 4.78 → 1.70 dB\nJoint weighted RMSE:\n3.35 → 0.88 dB", (-24.5, 20.5),
         (0.97, 0.05, "right", "bottom"), "upper right"),
    ]

    for ax, key, emp_k, iqr_k, rvals, y_old, y_new, title, ylabel, badge, ylim, loc_b, leg_loc in az_panels:
        ax.scatter(raw_az, rvals, s=7, color="#94A3B8", alpha=0.14, edgecolors="none", zorder=1,
                   label="Raw outdoor samples (P1+P2)")
        emp = np.array([b[emp_k] for b in b_az], float)
        if iqr_k:
            iqr = np.array([b[iqr_k] for b in b_az], float)
            ax.errorbar(baz, emp, yerr=iqr / 2.0, fmt="o", ms=5.0, color=C_DARK,
                        mfc="white", mew=1.4, ecolor="#475569", elinewidth=1.1, capsize=2.5,
                        zorder=5, label="Binned outdoor median ± IQR/2")
        else:
            ax.plot(baz, emp, "o", ms=5.0, color=C_DARK, mfc="white", mew=1.4,
                    zorder=5, label="Binned outdoor median")

        ax.plot(ang_old, y_old, color=C_RED, ls="--", lw=2.0, zorder=4,
                label="Old canonical 5820 MHz model")
        ax.plot(ang_new, y_new, color=C_NAVY, ls="-", lw=2.3, zorder=6,
                label="New 5658 MHz outdoor field fit")
        ax.axvline(0.0, color="#CBD5E1", lw=0.9, ls=":")
        ax.axhline(0.0, color="#CBD5E1", lw=0.9, ls=":")

        if key == "d_lc":
            ax.axvspan(-25, -5, color=C_AMBER, alpha=0.12, zorder=0)
            ax.annotate("Maple −az shallow shoulder\n(−25°..−5°): measured ≈ −6 dB\nvs model −16 dB (~10 dB gap\ncaused 85–89% false SIDE!)",
                        xy=(-12.0, -6.2), xytext=(-27.2, 6.2),
                        fontsize=7.7, fontweight="bold", color="#92400E", bbox=pill,
                        arrowprops=dict(arrowstyle="->", color=C_AMBER, lw=1.2), zorder=10)
            ax.annotate("", xy=(-12.0, -15.6), xytext=(-12.0, -6.6),
                        arrowprops=dict(arrowstyle="<->", color=C_RED, lw=1.3), zorder=9)
        if key == "d_rl":
            ax.axvspan(-25, -5, color=C_AMBER, alpha=0.10, zorder=0)
            ax.text(-15.0, -21.8, "−az shoulder\nflattening", fontsize=7.6, color="#92400E",
                    ha="center", va="bottom", bbox=pill)

        ax.text(loc_b[0], loc_b[1], badge, transform=ax.transAxes,
                ha=loc_b[2], va=loc_b[3], fontsize=7.9, color=C_DARK, bbox=pill, zorder=9)
        ax.set_xlim(-28, 49)
        ax.set_ylim(*ylim)
        ax.set_xlabel("True Azimuth (+ = left of boresight, deg)")
        ax.set_ylabel(ylabel)
        ax.set_title(title)
        ax.legend(loc=leg_loc, fontsize=7.5)

    # --- BOTTOM-RIGHT: Elevation d_el(el_galt_bore) ---
    ax_el = axes[1, 1]
    b_el = cp["binned_el_galt_2deg"]
    bel = np.array([b["el_galt_bore_deg"] for b in b_el], float)
    del_emp = np.array([b["d_el_emp"] for b in b_el], float)
    del_iqr = np.array([b["d_el_iqr"] for b in b_el], float)

    el_ang_o = np.array(cal_old_el["angle_deg"], float)
    el_db_o = np.array(cal_old_el["delta_db"], float)
    el_ang_n = np.array(cal_new_el["angle_deg"], float)
    el_db_n = np.array(cal_new_el["delta_db"], float)

    ax_el.scatter(raw_el, raw_del, s=8, color="#94A3B8", alpha=0.16, edgecolors="none", zorder=1,
                  label="Raw outdoor samples (|az|≤25°)")
    ax_el.errorbar(bel, del_emp, yerr=del_iqr / 2.0, fmt="o", ms=5.5, color=C_DARK,
                   mfc="white", mew=1.5, ecolor="#475569", elinewidth=1.2, capsize=3.0,
                   zorder=5, label="Binned outdoor median ± IQR/2")
    ax_el.plot(el_ang_o, el_db_o, color=C_RED, ls="--", lw=2.0, zorder=4,
               label="Old canonical model (g_U−C = 0 dB)")
    ax_el.plot(el_ang_n, el_db_n, color=C_NAVY, ls="-", lw=2.3, zorder=6,
               label="New outdoor fit (g_U−C = +3.48 dB)")

    y_o0 = float(np.interp(0.0, el_ang_o, el_db_o))
    y_n0 = float(np.interp(0.0, el_ang_n, el_db_n))
    ax_el.annotate("", xy=(0.0, y_n0), xytext=(0.0, y_o0),
                   arrowprops=dict(arrowstyle="<->", color=C_PURPLE, lw=1.6), zorder=9)
    ax_el.annotate("+3.48 dB U−C offset\n(identical Maple slope, bw_el=1.0;\ncaused +10.0° live elevation bias)",
                   xy=(0.0, 0.5 * (y_o0 + y_n0)), xytext=(2.8, -8.8),
                   fontsize=7.9, fontweight="bold", color="#5B21B6", bbox=pill,
                   arrowprops=dict(arrowstyle="->", color=C_PURPLE, lw=1.1), zorder=10)

    ax_el.axvline(0.0, color="#CBD5E1", lw=0.9, ls=":")
    ax_el.axhline(0.0, color="#CBD5E1", lw=0.9, ls=":")
    ax_el.set_xlim(-12, 16)
    ax_el.set_ylim(-13, 10)
    ax_el.set_xlabel("True Elevation vs Helmet Boresight el_galt_bore (deg)")
    ax_el.set_ylabel("d_el = U − C (dB)")
    ax_el.set_title("D. Elevation Pattern: d_el = U − C vs True GPS Elevation")
    ax_el.legend(loc="upper left", fontsize=7.6)

    fig.suptitle("Measured 5658 MHz Outdoor Antenna Patterns vs Canonical 5820 MHz Model & Asymmetric Field Fit",
                 fontsize=13.0, fontweight="bold", y=0.968)
    out = FIGS / "fig4_real_vs_sim_patterns.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"Saved {out}")


# ---------------------------------------------------------------------------
# Figure 5: Tracking Dynamics, Cross-Correlation Lag & End-to-End Latency Budget
# ---------------------------------------------------------------------------
def _compute_xcorr_curve(t: np.ndarray, sig_ref: np.ndarray, sig_est: np.ndarray,
                         lag_lo: int = -200, lag_hi: int = 500, step_ms: int = 10) -> tuple[np.ndarray, np.ndarray]:
    t_grid = np.arange(float(t[0]), float(t[-1]), step_ms / 1000.0)
    x_ref = np.interp(t_grid, t, sig_ref)
    x_est = np.interp(t_grid, t, sig_est)
    idx_near = np.searchsorted(t, t_grid)
    d_left = np.where(idx_near > 0, t_grid - t[np.clip(idx_near - 1, 0, len(t) - 1)], 99.0)
    d_right = np.where(idx_near < len(t), t[np.clip(idx_near, 0, len(t) - 1)] - t_grid, 99.0)
    valid = np.minimum(d_left, d_right) <= 0.25

    lags = np.arange(lag_lo, lag_hi + 1, step_ms)
    rs = np.full(len(lags), np.nan)
    n_g = len(t_grid)
    for idx, lag_ms in enumerate(lags):
        k = int(round(lag_ms / step_ms))
        if k >= 0:
            a, b, v = x_ref[:n_g - k], x_est[k:], valid[:n_g - k] & valid[k:]
        else:
            kk = -k
            a, b, v = x_ref[kk:], x_est[:n_g - kk], valid[kk:] & valid[:n_g - kk]
        if v.sum() >= 25:
            av, bv = a[v], b[v]
            if np.std(av) > 1e-6 and np.std(bv) > 1e-6:
                rs[idx] = float(np.corrcoef(av, bv)[0, 1])
    return lags, rs


def make_fig5(rp: dict[str, Any], ar: dict[str, Any]) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(15.6, 9.8))
    fig.subplots_adjust(left=0.06, right=0.96, top=0.90, bottom=0.095, wspace=0.27, hspace=0.33)
    ax_sw, ax_xc = axes[0, 0], axes[0, 1]
    ax_rt, ax_bd = axes[1, 0], axes[1, 1]

    p2_new = rp["pack2"]["new_field"]
    pill = dict(boxstyle="round,pad=0.26", facecolor="white", edgecolor="#CBD5E1", alpha=0.96, lw=0.8)
    tag_g = dict(boxstyle="round,pad=0.14", facecolor="white", edgecolor="none", alpha=0.90)

    # --- PANEL A: Zoom on fast +8.3 deg/s azimuth sweep (t=136..143 s) ---
    sub = [r for r in p2_new if 136.0 <= r["t_gps"] <= 143.0]
    ts = np.array([r["t_gps"] for r in sub], float)
    taz = np.array([r["true_az"] for r in sub], float)
    ang = np.array([r["angle"] if r["locked"] else np.nan for r in sub], float)
    m3 = np.array([r["shown_m3"] if r["locked"] else np.nan for r in sub], float)
    wt = np.array([r["shown_wt"] if r["locked"] else np.nan for r in sub], float)

    ax_sw.axvspan(138.0, 141.2, color="#EFF6FF", alpha=0.9, zorder=0,
                  label="Steady ramp window (+8.28 °/s)")
    ax_sw.plot(ts, taz, color=C_DARK, lw=2.2, label="True GPS azimuth", zorder=6)
    ax_sw.plot(ts, ang, "o-", color="#94A3B8", ms=2.6, lw=0.8, alpha=0.75, label="Raw RF angle (28.5 ms)", zorder=3)
    ax_sw.plot(ts, m3, color=C_AMBER, lw=1.6, ls="--", label="med3 filter (+50 ms vs raw)", zorder=4)
    ax_sw.plot(ts, wt, color=C_NAVY, lw=2.1, label="WorldTracker (+125.6 ms steady ramp)", zorder=5)

    ax_sw.annotate("Steady-ramp lag at +8.3 °/s:\nWT = +125.6 ms (~1.0° behind raw;\n+120 ms min-RMSE vs GPS;\ntheory τ−dt/2 = 126.0 ms!)",
                   xy=(140.2, 28.0), xytext=(136.2, 36.0),
                   fontsize=7.8, color=C_NAVY, fontweight="bold", bbox=pill,
                   arrowprops=dict(arrowstyle="->", color=C_NAVY, lw=1.1), zorder=10)
    ax_sw.set_xlim(136.0, 143.0)
    ax_sw.set_ylim(0, 56)
    ax_sw.set_xlabel("Pack 2 Flight Time t_gps (s)")
    ax_sw.set_ylabel("Azimuth (+ = left, deg)")
    ax_sw.set_title("A. Fast Return Azimuth Sweep (+8.3 °/s, t = 136–143 s)")
    ax_sw.legend(loc="lower right", fontsize=7.6)

    # --- PANEL B: Cross-correlation lag curves ---
    lk = [r for r in p2_new if r["locked"] and r["dist_m"] > 25.0 and abs(r["true_az"]) <= 40.0]
    t_lk = np.array([r["t_gps"] for r in lk], float)
    ang_lk = np.array([r["angle"] for r in lk], float)
    m3_lk = np.array([r["shown_m3"] for r in lk], float)
    wt_lk = np.array([r["shown_wt"] for r in lk], float)

    el_lk = [r for r in lk if r["el_deg"] is not None and r["el_wt"] is not None]
    te_lk = np.array([r["t_gps"] for r in el_lk], float)
    el_raw = np.array([r["el_deg"] for r in el_lk], float)
    el_wt = np.array([r["el_wt"] for r in el_lk], float)

    lags, r_m3 = _compute_xcorr_curve(t_lk, ang_lk, m3_lk, -150, 480, 10)
    _, r_wt = _compute_xcorr_curve(t_lk, ang_lk, wt_lk, -150, 480, 10)
    _, r_el = _compute_xcorr_curve(te_lk, el_raw, el_wt, -150, 480, 10)

    ax_xc.plot(lags, r_m3, color=C_AMBER, lw=2.0, ls="--", label="Az med3 − raw (peak +50 ms, r=0.997)")
    ax_xc.plot(lags, r_wt, color=C_NAVY, lw=2.2, label="Az WT − raw (peak +50 ms, EMA ramp +126 ms)")
    ax_xc.plot(lags, r_el, color=C_TEAL, lw=2.2, label="El WT − raw (peak +270 ms, r=0.970)")

    for lag_pk, r_pk, col in [(50, 0.9972, C_AMBER), (50, 0.9951, C_NAVY), (270, 0.9700, C_TEAL)]:
        ax_xc.scatter([lag_pk], [r_pk], s=48, color=col, edgecolor="white", lw=0.9, zorder=8)

    ax_xc.axvline(0, color="#94A3B8", lw=0.9, ls=":")
    ax_xc.axvline(126, color=C_NAVY, lw=1.0, ls=":", alpha=0.65)
    ax_xc.text(132, 0.888, "Az WT EMA\nsteady-ramp\n+126 ms", fontsize=7.5, color=C_NAVY)

    # Non-crossing clean annotations
    ax_xc.annotate("Causal 1st-order EMA:\nimpulse peak at 1 frame (+50 ms)\nwith asymmetric right tail\n(group delay = τ−dt/2 = 126 ms)",
                   xy=(58, 0.994), xytext=(-138, 0.916),
                   fontsize=7.5, color=C_DARK, bbox=pill,
                   arrowprops=dict(arrowstyle="->", color=C_NAVY, lw=0.95))
    ax_xc.annotate("El WT peak\n+270–280 ms\n(τ_el = 350 ms)",
                   xy=(270, 0.969), xytext=(290, 0.905),
                   fontsize=7.6, color="#115E59", fontweight="bold", bbox=pill,
                   arrowprops=dict(arrowstyle="->", color=C_TEAL, lw=1.0))

    ax_xc.set_xlim(-150, 480)
    ax_xc.set_ylim(0.84, 1.012)
    ax_xc.set_xlabel("Lag τ (ms; positive = filtered signal lags raw)")
    ax_xc.set_ylabel("Clock-Free Pearson Correlation r(τ)")
    ax_xc.set_title("B. Differential Cross-Correlation Lag Curves (Pack 2 New Cal)")
    ax_xc.legend(loc="lower left", fontsize=7.4)

    # --- PANEL C: Tracking |Error| & Lock % vs Angular Speed ---
    t3 = ar["task3_latency_and_angular_rates"]
    bins_new_45 = t3["error_vs_az_rate_new_cal"]
    bins_old_45 = t3["error_vs_az_rate_old_cal"]
    bin_gt15_60 = t3["error_vs_az_rate_wide_fov_d15_az60_new_cal"][3]

    rate_labels = [
        f"0–2 °/s\n(med {bins_new_45[0]['med_rate_dps']:.2f}\nn={bins_new_45[0]['n_total']})",
        f"2–5 °/s\n(med {bins_new_45[1]['med_rate_dps']:.2f}\nn={bins_new_45[1]['n_total']})",
        f"5–15 °/s\n(med {bins_new_45[2]['med_rate_dps']:.1f}\nn={bins_new_45[2]['n_total']})",
        f">15 °/s*\n(med {bin_gt15_60['med_rate_dps']:.1f}\nn={bin_gt15_60['n_total']}, |az|≤60°)",
    ]
    mae_wt_new = [bins_new_45[0]["world_tracker"]["mae_deg"],
                  bins_new_45[1]["world_tracker"]["mae_deg"],
                  bins_new_45[2]["world_tracker"]["mae_deg"],
                  bin_gt15_60["world_tracker"]["mae_deg"]]
    med_wt_new = [bins_new_45[0]["world_tracker"]["med_abs_deg"],
                  bins_new_45[1]["world_tracker"]["med_abs_deg"],
                  bins_new_45[2]["world_tracker"]["med_abs_deg"],
                  bin_gt15_60["world_tracker"]["med_abs_deg"]]
    lk_new_r = [bins_new_45[0]["lock_pct"],
                bins_new_45[1]["lock_pct"],
                bins_new_45[2]["lock_pct"],
                bin_gt15_60["lock_pct"]]
    lk_old_r = [bins_old_45[0]["lock_pct"],
                bins_old_45[1]["lock_pct"],
                bins_old_45[2]["lock_pct"],
                np.nan]

    xr = np.arange(len(rate_labels))
    wr = 0.28
    br1 = ax_rt.bar(xr - wr / 2, mae_wt_new, wr, color=C_NAVY, edgecolor="#1E3A8A", lw=0.9, label="WT |err| MAE (New Cal)")
    br2 = ax_rt.bar(xr + wr / 2, med_wt_new, wr, color="#60A5FA", edgecolor=C_NAVY, lw=0.9, label="WT |err| Median (New Cal)")
    for bars in (br1, br2):
        for bar in bars:
            h = bar.get_height()
            ax_rt.text(bar.get_x() + bar.get_width() / 2.0, h + 0.18, f"{h:.2f}°",
                       ha="center", va="bottom", fontsize=7.6, color=C_DARK)

    ax_rt.set_xticks(xr)
    ax_rt.set_xticklabels(rate_labels, fontsize=8.0)
    ax_rt.set_ylim(0, 12.8)
    ax_rt.set_ylabel("WorldTracker Azimuth |Error| (deg)")
    ax_rt.set_title("C. Tracking Accuracy & Lock % vs Target Angular Speed")

    ax_rlk = ax_rt.twinx()
    pl_n, = ax_rlk.plot(xr, lk_new_r, "s-", color=C_GREEN, ms=6.8, lw=1.9, label="Lock % (New Cal)")
    pl_o, = ax_rlk.plot(xr[:3], lk_old_r[:3], "o--", color=C_RED, ms=6.2, lw=1.4, label="Lock % (Old Model)")
    for i, ln in enumerate(lk_new_r):
        if i < 3:
            ax_rlk.text(xr[i], ln + 3.8, f"{ln:.1f}%",
                        ha="center", va="bottom", fontsize=7.8, fontweight="bold", color="#065F46")
        else:
            # Place 52.6% cleanly to the left of the >15°/s bars in white space
            ax_rlk.text(xr[i] - 0.18, ln - 7.5, f"{ln:.1f}%",
                        ha="right", va="top", fontsize=7.8, fontweight="bold", color="#065F46",
                        bbox=dict(boxstyle="round,pad=0.16", facecolor="white", edgecolor="#A7F3D0", alpha=0.95))
    for i in range(3):
        ax_rlk.text(xr[i], lk_old_r[i] - 5.0, f"{lk_old_r[i]:.0f}%",
                    ha="center", va="top", fontsize=7.6, fontweight="bold", color=C_RED, bbox=tag_g)
    ax_rlk.set_ylabel("Lock Availability (%)", color="#065F46")
    ax_rlk.tick_params(axis="y", colors="#065F46")
    ax_rlk.set_ylim(0, 136)
    ax_rlk.set_yticks([0, 25, 50, 75, 100])
    ax_rlk.grid(False)

    ax_rt.legend([br1, br2, pl_n, pl_o], [h.get_label() for h in (br1, br2, pl_n, pl_o)],
                 loc="upper center", bbox_to_anchor=(0.5, 0.995), fontsize=7.3, ncol=2, framealpha=0.96)

    # Put clean footnote below Panel C x-axis (zero overlap!)
    fig.text(0.06, 0.014,
             "*Note (Panel C): >15 °/s target angular rate only occurred during close FOV-edge pass-by (|az| = 45–60°, dist = 15–30 m).",
             fontsize=7.9, color="#475569", style="italic")

    # --- PANEL D: End-to-End RF-to-OSD Latency Budget ---
    bg = t3["theoretical_lag_budget"]
    c_ms = bg["components_ms"]
    rf_mid = c_ms["rf_burst_midpoint_ms"]      # 19.6
    py_osd = c_ms["python_processing_and_osd_tx_ms"]  # 8.9
    m3_ms = c_ms["brg_avg_3_median_filter_ms"]        # 48.0
    wt_az = c_ms["world_tracker_az_steady_ramp_ms"]   # 126.0
    wt_el = c_ms["world_tracker_el_steady_ramp_ms"]   # 326.0

    rows_lbl = [
        "Helmet Head Turn\n(200 Hz IMU FF)",
        "Raw RF Angle\n(no filter)",
        "med3 Filter\n(--brg-avg 3)",
        "WorldTracker Az\n(target motion)",
        "WorldTracker El\n(target motion)",
    ]
    y_pos = np.arange(len(rows_lbl))
    h_bar = 0.56

    rf_arr = np.array([0.0, rf_mid, rf_mid, rf_mid, rf_mid])
    py_arr = np.array([0.0, py_osd, py_osd, py_osd, py_osd])
    flt_arr = np.array([0.0, 0.0, m3_ms, wt_az, wt_el])
    totals = rf_arr + py_arr + flt_arr

    ax_bd.barh(y_pos, rf_arr, h_bar, color="#60A5FA", edgecolor=C_NAVY, lw=0.8,
               label=f"RF burst midpoint ({rf_mid:.1f} ms)")
    ax_bd.barh(y_pos, py_arr, h_bar, left=rf_arr, color=C_AMBER, edgecolor="#B45309", lw=0.8,
               label=f"Python + OSD TX ({py_osd:.1f} ms)")
    ax_bd.barh(y_pos, flt_arr, h_bar, left=rf_arr + py_arr, color=C_NAVY, edgecolor="#1E3A8A", lw=0.8,
               label="Temporal filter group delay")
    ax_bd.barh([0], [6.0], h_bar, color=C_GREEN, edgecolor="#065F46", lw=0.9,
               label="200 Hz IMU feedforward (~0 ms)")

    notes = [
        "~0 ms  (200 Hz BMI160 bypasses RF lag)",
        "28.5 ms  (19.6 RF + 8.9 proc/OSD)",
        "76.5 ms  (28.5 + 48.0 ms 1-frame med3)",
        "154.5 ms  (28.5 + 126.0 ms EMA τ=150)",
        "354.5 ms  (28.5 + 326.0 ms EMA τ=350)",
    ]
    for yi, tot, nt in zip(y_pos, totals, notes):
        ax_bd.text(max(tot, 6.0) + 8.0, yi, nt, va="center", ha="left",
                   fontsize=7.9, fontweight="bold" if yi in (0, 3) else "normal",
                   color="#065F46" if yi == 0 else C_DARK)

    ax_bd.set_yticks(y_pos)
    ax_bd.set_yticklabels(rows_lbl, fontsize=8.4)
    ax_bd.invert_yaxis()
    ax_bd.set_xlim(0, 710)
    ax_bd.set_xlabel("End-to-End RF-to-OSD Latency (ms)")
    ax_bd.set_title("D. End-to-End Latency Budget (20.8 Hz Loop, 39.1 ms Burst)")
    # Place legend cleanly in upper-right empty space (rows 0-2 end by x=410; x=440..710 is open!)
    ax_bd.legend(loc="upper right", fontsize=7.3, framealpha=0.96)

    fig.suptitle("Tracking Dynamics, Cross-Correlation Lag & End-to-End RF-to-OSD Latency Budget",
                 fontsize=13.0, fontweight="bold", y=0.968)
    out = FIGS / "fig5_tracking_dynamics_and_lag.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"Saved {out}")


def main() -> None:
    FIGS.mkdir(parents=True, exist_ok=True)
    setup_style()

    with open(EXP / "analysis_results.json") as f:
        ar = json.load(f)
    with open(EXP / "aligned_flights.json") as f:
        af = json.load(f)
    with open(EXP / "replayed_new_cal.json") as f:
        rp = json.load(f)
    with open(ROOT / "cal" / "head_curve_4ant_model_20261205.json") as f:
        cal_old_az = json.load(f)
    with open(ROOT / "cal" / "head_el_4ant_model_20261205.json") as f:
        cal_old_el = json.load(f)
    with open(ROOT / "cal" / "head_curve_4ant_field_20261206.json") as f:
        cal_new_az = json.load(f)
    with open(ROOT / "cal" / "head_el_4ant_field_20261206.json") as f:
        cal_new_el = json.load(f)

    make_fig1(af, ar)
    make_fig2(af, ar)
    make_fig3(rp, ar)
    make_fig4(af, ar, cal_old_az, cal_old_el, cal_new_az, cal_new_el)
    make_fig5(rp, ar)
    print("All 5 figures generated successfully.")


if __name__ == "__main__":
    main()
