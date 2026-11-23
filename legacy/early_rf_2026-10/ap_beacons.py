#!/usr/bin/env python3
"""Separate access points sharing one channel by their beacon timing, report level per AP.

Each AP sends a beacon every 102.4 ms at its own fixed offset (TBTT phase) and with its own
length, so grouping long frames by (start time mod 102.4 ms) splits the channel into APs.

Usage: python3 legacy/early_rf_2026-10/ap_beacons.py [--freq 2437] [--lna 32] [--vga 20] [--runs 3] [--label x]
"""
import argparse
import datetime
import json

import numpy as np

from wifi_measure import BEACON_PERIOD, block_power, capture, frames

PHASE_TOL = 0.5e-3  # beacons of one AP start within ~0.5 ms of their slot (channel-access jitter)


def ap_clusters(p, floor, seconds):
    # 1 Mbit/s DSSS beacons (2.4 GHz) last 1-3 ms, OFDM ones ~0.2-0.6 ms
    long = [f for f in frames(p, floor, 3, int(150e-6 / 3.2e-6)) if f[1] < 4000]
    if not long:
        return []
    ph = np.array([f[0] % BEACON_PERIOD for f in long])
    order = np.argsort(ph)
    groups, cur = [], [order[0]]
    for a, b in zip(order[:-1], order[1:]):
        if ph[b] - ph[a] < PHASE_TOL:
            cur.append(b)
        else:
            groups.append(cur)
            cur = [b]
    groups.append(cur)
    if len(groups) > 1 and ph[order[0]] + BEACON_PERIOD - ph[order[-1]] < PHASE_TOL:  # wrap-around
        groups[0] += groups.pop()
    expected = seconds / BEACON_PERIOD
    out = []
    for g in groups:
        if not 0.6 * expected <= len(g) <= 1.5 * expected:  # not one AP's beacon train
            continue
        lv = np.array([long[i][2] for i in g])
        du = np.array([long[i][1] for i in g])
        out.append({"phase_ms": round(float(np.median(ph[g])) * 1e3, 2), "beacons": len(g),
                    "duration_us": round(float(np.median(du))), "level_dB": round(float(np.median(lv)), 1),
                    "iqr_dB": round(float(np.percentile(lv, 75) - np.percentile(lv, 25)), 1)})
    return sorted(out, key=lambda c: -c["level_dB"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--freq", type=float, default=2437)
    ap.add_argument("--lna", type=int, default=32)
    ap.add_argument("--vga", type=int, default=20)
    ap.add_argument("--amp", action="store_true")
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--runs", type=int, default=3)
    ap.add_argument("--label", default="")
    args = ap.parse_args()

    for r in range(args.runs):
        p, clip = block_power(capture(args.freq, args))
        floor = float(np.median(p))
        cl = ap_clusters(p, floor, args.seconds)
        print(f"\nrun {r + 1} @ {args.freq:.0f} MHz LNA {args.lna} VGA {args.vga}: floor {floor:.1f} dBFS, "
              f"clipping {clip:.2f}%")
        print(f"  {'phase ms':>9} {'beacons':>8} {'dur us':>7} {'level':>8} {'IQR':>5}")
        for c in cl:
            print(f"  {c['phase_ms']:>9.2f} {c['beacons']:>8} {c['duration_us']:>7} "
                  f"{c['level_dB']:>6.1f}dB {c['iqr_dB']:>5.1f}")
        with open("logs/ap_log.jsonl", "a") as fh:
            fh.write(json.dumps({"label": args.label, "time": datetime.datetime.now().isoformat(timespec="seconds"),
                                 "freq_MHz": args.freq, "lna": args.lna, "vga": args.vga, "amp": args.amp,
                                 "floor_dBFS": round(floor, 1), "clip_pct": round(clip, 3), "aps": cl}) + "\n")


if __name__ == "__main__":
    main()
