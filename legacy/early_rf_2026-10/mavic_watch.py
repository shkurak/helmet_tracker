#!/usr/bin/env python3
"""Watch for a continuous wideband link (Mavic O3 video) by comparing the time-averaged sweep spectrum
with a drone-off baseline.

rf_scan.py looks for bins that are hit in single sweeps, which splits a weak (~5-8 dB) continuous block into
narrow fragments. Averaging ~150 sweeps in linear power cuts the per-bin noise to a fraction of a dB, so a
weak flat block stands out as a contiguous rise over the baseline.

Usage:
  python3 legacy/early_rf_2026-10/mavic_watch.py --save-baseline captures/rf_scans/base_5g8_mean.npz      # drone OFF
  python3 legacy/early_rf_2026-10/mavic_watch.py --baseline captures/rf_scans/base_5g8_mean.npz           # prints a line per pass, "DETECT" when found
"""
import argparse
import datetime
import json

import numpy as np

from rf_scan import sweep


def mean_db(db):
    return 10 * np.log10(np.mean(10 ** (db / 10), axis=0))


def regions(freqs, rise, thr, min_w):
    """Contiguous runs of rise > thr (1 MHz smoothed), at least min_w MHz wide."""
    step = float(np.median(np.diff(freqs)))
    k = max(1, int(round(1.0 / step)))
    r = np.convolve(rise, np.ones(k) / k, mode="same")
    on = r > thr
    edges = np.flatnonzero(np.diff(np.r_[0, on.astype(np.int8), 0]))
    out = []
    for a, b in zip(edges[0::2], edges[1::2]):
        w = (b - a) * step
        if w >= min_w:
            out.append({"lo": round(float(freqs[a]), 1), "hi": round(float(freqs[b - 1]), 1),
                        "centre": round(float((freqs[a] + freqs[b - 1]) / 2), 1), "width": round(w, 1),
                        "rise_dB": round(float(np.mean(rise[a:b])), 1)})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lo", type=float, default=5700)
    ap.add_argument("--hi", type=float, default=5900)
    ap.add_argument("--lna", type=int, default=40)
    ap.add_argument("--vga", type=int, default=20)
    ap.add_argument("--sweeps", type=int, default=150)
    ap.add_argument("--thr", type=float, default=2.0, help="dB rise of the averaged spectrum over baseline")
    ap.add_argument("--min-width", type=float, default=6.0, help="MHz")
    ap.add_argument("--save-baseline", metavar="FILE")
    ap.add_argument("--base-scans", type=int, default=4)
    ap.add_argument("--baseline", metavar="FILE")
    args = ap.parse_args()

    if args.save_baseline:
        acc = []
        for _ in range(args.base_scans):
            freqs, db = sweep(args.lo, args.hi, args.lna, args.vga, False, args.sweeps)
            acc.append(db)
        n = min(d.shape[1] for d in acc)
        base = mean_db(np.vstack([d[:, :n] for d in acc]))
        np.savez(args.save_baseline, freqs=freqs[:n], mean=base, lna=args.lna, vga=args.vga)
        print(f"baseline saved to {args.save_baseline}")
        return

    b = np.load(args.baseline)
    try:
        while True:
            freqs, db = sweep(args.lo, args.hi, args.lna, args.vga, False, args.sweeps)
            n = min(len(freqs), len(b["mean"]))
            rise = mean_db(db[:, :n]) - b["mean"][:n]
            regs = regions(freqs[:n], rise, args.thr, args.min_width)
            t = f"{datetime.datetime.now():%H:%M:%S}"
            if regs:
                for r in regs:
                    print(f"{t} DETECT {r['lo']:.1f}-{r['hi']:.1f} MHz  centre {r['centre']:.1f}  "
                          f"width {r['width']:.1f} MHz  +{r['rise_dB']:.1f} dB", flush=True)
            else:
                print(f"{t} quiet (max 1 MHz rise {np.max(np.convolve(rise, np.ones(2) / 2, 'same')):+.1f} dB)",
                      flush=True)
            with open("logs/mavic_watch.jsonl", "a") as fh:
                fh.write(json.dumps({"time": t, "regions": regs}) + "\n")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
