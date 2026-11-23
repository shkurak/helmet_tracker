#!/usr/bin/env python3
"""Live AP beacon meter: prints the beacon level every ~2 s while you position the antenna/phone.

Usage: python3 legacy/early_rf_2026-10/beacon_live.py [--freq 5745] [--lna 40] [--vga 20]   (Ctrl-C to stop)
"""
import argparse

import numpy as np

from wifi_measure import beacons, block_power, capture, folded_beacon


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--freq", type=float, default=5745)
    ap.add_argument("--lna", type=int, default=40)
    ap.add_argument("--vga", type=int, default=20)
    ap.add_argument("--amp", action="store_true")
    ap.add_argument("--seconds", type=float, default=1.0)
    args = ap.parse_args()
    print("beacon level (dB over floor). folded < ~0.5 dB = noise only. Ctrl-C to stop.")
    try:
        while True:
            p, clip = block_power(capture(args.freq, args))
            floor = float(np.median(p))
            b = beacons(p, floor)
            fold, _ = folded_beacon(p)
            lvl = f"{np.median([x[2] for x in b]):5.1f} dB ({len(b)} beacons)" if b else "  none          "
            bar = "#" * int(max(0.0, np.median([x[2] for x in b])) if b else 0)
            print(f"beacon {lvl}  folded {fold:5.2f} dB  clip {clip:4.2f}%  {bar}", flush=True)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
