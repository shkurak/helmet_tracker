#!/usr/bin/env python3
"""Live Pluto level meter for turning a directional antenna at a TDD (Mavic-style) source.

Each ~0.3 s capture (105 ms, gap-free) prints the band power with DC removed, a bar, the burst duty and the
10 ms frame correlation, so a Wi-Fi burst can be told apart from the 10 ms-framed source. Re-applies the
settings whenever the Pluto's LO no longer matches (it resets to defaults after a reboot).

  python3 legacy/early_rf_2026-10/pluto_live.py --fc 2472 --gain 40 --rx 1
"""
import argparse
import datetime
import subprocess

import numpy as np

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--uri", default="ip:192.168.2.1")
ap.add_argument("--fc", type=float, default=2472, help="MHz")
ap.add_argument("--fs", type=float, default=20, help="MS/s")
ap.add_argument("--gain", type=int, default=40)
ap.add_argument("--rx", type=int, default=1, choices=(1, 2))
ap.add_argument("--lo-db", type=float, default=-50, help="bar left end, dBFS")
ap.add_argument("--hi-db", type=float, default=-20, help="bar right end, dBFS")
args = ap.parse_args()
N = 1 << 21  # samples per buffer, both channels -> 105 ms at 20 MS/s


def attr(*a):
    return subprocess.run(["iio_attr", "-u", args.uri, *a], check=True, capture_output=True, text=True).stdout.strip()


def configure():
    attr("-c", "ad9361-phy", "altvoltage0", "frequency", str(int(args.fc * 1e6)))
    attr("-c", "ad9361-phy", "voltage0", "sampling_frequency", str(int(args.fs * 1e6)))
    attr("-i", "-c", "ad9361-phy", "voltage0", "rf_bandwidth", str(int(args.fs * 1e6)))
    for ch in ("voltage0", "voltage1"):
        attr("-i", "-c", "ad9361-phy", ch, "gain_control_mode", "manual")
        attr("-i", "-c", "ad9361-phy", ch, "hardwaregain", str(args.gain))


configure()
best = (-999.0, "")
k = 2 * (args.rx - 1)
print(f"RX{args.rx} {args.fc:.1f} MHz, {args.fs:.0f} MS/s, gain {args.gain} dB. Ctrl-C to stop.")
print("time      dBFS   bar" + " " * 38 + "burst/gap  duty  10ms  20ms")
try:
    while True:
        try:
            if abs(int(attr("-c", "ad9361-phy", "altvoltage0", "frequency")) - args.fc * 1e6) > 1e3:
                print("  (Pluto lost its settings, probably rebooted: re-applying)")
                configure()
            raw = subprocess.run(["iio_readdev", "-u", args.uri, "-b", str(N), "-s", str(N), "cf-ad9361-lpc",
                                  "voltage0", "voltage1", "voltage2", "voltage3"],
                                 check=True, capture_output=True, timeout=10).stdout
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired, ValueError):
            print("  (Pluto not answering, retrying)")
            continue
        d = np.frombuffer(raw, np.int16).reshape(-1, 4).astype(np.float32)[:, k:k + 2] / 2048
        x = d[:, 0] + 1j * d[:, 1]
        x -= x.mean()
        tot = 10 * np.log10(np.mean(np.abs(x) ** 2))
        b = 10 * np.log10((np.abs(x[: len(x) // 200 * 200].reshape(-1, 200)) ** 2).mean(1))  # 10 us bins
        fl = np.percentile(b, 5)
        on = b > fl + 3
        e = on - on.mean()
        den = np.dot(e, e) or 1
        ac10, ac20 = (np.dot(e[:-L], e[L:]) / den for L in (1000, 2000))
        n = int(np.clip((tot - args.lo_db) / (args.hi_db - args.lo_db), 0, 1) * 40)
        t = f"{datetime.datetime.now():%H:%M:%S}"
        if tot > best[0]:
            best = (tot, t)
        print(f"{t}  {tot:6.1f}  |{'#' * n}{' ' * (40 - n)}|  {np.percentile(b, 90) - fl:+5.1f} dB  "
              f"{on.mean() * 100:3.0f}%  {ac10:4.2f}  {ac20:4.2f}", flush=True)
except KeyboardInterrupt:
    print(f"\nstrongest: {best[0]:.1f} dBFS at {best[1]}")
