#!/usr/bin/env python3
"""Scan Wi-Fi bands with HackRF.

1. hackrf_sweep over 2.4 GHz and 5 GHz -> peak/avg power per 1 MHz bin, per Wi-Fi channel.
2. hackrf_transfer IQ capture at one frequency -> burst (packet) detection over time.

Usage: python3 wifi_scan.py [--freq 5745] [--amp] [--lna 24] [--vga 20]
"""
import argparse
import subprocess
import sys

import numpy as np

CH24 = {c: 2407 + 5 * c for c in range(1, 14)}
CH5 = {c: 5000 + 5 * c for c in (36, 40, 44, 48, 52, 56, 60, 64, 100, 104, 108, 112,
                                  116, 120, 124, 128, 132, 136, 140, 149, 153, 157, 161, 165)}


def sweep(f_lo, f_hi, args, sweeps=30):
    cmd = ["hackrf_sweep", "-f", f"{f_lo}:{f_hi}", "-w", "1000000", "-N", str(sweeps),
           "-l", str(args.lna), "-g", str(args.vga), "-a", "1" if args.amp else "0"]
    out = subprocess.run(cmd, capture_output=True, text=True)
    if out.returncode != 0 and not out.stdout:
        sys.exit(f"hackrf_sweep failed:\n{out.stderr}")
    bins = {}  # freq_mhz -> list of dB values
    for line in out.stdout.splitlines():
        p = [x.strip() for x in line.split(",")]
        if len(p) < 7:
            continue
        hz_low, step = float(p[2]), float(p[4])
        for i, v in enumerate(p[6:]):
            f = round((hz_low + (i + 0.5) * step) / 1e6)
            bins.setdefault(f, []).append(float(v))
    freqs = np.array(sorted(bins))
    peak = np.array([max(bins[f]) for f in freqs])
    avg = np.array([np.mean(bins[f]) for f in freqs])
    return freqs, peak, avg


def report(name, channels, freqs, peak, avg):
    floor = np.median(avg)
    print(f"\n=== {name}  (noise floor ~{floor:.1f} dB) ===")
    print(f"{'ch':>4} {'MHz':>6} {'peak dB':>8} {'avg dB':>7}  above floor")
    for ch, fc in channels.items():
        m = (freqs >= fc - 10) & (freqs <= fc + 10)
        if not m.any():
            continue
        pk, av = peak[m].max(), avg[m].mean()
        bar = "#" * max(0, int((pk - floor) / 2))
        print(f"{ch:>4} {fc:>6} {pk:8.1f} {av:7.1f}  {bar}")


def capture(freq_mhz, args, rate=20e6, seconds=0.5):
    n = int(rate * seconds)
    cmd = ["hackrf_transfer", "-r", "-", "-f", str(int(freq_mhz * 1e6)), "-s", str(int(rate)),
           "-n", str(n), "-l", str(args.lna), "-g", str(args.vga), "-a", "1" if args.amp else "0"]
    raw = subprocess.run(cmd, capture_output=True).stdout
    iq = np.frombuffer(raw, dtype=np.int8).astype(np.float32)
    if iq.size < 2:
        sys.exit("hackrf_transfer returned no samples")
    iq = (iq[0::2] + 1j * iq[1::2]) / 128.0
    iq = iq[int(rate * 0.05):]  # drop settling samples
    p = np.abs(iq) ** 2
    win = int(rate * 10e-6)  # 10 us power windows
    pw = p[: len(p) // win * win].reshape(-1, win).mean(axis=1)
    pw_db = 10 * np.log10(pw + 1e-12)
    floor = np.median(pw_db)
    busy = pw_db > floor + 6
    edges = np.flatnonzero(np.diff(busy.astype(int)) == 1)
    clip = np.mean(np.abs(iq.real) > 0.99) * 100
    print(f"\n=== IQ capture @ {freq_mhz} MHz, 20 MS/s, {len(pw) * 10 / 1000:.0f} ms ===")
    print(f"noise floor {floor:.1f} dBFS, max {pw_db.max():.1f} dBFS, "
          f"peak-over-floor {pw_db.max() - floor:.1f} dB")
    print(f"bursts detected: {len(edges)}, airtime busy: {busy.mean() * 100:.1f}%, clipping: {clip:.2f}%")
    if clip > 1:
        print("-> ADC clipping: lower LNA/VGA or disable amp")
    elif pw_db.max() - floor < 6:
        print("-> no bursts seen: raise gain (--amp / higher --lna), check antenna supports 5 GHz")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--freq", type=float, default=5745, help="MHz for IQ capture")
    ap.add_argument("--lna", type=int, default=24)
    ap.add_argument("--vga", type=int, default=20)
    ap.add_argument("--amp", action="store_true")
    args = ap.parse_args()

    f, pk, av = sweep(2400, 2500, args)
    report("2.4 GHz", CH24, f, pk, av)
    f, pk, av = sweep(5150, 5850, args)
    report("5 GHz", CH5, f, pk, av)
    capture(args.freq, args)


if __name__ == "__main__":
    main()
