#!/usr/bin/env python3
"""Measure Wi-Fi signal strength with HackRF to compare antennas.

Primary metric: BEACON level. The AP (phone hotspot) sends a ~380 us beacon every 102.4 ms at
fixed power and lowest rate, so the beacon level over the noise floor isolates the
AP -> antenna path. Secondary: a traffic capture during a real download (phone -> laptop data).

Keep the geometry fixed, run before/after each antenna change, compare 'beacon level'.

Usage: python3 legacy/early_rf_2026-10/wifi_measure.py [--freq 5745] [--lna 40] [--vga 20] [--amp] [--seconds 2] [--label x]
"""
import argparse
import datetime
import json
import re
import subprocess
import time

import numpy as np

RATE = 20e6
NFFT = 64            # 3.2 us per block, shorter than a Wi-Fi frame
DT = NFFT / RATE
TRAFFIC_URL = "https://proof.ovh.net/files/1Gb.dat"
BEACON_PERIOD = 0.1024


def capture(freq_mhz, args):
    n = int(RATE * (args.seconds + 0.05))
    cmd = ["hackrf_transfer", "-r", "-", "-f", str(int(freq_mhz * 1e6)), "-s", str(int(RATE)),
           "-n", str(n), "-l", str(args.lna), "-g", str(args.vga), "-a", "1" if args.amp else "0"]
    out = subprocess.run(cmd, capture_output=True)
    if len(out.stdout) < 2 * RATE * 0.1:
        raise SystemExit(f"hackrf_transfer returned no samples (HackRF busy? stop SDR++ source)\n"
                         f"{out.stderr.decode(errors='replace')[-300:]}")
    iq = np.frombuffer(out.stdout, dtype=np.int8).astype(np.float32)
    iq = (iq[0::2] + 1j * iq[1::2]) / 128.0
    return iq[int(RATE * 0.05):]  # drop tuner settling


def block_power(iq):
    """In-band power per 3.2 us block in dBFS, DC spike and filter edges excluded."""
    clip = float(np.mean(np.abs(iq.real) > 0.99) * 100)
    iq = iq - iq.mean()
    blocks = iq[: len(iq) // NFFT * NFFT].reshape(-1, NFFT) * np.hanning(NFFT)
    spec = np.abs(np.fft.fftshift(np.fft.fft(blocks, axis=1), axes=1)) ** 2
    f = np.fft.fftshift(np.fft.fftfreq(NFFT, 1 / RATE))
    keep = (np.abs(f) > 0.7e6) & (np.abs(f) < 8.5e6)
    return 10 * np.log10(spec[:, keep].mean(axis=1) + 1e-15), clip


def frames(p, floor, thr_db, min_blocks):
    """(start_s, duration_us, median level over floor dB) for runs above floor + thr_db."""
    busy = p > floor + thr_db
    idx = np.flatnonzero(np.diff(np.r_[0, busy.astype(np.int8), 0]))
    return [(a * DT, (b - a) * DT * 1e6, float(np.median(p[a:b]) - floor))
            for a, b in zip(idx[0::2], idx[1::2]) if b - a >= min_blocks]


def beacons(p, floor):
    """Long frames (250-700 us) that have a neighbour ~n*102.4 ms away = AP beacons."""
    # +3 dB threshold: noise averaged over ~44 FFT bins never stays 3 dB up for 250 us
    long = [f for f in frames(p, floor, 3, int(250e-6 / DT)) if f[1] < 700]
    t = np.array([f[0] for f in long])
    out = []
    for f in long:
        d = np.abs(t - f[0])
        d = d[d > 0.05]
        if d.size and np.min(np.abs(d / BEACON_PERIOD - np.round(d / BEACON_PERIOD))) < 0.002:
            out.append(f)
    return out


def folded_beacon(p):
    """Stack the capture in 102.4 ms slices so weak beacons add up while noise averages out.

    Returns (level over floor dB, phase ms): linear power in the best ~380 us window of the
    folded profile vs the profile median. Works far below the per-frame detection threshold.
    """
    per = int(round(BEACON_PERIOD / DT))  # 32000 blocks
    n = len(p) // per
    if n < 3:
        return None, None
    prof = (10 ** (p[: n * per] / 10)).reshape(n, per).mean(axis=0)
    w = int(380e-6 / DT)
    sm = np.convolve(np.r_[prof, prof[:w]], np.ones(w) / w, mode="valid")[:per]  # circular
    i = int(np.argmax(sm))
    return round(float(10 * np.log10(sm[i] / np.median(prof))), 2), round(i * DT * 1e3, 2)


def stats(p, floor):
    fr = frames(p, floor, 6, 3)
    b = beacons(p, floor)
    lv = [f[2] for f in b]
    fold, phase = folded_beacon(p)
    return {
        "folded_beacon_dB": fold,
        "beacons": len(b),
        "beacon_level_dB": round(float(np.median(lv)), 1) if lv else None,
        "beacon_spread_dB": round(float(np.percentile(lv, 75) - np.percentile(lv, 25)), 1) if lv else None,
        "frames": len(fr),
        "frame_level_dB": round(float(np.median([f[2] for f in fr])), 1) if fr else None,
        "p99_over_floor_dB": round(float(np.percentile(p, 99) - floor), 1),
        "busy_pct": round(float(np.mean(p > floor + 6) * 100), 2),
        "floor_dBFS": round(float(floor), 1),
    }


def rx_bytes():
    return sum(int(l.split()[1]) for l in open("/proc/net/dev").read().splitlines()[2:]
               if l.split(":")[0].strip().startswith("wl"))


def laptop_link(freq):
    devs = subprocess.run(["iw", "dev"], capture_output=True, text=True).stdout
    ifaces = [l.split()[1] for l in devs.splitlines() if l.strip().startswith("Interface")]
    link = "".join(subprocess.run(["iw", "dev", i, "link"], capture_output=True, text=True).stdout
                   for i in ifaces)
    if f"freq: {int(freq)}" not in link:
        raise SystemExit(f"Wi-Fi is not connected on {freq:.0f} MHz (hotspot off?):\n{link}")
    m = re.search(r"signal: (-?\d+) dBm", link)
    return int(m.group(1)) if m else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--freq", type=float, default=5745)
    ap.add_argument("--lna", type=int, default=40)
    ap.add_argument("--vga", type=int, default=20)
    ap.add_argument("--amp", action="store_true")
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--label", default="")
    args = ap.parse_args()

    link_dbm = laptop_link(args.freq)

    idle, clip_i = block_power(capture(args.freq, args))
    floor = float(np.median(idle))

    dl = subprocess.Popen(["curl", "-s", "-o", "/dev/null", "-A", "Mozilla/5.0",
                           "--max-time", str(int(args.seconds + 6)), TRAFFIC_URL])
    time.sleep(1.5)  # let TCP ramp up
    t0, b0 = time.time(), rx_bytes()
    busy, clip_t = block_power(capture(args.freq, args))
    mbit = (rx_bytes() - b0) * 8 / 1e6 / (time.time() - t0)
    dl.terminate()

    res = {"label": args.label, "time": datetime.datetime.now().isoformat(timespec="seconds"),
           "freq_MHz": args.freq, "laptop_link_dBm": link_dbm, "lna": args.lna, "vga": args.vga,
           "amp": args.amp, "download_Mbit": round(mbit, 1),
           "idle": stats(idle, floor), "traffic": stats(busy, floor),
           "clip_pct": round(max(clip_i, clip_t), 3)}

    print(f"\n=== {args.label or 'measurement'} @ {args.freq:.0f} MHz  LNA {args.lna} VGA {args.vga} "
          f"amp {'on' if args.amp else 'off'} ===")
    print(f"{'':9}{'FOLDED':>8}{'BEACON lvl':>11}{'(n, IQR)':>12}{'frame lvl':>11}{'frames':>8}{'p99':>7}{'busy%':>7}")
    for k in ("idle", "traffic"):
        s = res[k]
        bl = f"{s['beacon_level_dB']:.1f}dB" if s["beacon_level_dB"] is not None else "none"
        if k == "traffic":  # long data frames get mistaken for beacons during a download
            bl = "-"
        fl = f"{s['frame_level_dB']:.1f}dB" if s["frame_level_dB"] is not None else "none"
        fo = f"{s['folded_beacon_dB']:.2f}dB" if k == "idle" and s["folded_beacon_dB"] is not None else "-"
        print(f"{k:9}{fo:>8}{bl:>11}{'(' + str(s['beacons']) + ', ' + str(s['beacon_spread_dB']) + ')':>12}"
              f"{fl:>11}{s['frames']:>8}{s['p99_over_floor_dB']:>6.1f}{s['busy_pct']:>7.2f}")
    print(f"floor {floor:.1f} dBFS, clipping {res['clip_pct']}%, laptop link {link_dbm} dBm, "
          f"download {mbit:.1f} Mbit/s")
    if mbit < 2:
        print("WARNING: download too slow/failed - traffic row is not meaningful")
    with open("logs/antenna_log.jsonl", "a") as fh:
        fh.write(json.dumps(res) + "\n")
    summary()


def summary():
    """Median idle beacon level per antenna state (label without the _N run suffix)."""
    groups = {}
    for line in open("logs/antenna_log.jsonl"):
        r = json.loads(line)
        lv = r["idle"].get("beacon_level_dB")
        if lv is None:
            continue
        name = re.sub(r"_\d+$", "", r["label"])
        groups.setdefault(name, []).append((lv, r.get("laptop_link_dBm")))
    print("\nhistory (idle beacon level, median of runs):")
    for name, v in groups.items():
        links = [l for _, l in v if l is not None]
        print(f"  {name:20} {np.median([x for x, _ in v]):5.1f} dB  ({len(v)} runs, laptop link "
              f"{np.median(links) if links else float('nan'):.0f} dBm)")


if __name__ == "__main__":
    main()
