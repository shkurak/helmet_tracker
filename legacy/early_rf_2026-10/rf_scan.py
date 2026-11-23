#!/usr/bin/env python3
"""Find RF sources in the 2.4 and 5 GHz bands with HackRF (meant for locating the Mavic's channel).

1. hackrf_sweep repeatedly over each band -> per-bin power over time (sweeps x bins).
2. Noise floor per frequency = low percentile of the per-bin medians in a +-40 MHz window, so a
   continuous source doesn't raise its own floor.
3. A bin is "hit" in a sweep when it is > floor + --thr dB. Bins hit in >= --min-occ of the sweeps
   are merged into sources: centre, width, occupancy (duty), mean/peak level over floor.
4. Optional --dwell: 1 s IQ capture at each source -> burst length, duty, repetition period,
   102.4 ms Wi-Fi beacon check, ADC clipping.
5. Optional baseline: scan once with the drone OFF (--save-baseline), then with it ON
   (--baseline): sources not in the baseline are flagged NEW.

Each scan is logged to logs/scan_log.jsonl; --png saves a waterfall per band to captures/rf_scans/.

Usage:
  python3 legacy/early_rf_2026-10/rf_scan.py                         # one scan of both bands
  python3 legacy/early_rf_2026-10/rf_scan.py --save-baseline base.json
  python3 legacy/early_rf_2026-10/rf_scan.py --baseline base.json --watch --dwell
  python3 legacy/early_rf_2026-10/rf_scan.py --bands 5g --png
"""
import argparse
import datetime
import json
import os
import subprocess
import sys

import numpy as np

BANDS = {"2g4": (2400, 2500), "5g": (5150, 5900), "5g8": (5700, 5900)}  # 5g8: behind a 5.8 GHz filter
# Default HackRF gains with the external 20 dB LNA in front (2.4 GHz clips above -l ~24)
GAIN = {"2g4": (16, 20), "5g": (40, 20), "5g8": (40, 20)}
RATE = 20e6

# Wi-Fi channel centres (20/40/80 MHz) to tell standard Wi-Fi from non-standard channels
WIFI_20 = [2412 + 5 * k for k in range(13)] + [5000 + 5 * c for c in
          (36, 40, 44, 48, 52, 56, 60, 64, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144,
           149, 153, 157, 161, 165, 169, 173, 177)]
WIFI_40 = [2422 + 5 * k for k in range(9)] + [5000 + 5 * c for c in
          (38, 46, 54, 62, 102, 110, 118, 126, 134, 142, 151, 159, 167, 175)]
WIFI_80 = [5000 + 5 * c for c in (42, 58, 106, 122, 138, 155, 171)]
# DJI O3/O3+ operating ranges (video downlink 10/20/40 MHz wide; region decides which band)
DJI_RANGES = [(2400, 2483.5), (5725, 5850)]


def sweep(f_lo, f_hi, lna, vga, amp, n):
    cmd = ["hackrf_sweep", "-f", f"{f_lo}:{f_hi}", "-w", "500000", "-N", str(n),
           "-l", str(lna), "-g", str(vga), "-a", "1" if amp else "0"]
    out = subprocess.run(cmd, capture_output=True, text=True)
    bins = {}
    for line in out.stdout.splitlines():
        p = line.split(",")
        if len(p) < 7:
            continue
        lo, step = float(p[2]), float(p[4])
        for i, v in enumerate(p[6:]):
            bins.setdefault(round((lo + (i + 0.5) * step) / 1e3), []).append(float(v))
    freqs = sorted(f for f in bins if f_lo * 1e3 <= f <= f_hi * 1e3)
    if not freqs:
        sys.exit(f"hackrf_sweep returned no data (HackRF busy? stop the SDR++ source)\n{out.stderr[-300:]}")
    m = min(len(bins[f]) for f in freqs)
    return np.array(freqs) / 1e3, np.array([bins[f][:m] for f in freqs]).T  # MHz, (sweeps, bins) dB


def smooth(db, k=3):
    """Linear mean over k adjacent bins per sweep: single-FFT bins scatter ~5.6 dB, a 3-bin mean
    cuts noise false alarms by orders of magnitude while sources (>= 1.4 MHz) span >= 3 bins."""
    lin = 10 ** (db / 10)
    ker = np.ones(k) / k
    return 10 * np.log10(np.apply_along_axis(lambda r: np.convolve(r, ker, mode="same"), 1, lin))


def noise_floor(freqs, db, window=40.0, pct=20):
    """Low percentile of the per-bin time medians within +-window MHz, so a continuous source
    doesn't raise its own floor."""
    med = np.median(db, axis=0)
    return np.array([np.percentile(med[np.abs(freqs - f) <= window], pct) for f in freqs])


def find_sources(freqs, db, floor, hit_thr, min_occ, cont_thr, min_width):
    """Two detectors, merged into contiguous sources:
    - continuous: time-mean power > floor + cont_thr (100 sweeps average the noise to ~0.3 dB);
    - bursty: > bin's own median + hit_thr in >= min_occ of sweeps (and >= 2 sweeps).
    Occupancy = share of sweeps > floor + 6 dB (noise alone gives ~1%)."""
    rel = db - floor
    mean_rel = 10 * np.log10((10 ** (rel / 10)).mean(axis=0))
    hits = ((db - np.median(db, axis=0)) > hit_thr).sum(axis=0)
    active = (mean_rel > cont_thr) | (hits >= max(2, min_occ * db.shape[0]))
    occ = (rel > 6).mean(axis=0)
    step = np.median(np.diff(freqs))
    out, i = [], 0
    while i < len(freqs):
        if not active[i]:
            i += 1
            continue
        j = i
        while j + 1 < len(freqs) and (active[j + 1] or (j + 2 < len(freqs) and active[j + 2])):
            j += 1  # bridge single-bin gaps (DC / sweep-step edges)
        sl = slice(i, j + 1)
        width = freqs[j] - freqs[i] + step
        if width >= min_width:
            lin = 10 ** (rel[:, sl] / 10)
            out.append({"lo_MHz": round(float(freqs[i] - step / 2), 1), "hi_MHz": round(float(freqs[j] + step / 2), 1),
                        "centre_MHz": round(float((freqs[i] + freqs[j]) / 2), 1), "width_MHz": round(float(width), 1),
                        "occupancy_pct": round(float(np.median(occ[sl])) * 100, 1),
                        "mean_dB": round(float(10 * np.log10(lin.mean())), 1),
                        "peak_dB": round(float(np.percentile(rel[:, sl].max(axis=1), 95)), 1)})
        i = j + 1
    return out


def wifi_match(c, w):
    for grid, bw in ((WIFI_20, 20), (WIFI_40, 40), (WIFI_80, 80)):
        for fc in grid:
            # a source fits a Wi-Fi channel if it lies inside it and is close to its centre
            if abs(c - fc) <= 3 + max(0, bw - w) / 2 and w <= bw + 4:
                return f"Wi-Fi {bw} MHz @ {fc}"
    return None


def capture(freq, lna, vga, amp, seconds):
    n = int(RATE * (seconds + 0.05))
    cmd = ["hackrf_transfer", "-r", "-", "-f", str(int(freq * 1e6)), "-s", str(int(RATE)),
           "-n", str(n), "-l", str(lna), "-g", str(vga), "-a", "1" if amp else "0"]
    raw = subprocess.run(cmd, capture_output=True).stdout
    if len(raw) < 2 * RATE * 0.2:
        return None
    iq = np.frombuffer(raw, dtype=np.int8).astype(np.float32)
    return ((iq[0::2] + 1j * iq[1::2]) / 128.0)[int(RATE * 0.05):]


def dwell(src, lna, vga, amp, seconds=1.0, nfft=256):
    """Time structure of one source from an IQ capture at its centre."""
    fc = src["centre_MHz"]
    iq = capture(fc, lna, vga, amp, seconds)
    if iq is None:
        return {"error": "no samples"}
    clip = float(np.mean(np.abs(iq.real) > 0.99) * 100)
    iq = iq - iq.mean()
    dt = nfft / RATE  # 12.8 us blocks
    blocks = iq[: len(iq) // nfft * nfft].reshape(-1, nfft) * np.hanning(nfft)
    spec = np.abs(np.fft.fftshift(np.fft.fft(blocks, axis=1), axes=1)) ** 2
    f = np.fft.fftshift(np.fft.fftfreq(nfft, 1 / RATE)) / 1e6
    half = min(src["width_MHz"] / 2, 8.5)
    inb = (np.abs(f) <= half) & (np.abs(f) > 0.3)
    outb = (np.abs(f) > half + 1) & (np.abs(f) < 8.5)
    p = 10 * np.log10(spec[:, inb].mean(axis=1) + 1e-15)
    # floor: out-of-band bins if the source is narrow, else the quietest 5% of in-band blocks
    if outb.sum() >= 8:
        floor = float(np.median(10 * np.log10(spec[:, outb].mean(axis=1) + 1e-15)))
    else:
        floor = float(np.percentile(p, 5))
    busy = p > floor + 6
    edges = np.flatnonzero(np.diff(np.r_[0, busy.astype(np.int8), 0]))
    runs = [(a, b) for a, b in zip(edges[0::2], edges[1::2]) if b - a >= 2]  # >= 25 us
    res = {"clip_pct": round(clip, 2), "duty_pct": round(float(busy.mean()) * 100, 1),
           "bursts": len(runs), "level_dB": round(float(np.percentile(p, 99) - floor), 1)}
    if runs:
        dur = np.array([(b - a) * dt * 1e6 for a, b in runs])
        res["burst_us_median"] = round(float(np.median(dur)))
        res["burst_us_max"] = round(float(dur.max()))
        starts = np.array([a for a, _ in runs]) * dt
        # repetition period: autocorrelation of the busy series, 0.5-150 ms
        x = busy.astype(np.float32) - busy.mean()
        ac = np.fft.irfft(np.abs(np.fft.rfft(x, 2 * len(x))) ** 2)[: len(x)]
        lo, hi = int(0.5e-3 / dt), min(int(150e-3 / dt), len(x) // 2)
        if hi > lo and ac[0] > 0:
            k = lo + int(np.argmax(ac[lo:hi]))
            if k > lo + 2:  # a peak at the search edge is just the burst's own decay
                res["period_ms"] = round(k * dt * 1e3, 2)
                res["period_strength"] = round(float(ac[k] / ac[0]), 2)
        # Wi-Fi beacon: long frames recurring at n x 102.4 ms
        long_t = starts[(dur > 150) & (dur < 4000)]
        hits = 0
        for t in long_t:
            d = np.abs(long_t - t)
            d = d[d > 0.05]
            hits += bool(d.size and np.min(np.abs(d / 0.1024 - np.round(d / 0.1024))) < 0.003)
        res["beacons_102ms"] = int(hits)
    return res


def classify(src):
    tags = []
    c, w = src["centre_MHz"], src["width_MHz"]
    wm = wifi_match(c, w)
    d = src.get("dwell", {})
    if d.get("beacons_102ms", 0) >= 3:
        tags.append("Wi-Fi AP (102.4 ms beacons)")
    elif wm:
        tags.append(wm)
    else:
        tags.append("off Wi-Fi grid")
    duty = d.get("duty_pct", src["occupancy_pct"])
    in_dji = any(lo <= c <= hi for lo, hi in DJI_RANGES)
    if duty >= 30 and 8 <= w <= 45 and in_dji and d.get("beacons_102ms", 0) < 3:
        tags.append("CONTINUOUS WIDEBAND -> drone video candidate")
    elif duty >= 25 and w <= 3:
        tags.append("narrow constant line (likely HackRF spur)")
    elif duty >= 30:
        tags.append("continuous")
    if d.get("clip_pct", 0) > 0.5:
        tags.append(f"ADC CLIPPING {d['clip_pct']}% - lower gain / add attenuator")
    return "; ".join(tags)


def is_new(src, base):
    """NEW if no baseline source overlaps it, STRONGER if it is >= 6 dB above all that do."""
    over = [b["mean_dB"] for b in base
            if min(src["hi_MHz"], b["hi_MHz"]) - max(src["lo_MHz"], b["lo_MHz"])
            > 0.5 * min(src["width_MHz"], b["width_MHz"])]
    if not over:
        return "NEW"
    return "STRONGER" if src["mean_dB"] > max(over) + 6 else ""


def save_png(path, band, freqs, db, floor, sources):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rel = db - floor
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(14, 8), sharex=True, gridspec_kw={"height_ratios": [1, 2]})
    a1.plot(freqs, rel.max(axis=0), lw=0.6, label="max")
    a1.plot(freqs, 10 * np.log10((10 ** (rel / 10)).mean(axis=0)), lw=0.8, label="mean")
    for s in sources:
        a1.axvspan(s["lo_MHz"], s["hi_MHz"], color="orange", alpha=0.25)
    a1.set_ylabel("dB over floor")
    a1.legend(loc="upper right")
    a1.grid(alpha=0.3)
    a2.imshow(rel, aspect="auto", origin="lower", cmap="viridis", vmin=0, vmax=25,
              extent=[freqs[0], freqs[-1], 0, rel.shape[0]])
    a2.set_xlabel("MHz")
    a2.set_ylabel("sweep #")
    fig.suptitle(f"{band} {datetime.datetime.now():%Y-%m-%d %H:%M:%S}")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def scan(args, base):
    stamp = datetime.datetime.now()
    result = {"time": stamp.isoformat(timespec="seconds"), "label": args.label, "bands": {}}
    for band in args.bands.split(","):
        f_lo, f_hi = BANDS[band]
        lna = args.lna if args.lna is not None else GAIN[band][0]
        vga = args.vga if args.vga is not None else GAIN[band][1]
        freqs, raw = sweep(f_lo, f_hi, lna, vga, args.amp, args.sweeps)
        db = smooth(raw)
        floor = noise_floor(freqs, db)
        srcs = find_sources(freqs, db, floor, args.thr, args.min_occ / 100, args.cont_thr, args.min_width)
        if args.dwell:  # strongest / most occupied first; each dwell costs ~2 s
            wide = [s for s in srcs if s["width_MHz"] >= 5]  # narrow lines are spurs, not links
            for s in sorted(wide, key=lambda s: -(s["width_MHz"] + s["mean_dB"]))[: args.dwell_max]:
                s["dwell"] = dwell(s, lna, vga, args.amp)
        for s in srcs:
            s["type"] = classify(s)
            if base is not None:
                s["vs_baseline"] = is_new(s, base.get(band, []))
        result["bands"][band] = {"lna": lna, "vga": vga, "sweeps": int(db.shape[0]),
                                 "floor_dB": round(float(np.median(floor)), 1), "sources": srcs}
        print_band(band, result["bands"][band], args.dwell, base is not None)
        if args.png:
            os.makedirs("captures/rf_scans", exist_ok=True)
            p = f"captures/rf_scans/{stamp:%Y%m%d_%H%M%S}_{band}.png"
            save_png(p, band, freqs, db, floor, srcs)
            np.savez_compressed(p[:-4] + ".npz", freqs=freqs, db=raw.astype(np.float32), floor=floor)
            print(f"  saved {p} (+ .npz raw sweeps)")
    with open("logs/scan_log.jsonl", "a") as fh:
        fh.write(json.dumps(result) + "\n")
    return result


def print_band(band, r, dwell_on, with_base):
    f_lo, f_hi = BANDS[band]
    print(f"\n=== {f_lo}-{f_hi} MHz  LNA {r['lna']} VGA {r['vga']}  {r['sweeps']} sweeps  "
          f"floor {r['floor_dB']} dB  {len(r['sources'])} sources ===")
    if not r["sources"]:
        return
    hdr = f"{'centre':>8} {'width':>6} {'occ%':>5} {'mean':>5} {'peak':>5}"
    if dwell_on:
        hdr += f" {'duty%':>6} {'bursts':>6} {'burst us':>9} {'period ms':>10} {'clip%':>5}"
    print(hdr + ("  base" if with_base else "") + "  type")
    for s in sorted(r["sources"], key=lambda s: s["centre_MHz"]):
        line = (f"{s['centre_MHz']:>8.1f} {s['width_MHz']:>6.1f} {s['occupancy_pct']:>5.1f} "
                f"{s['mean_dB']:>5.1f} {s['peak_dB']:>5.1f}")
        if dwell_on:
            d = s.get("dwell", {})
            per = f"{d['period_ms']}({d['period_strength']})" if "period_ms" in d else "-"
            line += (f" {d.get('duty_pct', '-'):>6} {d.get('bursts', '-'):>6} "
                     f"{d.get('burst_us_median', '-'):>9} {per:>10} {d.get('clip_pct', '-'):>5}")
        if with_base:
            line += f"  {s.get('vs_baseline', ''):>4}"
        print(line + "  " + s["type"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bands", default="2g4,5g", help="comma list of: " + ",".join(BANDS))
    ap.add_argument("--lna", type=int, help="override HackRF IF gain (default per band: 2g4 16, 5g 40)")
    ap.add_argument("--vga", type=int)
    ap.add_argument("--amp", action="store_true", help="HackRF front-end amp (keep off with the external LNA)")
    ap.add_argument("--sweeps", type=int, default=100)
    ap.add_argument("--thr", type=float, default=10.0, help="burst hit: dB over the bin's median (3-bin mean)")
    ap.add_argument("--cont-thr", type=float, default=4.0, help="continuous: time-mean dB over floor")
    ap.add_argument("--min-occ", type=float, default=2.0, help="%% of sweeps a bin must be hit")
    ap.add_argument("--min-width", type=float, default=1.0, help="MHz")
    ap.add_argument("--dwell", action="store_true", help="IQ capture at each source for time structure")
    ap.add_argument("--dwell-max", type=int, default=8, help="max sources to dwell on per band")
    ap.add_argument("--png", action="store_true", help="save waterfall PNG + raw sweeps to captures/rf_scans/")
    ap.add_argument("--save-baseline", metavar="FILE", help="scan with the drone OFF and save as reference")
    ap.add_argument("--base-scans", type=int, default=3, help="scans merged into the baseline")
    ap.add_argument("--baseline", metavar="FILE", help="flag sources not present in this baseline")
    ap.add_argument("--watch", action="store_true", help="repeat until Ctrl-C")
    ap.add_argument("--label", default="")
    args = ap.parse_args()

    base = None
    if args.baseline:
        with open(args.baseline) as fh:
            base = {b: v["sources"] for b, v in json.load(fh)["bands"].items()}
    try:
        if args.save_baseline:  # union of several scans so bursty APs and spurs are all in it
            merged = None
            for k in range(args.base_scans):
                print(f"\n##### baseline scan {k + 1}/{args.base_scans} {datetime.datetime.now():%H:%M:%S}")
                r = scan(args, None)
                if merged is None:
                    merged = r
                else:
                    for band, v in r["bands"].items():
                        merged["bands"][band]["sources"] += v["sources"]
            with open(args.save_baseline, "w") as fh:
                json.dump(merged, fh, indent=1)
            print(f"baseline saved to {args.save_baseline}")
            return
        while True:
            print(f"\n##### {datetime.datetime.now():%H:%M:%S}")
            scan(args, base)
            if not args.watch:
                break
    except KeyboardInterrupt:
        pass

if __name__ == "__main__":
    main()
