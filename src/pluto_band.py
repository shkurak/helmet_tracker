#!/usr/bin/env python3
"""Band power of a wide signal on both Pluto channels, for comparing transmitters (HackRF replay vs real drone).

Pluto LO at --freq, fs 20 MS/s, manual gain. Power = sum of the spectrum over |f - freq| in [--inner, --outer] MHz,
so the Pluto's DC leak and the HackRF's own LO leak at the centre (which the drone does not have) are left out.
Median over --caps captures (Wi-Fi bursts drop out). With --bg LABEL the background power of that earlier run
(same gain) is subtracted, giving signal power and SNR.

    python3 src/pluto_band.py --label bg --gain 30
    python3 src/pluto_band.py --label "hackrf x47 amp1 orig" --gain 30 --bg bg
"""
import argparse
import datetime
import json
import subprocess

import numpy as np

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--uri", default="ip:192.168.2.1")
ap.add_argument("--freq", type=float, default=5665, help="MHz")
ap.add_argument("--gain", type=int, default=30, help="RX gain, both channels")
ap.add_argument("--inner", type=float, default=0.3, help="MHz left out around the centre")
ap.add_argument("--outer", type=float, default=8.0, help="MHz, band edge either side")
ap.add_argument("--caps", type=int, default=20)
ap.add_argument("--n", type=int, default=65536, help="samples per capture")
ap.add_argument("--label", required=True)
ap.add_argument("--bg", help="label of a background run at the same gain")
ap.add_argument("--log", default="logs/hackrf_cal.jsonl")
args = ap.parse_args()
FS, NF = 20e6, 4096
WIN = np.hanning(NF).astype(np.float32)


def attr(*a):
    return subprocess.run(["iio_attr", "-u", args.uri, *a], check=True, capture_output=True, text=True).stdout.strip()


def configure():
    attr("-c", "ad9361-phy", "altvoltage0", "frequency", str(int(args.freq * 1e6)))
    attr("-c", "ad9361-phy", "voltage0", "sampling_frequency", str(int(FS)))
    attr("-i", "-c", "ad9361-phy", "voltage0", "rf_bandwidth", str(int(FS)))
    for ch in ("voltage0", "voltage1"):
        attr("-i", "-c", "ad9361-phy", ch, "gain_control_mode", "manual")
        attr("-i", "-c", "ad9361-phy", ch, "hardwaregain", str(args.gain))
    attr("-o", "-c", "ad9361-phy", "voltage0", "hardwaregain", "-89.75")
    attr("-o", "-c", "ad9361-phy", "voltage1", "hardwaregain", "-89.75")
    attr("-c", "ad9361-phy", "altvoltage1", "powerdown", "1")  # TX LO off: the Pluto sends nothing
    if abs(int(attr("-c", "ad9361-phy", "altvoltage0", "frequency")) - args.freq * 1e6) > 1e3:
        raise RuntimeError("Pluto did not take the LO setting")


def capture():
    raw = subprocess.run(["iio_readdev", "-u", args.uri, "-b", str(args.n), "-s", str(args.n), "cf-ad9361-lpc",
                          "voltage0", "voltage1", "voltage2", "voltage3"],
                         check=True, capture_output=True, timeout=10).stdout
    d = np.frombuffer(raw, np.int16).reshape(-1, 4).astype(np.float32)
    f = (np.arange(NF) - NF / 2) * FS / NF / 1e6
    band = (np.abs(f) >= args.inner) & (np.abs(f) <= args.outer)
    out = []
    for k in (0, 2):
        x = (d[:, k] + 1j * d[:, k + 1]) / 2048
        X = np.fft.fftshift(np.fft.fft(x[: len(x) // NF * NF].reshape(-1, NF) * WIN, axis=1), axes=1)
        p = np.mean(np.abs(X) ** 2, axis=0) / (NF * np.sum(WIN ** 2))
        out.append((float(p[band].sum()), float(np.abs(x).max()), float((np.abs(d[:, k:k + 2]) >= 2047).any(1).mean())))
    return out


configure()
rows = [capture() for _ in range(args.caps)]
res = {"time": datetime.datetime.now().isoformat(timespec="seconds"), "label": args.label, "gain": args.gain,
       "freq": args.freq, "inner": args.inner, "outer": args.outer}
for c in (0, 1):
    p = np.array([r[c][0] for r in rows])
    res[f"rx{c + 1}"] = {"band_dbfs": round(10 * np.log10(np.median(p)), 2),
                         "spread_db": round(10 * np.log10(np.percentile(p, 90) / np.percentile(p, 10)), 2),
                         "peak": round(max(r[c][1] for r in rows), 3), "clip": max(r[c][2] for r in rows)}
if args.bg:
    bgs = [json.loads(line) for line in open(args.log) if line.strip()]
    bgs = [b for b in bgs if b["label"] == args.bg and b["gain"] == args.gain]
    if not bgs:
        raise SystemExit(f"no background '{args.bg}' at gain {args.gain} in {args.log}")
    bg = bgs[-1]
    for c in ("rx1", "rx2"):
        s, n = 10 ** (res[c]["band_dbfs"] / 10), 10 ** (bg[c]["band_dbfs"] / 10)
        res[c]["snr_db"] = round(10 * np.log10(max(s - n, 1e-12) / n), 2)
        res[c]["sig_dbfs"] = round(10 * np.log10(max(s - n, 1e-12)), 2)
with open(args.log, "a") as fh:
    fh.write(json.dumps(res) + "\n")
for c in ("rx1", "rx2"):
    r = res[c]
    extra = f"  signal {r['sig_dbfs']:7.2f} dBFS  SNR {r['snr_db']:6.2f} dB" if "snr_db" in r else ""
    print(f"{c}: band {r['band_dbfs']:7.2f} dBFS (p10-p90 {r['spread_db']:.1f} dB)  peak {r['peak']:.3f}  "
          f"clip {r['clip']:.1e}{extra}")
