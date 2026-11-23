#!/usr/bin/env python3
"""Compare the two Pluto receive antennas on a HackRF CW tone, both channels captured at the same instant.

For each frequency the HackRF sends a CW carrier at F, the Pluto LO sits --offset MHz below it, and the tone power is
measured in both RX channels (same manual gain), then again with the HackRF off. The RX2-RX1 difference is the
antenna difference plus the small chain mismatch; swap the antennas between the chains and run again to cancel that.

  python3 bench/antenna_compare.py --freqs 5650:5950:25 --label "trim=RX1 patch=RX2"
  python3 bench/antenna_compare.py --live --freqs 5800               # about 1 line/s at one frequency, while moving an antenna

At 1 m on the table with no LNA, Pluto gain 60 and HackRF TX gain 47 put the tone 15-30 dB over the noise.
"""
import argparse
import datetime
import json
import os
import signal
import subprocess
import time

import numpy as np

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--uri", default="ip:192.168.2.1")
ap.add_argument("--freqs", default="5800", help="MHz: list '5750,5800' or range 'start:stop:step'")
ap.add_argument("--offset", type=float, default=1.0, help="tone offset above the Pluto LO, MHz")
ap.add_argument("--fs", type=float, default=20, help="Pluto MS/s")
ap.add_argument("--gain", type=int, default=60, help="Pluto RX gain, both channels")
ap.add_argument("--txgain", type=int, default=47, help="HackRF TX VGA gain 0-47 (amp always off)")
ap.add_argument("--reps", type=int, default=5, help="105 ms captures per frequency with TX on")
ap.add_argument("--label", default="", help="note stored in the log, e.g. 'trim=RX1 patch=RX2'")
ap.add_argument("--log", default="logs/antenna_compare.jsonl")
ap.add_argument("--live", action="store_true", help="keep the HackRF on at the first frequency and print every capture")
args = ap.parse_args()

N = 1 << 21  # samples per buffer, both channels -> 105 ms at 20 MS/s
NF = 8192  # FFT size -> 2.44 kHz bins at 20 MS/s
WIN = np.blackman(NF)
LOBE = 4  # bins either side of the peak that hold the windowed tone
SEARCH = 0.2  # MHz either side of the expected tone (HackRF/Pluto clock offset)
if ":" in args.freqs:
    a, b, s = (float(v) for v in args.freqs.split(":"))
    FREQS = list(np.arange(a, b + s / 2, s))
else:
    FREQS = [float(v) for v in args.freqs.split(",")]


def attr(*a):
    return subprocess.run(["iio_attr", "-u", args.uri, *a], check=True, capture_output=True, text=True).stdout.strip()


def configure(lo):
    attr("-c", "ad9361-phy", "altvoltage0", "frequency", str(int(lo)))
    attr("-c", "ad9361-phy", "voltage0", "sampling_frequency", str(int(args.fs * 1e6)))
    attr("-i", "-c", "ad9361-phy", "voltage0", "rf_bandwidth", str(int(args.fs * 1e6)))
    for ch in ("voltage0", "voltage1"):
        attr("-i", "-c", "ad9361-phy", ch, "gain_control_mode", "manual")
        attr("-i", "-c", "ad9361-phy", ch, "hardwaregain", str(args.gain))
    if abs(int(attr("-c", "ad9361-phy", "altvoltage0", "frequency")) - lo) > 1e3:
        raise RuntimeError("Pluto did not take the LO setting")


def capture():
    """Returns per-channel power spectra (dBFS per bin, Parseval-scaled) and clip fraction."""
    raw = subprocess.run(["iio_readdev", "-u", args.uri, "-b", str(N), "-s", str(N), "cf-ad9361-lpc",
                          "voltage0", "voltage1", "voltage2", "voltage3"],
                         check=True, capture_output=True, timeout=10).stdout
    d = np.frombuffer(raw, np.int16).reshape(-1, 4).astype(np.float32)
    out = []
    for k in (0, 2):
        x = (d[:, k] + 1j * d[:, k + 1]) / 2048
        x -= x.mean()
        seg = x[: len(x) // NF * NF].reshape(-1, NF) * WIN
        p = np.fft.fftshift(np.mean(np.abs(np.fft.fft(seg, axis=1)) ** 2, axis=0)) / (NF * np.sum(WIN ** 2))
        out.append(p)
    clip = [(np.abs(d[:, k:k + 2]) >= 2047).any(1).mean() for k in (0, 2)]
    return out, clip


def tone(p, i):
    """Tone power (dBFS) in the main lobe around bin i, noise-corrected, and the noise level per bin."""
    f = np.arange(NF)
    near = (np.abs(f - i) > 3 * LOBE) & (np.abs(f - i) < 100)
    noise = np.median(p[near])
    lobe = p[i - LOBE:i + LOBE + 1].sum() - (2 * LOBE + 1) * noise
    return 10 * np.log10(max(lobe, 1e-15)), 10 * np.log10(noise), 10 * np.log10(max(lobe / ((2 * LOBE + 1) * noise), 1e-6))


def hackrf_on(fhz):
    p = subprocess.Popen(["hackrf_transfer", "-c", "127", "-f", str(int(fhz)), "-s", "10000000", "-a", "0",
                          "-x", str(args.txgain)], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    time.sleep(1.0)
    if p.poll() is not None:
        raise RuntimeError("hackrf_transfer exited: " + p.stderr.read()[-300:])
    return p


def hackrf_off(p):
    p.send_signal(signal.SIGINT)
    try:
        p.wait(5)
    except subprocess.TimeoutExpired:
        p.kill()
        p.wait()
    time.sleep(0.3)


bins = (np.arange(NF) - NF / 2) * args.fs / NF  # MHz
win = np.abs(bins - args.offset) < SEARCH
os.makedirs(os.path.dirname(args.log) or ".", exist_ok=True)

if args.live:
    F = FREQS[0]
    configure((F - args.offset) * 1e6)
    print(f"live at {F:.1f} MHz, Pluto gain {args.gain}, HackRF TX gain {args.txgain}. Ctrl-C to stop.")
    print("time      RX1 dBFS  RX2 dBFS  RX2-RX1   (bar: RX2-RX1 from -20 to +20 dB, | = 0)")
    tx, miss, diffs = hackrf_on(F * 1e6), 0, []
    try:
        while True:
            if abs(int(attr("-c", "ad9361-phy", "altvoltage0", "frequency")) - (F - args.offset) * 1e6) > 1e3:
                print("  (Pluto lost its settings, probably rebooted: re-applying)")
                configure((F - args.offset) * 1e6)
            try:
                (p1, p2), clip = capture()
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
                print("  (Pluto not answering, retrying)")
                continue
            ps = p1 / np.median(p1) + p2 / np.median(p2)
            i = int(np.flatnonzero(win)[np.argmax(ps[win])])
            if max(p1[i] / np.median(p1), p2[i] / np.median(p2)) < 30:
                miss += 1
                print(f"{datetime.datetime.now():%H:%M:%S}  no tone")
                if miss >= 5:
                    print("  (restarting the HackRF)")
                    hackrf_off(tx)
                    tx, miss = hackrf_on(F * 1e6), 0
                continue
            miss = 0
            t1, t2 = tone(p1, i)[0], tone(p2, i)[0]
            diffs.append(t2 - t1)
            n = int(np.clip((t2 - t1 + 20) / 40, 0, 1) * 40)
            bar = "".join("#" if k < n else (" " if k != 20 else "|") for k in range(41))
            flag = "  CLIP" if max(clip) > 0 else ""
            print(f"{datetime.datetime.now():%H:%M:%S}  {t1:8.1f}  {t2:8.1f}  {t2 - t1:+6.1f}   [{bar}]{flag}", flush=True)
    except KeyboardInterrupt:
        if diffs:
            print(f"\nRX2-RX1 over {len(diffs)} captures: median {np.median(diffs):+.1f} dB, "
                  f"p10 {np.percentile(diffs, 10):+.1f}, p90 {np.percentile(diffs, 90):+.1f}")
    finally:
        hackrf_off(tx)
    raise SystemExit
print(f"Pluto gain {args.gain} dB both RX, HackRF TX gain {args.txgain} (amp off), tone at LO+{args.offset} MHz, "
      f"{args.reps}x105 ms per frequency. {args.label}")
print("  F MHz  |  RX1 tone  SNR   off  |  RX2 tone  SNR   off  | RX2-RX1  spread | clip1 clip2  dF kHz")
rows = []
for F in FREQS:
    lo = (F - args.offset) * 1e6
    configure(lo)
    # at 5.8 GHz the HackRF sometimes streams without radiating the tone (PLL not locked?): restart it until it shows
    for attempt in range(4):
        tx = hackrf_on(F * 1e6)
        try:
            for _ in range(6):
                pk = max(np.max(p[win]) / np.median(p) for p in capture()[0])
                if pk > 30:
                    break
            if pk > 30 or attempt == 3:
                caps = [capture() for _ in range(args.reps)]
                break
        finally:
            hackrf_off(tx)
    if pk <= 30:
        print(f"{F:7.1f}  | no tone after 4 HackRF restarts, the row below is noise")
    elif attempt:
        print(f"{F:7.1f}  | tone appeared after {attempt} HackRF restart(s)")
    off, _ = capture()
    psum = np.mean([c[0][0] / np.median(c[0][0]) + c[0][1] / np.median(c[0][1]) for c in caps], axis=0)
    i = int(np.flatnonzero(win)[np.argmax(psum[win])])
    r = [[tone(c[0][ch], i) for c in caps] for ch in (0, 1)]
    t1, t2 = (np.array([v[0] for v in r[ch]]) for ch in (0, 1))
    diff = t2 - t1
    row = {"time": datetime.datetime.now().isoformat(timespec="seconds"), "label": args.label, "f_mhz": F,
           "gain": args.gain, "txgain": args.txgain, "df_khz": round((bins[i] - args.offset) * 1e3, 1)}
    for ch, t in ((1, t1), (2, t2)):
        row[f"rx{ch}_dbfs"] = round(float(np.median(t)), 2)
        row[f"rx{ch}_snr"] = round(float(np.median([v[2] for v in r[ch - 1]])), 1)
        row[f"rx{ch}_noise"] = round(float(np.median([v[1] for v in r[ch - 1]])), 1)
        row[f"rx{ch}_off_snr"] = round(float(tone(off[ch - 1], i)[2]), 1)
        row[f"rx{ch}_clip"] = round(float(np.max([c[1][ch - 1] for c in caps])) * 100, 3)
    row["diff_db"] = round(float(np.median(diff)), 2)
    row["diff_spread"] = round(float(np.ptp(diff)), 2)
    rows.append(row)
    with open(args.log, "a") as fh:
        fh.write(json.dumps(row) + "\n")
    flag = "  CLIP" if max(row["rx1_clip"], row["rx2_clip"]) > 0 else ""
    print(f"{F:7.1f}  | {row['rx1_dbfs']:7.1f} {row['rx1_snr']:5.1f} {row['rx1_off_snr']:5.1f}  | "
          f"{row['rx2_dbfs']:7.1f} {row['rx2_snr']:5.1f} {row['rx2_off_snr']:5.1f}  | {row['diff_db']:+6.1f}  "
          f"{row['diff_spread']:5.1f}   | {row['rx1_clip']:5.2f} {row['rx2_clip']:5.2f}  {row['df_khz']:+6.1f}{flag}",
          flush=True)
if len(rows) > 1:
    d = [r["diff_db"] for r in rows]
    print(f"RX2-RX1 over {len(rows)} frequencies: median {np.median(d):+.1f} dB, range {min(d):+.1f} to {max(d):+.1f}")
