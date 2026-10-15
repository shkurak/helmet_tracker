#!/usr/bin/env python3
"""Conducted comparison of the Pluto's two receive chains, using its own TX1 or the HackRF as the source.

TX1 sends a DDS tone at LO + --offset, through a splitter into both chains (filter, limiter, RX port).
Both channels are captured at the same instant on the same clock, so the script reports the RX2-RX1 level difference
and also the RX2-RX1 phase difference (the phase is only meaningful between the two channels, not in absolute terms).
At every frequency it also captures once with TX1 turned down to -89.75 dB, to show spurs at the tone frequency.
TX1 is turned down again when the script ends.

  [TX1]-(M-M)->[splitter]=C=>[BPF1]-[LIM1]=>[RX1]
                         =D=>[BPF2]-[LIM2]=>[RX2]

Set the level with --txatt, not with external attenuators. On this board TX1 leaks into both RX channels about 45 dB
below its output at 5.5-6 GHz. With 40 dB of external attenuation the leak was as strong as the cabled tone and produced
fake notches and slopes. Without attenuators it sits about 40 dB below. To check, unplug the splitter input: what is left is the leak.

  python3 chain_compare.py --label "chains, C->RX1 D->RX2"
  python3 chain_compare.py --live --freqs 5800                 # one frequency, about 1 line/s

--source hackrf: the HackRF sends a CW carrier at F instead (amp always off, level with --txgain), and the Pluto's TX is
switched off completely (DDS at zero, both TX outputs at -89.75 dB, TX LO powered down). There is no board leak then,
but the HackRF's own radiation reaches the cables and the Pluto: with 2x 20 dB attenuators between the HackRF and the
splitter it was only 10-15 dB below the cabled tone and moved RX2-RX1 by up to 1.4 dB and 7 degrees. So the same rule
holds: no attenuators in the cable path, set the level with --txgain. The HackRF is not locked to the Pluto's clock
(about -15 ppm, so -90 kHz at 5.8 GHz), so the tone is searched within 0.2 MHz, and only the RX2-RX1 phase means
anything (as before). At 5.8 GHz the HackRF sometimes streams without radiating; it is restarted until the tone shows
(up to 4 times). Leak check: unplug at the splitter input and put 50 ohm on it; what is left is the radiation.

  [HackRF]-(barrel)-[splitter]=cable=>[RX1]
                              =cable=>[RX2]
  python3 chain_compare.py --source hackrf --txgain 27 --gain 50 --freqs 5500:6000:10 --label "..."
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
ap.add_argument("--freqs", default="5400:6000:50", help="MHz: list '5750,5800' or range 'start:stop:step'")
ap.add_argument("--offset", type=float, default=1.0, help="tone offset above the LO, MHz")
ap.add_argument("--fs", type=float, default=20, help="MS/s")
ap.add_argument("--gain", type=int, default=15, help="RX gain, both channels")
ap.add_argument("--source", choices=("pluto", "hackrf"), default="pluto",
                help="pluto: TX1 DDS tone at LO+offset; hackrf: HackRF CW at F, the Pluto's TX switched off")
ap.add_argument("--txatt", type=float, default=30, help="TX1 attenuation, dB (0 = full power, 89.75 = off)")
ap.add_argument("--txgain", type=int, default=47, help="HackRF TX VGA gain 0-47, amp always off (--source hackrf)")
ap.add_argument("--reps", type=int, default=5, help="105 ms captures per frequency")
ap.add_argument("--label", default="", help="note stored in the log, e.g. 'chains, C->RX1 D->RX2'")
ap.add_argument("--log", default="logs/chain_compare.jsonl")
ap.add_argument("--live", action="store_true", help="stay at the first frequency and print every capture")
args = ap.parse_args()
if args.source == "pluto" and args.txatt < 10:
    ap.error("--txatt below 10 dB is refused: with TX1 cabled straight to the splitter that could approach the RX input limit")

N = 1 << 21  # samples per buffer, both channels -> 105 ms at 20 MS/s
NF = 8192  # FFT size -> 2.44 kHz bins at 20 MS/s
WIN = np.blackman(NF)
LOBE = 4  # bins either side of the peak that hold the windowed tone
if ":" in args.freqs:
    a, b, s = (float(v) for v in args.freqs.split(":"))
    FREQS = list(np.arange(a, b + s / 2, s))
else:
    FREQS = [float(v) for v in args.freqs.split(",")]
if args.source == "hackrf" and min(FREQS) < 4000 and args.txgain > 30:
    ap.error("below 4 GHz the HackRF puts out up to a few dBm even with its amp off; straight into the splitter that is "
             "close to the Pluto's +2.5 dBm input limit. Use --txgain 30 or less.")


def attr(*a):
    return subprocess.run(["iio_attr", "-u", args.uri, *a], check=True, capture_output=True, text=True).stdout.strip()


def tx_level(att):
    attr("-o", "-c", "ad9361-phy", "voltage0", "hardwaregain", f"{-att:.2f}")


def configure(lo):
    attr("-c", "ad9361-phy", "altvoltage0", "frequency", str(int(lo)))  # RX LO
    attr("-c", "ad9361-phy", "voltage0", "sampling_frequency", str(int(args.fs * 1e6)))
    attr("-i", "-c", "ad9361-phy", "voltage0", "rf_bandwidth", str(int(args.fs * 1e6)))
    for ch in ("voltage0", "voltage1"):
        attr("-i", "-c", "ad9361-phy", ch, "gain_control_mode", "manual")
        attr("-i", "-c", "ad9361-phy", ch, "hardwaregain", str(args.gain))
    attr("-o", "-c", "ad9361-phy", "voltage1", "hardwaregain", "-89.75")  # TX2 off
    if args.source == "hackrf":
        tx_level(89.75)
        for k in range(8):
            attr("-c", "cf-ad9361-dds-core-lpc", f"altvoltage{k}", "scale", "0")
        attr("-c", "ad9361-phy", "altvoltage1", "powerdown", "1")  # TX LO off: the Pluto sends nothing
    else:
        attr("-c", "ad9361-phy", "altvoltage1", "powerdown", "0")
        attr("-c", "ad9361-phy", "altvoltage1", "frequency", str(int(lo)))  # TX LO
        attr("-o", "-c", "ad9361-phy", "voltage0", "rf_bandwidth", str(int(args.fs * 1e6)))
        tx_level(args.txatt)  # before the tone is switched on
        # DDS: TX1 I and Q tone 1 at the offset, 90 degrees apart, so one sideband; every other DDS tone at zero
        for k in range(8):
            attr("-c", "cf-ad9361-dds-core-lpc", f"altvoltage{k}", "scale", "0")
        for k, ph in ((0, 90000), (2, 0)):
            attr("-c", "cf-ad9361-dds-core-lpc", f"altvoltage{k}", "frequency", str(int(args.offset * 1e6)))
            attr("-c", "cf-ad9361-dds-core-lpc", f"altvoltage{k}", "phase", str(ph))
            attr("-c", "cf-ad9361-dds-core-lpc", f"altvoltage{k}", "scale", "0.5")
        attr("-c", "cf-ad9361-dds-core-lpc", "altvoltage0", "raw", "1")
    if abs(int(attr("-c", "ad9361-phy", "altvoltage0", "frequency")) - lo) > 1e3:
        raise RuntimeError("Pluto did not take the LO setting")


def capture():
    """Per-channel power spectra (Parseval-scaled, per bin), RX2*conj(RX1) cross-spectrum, clip fractions."""
    raw = subprocess.run(["iio_readdev", "-u", args.uri, "-b", str(N), "-s", str(N), "cf-ad9361-lpc",
                          "voltage0", "voltage1", "voltage2", "voltage3"],
                         check=True, capture_output=True, timeout=10).stdout
    d = np.frombuffer(raw, np.int16).reshape(-1, 4).astype(np.float32)
    X = []
    for k in (0, 2):
        x = (d[:, k] + 1j * d[:, k + 1]) / 2048
        x -= x.mean()
        X.append(np.fft.fftshift(np.fft.fft(x[: len(x) // NF * NF].reshape(-1, NF) * WIN, axis=1), axes=1))
    norm = NF * np.sum(WIN ** 2)
    p1, p2 = (np.mean(np.abs(v) ** 2, axis=0) / norm for v in X)
    cross = np.mean(X[1] * np.conj(X[0]), axis=0) / norm
    clip = [(np.abs(d[:, k:k + 2]) >= 2047).any(1).mean() for k in (0, 2)]
    return p1, p2, cross, clip


def tone(p, i):
    """Tone power (dBFS) in the main lobe around bin i, noise-corrected, and its SNR over the noise in the lobe."""
    f = np.arange(NF)
    near = (np.abs(f - i) > 3 * LOBE) & (np.abs(f - i) < 100)
    noise = np.median(p[near])
    lobe = p[i - LOBE:i + LOBE + 1].sum() - (2 * LOBE + 1) * noise
    return 10 * np.log10(max(lobe, 1e-15)), 10 * np.log10(max(lobe / ((2 * LOBE + 1) * noise), 1e-6))


bins = (np.arange(NF) - NF / 2) * args.fs / NF  # MHz
if args.source == "hackrf":
    win = np.abs(bins - args.offset) < 0.2  # HackRF clock offset
else:
    # the tone sits at +offset; look at -offset too in case the DDS sideband comes out the other way round
    win = (np.abs(np.abs(bins) - args.offset) < 0.02)
os.makedirs(os.path.dirname(args.log) or ".", exist_ok=True)


def peak(p1, p2):
    ps = p1 / np.median(p1) + p2 / np.median(p2)
    return int(np.flatnonzero(win)[np.argmax(ps[win])])


def seen(p1, p2):
    """True if a tone stands 15 dB over the median bin in either channel."""
    return max(np.max(p[win]) / np.median(p) for p in (p1, p2)) > 30


hackrf = None


def source_on(F):
    """Switch the tone on at F MHz. The HackRF is restarted until the tone shows; returns False if it never did."""
    global hackrf
    if args.source == "pluto":
        tx_level(args.txatt)
        return True
    for attempt in range(4):
        hackrf = subprocess.Popen(["hackrf_transfer", "-c", "127", "-f", str(int(F * 1e6)), "-s", "10000000", "-a", "0",
                                   "-x", str(args.txgain)], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        time.sleep(1.0)
        if hackrf.poll() is not None:
            raise RuntimeError("hackrf_transfer exited: " + hackrf.stderr.read()[-300:])
        for _ in range(6):
            if seen(*capture()[:2]):
                if attempt:
                    print(f"  ({F:.1f} MHz: tone appeared after {attempt} HackRF restart(s))")
                return True
        if attempt < 3:
            source_off()
    return False  # the HackRF is left running: the tone may just be weak (leak check)


def source_off():
    global hackrf
    if args.source == "pluto":
        tx_level(89.75)
    elif hackrf is not None:
        hackrf.send_signal(signal.SIGINT)
        try:
            hackrf.wait(5)
        except subprocess.TimeoutExpired:
            hackrf.kill()
            hackrf.wait()
        hackrf = None
        time.sleep(0.3)


diffs, phases = [], []
if args.source == "hackrf":
    print(f"RX gain {args.gain} dB both channels, HackRF CW at F (TX gain {args.txgain}, amp off), Pluto LO at "
          f"F-{args.offset} MHz, Pluto TX off. {args.label}")
else:
    print(f"RX gain {args.gain} dB both channels, TX1 attenuation {args.txatt} dB, tone at LO+{args.offset} MHz. {args.label}")
try:
    if args.live:
        F = FREQS[0]
        lo = (F - args.offset) * 1e6
        configure(lo)
        if not source_on(F):
            print("  (no tone yet; carrying on)")
        miss = 0
        print("time      RX1 dBFS  RX2 dBFS  RX2-RX1  phase deg")
        while True:
            if abs(int(attr("-c", "ad9361-phy", "altvoltage0", "frequency")) - lo) > 1e3:
                print("  (Pluto lost its settings, probably rebooted: re-applying)")
                configure(lo)
            try:
                p1, p2, cross, clip = capture()
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
                print("  (Pluto not answering, retrying)")
                continue
            if args.source == "hackrf" and not seen(p1, p2):
                miss += 1
                print(f"{datetime.datetime.now():%H:%M:%S}  no tone")
                if miss >= 5:
                    print("  (restarting the HackRF)")
                    source_off()
                    source_on(F)
                    miss = 0
                continue
            miss = 0
            i = peak(p1, p2)
            t1, t2 = tone(p1, i)[0], tone(p2, i)[0]
            ph = np.degrees(np.angle(cross[i]))
            diffs.append(t2 - t1)
            phases.append(np.exp(1j * np.radians(ph)))
            flag = "  CLIP" if max(clip) > 0 else ""
            print(f"{datetime.datetime.now():%H:%M:%S}  {t1:8.1f}  {t2:8.1f}  {t2 - t1:+6.2f}  {ph:+7.1f}{flag}", flush=True)
    print("  F MHz  |  RX1 dBFS  SNR   off  |  RX2 dBFS  SNR   off  | RX2-RX1 spread | phase spread | clip1 clip2")
    rows = []
    for F in FREQS:
        configure((F - args.offset) * 1e6)
        capture()  # let the LO and calibration settle
        found = source_on(F)
        caps = [capture() for _ in range(args.reps)]
        source_off()
        off = capture()
        if not found:
            print(f"{F:7.1f}  | no tone after 4 HackRF restarts, the row below is noise")
        i = peak(np.mean([c[0] for c in caps], 0), np.mean([c[1] for c in caps], 0))
        t1, t2 = (np.array([tone(c[ch], i)[0] for c in caps]) for ch in (0, 1))
        s1, s2 = (np.median([tone(c[ch], i)[1] for c in caps]) for ch in (0, 1))
        ph = np.angle([c[2][i] for c in caps])
        phm = np.angle(np.mean(np.exp(1j * ph)))
        row = {"time": datetime.datetime.now().isoformat(timespec="seconds"), "label": args.label, "f_mhz": F,
               "gain": args.gain, "source": args.source, "tone_mhz": round(float(bins[i]), 4),
               "rx1_dbfs": round(float(np.median(t1)), 2), "rx2_dbfs": round(float(np.median(t2)), 2),
               "rx1_snr": round(float(s1), 1), "rx2_snr": round(float(s2), 1),
               "rx1_off_snr": round(float(tone(off[0], i)[1]), 1), "rx2_off_snr": round(float(tone(off[1], i)[1]), 1),
               "diff_db": round(float(np.median(t2 - t1)), 2), "diff_spread": round(float(np.ptp(t2 - t1)), 2),
               "phase_deg": round(float(np.degrees(phm)), 1),
               "phase_spread": round(float(np.degrees(np.ptp(np.angle(np.exp(1j * (ph - phm)))))), 1),
               "rx1_clip": round(float(max(c[3][0] for c in caps)) * 100, 3),
               "rx2_clip": round(float(max(c[3][1] for c in caps)) * 100, 3)}
        if args.source == "hackrf":
            row.update(txgain=args.txgain, found=found)
        else:
            row["txatt"] = args.txatt
        rows.append(row)
        with open(args.log, "a") as fh:
            fh.write(json.dumps(row) + "\n")
        flag = "  CLIP" if max(row["rx1_clip"], row["rx2_clip"]) > 0 else ""
        flag += "  (tone at -offset)" if bins[i] < 0 else ""
        print(f"{F:7.1f}  | {row['rx1_dbfs']:7.1f} {row['rx1_snr']:5.1f} {row['rx1_off_snr']:5.1f}  | "
              f"{row['rx2_dbfs']:7.1f} {row['rx2_snr']:5.1f} {row['rx2_off_snr']:5.1f}  | {row['diff_db']:+6.2f} "
              f"{row['diff_spread']:5.2f} | {row['phase_deg']:+6.1f} {row['phase_spread']:5.1f} | "
              f"{row['rx1_clip']:5.2f} {row['rx2_clip']:5.2f}{flag}", flush=True)
    if len(rows) > 1:
        d = [r["diff_db"] for r in rows]
        print(f"RX2-RX1 over {len(rows)} frequencies: median {np.median(d):+.2f} dB, range {min(d):+.2f} to {max(d):+.2f}")
except KeyboardInterrupt:
    if diffs:
        print(f"\nRX2-RX1 over {len(diffs)} captures: median {np.median(diffs):+.2f} dB, "
              f"p10 {np.percentile(diffs, 10):+.2f}, p90 {np.percentile(diffs, 90):+.2f}, "
              f"phase {np.degrees(np.angle(np.mean(phases))):+.1f} deg")
finally:
    if args.source == "hackrf":
        source_off()
    else:
        try:
            tx_level(89.75)
            print("TX1 turned down to -89.75 dB")
        except subprocess.CalledProcessError:
            print("could not turn TX1 down (Pluto not answering)")
