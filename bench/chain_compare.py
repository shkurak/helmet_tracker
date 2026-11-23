#!/usr/bin/env python3
"""Conducted comparison of the Pluto's two receive chains, using its own TX1 or the HackRF as the source.

TX1 sends a DDS tone at LO + --offset, through a splitter into both chains (filter, limiter, RX port).
Both channels are captured at the same instant on the same clock, so the script reports the RX2-RX1 level difference
and also the RX2-RX1 phase difference (the phase is only meaningful between the two channels, not in absolute terms).
At every frequency it also captures once with the source off (TX1 at -89.75 dB, or the HackRF carrier moved 50 MHz away),
to show spurs at the tone frequency. TX1 is turned down again when the script ends.

  [TX1]-(M-M)->[splitter]=C=>[BPF1]-[LIM1]=>[RX1]
                         =D=>[BPF2]-[LIM2]=>[RX2]

Set the level with --txatt, not with external attenuators. On this board TX1 leaks into both RX channels about 45 dB
below its output at 5.5-6 GHz. With 40 dB of external attenuation the leak was as strong as the cabled tone and produced
fake notches and slopes. Without attenuators it sits about 40 dB below. To check, unplug the splitter input: what is left is the leak.

  python3 bench/chain_compare.py --label "chains, C->RX1 D->RX2"
  python3 bench/chain_compare.py --live --freqs 5800                 # one frequency, about 1 line/s

--source hackrf: the HackRF sends a CW carrier at F instead (amp off, level with --txgain), and the Pluto's TX is
switched off completely (DDS at zero, both TX outputs at -89.75 dB, TX LO powered down). There is no board leak then,
but the HackRF's own radiation reaches the cables and the Pluto: with 2x 20 dB attenuators between the HackRF and the
splitter it was only 10-15 dB below the cabled tone and moved RX2-RX1 by up to 1.4 dB and 7 degrees. So the same rule
holds: no attenuators in the cable path, set the level with --txgain. The HackRF is not locked to the Pluto's clock
(about -15 ppm, so -90 kHz at 5.8 GHz), so the tone is searched within 0.2 MHz, and only the RX2-RX1 phase means
anything (as before). The HackRF is driven through libhackrf (hackrf_cw.py): it keeps streaming and only retunes,
and its own LO sits 250 kHz away from the tone, so a stalled HackRF shows as "no tone" instead of a weak one. If the
tone does not show, the HackRF is retuned, then restarted (up to 4 tries).
Each point takes --reps captures of 3 ms (--samples 65536). The noise of the RX2/RX1 ratio is read from its scatter
between the 8192-sample blocks of each capture: if one capture is noisier than 0.02 dB / 0.2 deg (a weak tone, e.g.
a filter skirt), the point is taken again with 4x longer captures ("weak, long captures"). If the captures disagree by
more than 6x their noise (a touched cable, a glitch), the set is retaken up to twice; if it still disagrees the row is
flagged UNSTABLE ("unstable": true in the log) and part_solve.py skips it. The log also keeps noise_db / noise_deg,
the expected 1-sigma of each row. A 51-point sweep takes ~25 s with strong tones, ~65 s if every point is weak.
Leak check: unplug at the splitter input and put 50 ohm on it; what is left is the radiation.

  [HackRF]-(barrel)-[splitter]=cable=>[RX1]
                              =cable=>[RX2]
  python3 bench/chain_compare.py --source hackrf --txgain 27 --gain 50 --freqs 5500:6000:10 --label "..."

--lo (HackRF only): the Pluto stays tuned to --lo and the HackRF tone steps through --offsets around it, so the tone
crosses the receiver's baseband instead of the RF band. A normal sweep always puts the tone at LO + 1 MHz, so it sees
the RF parts at every frequency but the two channels' analog baseband filters only at +1 MHz. A 20 MHz wide signal
uses the whole baseband, and filter differences between the channels show up towards its edges. Divide by a normal
sweep at the same tone frequencies (same wiring) to get the baseband part alone. Offsets within 0.3 MHz of 0 (DC is
removed) are skipped. --rfbw sets the analog bandwidth (default --fs); use what the receiving software will use.
  python3 bench/chain_compare.py --source hackrf --txgain 27 --gain 50 --lo 5819.5 --offsets=-9:9:1 --label "..."

--txgains (level mode, HackRF only, one frequency): the Pluto and the HackRF stay at --freqs, and the HackRF level steps
through --txgains with its amp off, then through --amp-txgains with the amp on (+8...14 dB at 5.8 GHz; the overlap shows
how much). Made for testing a limiter: the LNA between the HackRF and the splitter, the limiter on one path, a 20 dB
attenuator in front of each RX port. The plain path is the reference for the limiter's input level, and
`part_solve.py level` turns the run into the limiter's compression and phase change against its input.
  [HackRF]-(D)-[LNA]-(B)-[splitter]=cable A=>[limiter A]-(C)-[20 dB]=>[RX1]
                                   =cable B=>[20 dB]=>[RX2]
  python3 bench/chain_compare.py --source hackrf --freqs 5820 --gain 10 --txgains 25:47:1 --amp-txgains 27:47:1 --label "..."
Safety. The Pluto's RX limit is +2.5 dBm. The HackRF gives at most 0 dBm at 4-6 GHz (FAQ: -10...0 dBm, amp on), so
only the LNA can push an RX port over the limit, and only if an attenuator is missing: with both in place an RX port
gets at most the LNA's saturated output - 24 dB, under -2 dBm even for a +22 dBm LNA. The run guards that:
- The first step must be amp off, TX gain <= 25: harmless even with no attenuators (<= about -10 dBm at an RX port).
- Wiring check there, at RX gain 50 (where the bare chains were measured: HackRF -> splitter -> cables -> RX read
  -25 dBFS at TX gain 27, 5820 MHz), so the gain table plays no part. Both channels must read the bare level -12/+8 dB
  (+ --expect; LNA +20 with attenuators -20 makes 0): a missing attenuator shows as +20 dB (as +8 even if the LNA
  only gave 8 dB). The two channels must agree within 8 dB: one missing attenuator shows as a 20 dB difference
  whatever the HackRF's level or the LNA's gain. Too weak by 12 dB means the LNA is off (its powerbank switches off
  at low load) or gives under 8 dB (then measure it and set --expect). Any of these stops the run. The same tone is
  then read at --gain, and what the gain table loses against the nominal change is added to the cap below.
- Steps may raise the level by at most 2 dB (the amp counted as +14 dB), checked before anything is sent.
- After every step: a channel that rises more than 5 dB beyond the step (a joint or attenuator came loose), or a tone
  that vanished (the level above it would be unchecked), stops the run; so does one that falls more than 10 dB beyond
  the step (the LNA switched off: its powerbank cuts out at low load, the data would be useless). A channel at an estimated RX input of 0 dBm,
  on a deliberately pessimistic scale (C_SAFE: as if the HackRF gave -10 dBm at TX gain 47 with the amp OFF, about 8 dB
  more than expected; plus the measured gain-table loss), ends the stepping, as does clipping. The cap trusts the
  Pluto's reading; it is the last line behind the wiring check, for the case of both attenuators missing.
- SIGINT, SIGTERM and SIGHUP close the HackRF with its amp off; the amp is never on outside --amp-txgains steps.
  A killed process (kill -9, a crash, a pulled cable) can leave the HackRF sending: unplug its USB before touching
  the wiring after any run that did not end with "HackRF closed, amp off".
At the end the last step and a low one (the strongest at least 10 dB below the top) are taken again with --check-gain
dB less RX gain: if the Pluto itself stays linear at the top, RX2/RX1 changes the same at both.
--open-path 1 (or 2): leak check, the same run with that path unscrewed at the limiter's input on purpose. The wiring
check then requires the other channel at the bare level and the open one at least 15 dB below it; whatever the open
channel still shows at each step is radiation (`part_solve.py level --leak`).
"""
import argparse
import datetime
import json
import os
import signal
import subprocess
import time

import numpy as np

from hackrf_cw import HackRFCW

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--uri", default="ip:192.168.2.1")
ap.add_argument("--freqs", default="5400:6000:50", help="MHz: list '5750,5800' or range 'start:stop:step'")
ap.add_argument("--offset", type=float, default=1.0, help="tone offset above the LO, MHz")
ap.add_argument("--fs", type=float, default=20, help="MS/s")
ap.add_argument("--rfbw", type=float, help="analog RF bandwidth, MHz (default: --fs)")
ap.add_argument("--lo", type=float, help="MHz: keep the Pluto here and step the HackRF tone through --offsets")
ap.add_argument("--offsets", default="-9:9:1", help="MHz from --lo: list or range, as --freqs; write --offsets=-9:9:1 (with =) for negative values")
ap.add_argument("--gain", type=int, default=15, help="RX gain, both channels")
ap.add_argument("--source", choices=("pluto", "hackrf"), default="pluto",
                help="pluto: TX1 DDS tone at LO+offset; hackrf: HackRF CW at F, the Pluto's TX switched off")
ap.add_argument("--txatt", type=float, default=30, help="TX1 attenuation, dB (0 = full power, 89.75 = off)")
ap.add_argument("--txgain", type=int, default=27, help="HackRF TX VGA gain 0-47 (--source hackrf), amp off")
ap.add_argument("--txgains", help="level mode: HackRF TX gains to step through at one frequency, amp off, e.g. 25:47:1")
ap.add_argument("--amp-txgains", help="level mode: then these TX gains with the amp on, e.g. 27:47:1")
ap.add_argument("--expect", type=float, default=0,
                help="dB the parts in front of the RX ports add relative to the bare chains, for the wiring check "
                     "(LNA +20 with 20 dB attenuators: 0)")
ap.add_argument("--open-path", type=int, choices=(1, 2),
                help="level mode: leak check with this path unscrewed at the limiter's input on purpose")
ap.add_argument("--check-gain", type=int, default=10,
                help="level mode: repeat the last step and a low one with this many dB less RX gain (0: skip)")
ap.add_argument("--reps", type=int, default=5, help="captures per frequency")
ap.add_argument("--samples", type=int, default=1 << 16, help="samples per capture and channel (65536 = 3.3 ms at 20 MS/s)")
ap.add_argument("--label", default="", help="note stored in the log, e.g. 'chains, C->RX1 D->RX2'")
ap.add_argument("--log", default="logs/chain_compare.jsonl")
ap.add_argument("--live", action="store_true", help="stay at the first frequency and print every capture")
args = ap.parse_args()


def _stop(signum, frame):
    raise SystemExit(f"stopped by signal {signum}")  # runs the finally below: HackRF closed, amp off


signal.signal(signal.SIGTERM, _stop)
signal.signal(signal.SIGHUP, _stop)
if args.lo is not None and (args.source != "hackrf" or args.live):
    ap.error("--lo needs --source hackrf and no --live")
LEVEL = args.txgains is not None
if LEVEL and (args.source != "hackrf" or args.live or args.lo is not None):
    ap.error("--txgains needs --source hackrf and no --live / --lo")
if args.amp_txgains and not LEVEL:
    ap.error("--amp-txgains needs --txgains")
if args.open_path and not LEVEL:
    ap.error("--open-path needs --txgains")
if LEVEL and not -10 <= args.gain - args.check_gain:
    ap.error("--gain minus --check-gain must stay at or above -10 (the Pluto's lowest RX gain at 5.8 GHz)")
if args.source == "pluto" and args.txatt < 10:
    ap.error("--txatt below 10 dB is refused: with TX1 cabled straight to the splitter that could approach the RX input limit")

NF = 8192  # FFT size -> 2.44 kHz bins at 20 MS/s
N = max(args.samples // NF, 1) * NF  # samples per capture, both channels
N_LONG = 4 * N  # for weak tones (see weak()): the Pluto's own noise no longer cancels, so average 4x longer
WIN = np.blackman(NF)
LOBE = 4  # bins either side of the peak that hold the windowed tone


AMP_NOM = 14  # dB the amp is credited with when step sizes are checked (it gives about 8-14 dB at 5.8 GHz)


def nominal(g, amp):
    return g + (AMP_NOM if amp else 0)


def mhz_list(text):
    if ":" in text:
        a, b, s = (float(v) for v in text.split(":"))
        return [round(float(v), 6) for v in np.arange(a, b + s / 2, s)]
    return [float(v) for v in text.split(",")]


if args.lo is None:
    FREQS = mhz_list(args.freqs)
    OFFS = [args.offset] * len(FREQS)  # tone offset from the Pluto LO at each point
else:
    OFFS = [o for o in mhz_list(args.offsets) if abs(o) >= 0.3]
    if not OFFS or max(abs(o) for o in OFFS) > args.fs / 2 - 0.5:
        ap.error(f"--offsets must lie within +-{args.fs / 2 - 0.5:g} MHz at --fs {args.fs:g}")
    FREQS = [args.lo + o for o in OFFS]
STEPS = []  # level mode: (TX gain, amp) in order
if LEVEL:
    raw = [(g, False) for g in mhz_list(args.txgains)] + \
          [(g, True) for g in (mhz_list(args.amp_txgains) if args.amp_txgains else [])]
    if len(FREQS) != 1 or any(not 0 <= g <= 47 or g != int(g) for g, _ in raw):
        ap.error("level mode needs one frequency in --freqs and whole TX gains 0-47")
    STEPS = [(int(g), amp) for g, amp in raw]
    if not 5500 <= FREQS[0] <= 6000:
        ap.error("level mode runs at 5500-6000 MHz, where the bare-chain level for the wiring check was measured")
    if STEPS[0][1] or STEPS[0][0] > 25:
        ap.error("the first step must have the amp off and TX gain 25 or less: the wiring check runs there, at a level "
                 "that is harmless even if an attenuator is missing")
    top = nominal(*STEPS[0])
    for g, amp in STEPS[1:]:
        if nominal(g, amp) > top + 2:
            ap.error(f"step {g}{' amp' if amp else ''} raises the level by more than 2 dB over the steps before it "
                     f"(the amp counts as +{AMP_NOM} dB); every level must be checked before the next one")
        top = max(top, nominal(g, amp))
if args.source == "hackrf" and min(FREQS) < 4000 and max([g for g, _ in STEPS] if LEVEL else [args.txgain]) > 30:
    ap.error("below 4 GHz the HackRF puts out up to a few dBm even with its amp off; straight into the splitter that is "
             "close to the Pluto's +2.5 dBm input limit. Use --txgain 30 or less.")
if args.source == "hackrf" and min(FREQS) < 4000 and args.amp_txgains:
    ap.error("below 4 GHz the amp gives up to +15 dBm: refused")


def attr(*a):
    return subprocess.run(["iio_attr", "-u", args.uri, *a], check=True, capture_output=True, text=True).stdout.strip()


def tx_level(att):
    attr("-o", "-c", "ad9361-phy", "voltage0", "hardwaregain", f"{-att:.2f}")


def configure(lo):
    attr("-c", "ad9361-phy", "altvoltage0", "frequency", str(int(lo)))  # RX LO
    attr("-c", "ad9361-phy", "voltage0", "sampling_frequency", str(int(args.fs * 1e6)))
    attr("-i", "-c", "ad9361-phy", "voltage0", "rf_bandwidth", str(int((args.rfbw or args.fs) * 1e6)))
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


def set_lo(lo):
    """Retune only (the rest of configure() stays set). If the LO does not read back, the Pluto has probably
    rebooted and lost every setting, so everything is applied again."""
    attr("-c", "ad9361-phy", "altvoltage0", "frequency", str(int(lo)))
    if args.source == "pluto":
        attr("-c", "ad9361-phy", "altvoltage1", "frequency", str(int(lo)))
    if abs(int(attr("-c", "ad9361-phy", "altvoltage0", "frequency")) - lo) > 1e3:
        print("  (Pluto lost its settings, probably rebooted: re-applying)")
        configure(lo)


def capture(n=None):
    """Per-channel power spectra (Parseval-scaled, per bin), RX2*conj(RX1) cross-spectrum, clip fractions, and the
    per-block spectra of both channels inside the tone search window (for the noise of the RX2/RX1 ratio)."""
    n = n or N
    raw = subprocess.run(["iio_readdev", "-u", args.uri, "-b", str(n), "-s", str(n), "cf-ad9361-lpc",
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
    return p1, p2, cross, clip, (X[0][:, win], X[1][:, win])


def tone(p, i):
    """Tone power (dBFS) in the main lobe around bin i, noise-corrected, its SNR over the noise in the lobe, and that
    noise (dBFS)."""
    f = np.arange(NF)
    near = (np.abs(f - i) > 3 * LOBE) & (np.abs(f - i) < 100)
    noise = np.median(p[near])
    lobe = p[i - LOBE:i + LOBE + 1].sum() - (2 * LOBE + 1) * noise
    return (10 * np.log10(max(lobe, 1e-15)), 10 * np.log10(max(lobe / ((2 * LOBE + 1) * noise), 1e-6)),
            10 * np.log10((2 * LOBE + 1) * noise))


bins = (np.arange(NF) - NF / 2) * args.fs / NF  # MHz


def window(off):
    """Bins where the tone is searched, for a tone at LO + off MHz."""
    if args.source == "hackrf":
        return np.abs(bins - off) < 0.2  # HackRF clock offset
    # the tone sits at +offset; look at -offset too in case the DDS sideband comes out the other way round
    return np.abs(np.abs(bins) - off) < 0.02


win = window(OFFS[0])
os.makedirs(os.path.dirname(args.log) or ".", exist_ok=True)


def peak(p1, p2):
    ps = p1 / np.median(p1) + p2 / np.median(p2)
    return int(np.flatnonzero(win)[np.argmax(ps[win])])


def seen(p1, p2):
    """True if a tone stands 15 dB over the median bin in either channel."""
    return max(np.max(p[win]) / np.median(p) for p in (p1, p2)) > 30


hackrf = None  # opened inside the try below, so the finally always closes it
FIXES = ("retune", "retune", "restart", "restart")


def source_on(F):
    """Switch the tone on at F MHz. The HackRF is retuned, then restarted, until the tone shows; returns False if it
    never did (it is left on: the tone may just be weak, as in a leak check)."""
    if args.source == "pluto":
        tx_level(args.txatt)
        return True
    hackrf.tune(F * 1e6)
    for attempt in range(len(FIXES) + 1):
        t0 = time.time()
        while time.time() - t0 < 1.0:  # the very first start takes a few hundred ms
            if seen(*capture()[:2]):
                if attempt:
                    print(f"  ({F:.1f} MHz: tone appeared after {', '.join(FIXES[:attempt])})")
                return True
        if attempt == len(FIXES):
            return False
        if FIXES[attempt] == "retune":
            hackrf.tune((F + 1) * 1e6)
            hackrf.tune(F * 1e6)
        else:
            hackrf.restart()


def source_off(F):
    """Pluto: TX1 down to -89.75 dB. HackRF: carrier 50 MHz away, outside the 20 MHz the Pluto sees, still streaming."""
    if args.source == "pluto":
        tx_level(89.75)
    else:
        hackrf.tune((F + 50) * 1e6)


def summarize(caps):
    """Tone bin, per-capture levels, and robust averages: median level difference, and the circular mean of the phase
    nudged by the median deviation from it, so one odd capture out of five barely moves either."""
    i = peak(np.mean([c[0] for c in caps], 0), np.mean([c[1] for c in caps], 0))
    t1, t2 = (np.array([tone(c[ch], i)[0] for c in caps]) for ch in (0, 1))
    ph = np.angle([c[2][i] for c in caps])
    phm = np.angle(np.mean(np.exp(1j * ph)))
    dev = np.angle(np.exp(1j * (ph - phm)))
    # Noise of the RX2/RX1 ratio, from its scatter between the 8192-sample blocks inside each capture. The HackRF's
    # own phase noise is common to both channels and drops out; what is left is the Pluto's noise and any pickup.
    j = int(np.searchsorted(np.flatnonzero(win), i))
    v_db, v_ph = [], []
    with np.errstate(divide="ignore", invalid="ignore"):
        for c in caps:
            z = c[4][1][:, j] / c[4][0][:, j]
            u = np.mean(z / np.abs(z))
            v_ph.append(np.var(np.angle(z * np.conj(u)), ddof=1) / len(z))
            v_db.append(np.var(20 * np.log10(np.abs(z)), ddof=1) / len(z))
    return {"i": i, "caps": caps, "t1": t1, "t2": t2,
            "noise_db": float(np.sqrt(np.mean(v_db))), "noise_deg": float(np.degrees(np.sqrt(np.mean(v_ph)))),
            "s1": np.median([tone(c[0], i)[1] for c in caps]), "s2": np.median([tone(c[1], i)[1] for c in caps]),
            "n1": np.median([tone(c[0], i)[2] for c in caps]), "n2": np.median([tone(c[1], i)[2] for c in caps]),
            "diff": np.median(t2 - t1), "diff_spread": np.ptp(t2 - t1),
            "phase": np.degrees(np.angle(np.exp(1j * (phm + np.median(dev))))), "phase_spread": np.degrees(np.ptp(dev))}


def weak(st):
    """One capture's ratio noisier than 0.02 dB / 0.2 deg, so that 5 of them would miss 0.01 dB / 0.1 deg
    (a strong tone gives ~0.006 dB / 0.03 deg)."""
    return st["noise_db"] > 0.02 or st["noise_deg"] > 0.2


def steady(st):
    """Captures agree as well as their noise allows (5 draws span ~2.3 sigma, so 6 sigma is far out). Floors of
    0.05 dB / 0.5 deg keep tiny drifts from counting; a touched cable moves things by tenths of a dB and degrees."""
    return (st["diff_spread"] <= max(0.05, 6 * st["noise_db"]) and
            st["phase_spread"] <= max(0.5, 6 * st["noise_deg"]))


BARE_DBFS, BARE_GAIN, BARE_TX = -25.0, 50, 27  # bare chains (HackRF -> splitter -> cables -> limiters -> RX) at 5820 MHz,
# amp off (comp6 final M1b/M2b, 2026-10-15); the HackRF drifted up to 3 dB within an hour that day
C_SAFE = 41  # RX input dBm = dBFS - RX gain + C, pessimistic: the bare chains' -25 dBFS at gain 50 taken as -34 dBm,
# i.e. a HackRF giving -10 dBm at TX gain 47 with the amp OFF (expected nearer -18, so C about 33)
CAP_DBM = 0  # no step above an RX input estimated this high on the C_SAFE scale (the limit is +2.5 dBm)
G_CORR = 6.0  # dB the cap adds for the RX gain table between gain 50 and --gain; the wiring check measures it


def wiring_check(F, txgain):
    """Before the level goes up (see the docstring): both channels at RX gain 50 against the bare chains, and against
    each other; then the same tone at --gain, for the RX gain table. Stops the run (the HackRF is closed with its amp
    off) on any doubt."""
    global G_CORR
    for ch in ("voltage0", "voltage1"):
        attr("-i", "-c", "ad9361-phy", ch, "hardwaregain", str(BARE_GAIN))
    capture()  # settle
    if not seen(*capture()[:2]):
        raise SystemExit("STOP (wiring check): no tone at all. Is the LNA powered (LED) and every joint made?")
    caps = [capture() for _ in range(3)]
    st = summarize(caps)
    for ch in ("voltage0", "voltage1"):
        attr("-i", "-c", "ad9361-phy", ch, "hardwaregain", str(args.gain))
    capture()
    stg = summarize([capture(N_LONG) for _ in range(3)])
    exp = BARE_DBFS + (txgain - BARE_TX) + args.expect
    d = [float(np.median(st[k])) - exp for k in ("t1", "t2")]
    print(f"wiring check at TX gain {txgain}, amp off, RX gain {BARE_GAIN}: RX1 {d[0]:+.1f} dB, RX2 {d[1]:+.1f} dB from the "
          f"bare chains{f' {args.expect:+g} dB' if args.expect else ''} (limits -12/+8 dB" +
          (f", path {args.open_path} >= 15 dB below the other)" if args.open_path else ", channels within 8 dB)"))
    if max(max(c[3]) for c in caps) > 0:
        raise SystemExit("STOP (wiring check): clipping at RX gain 50 at the lowest level. An attenuator is missing.")
    used = [2 - args.open_path] if args.open_path else [0, 1]
    if max(d[k] for k in used) > 8:
        raise SystemExit("STOP (wiring check): far stronger than expected. Is an attenuator missing in front of an RX port? "
                         "Nothing was raised; the HackRF is off.")
    if min(d[k] for k in used) < -12:
        raise SystemExit("STOP (wiring check): far weaker than expected. Is the LNA on (LED; the powerbank switches off at "
                         "low load), is it the right way round, and is every joint made?")
    if args.open_path:
        if d[args.open_path - 1] > d[2 - args.open_path] - 15:
            raise SystemExit(f"STOP (wiring check): path {args.open_path} is not open (it reads within 15 dB of the other).")
    elif abs(d[0] - d[1]) > 8:
        raise SystemExit(f"STOP (wiring check): the channels differ by {abs(d[0] - d[1]):.1f} dB. An attenuator is missing "
                         "on the stronger one, or a joint is open on the weaker one. Nothing was raised; the HackRF is off.")
    # How much less the tone reads at --gain than the gain change says: the cap counts it (never less than 0)
    err = [float(np.median(st[t]) - np.median(stg[t])) - (BARE_GAIN - args.gain)
           for k, t, s in ((0, "t1", "s1"), (1, "t2", "s2")) if k in used and stg[s] >= 15]
    if err:
        G_CORR = max(0.0, max(err))
        print(f"RX gain {BARE_GAIN} -> {args.gain}: the tone fell {BARE_GAIN - args.gain + max(err):.1f} dB for a "
              f"{BARE_GAIN - args.gain} dB change; the power cap counts {G_CORR:.1f} dB extra")
    else:
        print(f"RX gain {BARE_GAIN} -> {args.gain}: tone too weak to measure the gain table (SNR "
              f"{min(stg['s1'], stg['s2']):.0f} dB); the power cap counts {G_CORR:.1f} dB extra")


def step_guard(row, prev, step, prev_step):
    """After each step (see the docstring). Raises SystemExit on a vanished tone or a jump; returns a reason to stop
    raising the level (cap, clipping) or None."""
    if not row["found"]:
        raise SystemExit("STOP: the tone vanished above a checked step, so the level is no longer watched. Did the LNA "
                         "switch off (its powerbank cuts out at low load)? The rows so far are logged.")
    if prev is not None:
        dn = nominal(*step) - nominal(*prev_step)
        for ch in ("rx1", "rx2"):
            rise = row[ch + "_dbfs"] - prev[ch + "_dbfs"]
            if row[ch + "_snr"] > 10 and prev[ch + "_snr"] > 10 and rise > dn + 5:
                raise SystemExit(f"STOP: {ch.upper()} rose {rise:+.1f} dB on a {dn:+d} dB step. A joint or an attenuator "
                                 "may have come loose (or the LNA came back on).")
            if prev[ch + "_snr"] > 10 and rise < dn - 10:
                raise SystemExit(f"STOP: {ch.upper()} fell {rise:+.1f} dB on a {dn:+d} dB step. Did the LNA switch off "
                                 "(its powerbank cuts out at low load)? The rows so far are logged.")
    est = max(row["rx1_dbfs"], row["rx2_dbfs"]) - args.gain + C_SAFE + G_CORR
    if est > CAP_DBM:
        return f"estimated RX input {est:+.1f} dBm on the pessimistic scale reached the {CAP_DBM:+g} dBm cap"
    if max(row["rx1_clip"], row["rx2_clip"]) > 0:
        return "clipping (lower --gain for the top of the range)"
    return None


def measure(F, ofs, key):
    """One point at the HackRF's current level: tone on, captures (4x longer if weak, retaken if unsteady), tone off.
    Logs and prints the row and returns it."""
    found = source_on(F)
    n = N
    st = summarize([capture() for _ in range(args.reps)])
    if found and weak(st):
        # e.g. a filter skirt or stopband: 27 dB down gave errors up to 0.17 dB / 2 deg with short captures
        n = N_LONG
        st = summarize([capture(n) for _ in range(args.reps)])
    retakes = 0
    # Captures that disagree beyond their noise mean a transient (a touched cable, a HackRF glitch).
    # Take the set again, keep the steadiest.
    while found and not steady(st) and retakes < 2:
        retakes += 1
        st2 = summarize([capture(n) for _ in range(args.reps)])
        if st2["phase_spread"] + 10 * st2["diff_spread"] < st["phase_spread"] + 10 * st["diff_spread"]:
            st = st2
    source_off(F)
    off = capture()
    if not found:
        print(f"{key}  | no tone after {len(FIXES)} HackRF retunes/restarts, the row below is noise")
    i, caps = st["i"], st["caps"]
    row = {"time": datetime.datetime.now().isoformat(timespec="seconds"), "label": args.label, "f_mhz": F,
           "gain": args.gain, "source": args.source, "tone_mhz": round(float(bins[i]), 4),
           "lo_mhz": round(F - ofs, 4), "offset_mhz": ofs, "fs": args.fs, "rfbw": args.rfbw or args.fs,
           "rx1_dbfs": round(float(np.median(st["t1"])), 2), "rx2_dbfs": round(float(np.median(st["t2"])), 2),
           "rx1_snr": round(float(st["s1"]), 1), "rx2_snr": round(float(st["s2"]), 1),
           "rx1_floor": round(float(st["n1"]), 1), "rx2_floor": round(float(st["n2"]), 1),  # noise in the tone's lobe, dBFS
           "rx1_off_snr": round(float(tone(off[0], i)[1]), 1), "rx2_off_snr": round(float(tone(off[1], i)[1]), 1),
           "diff_db": round(float(st["diff"]), 2), "diff_spread": round(float(st["diff_spread"]), 2),
           "phase_deg": round(float(st["phase"]), 1), "phase_spread": round(float(st["phase_spread"]), 1),
           "rx1_clip": round(float(max(c[3][0] for c in caps)) * 100, 3),
           "rx2_clip": round(float(max(c[3][1] for c in caps)) * 100, 3),
           "reps": args.reps, "samples": n, "retakes": retakes,
           "noise_db": round(st["noise_db"] / np.sqrt(args.reps), 4),  # expected 1-sigma of diff_db
           "noise_deg": round(st["noise_deg"] / np.sqrt(args.reps), 3),  # and of phase_deg
           "unstable": bool(found and not steady(st))}
    if args.source == "hackrf":
        row.update(txgain=hackrf.txgain, amp=hackrf.amp, found=found)
    else:
        row["txatt"] = args.txatt
    with open(args.log, "a") as fh:
        fh.write(json.dumps(row) + "\n")
    flag = "  CLIP" if max(row["rx1_clip"], row["rx2_clip"]) > 0 else ""
    flag += "  (tone at -offset)" if bins[i] * ofs < 0 else ""
    flag += "  UNSTABLE" if row["unstable"] else (f"  (steady after {retakes} retake(s))" if retakes else "")
    flag += "  weak, long captures" if n == N_LONG else ""
    print(f"{key}  | {row['rx1_dbfs']:7.1f} {row['rx1_snr']:5.1f} {row['rx1_off_snr']:5.1f}  | "
          f"{row['rx2_dbfs']:7.1f} {row['rx2_snr']:5.1f} {row['rx2_off_snr']:5.1f}  | {row['diff_db']:+6.2f} "
          f"{row['diff_spread']:5.2f} | {row['phase_deg']:+6.1f} {row['phase_spread']:5.1f} | "
          f"{row['rx1_clip']:5.2f} {row['rx2_clip']:5.2f}{flag}", flush=True)
    return row


diffs, phases = [], []
if args.lo is not None:
    print(f"RX gain {args.gain} dB both channels, Pluto LO fixed at {args.lo} MHz ({args.fs:g} MS/s, RF bandwidth "
          f"{args.rfbw or args.fs:g} MHz), HackRF CW at LO + offset (TX gain {args.txgain}, amp off), Pluto TX off. {args.label}")
elif LEVEL:
    print(f"RX gain {args.gain} dB both channels, HackRF CW at {FREQS[0]:g} MHz stepping TX gain {args.txgains} amp off"
          f"{', then ' + args.amp_txgains + ' amp ON' if args.amp_txgains else ''}, Pluto LO at F-{args.offset} MHz, "
          f"Pluto TX off. {args.label}")
elif args.source == "hackrf":
    print(f"RX gain {args.gain} dB both channels, HackRF CW at F (TX gain {args.txgain}, amp off), Pluto LO at "
          f"F-{args.offset} MHz, Pluto TX off. {args.label}")
else:
    print(f"RX gain {args.gain} dB both channels, TX1 attenuation {args.txatt} dB, tone at LO+{args.offset} MHz. {args.label}")
try:
    if args.source == "hackrf":
        hackrf = HackRFCW(STEPS[0][0] if LEVEL else args.txgain)  # opens with the amp off; sends nothing until tuned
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
                p1, p2, cross, clip = capture()[:4]
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
                print("  (Pluto not answering, retrying)")
                continue
            if args.source == "hackrf" and not seen(p1, p2):
                miss += 1
                print(f"{datetime.datetime.now():%H:%M:%S}  no tone")
                if miss >= 5:
                    print("  (retuning the HackRF)")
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
            time.sleep(0.8)  # a capture is only 3 ms; about 1 line/s is enough to watch
    rows = []
    configure((FREQS[0] - OFFS[0]) * 1e6)
    if LEVEL:
        F, ofs = FREQS[0], OFFS[0]
        capture()  # let the LO and calibration settle
        source_on(F)
        wiring_check(F, STEPS[0][0])
        print("TXg amp  |  RX1 dBFS  SNR   off  |  RX2 dBFS  SNR   off  | RX2-RX1 spread | phase spread | clip1 clip2")
        done, prev = [], None
        for g, amp in STEPS:
            hackrf.set_level(g, amp)
            set_lo((F - ofs) * 1e6)  # re-applies everything if the Pluto rebooted
            row = measure(F, ofs, f"{g:3d} {'ON ' if amp else 'off'}")
            rows.append(row)
            done.append((g, amp))
            why = step_guard(row, prev, (g, amp), done[-2] if len(done) > 1 else None)
            if why:
                print(f"{why}: no higher steps.")
                break
            prev = row
        if args.check_gain:
            args.gain -= args.check_gain
            for ch in ("voltage0", "voltage1"):
                attr("-i", "-c", "ad9361-phy", ch, "hardwaregain", str(args.gain))
            # A low step: the strongest one at least 10 dB below the top, so it stays clear of the noise at the lower gain
            top = max(rows[-1]["rx1_dbfs"], rows[-1]["rx2_dbfs"])
            below = [(max(r["rx1_dbfs"], r["rx2_dbfs"]), k) for k, r in zip(done, rows)
                     if max(r["rx1_dbfs"], r["rx2_dbfs"]) <= top - 10]
            low = max(below)[1] if below else done[0]
            print(f"linearity check: TX gain {done[-1][0]} and {low[0]} again at RX gain {args.gain}")
            for g, amp in (done[-1], low):
                hackrf.set_level(g, amp)
                set_lo((F - ofs) * 1e6)
                rows.append(measure(F, ofs, f"{g:3d} {'ON ' if amp else 'off'}"))
        print(f"{len(rows)} rows logged; analyse with: python3 bench/part_solve.py level --run \"{args.label}\" --path 1")
        raise SystemExit
    print("  F MHz  |  RX1 dBFS  SNR   off  |  RX2 dBFS  SNR   off  | RX2-RX1 spread | phase spread | clip1 clip2")
    for F, ofs in zip(FREQS, OFFS):
        win = window(ofs)
        set_lo((F - ofs) * 1e6)
        capture()  # let the LO and calibration settle
        rows.append(measure(F, ofs, f"{F:7.1f}"))
    if len(rows) > 1:
        d = [r["diff_db"] for r in rows]
        print(f"RX2-RX1 over {len(rows)} frequencies: median {np.median(d):+.2f} dB, range {min(d):+.2f} to {max(d):+.2f}")
except KeyboardInterrupt:
    if diffs:
        print(f"\nRX2-RX1 over {len(diffs)} captures: median {np.median(diffs):+.2f} dB, "
              f"p10 {np.percentile(diffs, 10):+.2f}, p90 {np.percentile(diffs, 90):+.2f}, "
              f"phase {np.degrees(np.angle(np.mean(phases))):+.1f} deg")
finally:
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, signal.SIG_IGN)  # a second Ctrl-C must not cut the cleanup short
    if hackrf is not None:
        hackrf.close()
        print("HackRF closed, amp off")
    elif args.source == "pluto":
        try:
            tx_level(89.75)
            print("TX1 turned down to -89.75 dB")
        except subprocess.CalledProcessError:
            print("could not turn TX1 down (Pluto not answering)")
