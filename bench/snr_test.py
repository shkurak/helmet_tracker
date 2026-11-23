#!/usr/bin/env python3
"""Signal-to-noise of both Pluto channels against RX gain, to decide whether an LNA in front helps.

At each RX gain in --gains, two kinds of measurement:
- noise: the HackRF is closed (not transmitting). Each chain then sees the splitter, terminated by the idle HackRF
  and the other chain, at about room temperature, like an antenna looking at the horizon. The noise density N0
  (dBFS/Hz) is the median over the band (0.5-8 MHz either side of the LO) of each 8192-sample block's spectrum,
  divided by ln 2 (the median of an exponential distribution), then the median over all blocks. So Wi-Fi bursts in
  fewer than half the blocks drop out; "busy" is the share of blocks more than 1 dB above that median.
- tone: the HackRF sends a CW carrier at --freq with TX gain --txgain, amp off; tone level S (dBFS) per channel,
  measured as in chain_compare.py.
The noise pass runs first and again at the end, and the two must agree. C/N0 = S - N0 (dB-Hz) stops depending on the
RX gain once the noise from the input (the front end's own and what comes in) dominates; while noise made further
along dominates, C/N0 rises with the gain, and that noise is what an LNA in front can beat. The SNR of a 20 MHz wide
signal is C/N0 - 73 dB.

  [HackRF]-(D)-[splitter]=out1-(B)-[LNA]=cable A=>[lim A]-(C)=>[RX1]
                         =out2=cable B=>[lim B]-(A)=>[RX2]
  python3 bench/snr_test.py --label "snr bare"            # cable A straight on out1, no LNA
  python3 bench/snr_test.py --label "snr LNA@1"           # the LNA at the start of chain 1, as at the antenna
  python3 bench/snr_test.py --compare "snr bare" "snr LNA@1" --path 1

--compare (no hardware): the LNA's gain (the tone on its path against the other path, so the HackRF's drift
cancels), how much it raises the noise, and C/N0 with and without it at each gain, best against best.
Safety: here the LNA feeds an RX port with no attenuator, so the HackRF stays at TX gain 10 or less with its amp off
(an RX input of about -30 dBm at most, against the Pluto's +2.5 dBm limit); more is refused. Take the LNA out
straight after the test.
"""
import argparse
import datetime
import json
import os
import signal
import subprocess

import numpy as np

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--uri", default="ip:192.168.2.1")
ap.add_argument("--freq", type=float, default=5820, help="tone, MHz")
ap.add_argument("--offset", type=float, default=1.0, help="tone offset above the Pluto LO, MHz")
ap.add_argument("--fs", type=float, default=20, help="MS/s")
ap.add_argument("--rfbw", type=float, help="analog RF bandwidth, MHz (default: --fs)")
ap.add_argument("--gains", default="20,30,40,50,56,62", help="RX gains, both channels")
ap.add_argument("--txgain", type=int, default=5, help="HackRF TX VGA gain, 0-10, amp off")
ap.add_argument("--caps", type=int, default=10, help="noise captures per gain (65536 samples, 8 blocks each)")
ap.add_argument("--reps", type=int, default=5, help="tone captures per gain")
ap.add_argument("--label", default="", help="note stored in the log, e.g. 'snr bare'")
ap.add_argument("--log", default="logs/snr_test.jsonl")
ap.add_argument("--compare", nargs=2, metavar=("BASE", "WITH"), help="labels of a run without and with the LNA")
ap.add_argument("--path", type=int, choices=(1, 2), default=1, help="--compare: the LNA's path")
args = ap.parse_args()


def compare(base, withl, path):
    rows = [json.loads(line) for line in open(args.log) if line.strip()]
    B = {r["gain"]: r for r in rows if r["label"] == base and r.get("valid", True)}
    W = {r["gain"]: r for r in rows if r["label"] == withl and r.get("valid", True)}
    gains = sorted(set(B) & set(W))
    if not gains:
        raise SystemExit(f"no common gains for {base!r} and {withl!r} in {args.log} (invalid runs are skipped)")
    a, o = f"rx{path}", f"rx{3 - path}"
    print(f"LNA on path {path} ({withl!r}) against {base!r}; the other path's tone change is the HackRF's drift")
    print("gain | drift | LNA gain | noise rise  other | C/N0 dB-Hz without  with   gain | SNR 20 MHz without  with")
    best = []
    for g in gains:
        b, w = B[g], W[g]
        drift = w[o + "_dbfs"] - b[o + "_dbfs"]
        lna = w[a + "_dbfs"] - b[a + "_dbfs"] - drift
        cb, cw = b[a + "_cn0"], w[a + "_cn0"] - drift
        best.append((cb, cw, g))
        print(f"{g:4d} | {drift:+5.2f} | {lna:+8.2f} | {w[a + '_n0'] - b[a + '_n0']:+10.2f} {w[o + '_n0'] - b[o + '_n0']:+6.2f} | "
              f"{cb:17.1f} {cw:5.1f} {cw - cb:+6.1f} | {cb - 73:18.1f} {cw - 73:5.1f}")
    (cb, gb), (cw, gw) = max((x[0], x[2]) for x in best), max((x[1], x[2]) for x in best)
    print(f"best without: {cb:.1f} dB-Hz (RX gain {gb}); best with: {cw:.1f} dB-Hz (RX gain {gw}); the LNA adds "
          f"{cw - cb:+.1f} dB of SNR, {10 ** ((cw - cb) / 20):.2f}x the range in free space")


if args.compare:
    compare(*args.compare, args.path)
    raise SystemExit
if not 0 <= args.txgain <= 10:
    ap.error("--txgain must be 0-10: the LNA feeds an RX port with no attenuator in this test")

from hackrf_cw import HackRFCW  # noqa: E402  (not needed for --compare)

GAINS = [int(g) for g in args.gains.split(",")]
NF = 8192
N = 1 << 16
WIN = np.blackman(NF)
NORM = NF * np.sum(WIN ** 2)  # Parseval: per-bin powers sum to the mean square of the samples
LOBE = 4
bins = (np.arange(NF) - NF / 2) * args.fs / NF  # MHz
BAND = (np.abs(bins) >= 0.5) & (np.abs(bins) <= 8)
TWIN = np.abs(bins - args.offset) < 0.2  # tone search window (the HackRF is about -15 ppm off the Pluto's clock)
LO = (args.freq - args.offset) * 1e6


def _stop(signum, frame):
    raise SystemExit(f"stopped by signal {signum}")  # runs the finally below: HackRF closed


signal.signal(signal.SIGTERM, _stop)
signal.signal(signal.SIGHUP, _stop)


def attr(*a):
    return subprocess.run(["iio_attr", "-u", args.uri, *a], check=True, capture_output=True, text=True).stdout.strip()


def configure():
    attr("-c", "ad9361-phy", "altvoltage0", "frequency", str(int(LO)))
    attr("-c", "ad9361-phy", "voltage0", "sampling_frequency", str(int(args.fs * 1e6)))
    attr("-i", "-c", "ad9361-phy", "voltage0", "rf_bandwidth", str(int((args.rfbw or args.fs) * 1e6)))
    for ch in ("voltage0", "voltage1"):
        attr("-i", "-c", "ad9361-phy", ch, "gain_control_mode", "manual")
        attr("-o", "-c", "ad9361-phy", ch, "hardwaregain", "-89.75")
    for k in range(8):
        attr("-c", "cf-ad9361-dds-core-lpc", f"altvoltage{k}", "scale", "0")
    attr("-c", "ad9361-phy", "altvoltage1", "powerdown", "1")  # the Pluto sends nothing
    if abs(int(attr("-c", "ad9361-phy", "altvoltage0", "frequency")) - LO) > 1e3:
        raise RuntimeError("Pluto did not take the LO setting")


def set_gain(g):
    if abs(int(attr("-c", "ad9361-phy", "altvoltage0", "frequency")) - LO) > 1e3:
        print("  (Pluto lost its settings, probably rebooted: re-applying)")
        configure()
    for ch in ("voltage0", "voltage1"):
        attr("-i", "-c", "ad9361-phy", ch, "hardwaregain", str(g))
    blocks()  # settle


def blocks():
    """Per-block power spectra of both channels (block x bin, Parseval-scaled) and the clip fractions."""
    raw = subprocess.run(["iio_readdev", "-u", args.uri, "-b", str(N), "-s", str(N), "cf-ad9361-lpc",
                          "voltage0", "voltage1", "voltage2", "voltage3"],
                         check=True, capture_output=True, timeout=10).stdout
    d = np.frombuffer(raw, np.int16).reshape(-1, 4).astype(np.float32)
    P = []
    for k in (0, 2):
        x = (d[:, k] + 1j * d[:, k + 1]) / 2048
        x -= x.mean()
        X = np.fft.fftshift(np.fft.fft(x[: len(x) // NF * NF].reshape(-1, NF) * WIN, axis=1), axes=1)
        P.append(np.abs(X) ** 2 / NORM)
    return P, [float((np.abs(d[:, k:k + 2]) >= 2047).any(1).mean()) for k in (0, 2)]


def noise_pass():
    """{gain: [(N0 dBFS/Hz, busy share) per channel]}"""
    out = {}
    for g in GAINS:
        set_gain(g)
        per, mean = [[], []], [0, 0]
        for _ in range(args.caps):
            P, _ = blocks()
            for c in (0, 1):
                per[c].extend(np.median(P[c][:, BAND], axis=1) / np.log(2))
                mean[c] = mean[c] + P[c].mean(0)
        if max(np.max(m[TWIN]) / np.median(m[BAND]) for m in mean) > 30:
            raise SystemExit(f"STOP: a tone at {args.freq:g} MHz while the HackRF should be silent. A crashed run or another "
                             "program left it transmitting: unplug the HackRF's USB, then run again.")
        res = []
        for v in (np.array(p) for p in per):
            m = np.median(v)
            res.append((10 * np.log10(m * NF / (args.fs * 1e6)), float(np.mean(v > m * 10 ** 0.1))))
        out[g] = res
        print(f"  noise, RX gain {g:2d}: RX1 {res[0][0]:7.2f}  RX2 {res[1][0]:7.2f} dBFS/Hz  (busy {res[0][1]:.0%} / "
              f"{res[1][1]:.0%})", flush=True)
    return out


def tone(p, i):
    """Tone power (dBFS) in the main lobe around bin i, noise-corrected, and its SNR in the lobe (as chain_compare)."""
    f = np.arange(NF)
    near = (np.abs(f - i) > 3 * LOBE) & (np.abs(f - i) < 100)
    noise = np.median(p[near])
    lobe = p[i - LOBE:i + LOBE + 1].sum() - (2 * LOBE + 1) * noise
    return 10 * np.log10(max(lobe, 1e-15)), 10 * np.log10(max(lobe / ((2 * LOBE + 1) * noise), 1e-6))


def tone_pass(h):
    out = {}
    for g in GAINS:
        set_gain(g)
        lv, sn, clip = [[], []], [[], []], [0.0, 0.0]
        for _ in range(args.reps):
            P, cl = blocks()
            p = [P[c].mean(0) for c in (0, 1)]
            ps = p[0] / np.median(p[0]) + p[1] / np.median(p[1])
            i = int(np.flatnonzero(TWIN)[np.argmax(ps[TWIN])])
            for c in (0, 1):
                t = tone(p[c], i)
                lv[c].append(t[0])
                sn[c].append(t[1])
                clip[c] = max(clip[c], cl[c])
        out[g] = [(float(np.median(lv[c])), float(np.median(sn[c])), clip[c], float(np.ptp(lv[c]))) for c in (0, 1)]
        flag = "  CLIP" if max(clip) > 0 else ""
        print(f"  tone,  RX gain {g:2d}: RX1 {out[g][0][0]:7.2f} dBFS (SNR {out[g][0][1]:4.1f})  RX2 {out[g][1][0]:7.2f} "
              f"dBFS (SNR {out[g][1][1]:4.1f}){flag}", flush=True)
    return out


print(f"{args.freq:g} MHz, Pluto LO {LO / 1e6:g} MHz, {args.fs:g} MS/s; RX gains {GAINS}; HackRF TX gain {args.txgain}, "
      f"amp off. {args.label}")
h = None
try:
    configure()
    print("noise pass 1 (HackRF closed)")
    n1 = noise_pass()
    h = HackRFCW(args.txgain)  # opens with the amp off; this script never switches it on
    h.tune(args.freq * 1e6)
    set_gain(GAINS[-1])
    for attempt in range(3):
        P, _ = blocks()
        p = [x.mean(0) for x in P]
        if max(np.max(x[TWIN]) / np.median(x) for x in p) > 30:
            break
        print("  (no tone yet: restarting the HackRF)")
        h.restart()
    else:
        raise SystemExit("STOP: no tone from the HackRF")
    print(f"tone pass (HackRF at {args.freq:g} MHz)")
    tn = tone_pass(h)
    h.close()
    h = None
    print("noise pass 2 (HackRF closed)")
    n2 = noise_pass()
finally:
    if h is not None:
        h.close()
        print("HackRF closed")

os.makedirs(os.path.dirname(args.log) or ".", exist_ok=True)
now = datetime.datetime.now().isoformat(timespec="seconds")
print("gain |  RX1 N0 (pass 1/2)   S dBFS   C/N0 | RX2 N0 (pass 1/2)   S dBFS   C/N0 |  dB-Hz; SNR 20 MHz = C/N0 - 73")
with open(args.log, "a") as fh:
    # RX1 - RX2 tone over the gains where both tones stand ≥ 15 dB clear of the noise (weaker ones scatter by ~1 dB)
    ratio = [tn[g][0][0] - tn[g][1][0] for g in GAINS if min(tn[g][0][1], tn[g][1][1]) >= 15] or [0.0]
    # the LNA's powerbank switching off shows as a jump in one path: noise between the passes, or the tone across gains
    bad = max(abs(n1[g][c][0] - n2[g][c][0]) for g in GAINS for c in (0, 1)) > 1 or np.ptp(ratio) > 2
    for g in GAINS:
        row = {"time": now, "label": args.label, "f_mhz": args.freq, "fs": args.fs, "rfbw": args.rfbw or args.fs,
               "gain": g, "txgain": args.txgain, "valid": not bad}
        line = f"{g:4d} |"
        for c in (0, 1):
            k = f"rx{c + 1}"
            n0 = 10 * np.log10((10 ** (n1[g][c][0] / 10) + 10 ** (n2[g][c][0] / 10)) / 2)
            s, snr, clip, spread = tn[g][c]
            row.update({k + "_n0": round(float(n0), 2), k + "_n0_1": round(n1[g][c][0], 2), k + "_n0_2": round(n2[g][c][0], 2),
                        k + "_busy": round(max(n1[g][c][1], n2[g][c][1]), 3), k + "_dbfs": round(s, 2),
                        k + "_snr": round(snr, 1), k + "_clip": round(clip * 100, 3), k + "_spread": round(spread, 2),
                        k + "_cn0": round(float(s - n0), 2)})
            line += f" {n1[g][c][0]:7.2f} {n2[g][c][0]:7.2f}  {s:7.2f}  {s - n0:5.1f} |"
        fh.write(json.dumps(row) + "\n")
        flags = [f"RX{c + 1} noise passes differ by {abs(n1[g][c][0] - n2[g][c][0]):.1f} dB"
                 for c in (0, 1) if abs(n1[g][c][0] - n2[g][c][0]) > 0.5]
        flags += [f"RX{c + 1} busy {max(n1[g][c][1], n2[g][c][1]):.0%}" for c in (0, 1) if max(n1[g][c][1], n2[g][c][1]) > 0.1]
        flags += [f"RX{c + 1} CLIP" for c in (0, 1) if tn[g][c][2] > 0]
        flags += [f"RX{c + 1} tone {tn[g][c][0]:.0f} dBFS, near full scale" for c in (0, 1) if tn[g][c][0] > -10]
        print(line + ("  " + "; ".join(flags) if flags else ""))
if bad:
    print(f"INVALID RUN (logged with valid=false): the noise changed between the passes or RX1 - RX2 changed by "
          f"{np.ptp(ratio):.1f} dB across the gains (expected < 1). Did the LNA's power drop? Check it and run again.")
print(f"logged to {args.log}; compare with: python3 bench/snr_test.py --compare \"<without>\" \"<with>\" --path 1")
