#!/usr/bin/env python3
"""Live two-channel bearing meter: squinted patches on RX1 (left) and RX2 (right), amplitude comparison.

Each capture is gap-free on both channels, so P1 and P2 come from the same samples and changes in source power cancel
in their ratio. Prints dB over noise per channel, dDB = P1 - P2 (> 0: source on the left), a left/right bar, the angle
from a calibration curve (--cal) and the RX2/RX1 phase and coherence (logged, not used for the angle yet).

Two ways to measure the power:
  wideband (default): bursty signal such as the Mavic downlink. 10 us bins of |x1|^2 + |x2|^2 above the floor are
    "on"; P = mean power over the on bins minus the channel's noise from the off bins. Needs gaps in the signal.
  --tone OFFSET_MHZ: a CW test tone at fc + offset (HackRF clock error allowed within --search). Power in the tone's FFT
    bins minus the noise around it.

Calibration file (--cal): JSON {"angle_deg": [...], "delta_db": [...]}, angle positive = source to the right. Only the
monotonic stretch around 0 deg is used for the angle; beyond it the meter reports the side only.

  python3 df_live.py --tone 0.25 --label "table test"
  python3 df_live.py --fc 5819.5 --cal cal/df_pattern.json
"""
import argparse
import datetime
import json
import subprocess
from pathlib import Path

import numpy as np


def attr(uri, *a):
    return subprocess.run(["iio_attr", "-u", uri, *a], check=True, capture_output=True, text=True).stdout.strip()


def configure(args):
    attr(args.uri, "-c", "ad9361-phy", "altvoltage0", "frequency", str(int(args.fc * 1e6)))
    attr(args.uri, "-c", "ad9361-phy", "voltage0", "sampling_frequency", str(int(args.fs * 1e6)))
    attr(args.uri, "-i", "-c", "ad9361-phy", "voltage0", "rf_bandwidth", str(int(args.rfbw * 1e6)))
    for ch in ("voltage0", "voltage1"):
        attr(args.uri, "-i", "-c", "ad9361-phy", ch, "gain_control_mode", "manual")
        attr(args.uri, "-i", "-c", "ad9361-phy", ch, "hardwaregain", str(args.gain))


def capture(args, n):
    raw = subprocess.run(["iio_readdev", "-u", args.uri, "-b", str(n), "-s", str(n), "cf-ad9361-lpc",
                          "voltage0", "voltage1", "voltage2", "voltage3"],
                         check=True, capture_output=True, timeout=10).stdout
    d = np.frombuffer(raw, np.int16).reshape(-1, 4).astype(np.float32) / 2048
    return d[:, 0] + 1j * d[:, 1], d[:, 2] + 1j * d[:, 3]


def db(p):
    return float(10 * np.log10(max(p, 1e-15)))


def measure_wideband(x1, x2, fs):
    """Burst-gated power on the same samples. Powers are linear, full scale = 1."""
    x1 = x1 - x1.mean()
    x2 = x2 - x2.mean()
    L = max(1, int(round(fs * 10e-6)))  # 10 us bins
    m = len(x1) // L * L
    a1, a2 = np.abs(x1[:m]) ** 2, np.abs(x2[:m]) ** 2
    b1, b2 = a1.reshape(-1, L).mean(1), a2.reshape(-1, L).mean(1)
    s = b1 + b2
    fl = np.percentile(s, 5)
    on = s > 2 * fl  # +3 dB over the 5th percentile, as in pluto_live.py
    off = s < 1.4 * fl
    r = dict(duty=float(on.mean()), n_on=int(on.sum()), n_off=int(off.sum()))
    if on.sum() < 10 or off.sum() < 10:
        r["ok"] = False  # nothing above the floor, or a continuous signal: no signal or no noise reference
        r["why"] = "no sig" if on.sum() < 10 else "no ref"
        n1 = n2 = 0.0
        on = np.ones_like(on) if on.sum() < 10 else on
    else:
        r["ok"] = True
        n1, n2 = b1[off].mean(), b2[off].mean()
    t1, t2 = b1[on].mean(), b2[on].mean()
    idx = np.repeat(on, L)
    c = np.vdot(x1[:m][idx], x2[:m][idx])  # sum x2 * conj(x1)
    r.update(p1=t1 - n1, p2=t2 - n2, n1=n1, n2=n2, phase=float(np.degrees(np.angle(c))),
             coh=float(abs(c) / np.sqrt(a1[idx].sum() * a2[idx].sum())))
    return r


def measure_tone(x1, x2, fs, offset, search, nfft=4096):
    """Tone power from averaged FFTs. Powers are linear, full scale = 1, noise scaled to the tone's bins."""
    m = len(x1) // nfft * nfft
    w = np.hanning(nfft)
    X1 = np.fft.fftshift(np.fft.fft(x1[:m].reshape(-1, nfft) * w, axis=1), axes=1)
    X2 = np.fft.fftshift(np.fft.fft(x2[:m].reshape(-1, nfft) * w, axis=1), axes=1)
    S1, S2 = (np.abs(X1) ** 2).mean(0), (np.abs(X2) ** 2).mean(0)
    C = (X2 * np.conj(X1)).mean(0)
    f = (np.arange(nfft) - nfft // 2) * fs / nfft
    win = np.flatnonzero(np.abs(f - offset) <= search)
    k = win[np.argmax((S1 + S2)[win])]
    sig = np.arange(k - 2, k + 3)  # Hann main lobe
    near = np.flatnonzero((np.abs(f - f[k]) <= 500e3) & (np.abs(f - f[k]) > 10 * fs / nfft) & (np.abs(f) > 50e3))
    scale = 1 / (nfft * (w ** 2).sum())  # bin sum -> mean power per sample
    n1, n2 = np.median(S1[near]) * len(sig) * scale, np.median(S2[near]) * len(sig) * scale
    t1, t2 = S1[sig].sum() * scale, S2[sig].sum() * scale
    c = C[sig].sum()
    return dict(ok=True, p1=t1 - n1, p2=t2 - n2, n1=n1, n2=n2, f_tone=float(f[k]), phase=float(np.degrees(np.angle(c))),
                coh=float(abs(c) / np.sqrt(S1[sig].sum() * S2[sig].sum())))


def load_cal(path):
    """Monotonic stretch of the curve around 0 deg -> (angles, deltas) with deltas increasing, for np.interp."""
    c = json.loads(Path(path).read_text())
    ang, dd = np.asarray(c["angle_deg"], float), np.asarray(c["delta_db"], float)
    u = np.unique(ang)
    dd = np.array([np.mean(dd[ang == a]) for a in u])  # repeats (e.g. 0 deg at start and end) averaged
    i0 = int(np.argmin(np.abs(u)))
    sgn = np.sign(dd[min(i0 + 1, len(u) - 1)] - dd[max(i0 - 1, 0)])
    lo = i0
    while lo > 0 and np.sign(dd[lo] - dd[lo - 1]) == sgn:
        lo -= 1
    hi = i0
    while hi < len(u) - 1 and np.sign(dd[hi + 1] - dd[hi]) == sgn:
        hi += 1
    a, d = u[lo:hi + 1], dd[lo:hi + 1]
    if len(a) < 2:
        raise SystemExit(f"{path}: no monotonic stretch around 0 deg")
    return (a, d) if sgn > 0 else (a[::-1], d[::-1])


def angle_from(cal, delta):
    """Angle in deg, or None plus the side when delta lies beyond the monotonic stretch."""
    a, d = cal
    if d[0] <= delta <= d[-1]:
        return float(np.interp(delta, d, a)), None
    edge = a[0] if delta < d[0] else a[-1]
    return None, ("R" if edge > 0 else "L")


def bar(delta, span, width=41):
    """Centre '|', marker towards the stronger side: left of centre when RX1 (left patch) is stronger."""
    c = width // 2
    pos = int(round(c - np.clip(delta / span, -1, 1) * c))
    s = [" "] * width
    s[c] = "|"
    s[pos] = "#"
    return "".join(s)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--uri", default="ip:192.168.2.1")
    ap.add_argument("--fc", type=float, default=5819.5, help="LO, MHz")
    ap.add_argument("--fs", type=float, default=20, help="MS/s")
    ap.add_argument("--rfbw", type=float, help="analog filter, MHz (default = fs)")
    ap.add_argument("--gain", type=int, default=56, help="manual RX gain, both channels")
    ap.add_argument("--ms", type=float, default=52, help="capture length per update, ms (gap-free)")
    ap.add_argument("--tone", type=float, help="CW tone mode: tone offset from fc, MHz")
    ap.add_argument("--search", type=float, default=0.1, help="tone search half-width, MHz")
    ap.add_argument("--cal", help="calibration curve JSON (angle_deg, delta_db)")
    ap.add_argument("--min-snr", type=float, default=6, help="below this (weaker channel, dB) the angle is not shown")
    ap.add_argument("--span", type=float, default=15, help="bar full scale, dB")
    ap.add_argument("--label", default="", help="stored with every logged line")
    ap.add_argument("--log", default="logs/df_live.jsonl")
    ap.add_argument("--count", type=int, help="stop after this many updates")
    args = ap.parse_args()
    args.rfbw = args.rfbw or args.fs
    fs = args.fs * 1e6
    n = int(args.ms * 1e-3 * fs)
    cal = load_cal(args.cal) if args.cal else None
    if cal:
        print(f"cal {args.cal}: angle from {cal[0].min():+.0f} to {cal[0].max():+.0f} deg, "
              f"dDB {cal[1][0]:+.1f}...{cal[1][-1]:+.1f}")

    configure(args)
    mode = f"tone {args.tone:+.3f} MHz" if args.tone is not None else "wideband, burst-gated"
    print(f"{args.fc:.1f} MHz, {args.fs:g} MS/s, gain {args.gain} dB, {args.ms:g} ms per update, {mode}. "
          f"RX1 = left, RX2 = right. Ctrl-C to stop.")
    print("time      SNR1  SNR2    dDB  " + "L" + " " * 39 + "R" + "   angle    phase  coh  " +
          ("f_tone" if args.tone is not None else "duty"))
    log = open(args.log, "a")
    done = 0
    try:
        while args.count is None or done < args.count:
            try:
                if abs(int(attr(args.uri, "-c", "ad9361-phy", "altvoltage0", "frequency")) - args.fc * 1e6) > 1e3:
                    print("  (Pluto lost its settings, probably rebooted: re-applying)")
                    configure(args)
                x1, x2 = capture(args, n)
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired, ValueError):
                print("  (Pluto not answering, retrying)")
                continue
            if args.tone is not None:
                r = measure_tone(x1, x2, fs, args.tone * 1e6, args.search * 1e6)
            else:
                r = measure_wideband(x1, x2, fs)
            snr1 = db(r["p1"]) - db(r["n1"]) if r["n1"] > 0 else float("nan")
            snr2 = db(r["p2"]) - db(r["n2"]) if r["n2"] > 0 else float("nan")
            delta = db(r["p1"]) - db(r["p2"])
            weak = not r["ok"] or not min(snr1, snr2) >= args.min_snr
            ang, side = (angle_from(cal, delta) if cal and not weak else (None, None))
            if weak and r["ok"] and max(snr1, snr2) >= args.min_snr:
                side = "L" if snr1 > snr2 else "R"  # far patch in the noise: only the stronger side is known
                a_txt = f"{side} side"
            elif weak:
                a_txt = "  weak" if r["ok"] else r["why"].rjust(6)
            elif ang is not None:
                a_txt = f"{ang:+6.1f}"
            elif side:
                a_txt = f" {side} out"
            else:
                a_txt = "    --"
            t = datetime.datetime.now()
            extra = f"{r['f_tone'] / 1e3:+7.1f}k" if args.tone is not None else f"{r['duty'] * 100:3.0f}%"
            print(f"{t:%H:%M:%S}  {snr1:5.1f} {snr2:5.1f} {delta:+6.2f}  {bar(delta, args.span)}  {a_txt}  "
                  f"{r['phase']:+7.1f}  {r['coh']:.2f}  {extra}", flush=True)
            rec = dict(time=t.isoformat(timespec="milliseconds"), label=args.label, fc=args.fc, fs=args.fs,
                       rfbw=args.rfbw, gain=args.gain, ms=args.ms, tone=args.tone,
                       p1_dbfs=db(r["p1"]), p2_dbfs=db(r["p2"]), n1_dbfs=db(r["n1"]), n2_dbfs=db(r["n2"]),
                       snr1=snr1, snr2=snr2, delta_db=delta, angle=ang, side=side, weak=weak,
                       **{k: r[k] for k in ("ok", "phase", "coh", "duty", "f_tone") if k in r})
            log.write(json.dumps(rec) + "\n")
            log.flush()
            done += 1
    except KeyboardInterrupt:
        print()
    finally:
        log.close()


if __name__ == "__main__":
    main()
