#!/usr/bin/env python3
"""Record the bearing calibration curve: turn the mount step by step, type the angle, get the median dDB per angle.

Uses df_live.py's capture and measurement (same settings, same dDB = P1 - P2, RX1 = left patch, RX2 = right patch).
The angle is where the source is seen from the mount, positive = source to the right of the mount's forward
direction: turning the mount 20 deg to the LEFT puts the source at +20.

At each prompt:
  <angle>   take --n readings at that angle (an angle typed again is kept as a repeat; df_live averages repeats)
  r         redo the last angle (replaces it)
  u         undo (drop) the last angle
  q         finish: print the curve, the usable stretch and the slope near 0 deg
The curve file (--out) is rewritten after every step, so a crash loses nothing; it is the --cal file for df_live.py.
Points whose weaker channel has a median SNR below --min-snr are kept in "points" but left out of the curve.

  python3 pattern_sweep.py --fc 5819.0 --tone 0.35 --search 0.2 --gain 60 --label "field 1, 10 m"

Frequency mode (--freqs, CW tone only), against multipath: each reading is one pass over the frequencies. The phone
TX app is retuned in place over adb (its CW keeps streaming, so the HackRF clock does not jump) and the Pluto LO follows
at f - --lo-offset; the tone power of each channel is averaged (linear) over the frequencies before dDB is taken.
Fades from reflections with a path more than about c / span longer than the direct one (2 m for 150 MHz) average out.
Frequencies where neither channel sees the tone (phone not retuned in time) are dropped. On exit the phone goes back to
--fc + --lo-offset and the Pluto to --fc, as df_live expects.

  python3 pattern_sweep.py --freqs 5730:5870:20 --tone 0.4 --ms 10 --gain 50 --n 2 --label "indoor, freq avg"
"""
import argparse
import datetime
import json
import subprocess
import time
from pathlib import Path

import numpy as np

import df_live as d

ADB = str(Path.home() / "Android/Sdk/platform-tools/adb")
APP = "mavicfinder.hackrftx/.MainActivity"


def phone_freq(args, f):
    """Retune the phone's running CW to f MHz (started, not waited for)."""
    return subprocess.Popen([ADB, "-s", args.phone, "shell", "am", "start", "-n", APP, "--es", "freq", f"{f:g}"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def take_freqs(args, fs, n):
    """One pass over --freqs: tone power per channel averaged over the frequencies (linear). Pluto errors propagate."""
    if float(d.attr(args.uri, "-i", "-c", "ad9361-phy", "voltage0", "hardwaregain").split()[0]) != args.gain:
        print("  (Pluto lost its settings, probably rebooted: re-applying)")
        d.configure(args)
    per = []
    for f in args.freq_list:
        p = phone_freq(args, f)
        d.attr(args.uri, "-c", "ad9361-phy", "altvoltage0", "frequency", str(int(round((f - args.lo_offset) * 1e6))))
        p.wait(timeout=10)
        time.sleep(args.settle)
        x1, x2 = d.capture(args, n)
        r = d.measure_tone(x1, x2, fs, args.tone * 1e6, args.search * 1e6)
        s1 = d.db(r["p1"]) - d.db(r["n1"]) if r["n1"] > 0 else float("nan")
        s2 = d.db(r["p2"]) - d.db(r["n2"]) if r["n2"] > 0 else float("nan")
        per.append(dict(f=f, p1=float(r["p1"]), p2=float(r["p2"]), n1=float(r["n1"]), n2=float(r["n2"]),
                        delta_db=d.db(r["p1"]) - d.db(r["p2"]), snr1=s1, snr2=s2, phase=r["phase"], coh=r["coh"],
                        f_tone=r["f_tone"], seen=bool(max(s1, s2) >= args.seen_snr)))
    good = [q for q in per if q["seen"]]
    r = dict(per=per, n_freqs=len(good))
    if len(good) < len(per) / 2:
        r.update(ok=False, why=f"tone seen at {len(good)}/{len(per)} freqs", p1=0.0, p2=0.0, n1=0.0, n2=0.0, phase=0.0,
                 coh=0.0)
        return r
    ph = np.exp(1j * np.radians([q["phase"] for q in good])).mean()
    r.update(ok=True, **{k: float(np.mean([q[k] for q in good])) for k in ("p1", "p2", "n1", "n2", "coh")},
             phase=float(np.degrees(np.angle(ph))))
    return r


def take(args, fs, n):
    """One reading: the df_live measurement plus dDB and SNRs, or None if the Pluto did not answer."""
    try:
        if args.freq_list:
            r = take_freqs(args, fs, n)
        else:
            if abs(int(d.attr(args.uri, "-c", "ad9361-phy", "altvoltage0", "frequency")) - args.fc * 1e6) > 1e3:
                print("  (Pluto lost its settings, probably rebooted: re-applying)")
                d.configure(args)
            x1, x2 = d.capture(args, n)
            if args.tone is not None:
                r = d.measure_tone(x1, x2, fs, args.tone * 1e6, args.search * 1e6)
            else:
                r = d.measure_wideband(x1, x2, fs)
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired, ValueError):
        print("  (Pluto not answering, retrying)")
        return None
    r = {k: (float(v) if isinstance(v, (float, np.floating)) else v) for k, v in r.items()}
    r["delta_db"] = d.db(r["p1"]) - d.db(r["p2"])
    r["snr1"] = d.db(r["p1"]) - d.db(r["n1"]) if r["n1"] > 0 else float("nan")
    r["snr2"] = d.db(r["p2"]) - d.db(r["n2"]) if r["n2"] > 0 else float("nan")
    return r


def summarize(angle, reads, min_snr):
    ok = [r for r in reads if r["ok"]]
    if not ok:
        return dict(angle=angle, n=len(reads), n_ok=0, used=False)
    dd = np.array([r["delta_db"] for r in ok])
    s1, s2 = np.median([r["snr1"] for r in ok]), np.median([r["snr2"] for r in ok])
    ph = np.exp(1j * np.radians([r["phase"] for r in ok]))
    extra = {}
    if "per" in ok[0]:  # dDB range over the frequencies (median over passes per frequency): how much multipath there is
        fd = {}
        for r in ok:
            for q in r["per"]:
                if q["seen"]:
                    fd.setdefault(q["f"], []).append(q["delta_db"])
        m = [float(np.median(v)) for v in fd.values()]
        extra = dict(freq_lo_db=min(m), freq_hi_db=max(m), n_freqs=len(m))
    return dict(**extra, angle=angle, n=len(reads), n_ok=len(ok), delta_db=float(np.median(dd)),
                spread_db=float(dd.max() - dd.min()), snr1=float(s1), snr2=float(s2),
                phase=float(np.degrees(np.angle(ph.mean()))), phase_r=float(abs(ph.mean())),
                used=bool(min(s1, s2) >= min_snr))


def write_curve(path, points, meta):
    used = [p for p in points if p["used"]]
    c = dict(angle_deg=[p["angle"] for p in used], delta_db=[p["delta_db"] for p in used], points=points, meta=meta)
    Path(path).write_text(json.dumps(c, indent=1) + "\n")


def report(path, points):
    print(f"\n{'angle':>6} {'dDB':>7} {'spread':>6} {'SNR1':>5} {'SNR2':>5} {'phase':>6}  used")
    for p in sorted(points, key=lambda p: p["angle"]):
        if p["n_ok"]:
            print(f"{p['angle']:+6.1f} {p['delta_db']:+7.2f} {p['spread_db']:6.2f} {p['snr1']:5.1f} {p['snr2']:5.1f} "
                  f"{p['phase']:+6.0f}  {'yes' if p['used'] else 'no (weak)'}")
        else:
            print(f"{p['angle']:+6.1f}  no valid reading")
    used = [p for p in points if p["used"]]
    zeros = [p["delta_db"] for p in used if p["angle"] == 0]
    if len(zeros) > 1:
        print(f"0 deg repeats: {', '.join(f'{z:+.2f}' for z in zeros)} dB (max - min {max(zeros) - min(zeros):.2f})")
    if len({p["angle"] for p in used}) < 2:
        return
    try:
        a, dd = d.load_cal(path)
    except SystemExit as e:
        print(e)
        return
    print(f"usable stretch (monotonic around 0): {a.min():+.0f} to {a.max():+.0f} deg, dDB {dd.min():+.1f} to {dd.max():+.1f}")
    near = [(p["angle"], p["delta_db"]) for p in used if abs(p["angle"]) <= 15]
    if len({x for x, _ in near}) >= 2:
        k = np.polyfit(*zip(*near), 1)[0]
        print(f"slope within +-15 deg: {k:+.2f} dB/deg (paper estimate for a +-30 deg squint: about -0.5)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--uri", default="ip:192.168.2.1")
    ap.add_argument("--fc", type=float, default=5819.0, help="LO, MHz")
    ap.add_argument("--fs", type=float, default=20, help="MS/s")
    ap.add_argument("--rfbw", type=float, help="analog filter, MHz (default = fs)")
    ap.add_argument("--gain", type=int, default=60, help="manual RX gain, both channels")
    ap.add_argument("--ms", type=float, default=52, help="capture length per reading, ms")
    ap.add_argument("--tone", type=float, help="CW tone mode: tone offset from fc, MHz (wideband if omitted)")
    ap.add_argument("--search", type=float, default=0.2, help="tone search half-width, MHz")
    ap.add_argument("--n", type=int, help="readings (passes with --freqs) per angle, default 10 (2 with --freqs)")
    ap.add_argument("--freqs", help="frequency mode: phone TX frequencies A:B:STEP MHz, inclusive (e.g. 5730:5870:20)")
    ap.add_argument("--phone", default="192.168.0.103:5555", help="adb device of the phone TX app")
    ap.add_argument("--lo-offset", type=float, default=0.5, help="frequency mode: Pluto LO = f - this, MHz")
    ap.add_argument("--settle", type=float, default=0.05, help="frequency mode: wait after retuning, s")
    ap.add_argument("--seen-snr", type=float, default=15, help="frequency mode: stronger channel SNR that counts as "
                    "the tone being there, dB")
    ap.add_argument("--min-snr", type=float, default=6, help="weaker channel median SNR needed for the curve, dB")
    ap.add_argument("--out", help="curve file (default cal/df_pattern_<time>.json)")
    ap.add_argument("--label", default="", help="stored with every reading and in the curve file")
    ap.add_argument("--log", default="logs/pattern_sweep.jsonl", help="every single reading")
    args = ap.parse_args()
    args.rfbw = args.rfbw or args.fs
    args.freq_list = []
    if args.freqs:
        if args.tone is None:
            ap.error("--freqs needs --tone (offset of the tone from the Pluto LO, e.g. 0.4 with --lo-offset 0.5)")
        a, b, s = map(float, args.freqs.split(":"))
        args.freq_list = [round(x, 3) for x in np.arange(a, b + s / 2, s)]
    args.n = args.n or (2 if args.freq_list else 10)
    fs = args.fs * 1e6
    n = int(args.ms * 1e-3 * fs)
    start = datetime.datetime.now()
    out = args.out or f"cal/df_pattern_{start:%Y%m%d_%H%M}.json"
    meta = dict(start=start.isoformat(timespec="seconds"), label=args.label, fc=args.fc, fs=args.fs, rfbw=args.rfbw,
                gain=args.gain, ms=args.ms, tone=args.tone, n=args.n, min_snr=args.min_snr,
                freqs=args.freq_list, lo_offset=args.lo_offset if args.freq_list else None)

    d.configure(args)
    mode = f"tone {args.tone:+.3f} MHz" if args.tone is not None else "wideband, burst-gated"
    if args.freq_list:
        mode += f", {len(args.freq_list)} freqs {args.freq_list[0]:g}-{args.freq_list[-1]:g} MHz (phone {args.phone})"
    print(f"{args.fc:.1f} MHz, gain {args.gain} dB, {mode}, {args.n} readings per angle -> {out}")
    print("Angle = source seen from the mount, + = right (turn the mount LEFT for +). r redo, u undo, q finish.")
    points = []
    log = open(args.log, "a")
    try:
        while True:
            try:
                cmd = input("\nangle> ").strip().lower()
            except EOFError:
                break
            if cmd in ("q", "quit"):
                break
            if cmd == "u":
                if points:
                    print(f"dropped {points.pop()['angle']:+.1f}")
                    write_curve(out, points, meta)
                continue
            if cmd == "r":
                if not points:
                    continue
                angle = points.pop()["angle"]
                print(f"redo {angle:+.1f}")
            else:
                try:
                    angle = float(cmd)
                except ValueError:
                    print("type an angle in degrees, r, u or q")
                    continue
            reads = []
            while len(reads) < args.n:
                r = take(args, fs, n)
                if r is None:
                    continue
                reads.append(r)
                t = datetime.datetime.now().isoformat(timespec="milliseconds")
                log.write(json.dumps(dict(time=t, label=args.label, curve=out, angle=angle, **r)) + "\n")
                print(f"  {r['delta_db']:+6.2f}" if r["ok"] else "     --", end="", flush=True)
            log.flush()
            p = summarize(angle, reads, args.min_snr)
            points.append(p)
            write_curve(out, points, meta)
            if not p["n_ok"]:
                print(f"\n{angle:+.1f} deg: no valid reading ({reads[0].get('why', '')}), kept out of the curve")
                continue
            print(f"\n{angle:+.1f} deg: dDB {p['delta_db']:+.2f} (spread {p['spread_db']:.2f}), SNR {p['snr1']:.1f} / "
                  f"{p['snr2']:.1f}, phase {p['phase']:+.0f} (r {p['phase_r']:.2f}), {p['n_ok']}/{p['n']} valid"
                  + ("" if p["used"] else ", WEAK: kept out of the curve"))
            if "freq_lo_db" in p:
                print(f"  over {p['n_freqs']} freqs dDB {p['freq_lo_db']:+.1f} to {p['freq_hi_db']:+.1f} "
                      f"(range {p['freq_hi_db'] - p['freq_lo_db']:.1f} dB: multipath)")
            if p["spread_db"] > 1:
                print("  unsteady (spread > 1 dB): check nobody moved, consider r")
            prev = [q for q in points[:-1] if q["angle"] == angle and q["n_ok"]]
            if prev:
                print(f"  repeat of {angle:+.1f}: {p['delta_db'] - prev[-1]['delta_db']:+.2f} dB against the last time")
    except KeyboardInterrupt:
        print()
    finally:
        log.close()
        if args.freq_list:  # back where df_live and a single-frequency sweep expect the tone
            try:
                phone_freq(args, args.fc + args.lo_offset).wait(timeout=10)
                d.attr(args.uri, "-c", "ad9361-phy", "altvoltage0", "frequency", str(int(args.fc * 1e6)))
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
                print("could not retune the phone/Pluto back to --fc")
    report(out, points)
    print(f"curve: {out}  (df_live.py --cal {out})")


if __name__ == "__main__":
    main()
