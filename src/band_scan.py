#!/usr/bin/env python3
"""5.8 GHz band scan: find every analog FPV and DJI Mavic (O3) transmitter without knowing its frequency, then dwell
on each for its type, frequency and dDB (RX1 - RX2). Method and offline results: docs/findings/band_scan.md (20 Nov 2026).

1. Sweep: Pluto at 20 MS/s, 12 ms per step, steps --step MHz apart, keeping the middle +-step/2 of each.
2. Floor = median over the steps per channel and offset bin (the receiver's floor shape is the same at every step,
   a source fills only 1-2 steps at any offset). Excess = psd / floor - 1, both channels, stitched, smoothed 4 MHz.
3. Humps above --thr, strongest first: width < 3 MHz = artefact; narrow and peaky = FPV (dwell on its carrier, dDB from
   the band power over the sweep floor), but "burst" if it is not there in most 1 ms blocks of the dwell (steady());
   else a 12 ms dwell: CP contrast > --cp-thr = Mavic (dDB from the CP), else "wide" (unknown wideband, e.g. Wi-Fi).
   A Mavic within 20 MHz of one already found is the same one.

Usage:
    python3 src/band_scan.py                                    # sweep until Ctrl-C, Pluto at --uri
    python3 src/band_scan.py --count 3 --gain 56 --save logs/scan_bench   # also keep the raw step spectra (floor check)
    python3 src/band_scan.py --sim "fpv:5806:-8:+3,mav:5780:0:-2"         # no Pluto: recordings over the HackRF floor
                                                            # (kind:MHz:SNR dB:dDB, SNR as in docs/findings/band_scan.md)
"""
import argparse
import datetime
import json
import time
from pathlib import Path

import numpy as np

import df_live

FS = 20e6
CHANNELS = {}                                     # MHz -> "R5" (or "F8/R7" for a shared frequency)
for band, fr in (("A", (5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725)),
                 ("B", (5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866)),
                 ("E", (5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945)),
                 ("F", (5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880)),
                 ("R", (5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917))):
    for i, f in enumerate(fr):
        CHANNELS[f] = CHANNELS[f] + "/" + f"{band}{i + 1}" if f in CHANNELS else f"{band}{i + 1}"

# hump centre minus the carrier / channel centre, from the recordings (docs/findings/band_scan.md): FPV FM video puts its power a
# bit above the carrier; the Mavic plateau is slightly lopsided
BIAS = {"fpv": 0.75, "mav": 0.62, "wide": 0.0}
BW = 0.25                                         # spectrum bin, MHz
NF = df_live.BAND_NF
FO = np.fft.fftshift(np.fft.fftfreq(NF, 1 / FS)) / 1e6


class Bins:
    """250 kHz bins of the middle +-half MHz of a capture."""

    def __init__(self, half):
        self.keep = np.abs(FO) < half
        self.idx = np.floor((FO[self.keep] + half) / BW).astype(int)
        self.nb = int(round(2 * half / BW))
        self.cnt = np.bincount(self.idx, None, self.nb)
        self.c = -half + BW * (np.arange(self.nb) + 0.5)        # bin centres, MHz from the LO
        self.dc = np.abs(self.c) < 0.4                           # Pluto DC
        self.sig = (np.abs(self.c) >= df_live.BAND[0]) & (np.abs(self.c) <= df_live.BAND[1])

    def spec(self, x):
        p = np.fft.fftshift(df_live.psd(x - x.mean()))
        return np.bincount(self.idx, p[self.keep], self.nb) / self.cnt


class Pluto:
    def __init__(self, args):
        self.a, self.n = args, args.n
        args.fc = args.start + args.step / 2
        df_live.configure(args)
        self.fc = args.fc

    def get(self, fc):
        self.tune(fc)
        return df_live.capture(self.a, self.n)

    def tune(self, fc):
        if fc != self.fc:                     # a lock dwells on one frequency: no retune per capture
            df_live.attr(self.a.uri, "-c", "ad9361-phy", "altvoltage0", "frequency", str(int(round(fc * 1e6))))
            self.fc = fc
            if self.a.settle:
                time.sleep(self.a.settle)

    def set_gain(self, g):
        """head_app scan's auto gain: manual RX gain g dB on both channels, from the next capture on."""
        for ch in ("voltage0", "voltage1"):
            df_live.attr(self.a.uri, "-i", "-c", "ad9361-phy", ch, "hardwaregain", str(g))
        self.a.gain = g                       # check() compares the Pluto's gain with it (a reboot leaves 71)

    def check(self):
        df_live.check_gain(self.a)
        self.fc = None                        # check_gain may have re-applied args.fc: retune on the next get


class Sim:
    """Recorded FPV / Mavic moved to the given frequencies, over the real HackRF floor recording (the test_scan.py
    model): each source band-limited to the capture, its own dDB, the same noise floor shape at every step.
    set_gain (head_app scan's auto gain): from then on the samples are in Pluto units, the empty band at DBFS_56 at
    gain 56 and moving dB for dB with the gain, I and Q clipped at full scale (1) like the 12-bit ADC."""
    D = Path(__file__).resolve().parent.parent     # repo root (captures/)
    DBFS_56 = -38.0             # empty band, gain 56, Pi + Pluto 25 Nov (captures/false_fpv_2026-11-25: -38.1 dBFS)
    gain = None

    def set_gain(self, g):
        self.gain = g

    def __init__(self, spec, n, seed=1):
        self.n, self.rng = n, np.random.default_rng(seed)
        load = lambda p: self._load(self.D / p, 10_000_000)
        self.fpv = load("captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8")
        self.mav = load("captures/mavic_2026-10-13/mavic_5819M5_20Msps_20261013_134317.cs8")
        self.bg = load("captures/fpv_2026-11-12/bg_E3_off_lna40.cs8")
        self.bg /= np.sqrt(np.mean(np.abs(self.bg) ** 2))
        p_fpv, (p_mav_on, n_mav) = np.mean(np.abs(self.fpv[:4_000_000]) ** 2), (33.9, 2.27)   # Mavic in-burst / off
        self.src = []
        for item in spec.split(","):
            kind, f, snr, ddb = item.split(":")
            p = p_fpv if kind == "fpv" else p_mav_on - n_mav
            self.src.append((kind, float(f), np.sqrt(10 ** (float(snr) / 10) / p), float(ddb)))
        self.fsh = np.fft.fftshift(np.fft.fftfreq(n, 1 / FS)) / 1e6

    @staticmethod
    def _load(p, n):
        r = np.fromfile(p, np.int8, count=2 * n)
        x = (r[0::2].astype(np.float32) + 1j * r[1::2].astype(np.float32)).astype(np.complex64)
        return x - x.mean()

    def _piece(self, x):
        i = self.rng.integers(0, len(x) - self.n)
        return x[i:i + self.n]

    def get(self, fc):
        x1, x2 = self._piece(self.bg).copy(), self._piece(self.bg).copy()
        for kind, f, amp, ddb in self.src:
            k = int(round((f - fc) * 1e6 / FS * self.n))
            if abs(k) >= self.n * 0.95:
                continue
            X = np.fft.fftshift(np.fft.fft(self._piece(self.fpv if kind == "fpv" else self.mav)))
            Y = np.zeros_like(X)
            if k >= 0:
                Y[k:] = X[:self.n - k]
            else:
                Y[:self.n + k] = X[-k:]
            Y[np.abs(self.fsh) > 9.5] = 0
            y = (np.fft.ifft(np.fft.ifftshift(Y)) * amp).astype(np.complex64)
            x1 += y * 10 ** (ddb / 40)
            x2 += y * 10 ** (-ddb / 40)
        if self.gain is not None:
            k = np.float32(10 ** ((self.DBFS_56 + self.gain - 56) / 20))
            x1, x2 = ((np.clip(x.real * k, -1, 1) + 1j * np.clip(x.imag * k, -1, 1)).astype(np.complex64)
                      for x in (x1, x2))
        return x1, x2

    def check(self):
        pass


def smooth(e, n):
    """Moving average over n bins, edges padded with the end values (scipy uniform_filter1d 'nearest', numpy only)."""
    p = np.r_[np.full(n // 2, e[0]), e, np.full(n - 1 - n // 2, e[-1])]
    c = np.cumsum(np.r_[0.0, p])
    return (c[n:] - c[:-n]) / n


def sweep(rx, steps, bins):
    """-> f (MHz), smoothed excess s, floor (ch, bin), 1 MHz-smoothed and raw excess, raw spectra P (step, ch, bin)."""
    if hasattr(rx, "sweep_step"):
        return analyse(np.array([rx.sweep_step(float(fc), bins) for fc in steps]), steps, bins)
    return analyse(np.array([[bins.spec(x) for x in rx.get(fc)] for fc in steps]), steps, bins)


def analyse(P, steps, bins):
    """The sweep's spectra P (step, ch, bin) -> what sweep() returns (head_app scan collects P one step at a time)."""
    floor = np.median(P, axis=0)
    E = (P / floor - 1).mean(axis=1)
    E[:, bins.dc] = np.nan
    f = (steps[:, None] + bins.c[None, :]).ravel()
    e = E.ravel()
    bad = np.isnan(e)
    e[bad] = np.interp(f[bad], f[~bad], e[~bad])
    sm = lambda w: smooth(e, int(round(w / BW)))
    return f, sm(4.0), floor, sm(1.0), e, P


def hump(f, s, i):
    """Half-max edges around the peak at i -> (centre, width) MHz."""
    h, lo, hi = s[i] / 2, i, i
    while lo > 0 and s[lo - 1] > h:
        lo -= 1
    while hi < len(s) - 1 and s[hi + 1] > h:
        hi += 1
    return (f[lo] + f[hi]) / 2, f[hi] - f[lo]


def snap(fc):
    c = min(CHANNELS, key=lambda q: abs(q - fc))
    return (c, CHANNELS[c]) if abs(c - fc) <= 2 else (None, None)


def cp(rx, x1, x2):
    """df_live.measure_cp of a dwell. rx.apart (head_app scan with the RF switches, 25 Nov): x1 and x2 are two antennas
    captured one after the other on RX1, so their O3 slot timing differs and measure_cp's joint sum mixes two timings
    (offline, true dDB +4: joint +13, sd 3.4). Then each is measured on its own, as head_app measure_ants does: dDB =
    p1 - p1, contrast the higher one (+3.9, sd 1.2-1.7)."""
    if not getattr(rx, "apart", False):
        return df_live.measure_cp(x1, x2, FS)
    return cp_pair(df_live.measure_cp(x1, x1, FS), df_live.measure_cp(x2, x2, FS))


def cp_pair(a, b):
    """cp's result from the measure_cp of each capture on its own (a = az0, b = az1)."""
    m = a if a["contrast"] >= b["contrast"] else b
    return dict(contrast=m["contrast"], cfo_hz=m["cfo_hz"], snr1=a["snr1"], snr2=b["snr1"], ddb=a["p1"] - b["p1"],
                p1=a["p1"], p2=b["p1"])


# 25 Nov, Pi + the Mavic in the room: false FPV entries at 5785-5805 were bursts of <= 1 ms (Wi-Fi / RC packets?),
# lit in 1-3 of the twelve 1 ms blocks of a capture; analog FPV video is on all the time and lit 12 of 12, also with
# noise added down to 6 dB band SNR. Blocks within 3 dB of the whole capture's band SNR: real FPV 1.00, the bursts at
# most 0.50 (56 captures). Data and test: captures/false_fpv_2026-11-25/README.md.
STEADY, STEADY_BLOCKS = 0.75, 12
_FB = np.abs(np.fft.fftfreq(NF, 1 / FS)) / 1e6
_FB_BAND = (_FB >= df_live.BAND[0]) & (_FB <= df_live.BAND[1])
_FB_NOISE = (_FB >= df_live.BAND_NOISE[0]) & (_FB <= df_live.BAND_NOISE[1])


def steady(x, snr):
    """Fraction of the 1 ms blocks of capture x whose band SNR (as df_live.measure_band) is within 3 dB of snr, the
    whole capture's: ~1 for a signal that is on all the time, low for short bursts."""
    lit = 0
    for b in np.array_split(x - x.mean(), STEADY_BLOCKS):
        p = df_live.psd(b)
        lit += df_live.db(p[_FB_BAND].mean() / np.median(p[_FB_NOISE])) >= snr - 3
    return lit / STEADY_BLOCKS


SPUR_SIDE_FRAC = 0.08     # CW spur (Pluto 40 MHz XO harmonic): <8% of local excess lies outside +-0.4 MHz of peak bin
SPUR_PEAKY = 6.0          # minimum peakiness for pre-dwell narrowband CW spur rejection
SPUR_MAX_EXCESS = 3.0     # only reject weak/moderate CW spurs (<300% 4 MHz excess) before dwelling
MAVIC_3ANT_CP_SCALE = 1.3 # max-of-3 antennas raises 99% noise/Wi-Fi CP contrast tail from 4.6 -> ~5.5 (5.0 -> 6.5)


def is_cw_spur(f, e, near):
    """True when a narrow hump's local excess sits almost entirely within +-0.4 MHz of one raw 250 kHz bin
    (a 0-BW internal CW spur like Pluto's 40 MHz XO harmonics, unlike analog FM FPV which has +-2..4 MHz sidebands)."""
    idx = np.flatnonzero(near)
    if len(idx) == 0:
        return False
    f_pk = f[idx[int(np.argmax(e[idx]))]]
    outer = near & (np.abs(f - f_pk) >= 2.5)
    base = float(np.median(e[outer])) if np.any(outer) else 0.0
    core = near & (np.abs(f - f_pk) <= 0.4)
    side = near & (np.abs(f - f_pk) > 0.4) & (np.abs(f - f_pk) <= 2.5)
    e_core = float(np.maximum(e[core] - base, 0.0).sum())
    e_side = float(np.maximum(e[side] - base, 0.0).sum())
    return (e_side / max(e_core + e_side, 1e-9)) < SPUR_SIDE_FRAC


def find(rx, args, f, s, e1, e, floor, bins):
    s = s.copy()
    out, mavs = [], []
    n_lockable = 0
    for _ in range(args.max_src * 4):
        i = int(np.argmax(s))
        if s[i] < args.thr or n_lockable >= args.max_src:
            break
        c0, w = hump(f, s, i)
        h = float(s[i])
        if w < 3:                                 # mask-edge artefact (a real hump is >= ~4 MHz after smoothing)
            s[np.abs(f - c0) < 2] = -1
            continue
        near = np.abs(f - c0) < 5
        peaky = float(e1[near].max() / max(e[near].mean(), 1e-9))
        r = dict(hump_mhz=round(c0, 2), width_mhz=round(w, 1), excess_pct=round(100 * h, 1), peaky=round(peaky, 2))
        if w < 10 and peaky > args.peaky:
            if peaky > SPUR_PEAKY and h < SPUR_MAX_EXCESS and is_cw_spur(f, e, near):
                idx = np.flatnonzero(near)
                f_pk = f[idx[int(np.argmax(e[idx]))]]
                s[np.abs(f - f_pk) < 3.0] = -1    # narrowband CW spur: mask locally without dwelling or burning a slot
                continue
            s[np.abs(f - c0) < 10] = -1           # FPV with its FM tails
            est = c0 - BIAS["fpv"]
            ch, name = snap(est)
            fc = ch if ch else round(est, 1)
            if hasattr(rx, "dwell_fpv"):
                d = rx.dwell_fpv(fc, bins)
                best_i = int(np.argmax([q["band_snr"] for q in d]))
                r.update(band_snr=round(d[best_i]["band_snr"], 2))
                ps = [q["spec"][bins.sig].mean() for q in d]
                st = d[best_i]["steady"]
            else:
                x1, x2 = rx.get(fc)
                mb = df_live.measure_band(x1, x2, FS)     # what a lock on it measures (head_app scan lists only lockable)
                r.update(band_snr=round(max(mb["snr1"], mb["snr2"]), 2))
                ps = [bins.spec(x1)[bins.sig].mean(), bins.spec(x2)[bins.sig].mean()]
                st = steady(x1 if mb["snr1"] >= mb["snr2"] else x2, max(mb["snr1"], mb["snr2"]))
            p1, p2 = ps[0], ps[1]
            fs_fl = [floor[k][bins.sig].mean() for k in range(len(ps))]
            f1, f2 = fs_fl[0], fs_fl[1]
            ddb = df_live.db(p1 - f1) - df_live.db(p2 - f2) if p1 > f1 and p2 > f2 else float("nan")
            r.update(level=round(df_live.db(max(p / fl for p, fl in zip(ps, fs_fl))), 1))   # dB over the sweep floor
            r.update(kind="fpv", mhz=fc, channel=name, snr1=round(df_live.db(p1 / f1), 2),
                     snr2=round(df_live.db(p2 / f2), 2), ddb=round(ddb, 2))
            r.update(steady=round(st, 2))
            if st < STEADY:
                r["kind"] = "burst"               # not on all the time: not an analog FPV (head_app scan won't list it)
            elif r["level"] >= 1.5 or r.get("band_snr", 0.0) >= 4.0:
                n_lockable += 1
        else:
            span, skirt = np.abs(f - c0) < 8, np.abs(f - c0) < 13   # flat top: an FPV on top of it stays
            s[span] -= np.median(s[span])
            s[skirt] = np.minimum(s[skirt], 0)
            n_cp_ants = 1
            if hasattr(rx, "dwell_mavic"):
                d = rx.dwell_mavic(round(c0, 1), bins)
                n_cp_ants = len(d)
                c = cp_pair(d[0], d[1])
                if len(d) > 2:
                    c["contrast"] = max(q["contrast"] for q in d)
                ps = [q["spec"][bins.sig].mean() for q in d]
            else:
                x1, x2 = rx.get(round(c0, 1))
                c = cp(rx, x1, x2)
                ps = [bins.spec(x1)[bins.sig].mean(), bins.spec(x2)[bins.sig].mean()]
            fs_fl = [floor[k][bins.sig].mean() for k in range(len(ps))]
            r.update(level=round(df_live.db(max(p / fl for p, fl in zip(ps, fs_fl))), 1))
            cp_thr_eff = args.cp_thr * (MAVIC_3ANT_CP_SCALE if n_cp_ants > 2 else 1.0)
            kind = "mav" if c["contrast"] > cp_thr_eff else "wide"
            if kind == "mav" and any(abs(c0 - m) < 20 for m in mavs):
                continue                          # a piece of a Mavic already found (its plateau is lumpy)
            if kind == "mav":
                mavs.append(c0)
                n_lockable += 1
            r.update(kind=kind, mhz=round(c0 - BIAS[kind], 1), contrast=round(c["contrast"], 1))
            if kind == "mav":
                r.update(snr1=round(c["snr1"], 2), snr2=round(c["snr2"], 2), ddb=round(c["ddb"], 2),
                         cfo_hz=round(c["cfo_hz"]))
        out.append(r)
    return out, float(s.max())


def show(k, srcs, resid, secs, thr):
    print(f"sweep {k}: {secs:.1f} s, {len(srcs)} source(s), residual excess {100 * resid:.1f} % (thr {100 * thr:.1f} %)")
    for r in srcs:
        name = {"fpv": "FPV  ", "mav": "Mavic", "wide": "wide ", "burst": "burst"}[r["kind"]]
        ch = f" {r['channel']:6s}" if r.get("channel") else " " * 7
        q = (f"SNR {r['snr1']:6.1f} / {r['snr2']:6.1f}  dDB {r['ddb']:+6.1f}" if "ddb" in r else "")
        cp = f"  CP {r['contrast']:5.1f}" if "contrast" in r else ""
        print(f"  {name} {r['mhz']:7.1f} MHz{ch} width {r['width_mhz']:4.1f}  excess {r['excess_pct']:7.1f} %  "
              f"peaky {r['peaky']:4.1f}{cp}  {q}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--uri", default="ip:192.168.2.1")
    ap.add_argument("--gain", type=int, default=56, help="manual RX gain, both channels")
    ap.add_argument("--start", type=float, default=5640, help="MHz, low edge")
    ap.add_argument("--stop", type=float, default=5960, help="MHz, high edge")
    ap.add_argument("--step", type=float, default=16, help="MHz per step (the middle +-step/2 of 20 MHz is kept)")
    ap.add_argument("--ms", type=float, default=12, help="capture per step and per dwell, ms")
    ap.add_argument("--settle", type=float, default=0, help="wait after each retune, s")
    ap.add_argument("--thr", type=float, default=0.03,
                    help="smoothed excess over the floor for a source (offline noise: 99 %% below 0.024-0.029)")
    ap.add_argument("--peaky", type=float, default=2.5, help="FPV hump: 1 MHz peak / mean within +-5 MHz above this")
    ap.add_argument("--cp-thr", type=float, default=5, help="Mavic CP contrast (noise: 99 %% below 4.6)")
    ap.add_argument("--max-src", type=int, default=8)
    ap.add_argument("--count", type=int, help="stop after this many sweeps")
    ap.add_argument("--label", default="")
    ap.add_argument("--log", default="logs/band_scan.jsonl")
    ap.add_argument("--save", help="directory: keep each sweep's raw step spectra (npz) for a floor check")
    ap.add_argument("--sim", help="no Pluto: kind:MHz:SNR:dDB,... (fpv / mav) over the recorded HackRF floor")
    a = ap.parse_args()
    a.fs, a.rfbw = FS / 1e6, FS / 1e6
    a.n = int(round(a.ms * 1e-3 * FS))
    if not 2 <= a.step <= 18:
        ap.error("--step must be 2..18 MHz (20 MS/s, the filter edges are lost)")
    steps = a.start + a.step / 2 + a.step * np.arange(int(np.ceil((a.stop - a.start) / a.step)))
    if len(steps) < 8:
        ap.error("fewer than 8 steps: the median floor needs most steps free of signal")
    bins = Bins(a.step / 2)
    rx = Sim(a.sim, a.n) if a.sim else Pluto(a)
    if a.save:
        Path(a.save).mkdir(parents=True, exist_ok=True)
    Path(a.log).parent.mkdir(parents=True, exist_ok=True)
    print(f"{len(steps)} steps {steps[0]:.0f}..{steps[-1]:.0f} MHz, {a.ms:g} ms each, gain {a.gain}"
          + (" (simulated)" if a.sim else ""))
    k = 0
    try:
        while a.count is None or k < a.count:
            k += 1
            t0 = time.time()
            rx.check()
            f, s, floor, e1, e, P = sweep(rx, steps, bins)
            t_sweep = time.time() - t0
            srcs, resid = find(rx, a, f, s, e1, e, floor, bins)
            secs = time.time() - t0
            show(k, srcs, resid, secs, a.thr)
            now = datetime.datetime.now().isoformat(timespec="seconds")
            rec = dict(t=now, label=a.label, sweep=k, sim=a.sim, gain=a.gain, start=a.start, stop=a.stop,
                       step=a.step, ms=a.ms, thr=a.thr, sweep_s=round(t_sweep, 2), total_s=round(secs, 2),
                       residual_pct=round(100 * resid, 2), sources=srcs)
            with open(a.log, "a") as fh:
                fh.write(json.dumps(rec) + "\n")
            if a.save:
                np.savez_compressed(Path(a.save) / f"sweep_{now.replace(':', '')}_{k}.npz", P=P, steps=steps,
                                    bins=bins.c, f=f, s=s)
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    main()
