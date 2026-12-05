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

Frequency mode (--freqs, tone only), against indoor multipath: each update is one pass over the frequencies. The
phone TX app (mavicfinder.hackrftx) is retuned in place over adb and the Pluto LO follows at f - --lo-offset; the tone
power of each channel is averaged (linear) over the frequencies before dDB. On exit the phone goes back to
--fc + --lo-offset and the Pluto to --fc. 4 frequencies 40 MHz apart: ~1.7 s per update, ~1 deg indoors (23 Oct).

--phone-sweep (with --freqs, no adb, for the field): the phone app sweeps by itself (its "Frequency sweep" with the
same list, a fixed dwell per frequency, looping) and the Pluto follows: it tunes to the next frequency and captures
until the tone is there in both halves of a capture at the same level, i.e. the capture did not straddle a hop. A
frequency the phone has already left, or not seen within one sweep cycle, is dropped. Set --dwell to the app's dwell.

--rx1-right: the right antenna is on RX1 (the stand on 23 Oct; since 24 Oct it is wired RX1 = left again). Only the
bar and the side guess change; the angle from --cal is right either way if the curve was recorded with the same wiring.

--switch-gpio PIN (on the Pi, third antenna): an SPDT RF switch (HMC849A) in front of RX2, its CTRL on this BCM GPIO
(e.g. 17 = header pin 11), EN grounded. --switch 0 / 1 holds CTRL low / high; --switch alt (default) flips it before
every update, so the lines alternate between the two panels. Each line shows the CTRL level (sw), it is logged, and
the --avg history is kept per level. One --cal is applied to both levels for now (a curve per pair comes later).
Each capture is a new iio_readdev buffer, so no samples from before the flip get into it.

  python3 src/df_live.py --tone 0.25 --label "table test"
  python3 src/df_live.py --fc 5819.5 --cal cal/df_pattern.json
  python3 src/df_live.py --fc 5819.0 --freqs 5750:5870:40 --tone 0.4 --ms 10 --gain 50 --cal cal/df_pattern_20261023_2115_mirrored.json
"""
import argparse
import datetime
import json
import subprocess
import time
from pathlib import Path

import numpy as np

ADB = str(Path.home() / "Android/Sdk/platform-tools/adb")
APP = "mavicfinder.hackrftx/.MainActivity"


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


class FastCapture:
    """One libiio buffer kept open (python3-libiio, libiio 0.2x API) instead of an iio_readdev process per capture.
    Pi Zero 2 W, 25 Nov (libiio 0.26), 12 ms at 20 MS/s: iio_readdev 160-180 ms per capture; open buffer, 4 channels
    66 ms + 22 ms to convert, RX1 only (rx1_only, 2 channels, the switch modes) 34 + 16 ms: USB-bound (~28 MB/s).
    Freshness (20 dB gain step, then refills): with kbufs=1 the first refill after the change already has the new level
    (43 ms); with 2 the first is stale. So read(fresh=True) throws kbufs - 1 refills away first.
    Returns (x1, x2) like capture(); x2 is None with rx1_only."""

    def __init__(self, uri, n, kbufs=1, rx1_only=False):
        import iio                              # only here: the iio_readdev path needs no bindings
        self.ctx = iio.Context(uri)
        self.dev = self.ctx.find_device("cf-ad9361-lpc")
        self.chans = ("voltage0", "voltage1") if rx1_only else ("voltage0", "voltage1", "voltage2", "voltage3")
        for c in self.dev.channels:
            if not c.output:
                c.enabled = c.id in self.chans
        self.dev.set_kernel_buffers_count(kbufs)
        self.kbufs, self.n = kbufs, n
        self.buf = iio.Buffer(self.dev, n, False)

    def read(self, fresh=True):
        for _ in range(self.kbufs - 1 if fresh else 0):
            self.buf.refill()
        self.buf.refill()
        d = np.frombuffer(self.buf.read(), np.int16).reshape(-1, len(self.chans)).astype(np.float32) / 2048
        x1 = d[:, 0] + 1j * d[:, 1]
        return x1, (d[:, 2] + 1j * d[:, 3] if len(self.chans) == 4 else None)

    def set_attr(self, dev, chan, attr, value, output=False):
        """An attribute through this context (e.g. the RX gain), while the buffer holds the Pluto."""
        self.ctx.find_device(dev).find_channel(chan, output).attrs[attr].value = str(value)

    def close(self):
        """Free the buffer, then the context (the Buffer holds the device, so it goes first); the Pluto is free for
        iio_readdev / iio_attr again."""
        import gc
        self.buf = self.dev = None
        self.ctx = None
        gc.collect()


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
    """Tone power from averaged FFTs (x2 None: RX1 only). Powers are linear, full scale = 1, noise scaled to the tone's bins."""
    m = len(x1) // nfft * nfft
    w = np.hanning(nfft)
    X1 = np.fft.fftshift(np.fft.fft(x1[:m].reshape(-1, nfft) * w, axis=1), axes=1)
    S1 = (np.abs(X1) ** 2).mean(0)
    if x2 is None:              # RX1 only (FastCapture rx1_only, the switch modes): channel 2 = channel 1, half the maths
        S2, C = S1, S1.astype(complex)
    else:
        X2 = np.fft.fftshift(np.fft.fft(x2[:m].reshape(-1, nfft) * w, axis=1), axes=1)
        S2 = (np.abs(X2) ** 2).mean(0)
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


# Analog FPV video (continuous FM ~+-4 MHz, no gaps): power density over BAND (|f - fc|, MHz; the centre is left out:
# Pluto DC + a HackRF replay's LO leak) against the density in NOISE near the edges of a 20 MS/s capture, same capture
# and channel (pluto_band.py idea). Offline (captures/fpv_2026-11-12/README.md): dDB good to ~-10 dB FPV power over
# the 20 MHz noise if the floor is flat; a non-flat floor pulls dDB towards 0 (band_scan.py uses its sweep floor instead).
BAND, BAND_NOISE, BAND_NF = (0.3, 5.0), (7.5, 9.5), 4096


def psd(x, nf=BAND_NF):
    """Averaged Hann power spectrum (FFT order, unnormalised)."""
    k = len(x) // nf
    w = np.hanning(nf).astype(np.float32)
    return (np.abs(np.fft.fft(x[:k * nf].reshape(k, nf) * w, axis=1)) ** 2).mean(axis=0)


def band_pn(x, fs):
    """One channel's numbers for measure_band: (in-band power, noise density)."""
    f = np.abs(np.fft.fftfreq(BAND_NF, 1 / fs)) / 1e6
    p = psd(x)
    return p[(f >= BAND[0]) & (f <= BAND[1])].mean(), np.median(p[(f >= BAND_NOISE[0]) & (f <= BAND_NOISE[1])])


def band_detail(x, fs, nblk=12, nspec=32):
    """band_pn of one capture plus detail for the log (user, 26 Nov), all from the same FFT segments as psd():
    the band SNR (dB) of each of nblk equal time blocks (12 ms -> 1 ms: bursts, fading within the capture) and a coarse
    spectrum, nspec bins from the low to the high edge of the capture, dB over the noise density.
    -> ((p, n), blocks, spec)."""
    nf = BAND_NF
    k = len(x) // nf
    w = np.hanning(nf).astype(np.float32)
    S = np.abs(np.fft.fft(x[:k * nf].reshape(k, nf) * w, axis=1)) ** 2
    f = np.abs(np.fft.fftfreq(nf, 1 / fs)) / 1e6
    band, noise = (f >= BAND[0]) & (f <= BAND[1]), (f >= BAND_NOISE[0]) & (f <= BAND_NOISE[1])
    P = S.mean(axis=0)
    p, n = P[band].mean(), np.median(P[noise])
    blocks = []
    for g in np.array_split(np.arange(k), nblk):
        Q = S[g].mean(axis=0)
        blocks.append(db(Q[band].mean() / np.median(Q[noise])))
    spec = 10 * np.log10(np.maximum(np.fft.fftshift(P).reshape(nspec, nf // nspec).mean(axis=1) / n, 1e-15))
    return (p, n), blocks, spec


def band_pair(pn1, pn2):
    """measure_band from the band_pn of each channel (scan's lock pairs captures taken one at a time)."""
    (p1, n1), (p2, n2) = pn1, pn2
    d = db(p1 - n1) - db(p2 - n2) if p1 > n1 and p2 > n2 else db(p1) - db(p2)
    return dict(snr1=db(p1 / n1), snr2=db(p2 / n2), ddb=d)


def measure_band(x1, x2, fs):
    """FPV band power. snr = in-band / noise density per channel (0 dB = nothing); ddb noise-subtracted when both
    channels are above their noise, else the raw ratio."""
    return band_pair(band_pn(x1, fs), band_pn(x2, fs))


# DJI O3 video link (LTE-numerology OFDM, 15 kHz subcarriers, CP 4.7 us, 7 symbols per 0.5 ms slot, at 20 MS/s;
# docs/findings/mavic_link.md, 20 Nov 2026). Power can't separate it from the noise (it fills the whole 20 MHz), so use the
# cyclic prefix: x[n] x*[n + 1333] folded over the slot gives 7 bumps of 94 samples. Their phase is the same in both
# channels and all symbols (it depends only on the frequency offset), so they add up. The flat part of the fold
# (noise, and analog FPV video, which correlates at about one PAL line too) is subtracted. Detection = contrast of
# the bumps against that background (pure noise: 99 % below 4.6). Offline on the recording, 12 ms: 100 % at -5 dB
# in-burst SNR, dDB sd 0.9; 0 % false on FPV alone.
CP_N, CP_W, CP_SLOT, CP_SYM, CP_SEP = 1333, 94, 10000, 7, 1000
_cp_idx = {}


def measure_cp(x1, x2, fs):
    """Mavic CP contrast (> 5 = Mavic there), dDB, frequency offset; snr1/2 from the CP correlation, which reads low
    (by ~7 dB at +10, ~4.5 dB at -5 dB in-burst SNR): a relative number. Needs fs = 20 MS/s."""
    n = len(x1) - CP_N
    if n not in _cp_idx:
        _cp_idx[n] = np.arange(n) % CP_SLOT
    idx, k = _cp_idx[n], np.ones(CP_W)

    def fold(x):
        x = x - x.mean()                        # Pluto DC
        c = x[:-CP_N] * np.conj(x[CP_N:])
        e = 0.5 * (np.abs(x[:-CP_N]) ** 2 + np.abs(x[CP_N:]) ** 2)
        F = np.bincount(idx, c.real, CP_SLOT) + 1j * np.bincount(idx, c.imag, CP_SLOT)
        E = np.bincount(idx, e, CP_SLOT)
        w = CP_W - 1                            # circular sliding sum over the CP length
        return np.convolve(np.r_[F, F[:w]], k, 'valid'), np.convolve(np.r_[E, E[:w]], k, 'valid')

    G1, H1 = fold(x1)
    G2, H2 = fold(x2)
    M = np.abs(G1 + G2 - (G1 + G2).mean())
    far = np.ones(CP_SLOT, bool)
    picks = []
    for _ in range(CP_SYM):                     # the 7 symbol starts, at least CP_SEP apart
        p = int(np.argmax(M))
        picks.append(p)
        M[np.arange(p - CP_SEP, p + CP_SEP + 1) % CP_SLOT] = 0
        far[np.arange(p - 300, p + 301) % CP_SLOT] = False
    B1, B2 = G1[far].mean(), G2[far].mean()
    S1, S2 = (G1[picks] - B1).sum(), (G2[picks] - B2).sum()
    E1, E2 = H1[picks].sum(), H2[picks].sum()
    bg = (G1 + G2 - B1 - B2)[far]
    contrast = abs(S1 + S2) / (np.sqrt(CP_SYM) * np.sqrt(np.mean(np.abs(bg) ** 2)))
    r1, r2 = min(abs(S1) / E1, 0.999), min(abs(S2) / E2, 0.999)
    # p1 / p2: CP correlation level per channel, dB (proportional to the signal power; ddb = p1 - p2). 22 Nov: the
    # switch in front of RX1 compares p1 between two captures, the snr reads low non-linearly and would bend the curve.
    p1, p2 = db(abs(S1)), db(abs(S2))
    return dict(contrast=float(contrast), cfo_hz=float(-np.angle(S1 + S2) / (2 * np.pi * CP_N) * fs),
                snr1=db(r1 / (1 - r1)), snr2=db(r2 / (1 - r2)), ddb=p1 - p2, p1=p1, p2=p2)


def parse_freqs(s):
    """'A:B:STEP' MHz, inclusive -> list."""
    a, b, step = map(float, s.split(":"))
    return [round(x, 3) for x in np.arange(a, b + step / 2, step)]


def phone_freq(args, f):
    """Retune the phone's running CW to f MHz (started, not waited for)."""
    return subprocess.Popen([ADB, "-s", args.phone, "shell", "am", "start", "-n", APP, "--es", "freq", f"{f:g}"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def tone_snr(args, x1, x2, fs):
    r = measure_tone(x1, x2, fs, args.tone * 1e6, args.search * 1e6)
    s1 = db(r["p1"]) - db(r["n1"]) if r["n1"] > 0 else float("nan")
    s2 = db(r["p2"]) - db(r["n2"]) if r["n2"] > 0 else float("nan")
    return r, s1, s2


def follow_tone(args, fs, n, f):
    """--phone-sweep: capture at f until a capture holds the tone from start to end. -> (r, s1, s2, seen, tries)."""
    deadline = time.monotonic() + (len(args.freq_list) + 1) * args.dwell
    was_there = False
    tries = 0
    while True:
        tries += 1
        x1, x2 = capture(args, n)
        r, s1, s2 = tone_snr(args, x1, x2, fs)
        h = n // 2
        a, b = tone_snr(args, x1[:h], x2[:h], fs), tone_snr(args, x1[h:], x2[h:], fs)
        on = [max(q[1], q[2]) >= args.seen_snr for q in (a, b)]
        if all(on) and abs(db(a[0]["p1"] + a[0]["p2"]) - db(b[0]["p1"] + b[0]["p2"])) < 3:
            return r, s1, s2, True, tries
        if any(on):
            was_there = True
        elif was_there or time.monotonic() > deadline:  # the phone has moved on, or never came
            return r, s1, s2, False, tries


def measure_freqs(args, fs, n):
    """One pass over args.freq_list: tone power per channel averaged over the frequencies (linear), like measure_tone.
    Frequencies where neither channel sees the tone (phone not retuned in time) are dropped. Pluto errors propagate."""
    per = []
    for f in args.freq_list:
        t0 = time.monotonic()
        p = None if args.phone_sweep else phone_freq(args, f)
        attr(args.uri, "-c", "ad9361-phy", "altvoltage0", "frequency", str(int(round((f - args.lo_offset) * 1e6))))
        if args.phone_sweep:
            r, s1, s2, seen, tries = follow_tone(args, fs, n, f)
        else:
            p.wait(timeout=10)
            time.sleep(args.settle)
            x1, x2 = capture(args, n)
            r, s1, s2 = tone_snr(args, x1, x2, fs)
            seen, tries = bool(max(s1, s2) >= args.seen_snr), 1
        per.append(dict(f=f, p1=float(r["p1"]), p2=float(r["p2"]), n1=float(r["n1"]), n2=float(r["n2"]),
                        delta_db=db(r["p1"]) - db(r["p2"]), snr1=s1, snr2=s2, phase=r["phase"], coh=r["coh"],
                        f_tone=r["f_tone"], seen=seen, tries=tries, wait_s=round(time.monotonic() - t0, 3)))
    good = [q for q in per if q["seen"]]
    r = dict(per=per, n_freqs=len(good))
    if len(good) < len(per) / 2:
        r.update(ok=False, why=f"{len(good)}/{len(per)}f", p1=0.0, p2=0.0, n1=0.0, n2=0.0, phase=0.0, coh=0.0,
                 f_tone=float("nan"))
        return r
    ph = np.exp(1j * np.radians([q["phase"] for q in good])).mean()
    r.update(ok=True, **{k: float(np.mean([q[k] for q in good])) for k in ("p1", "p2", "n1", "n2", "coh")},
             phase=float(np.degrees(np.angle(ph))), f_tone=float(np.median([q["f_tone"] for q in good])))
    return r


def check_gain(args):
    """Frequency mode moves the LO, so a reboot is spotted by the gain instead (a reboot leaves 71 dB, slow_attack)."""
    if float(attr(args.uri, "-i", "-c", "ad9361-phy", "voltage0", "hardwaregain").split()[0]) != args.gain:
        print("  (Pluto lost its settings, probably rebooted: re-applying)")
        configure(args)


def restore_freq(args):
    """Phone and Pluto back to --fc, where the single-frequency tools expect the tone."""
    try:
        if not args.phone_sweep:
            phone_freq(args, args.fc + args.lo_offset).wait(timeout=10)
        attr(args.uri, "-c", "ad9361-phy", "altvoltage0", "frequency", str(int(args.fc * 1e6)))
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
        print("could not retune the phone/Pluto back to --fc")


def add_freq_args(ap):
    ap.add_argument("--freqs", help="frequency mode: phone TX frequencies A:B:STEP MHz, inclusive (e.g. 5750:5870:40)")
    ap.add_argument("--phone", default="192.168.0.103:5555", help="adb device of the phone TX app")
    ap.add_argument("--lo-offset", type=float, default=0.5, help="frequency mode: Pluto LO = f - this, MHz")
    ap.add_argument("--settle", type=float, default=0.05, help="frequency mode: wait after retuning, s")
    ap.add_argument("--seen-snr", type=float, default=15, help="frequency mode: stronger channel SNR that counts as "
                    "the tone being there, dB")
    ap.add_argument("--phone-sweep", action="store_true", help="frequency mode without adb: the phone app sweeps "
                    "--freqs on its own, the Pluto follows by waiting for the tone")
    ap.add_argument("--dwell", type=float, default=0.5, help="--phone-sweep: the app's dwell per frequency, s")


class RfSwitch:
    """CTRL of the RF switch on a Pi GPIO (libgpiod v2, as c3.py). mode '0' / '1' = fixed level, 'alt' = flip per call."""

    def __init__(self, pin, mode, chip="/dev/gpiochip0"):
        import gpiod  # only on the Pi
        from gpiod.line import Direction, Value
        self.pin, self.mode, self.Value = pin, mode, Value
        self.level = 1 if mode == "alt" else int(mode)  # 'alt' starts at 0 on the first next()
        self.req = gpiod.request_lines(chip, consumer="df_live switch", config={
            pin: gpiod.LineSettings(direction=Direction.OUTPUT, output_value=Value.INACTIVE)})

    def next(self):
        """Set CTRL for the coming capture, return its level (0/1)."""
        if self.mode == "alt":
            self.level ^= 1
        return self.set(self.level)

    def set(self, level):
        self.level = level
        self.req.set_value(self.pin, self.Value.ACTIVE if level else self.Value.INACTIVE)
        return level

    def close(self):
        self.req.release()


def _pava_nondec(y):
    """Pool Adjacent Violators Algorithm (PAVA): exact L2 projection onto non-decreasing sequences."""
    blocks = []  # [sum_y, count]
    for v in y:
        blocks.append([float(v), 1])
        while len(blocks) >= 2 and blocks[-2][0] / blocks[-2][1] >= blocks[-1][0] / blocks[-1][1]:
            b = blocks.pop()
            blocks[-1][0] += b[0]
            blocks[-1][1] += b[1]
    out = np.empty(len(y), float)
    idx = 0
    for s, c in blocks:
        out[idx:idx + c] = s / c
        idx += c
    return out


def monotonic_increasing(ang, dd, name="curve", min_slope=0.02):
    """Isotonic (PAVA non-decreasing) projection for elevation curves -> (angles, deltas) with deltas strictly increasing.

    An elevation curve (`head_el_*.json`, angle_deg + = source above helmet front) is physically non-decreasing
    across the front elevation span. Unlike `monotonic()` (which stops at the first dip for azimuth sidelobe
    fold-back), PAVA pools indoor standing-wave dips without truncating the span or inverting sign. Clean
    strictly increasing curves are returned untouched.
    """
    ang, dd = np.asarray(ang, float), np.asarray(dd, float)
    u = np.unique(ang)
    dd = np.array([np.mean(dd[ang == a]) for a in u])
    if len(u) < 2:
        raise SystemExit(f"{name}: need at least 2 distinct angles")
    if np.all(np.diff(dd) > 0):
        return u, dd
    iso0 = _pava_nondec(dd)
    if iso0[-1] <= iso0[0]:
        raise SystemExit(f"{name}: no increasing elevation curve")
    s_min = min(float(min_slope), 0.2 * (iso0[-1] - iso0[0]) / (u[-1] - u[0]))
    if s_min <= 0.0:
        raise SystemExit(f"{name}: no increasing elevation curve")
    d_proj = _pava_nondec(dd - s_min * u) + s_min * u
    return u, d_proj


def load_cal(path, increasing=None):
    """Monotonic stretch of the curve around 0 deg -> (angles, deltas) with deltas increasing, for np.interp.
    Elevation curves (`el_ref` or `d_el` in `ddb_def`, or `increasing=True`) use isotonic PAVA (`monotonic_increasing`)."""
    c = json.loads(Path(path).read_text())
    if increasing is None:
        increasing = bool(c.get("el_ref") or "d_el" in str(c.get("ddb_def", "")))
    if increasing:
        return monotonic_increasing(c["angle_deg"], c["delta_db"], path)
    return monotonic(c["angle_deg"], c["delta_db"], path)


def load_el_cal(path):
    """Load an elevation calibration curve (`head_el_*.json`) with isotonic non-decreasing PAVA."""
    return load_cal(path, increasing=True)


def monotonic(ang, dd, name="curve"):
    """(angles, deltas) of the monotonic stretch around 0 deg, deltas increasing (load_cal for a curve in memory)."""
    ang, dd = np.asarray(ang, float), np.asarray(dd, float)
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
        raise SystemExit(f"{name}: no monotonic stretch around 0 deg")
    return (a, d) if sgn > 0 else (a[::-1], d[::-1])


def angle_from(cal, delta):
    """Angle in deg, or None plus the side when delta lies beyond the monotonic stretch."""
    a, d = cal
    if d[0] <= delta <= d[-1]:
        return float(np.interp(delta, d, a)), None
    edge = a[0] if delta < d[0] else a[-1]
    return None, ("R" if edge > 0 else "L")


def bar(delta, span, width=41):
    """Centre '|', marker towards the stronger side: left of centre when delta > 0 (pass -dDB if RX1 is the right one)."""
    c = width // 2
    pos = int(round(c - np.clip(delta / span, -1, 1) * c))
    s = [" "] * width
    s[c] = "|"
    s[pos] = "#"
    return "".join(s)


def make_parser():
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
    ap.add_argument("--avg", type=int, default=1, help="angle and bar from the median dDB of the last N good updates")
    ap.add_argument("--label", default="", help="stored with every logged line")
    ap.add_argument("--log", default="logs/df_live.jsonl")
    ap.add_argument("--count", type=int, help="stop after this many updates")
    ap.add_argument("--rx1-right", action="store_true", help="the right antenna is on RX1: mirror the bar and side")
    ap.add_argument("--switch-gpio", type=int, help="BCM GPIO driving the RF switch CTRL in front of RX2 (Pi only)")
    ap.add_argument("--switch", choices=("0", "1", "alt"), default="alt",
                    help="--switch-gpio: hold CTRL low / high, or flip it before every update (default)")
    add_freq_args(ap)
    return ap


def parse_args(ap):
    args = ap.parse_args()
    args.rfbw = args.rfbw or args.fs
    args.freq_list = parse_freqs(args.freqs) if args.freqs else []
    if args.freq_list and args.tone is None:
        ap.error("--freqs needs --tone (offset of the tone from the Pluto LO, e.g. 0.4 with --lo-offset 0.5)")
    if args.phone_sweep and not args.freq_list:
        ap.error("--phone-sweep needs --freqs (the same list as the app's sweep)")
    return args


def run(args, on_update=None):
    """The meter loop: prints a line per update, logs it, and hands the logged record to on_update (df_web)."""
    left, right = ("RX2", "RX1") if args.rx1_right else ("RX1", "RX2")
    fs = args.fs * 1e6
    n = int(args.ms * 1e-3 * fs)
    cal = load_cal(args.cal) if args.cal else None
    if cal:
        print(f"cal {args.cal}: angle from {cal[0].min():+.0f} to {cal[0].max():+.0f} deg, "
              f"dDB {cal[1][0]:+.1f}...{cal[1][-1]:+.1f}")

    sw = RfSwitch(args.switch_gpio, args.switch) if args.switch_gpio is not None else None
    configure(args)
    mode = f"tone {args.tone:+.3f} MHz" if args.tone is not None else "wideband, burst-gated"
    if args.freq_list:
        mode += f", {len(args.freq_list)} freqs {args.freq_list[0]:g}-{args.freq_list[-1]:g} MHz per update"
    print(f"{args.fc:.1f} MHz, {args.fs:g} MS/s, gain {args.gain} dB, {args.ms:g} ms per capture, {mode}. "
          f"{left} = left, {right} = right. Ctrl-C to stop.")
    if sw:
        print(f"RF switch CTRL on GPIO{args.switch_gpio}: " + ("flipped every update" if args.switch == "alt"
                                                              else f"held {args.switch}") + ", sw = level")
    print(("sw " if sw else "") + ("time      SNR1  SNR2    dDB  " if args.avg == 1 else f"time      SNR1  SNR2  dDB{args.avg:<2d} ") + "L" + " " * 39 + "R" + "   angle    phase  coh  " +
          ("f_tone" if args.tone is not None else "duty"))
    log = open(args.log, "a")
    done = 0
    hists = {}  # --avg history per switch level (None without a switch)
    try:
        while args.count is None or done < args.count:
            level = sw.next() if sw else None
            hist = hists.setdefault(level, [])
            try:
                if args.freq_list:
                    check_gain(args)
                    r = measure_freqs(args, fs, n)
                else:
                    if abs(int(attr(args.uri, "-c", "ad9361-phy", "altvoltage0", "frequency")) - args.fc * 1e6) > 1e3:
                        print("  (Pluto lost its settings, probably rebooted: re-applying)")
                        configure(args)
                    x1, x2 = capture(args, n)
                    if args.tone is not None:
                        r = measure_tone(x1, x2, fs, args.tone * 1e6, args.search * 1e6)
                    else:
                        r = measure_wideband(x1, x2, fs)
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired, ValueError):
                print("  (Pluto not answering, retrying)")
                continue
            snr1 = db(r["p1"]) - db(r["n1"]) if r["n1"] > 0 else float("nan")
            snr2 = db(r["p2"]) - db(r["n2"]) if r["n2"] > 0 else float("nan")
            delta = db(r["p1"]) - db(r["p2"])
            weak = not r["ok"] or not min(snr1, snr2) >= args.min_snr
            if not weak:
                hist[:] = (hist + [delta])[-args.avg:]
            dm = float(np.median(hist)) if hist and not weak else delta  # what the angle and the bar use
            ang, side = (angle_from(cal, dm) if cal and not weak else (None, None))
            if weak and r["ok"] and max(snr1, snr2) >= args.min_snr:
                side = "L" if (snr1 > snr2) != args.rx1_right else "R"  # far one in the noise: only the side is known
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
            print((f"{level}  " if sw else "") + f"{t:%H:%M:%S}  {snr1:5.1f} {snr2:5.1f} {dm:+6.2f}  {bar(-dm if args.rx1_right else dm, args.span)}  {a_txt}  "
                  f"{r['phase']:+7.1f}  {r['coh']:.2f}  {extra}", flush=True)
            rec = dict(time=t.isoformat(timespec="milliseconds"), label=args.label, fc=args.fc, fs=args.fs,
                       rfbw=args.rfbw, gain=args.gain, ms=args.ms, tone=args.tone,
                       p1_dbfs=db(r["p1"]), p2_dbfs=db(r["p2"]), n1_dbfs=db(r["n1"]), n2_dbfs=db(r["n2"]),
                       snr1=snr1, snr2=snr2, delta_db=delta, delta_med=dm, avg=args.avg, angle=ang, side=side, weak=weak,
                       rx1_right=args.rx1_right, **({"sw": level} if sw else {}), **{k: r[k] for k in ("ok", "phase", "coh", "duty", "f_tone", "per")
                                                    if k in r})
            log.write(json.dumps(rec) + "\n")
            log.flush()
            if on_update:
                on_update(rec)
            done += 1
    except KeyboardInterrupt:
        print()
    finally:
        log.close()
        if sw:
            sw.close()
        if args.freq_list:
            restore_freq(args)


def main():
    run(parse_args(make_parser()))


if __name__ == "__main__":
    main()
