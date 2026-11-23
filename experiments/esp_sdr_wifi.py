#!/usr/bin/env python3
"""Wi-Fi traffic meter on an ESP32-C5 running ESPARGOS ESP-SDR firmware.

Sweeps Wi-Fi channels, takes raw IQ snapshots (CAP20, 10-bit) at 20 MS/s and
finds packet bursts by energy. Bursts >= 25 us are classified by waveform:
ofdm = 802.11a/g/n/ac (cyclic prefix), dsss = 802.11b (1 us symbols), other = neither
(e.g. Bluetooth, video links); short = too brief to tell (ACKs, fragments).
The analog filter is narrowed to --bw MHz: left open, neighbours alias in at 20 MS/s.

Snapshots are 16380 samples (0.82 ms) with gaps between them, so "busy" is the
fraction of sampled time a channel was occupied, not a full packet log.

Protocol: esp-sdr docs/protocol.md (ASCII commands, DATA <n> <crc32> <us> + payload).

  python3 experiments/esp_sdr_wifi.py --band 5 --snaps 20
  python3 experiments/esp_sdr_wifi.py --chan 36 40 44 --watch
  python3 experiments/esp_sdr_wifi.py --chan 149 --snaps 50 --save logs/c5_ch149.npz
"""
import argparse
import sys
import time
import zlib

import numpy as np
import serial

RATE_CODE = {80: 0, 40: 1, 20: 2, 10: 3, 8: 4, 4: 5}
CH24 = list(range(1, 14))
CH5 = [36, 40, 44, 48, 52, 56, 60, 64, 100, 104, 108, 112, 116, 120, 124, 128,
       132, 136, 140, 144, 149, 153, 157, 161, 165]


def chan_mhz(ch):
    return 2407 + 5 * ch if ch <= 14 else 5000 + 5 * ch


class EspSdr:
    def __init__(self, port):
        self.s = serial.Serial(port, 2000000, timeout=2)
        self.s.reset_input_buffer()
        nonce = str(int(time.time() * 1000))
        self.s.write(f"SYNC {nonce}\n".encode())
        deadline = time.time() + 5
        while time.time() < deadline:
            if self.s.readline().decode(errors="replace").strip() == f"SYNC {nonce}":
                break
        else:
            raise RuntimeError("no SYNC echo: is the viewer tab still connected?")

    def cmd(self, line):
        self.s.write((line + "\n").encode())
        reply = self.s.readline().decode(errors="replace").strip()
        if not reply or reply.startswith("ERR"):
            raise RuntimeError(f"{line!r} -> {reply!r}")
        return reply

    def capture(self, n, msps):
        h = self.cmd(f"CAP20 {n} {RATE_CODE[msps]}").split()
        if h[0] != "DATA":
            raise RuntimeError(f"unexpected reply {h}")
        n, crc = int(h[1]), int(h[2], 16)
        raw = self.s.read((n * 20 + 7) // 8)
        if zlib.crc32(raw) != crc:
            raise RuntimeError("capture CRC mismatch")
        return unpack20(raw, n)


def unpack20(raw, n):
    """20-bit samples LSB-first: bits 0-9 = I, 10-19 = -Q, signed 10-bit."""
    b = np.frombuffer(raw + b"\0" * 3, np.uint8).astype(np.uint64)
    pairs = (len(raw) + 4) // 5
    b = b[:pairs * 5].reshape(-1, 5)
    w40 = b[:, 0] | b[:, 1] << 8 | b[:, 2] << 16 | b[:, 3] << 24 | b[:, 4] << 32
    w = np.stack([w40 & 0xFFFFF, w40 >> 20], 1).reshape(-1)[:n].astype(np.int64)
    i = w & 0x3FF
    q = (w >> 10) & 0x3FF
    i = np.where(i >= 512, i - 1024, i)
    q = np.where(q >= 512, q - 1024, q)
    return (i - 1j * q).astype(np.complex64)


def bursts(x, floor, msps, thr_db=6.0, min_us=4.0):
    """Return [(start, length)] of runs where 1 us averaged power > floor + thr."""
    k = max(1, msps)  # samples per microsecond
    p = np.convolve(np.abs(x) ** 2, np.ones(k) / k, "same")
    on = p > floor * 10 ** (thr_db / 10)
    edges = np.flatnonzero(np.diff(np.r_[0, on.astype(np.int8), 0]))
    out = [(a, b - a) for a, b in zip(edges[::2], edges[1::2]) if b - a >= min_us * k]
    return out, p


def ofdm_score(seg, msps):
    """802.11a/g/n/ac OFDM: each 4 us symbol starts with a copy (0.8 us cyclic prefix)
    of its last 0.8 us. Fold the lag-3.2 us product over symbols; peak ~1 for OFDM."""
    lag, L, sym = int(3.2 * msps), int(0.8 * msps), int(4 * msps)
    c = seg[:-lag] * np.conj(seg[lag:])
    e = 0.5 * (np.abs(seg[:-lag]) ** 2 + np.abs(seg[lag:]) ** 2)
    m = len(c) // sym * sym
    if m < 3 * sym:
        return 0.0
    C, E = c[:m].reshape(-1, sym).sum(0), e[:m].reshape(-1, sym).sum(0)
    cs = np.convolve(np.r_[C, C[:L]], np.ones(L), "valid")[:sym]
    es = np.convolve(np.r_[E, E[:L]], np.ones(L), "valid")[:sym]
    return float(np.max(np.abs(cs) / es))


def dsss_score(seg, msps):
    """802.11b DSSS/CCK: 1 us symbols, so the lag-1 us product has a steady phase up to
    the DBPSK/DQPSK data; the 4th power removes it. ~1 for DSSS, ~0 for noise/OFDM."""
    lag = msps
    z = seg[lag:] * np.conj(seg[:-lag])
    a = np.abs(z)
    return float(np.abs(np.sum(z ** 4 / np.maximum(a, 1e-9) ** 3)) / max(np.sum(a), 1e-9))


def classify(x, a, ln, msps):
    seg = x[a + 5 * msps: a + ln - msps]  # skip the first 5 us (AGC settling)
    if len(seg) < 25 * msps:
        return "short"
    if ofdm_score(seg, msps) > 0.4:
        return "ofdm"
    if dsss_score(seg, msps) > 0.5:
        return "dsss"
    return "other"


def measure(sdr, ch, snaps, msps, n, keep=None):
    sdr.cmd(f"FREQ {chan_mhz(ch)}")
    caps = [sdr.capture(n, msps) for _ in range(snaps)]
    if keep is not None:
        keep[ch] = np.array(caps)
    for x in caps:  # remove DC (LO leakage) per snapshot
        x -= x.mean()
    # Noise floor: low percentile of 1 us power across all snapshots on this channel.
    k = max(1, msps)
    pw = [np.convolve(np.abs(x) ** 2, np.ones(k) / k, "valid") for x in caps]
    floor = float(np.percentile(np.concatenate(pw), 10))
    busy = total = 0
    lens, peaks, kinds = [], [], dict(ofdm=0, dsss=0, other=0, short=0)
    for x in caps:
        bl, p = bursts(x, floor, msps)
        total += len(x)
        for a, ln in bl:
            busy += ln
            lens.append(ln / msps)
            peaks.append(10 * np.log10(p[a:a + ln].max() / floor))
            kinds[classify(x, a, ln, msps)] += 1
    return dict(ch=ch, mhz=chan_mhz(ch), floor_db=10 * np.log10(floor), busy=100 * busy / total,
                bursts=len(lens), **kinds, med_us=float(np.median(lens)) if lens else 0.0,
                peak_db=float(max(peaks)) if peaks else 0.0)


def bar(pct, width=20):
    f = int(round(min(pct, 100) / 100 * width))
    return "#" * f + "." * (width - f)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--band", choices=["2.4", "5", "all"], default="5")
    ap.add_argument("--chan", type=int, nargs="+", help="explicit channel numbers")
    ap.add_argument("--snaps", type=int, default=20, help="snapshots per channel")
    ap.add_argument("--msps", type=int, default=20, choices=sorted(RATE_CODE))
    ap.add_argument("--samples", type=int, default=16380)
    ap.add_argument("--bw", type=int, default=18,
                    help="analog bandwidth MHz (C5: 11-48, 0 = open); open at 20 MS/s aliases neighbours in")
    ap.add_argument("--watch", action="store_true", help="repeat the sweep until Ctrl-C")
    ap.add_argument("--save", help="write raw IQ snapshots to this .npz")
    a = ap.parse_args()

    chans = a.chan or {"2.4": CH24, "5": CH5, "all": CH24 + CH5}[a.band]
    sdr = EspSdr(a.port)
    sdr.cmd(f"BANDWIDTH {a.bw}")
    print(sdr.cmd("INFO"), "|", sdr.cmd("GAIN?"), "| bw", a.bw, file=sys.stderr)
    keep = {} if a.save else None
    try:
        while True:
            t0 = time.time()
            print(f"\n{'ch':>4} {'MHz':>5} {'floor':>6} {'busy%':>6} {'':20} {'bursts':>6} "
                  f"{'ofdm':>5} {'dsss':>5} {'other':>5} {'short':>5} {'med_us':>7} {'peak_dB':>7}")
            for ch in chans:
                r = measure(sdr, ch, a.snaps, a.msps, a.samples, keep)
                print(f"{r['ch']:>4} {r['mhz']:>5} {r['floor_db']:6.1f} {r['busy']:6.1f} {bar(r['busy'])} "
                      f"{r['bursts']:>6} {r['ofdm']:>5} {r['dsss']:>5} {r['other']:>5} {r['short']:>5} "
                      f"{r['med_us']:7.0f} {r['peak_db']:7.1f}", flush=True)
            dt = time.time() - t0
            print(f"sweep {dt:.1f} s, {len(chans) * a.snaps / dt:.1f} snapshots/s, "
                  f"{a.samples / a.msps:.0f} us each", file=sys.stderr)
            if not a.watch:
                break
    except KeyboardInterrupt:
        pass
    finally:
        sdr.cmd("RELEASE")
    if keep:
        np.savez_compressed(a.save, msps=a.msps, **{f"ch{c}": v for c, v in keep.items()})
        print(f"saved {a.save}", file=sys.stderr)


if __name__ == "__main__":
    main()
