"""What makes the FPV band level jump by ~1 dB within a few ms? Offline, raw I/Q only.

1. captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8: HackRF, E3 FPV 5665 MHz, 2 m, drone DISARMED (props still),
   17 s contiguous at 20 MS/s. Level per 0.5 ms block for two measures:
     band  = df_live's FPV band, 0.3-5 MHz from the carrier (both sides)
     total = everything 0.3-8 MHz from the carrier (FM video is constant-envelope: the total should not move with the
             picture, the 0.3-5 part can)
   -> same-antenna level change at lags 0.5 ms .. 4 s, and the strongest periods in the block series.
2. captures/false_fpv_2026-11-25/a8_ref/raw_first4.npz: Pi + Pluto, A8 5725 in the room, 12 ms captures through the
   switches. Same measures inside each 12 ms capture.
"""
import sys
from pathlib import Path
import numpy as np

R = Path(__file__).resolve().parents[2]
FS, NF = 20e6, 1024
f = np.abs(np.fft.fftfreq(NF, 1 / FS)) / 1e6
BAND = (f >= 0.3) & (f <= 5.0)
TOTAL = (f >= 0.3) & (f <= 8.0)
W = np.hanning(NF).astype(np.float32)


def block_levels(x, blk):
    """x complex -> (band dB, total dB) per block of blk samples (whole FFT frames inside each block)."""
    k = blk // NF
    nb = len(x) // blk
    fr = x[:nb * blk].reshape(nb, blk)[:, :k * NF].reshape(nb, k, NF)
    S = (np.abs(np.fft.fft(fr * W, axis=2)) ** 2).mean(axis=1)
    return 10 * np.log10(S[:, BAND].mean(1)), 10 * np.log10(S[:, TOTAL].mean(1))


def q(d):
    d = np.abs(d)
    return f"median {np.median(d):4.2f}  p90 {np.percentile(d, 90):4.2f}"


def lags_report(name, L, blk_ms, lags_ms):
    print(f"  {name}:")
    for lag in lags_ms:
        k = int(round(lag / blk_ms))
        if 0 < k < len(L):
            print(f"    lag {lag:7.1f} ms: {q(L[k:] - L[:-k])} dB")


def e3():
    p = R / "captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8"
    raw = np.memmap(p, np.int8, mode="r")
    n = min(len(raw) // 2, int(17 * FS))
    blk = int(0.5e-3 * FS)
    bands, totals = [], []
    step = int(1 * FS)
    for s in range(0, n - step + 1, step):
        r = np.asarray(raw[2 * s:2 * (s + step)], np.float32)
        x = (r[0::2] + 1j * r[1::2]).astype(np.complex64)
        x -= x.mean()
        b, t = block_levels(x, blk)
        bands.append(b); totals.append(t)
    B, T = np.concatenate(bands), np.concatenate(totals)
    print(f"E3 HackRF desk, {len(B)} blocks of 0.5 ms ({len(B) * 0.5e-3:.1f} s); band sd {B.std():.2f} dB, total sd {T.std():.2f} dB")
    lags = [0.5, 1, 2, 3, 5, 10, 20, 40, 80, 160, 500, 1000, 4000]
    lags_report("band 0.3-5 MHz", B, 0.5, lags)
    lags_report("total 0.3-8 MHz", T, 0.5, lags)
    # strongest periods of the band series
    for name, L in (("band", B), ("total", T)):
        y = L - L.mean()
        sp = np.abs(np.fft.rfft(y * np.hanning(len(y)))) ** 2
        fr = np.fft.rfftfreq(len(y), 0.5e-3)
        ok = fr > 1
        top = np.argsort(sp[ok])[::-1][:6]
        print(f"  {name} strongest lines (Hz): " + ", ".join(f"{fr[ok][i]:.2f}" for i in sorted(top)))
    # what an alternate-blocks pairing would leave (same antenna, so the truth is 0 dB)
    for seg_ms in (0.5, 1, 3):
        k = int(round(seg_ms / 0.5))
        m = len(B) // (2 * k) * 2 * k
        Bp = 10 ** (B[:m].reshape(-1, 2 * k) / 10)
        a, b = Bp[:, :k].mean(1), Bp[:, k:].mean(1)
        # 6 ms windows: average 6/(2*seg) pairs
        per = max(1, int(round(6 / (2 * seg_ms))))
        mm = len(a) // per * per
        d = 10 * np.log10(a[:mm].reshape(-1, per).mean(1) / b[:mm].reshape(-1, per).mean(1))
        print(f"  band, A/B alternating every {seg_ms} ms inside 6 ms: {q(d)} dB")
    return B


def a8():
    d = np.load(R / "captures/false_fpv_2026-11-25/a8_ref/raw_first4.npz")
    blk = int(0.25e-3 * FS) // NF * NF or NF
    print(f"\nA8 Pluto room, 8 captures of 12 ms, blocks of {blk / FS * 1e3:.3f} ms")
    allB, allT = [], []
    for k in d.files:
        r = d[k].astype(np.float32) / 2048
        x = (r[:, 0] + 1j * r[:, 1]).astype(np.complex64)
        x -= x.mean()
        b, t = block_levels(x, blk)
        allB.append(b); allT.append(t)
        print(f"  {k}: band {' '.join(f'{v:5.1f}' for v in b[::4])}")
    bm = blk / FS * 1e3
    for name, Ls in (("band 0.3-5 MHz", allB), ("total 0.3-8 MHz", allT)):
        print(f"  {name}:")
        for lag in (0.25, 0.5, 1, 2, 3, 5, 10):
            k = int(round(lag / bm))
            dd = np.concatenate([L[k:] - L[:-k] for L in Ls if len(L) > k])
            print(f"    lag {lag:5.2f} ms: {q(dd)} dB")


if __name__ == "__main__":
    what = sys.argv[1:] or ["e3", "a8"]
    if "e3" in what:
        e3()
    if "a8" in what:
        a8()
