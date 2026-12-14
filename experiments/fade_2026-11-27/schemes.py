"""How much dDB error does the video picture alone put into each way of reading L and R? Offline, E3 HackRF desk
recording (one antenna, drone disarmed, static scene), so the true dDB is 0 dB and any reading is pure error from
the level moving with the picture (50 Hz PAL field, raw_fluct.py).

Schemes (each reading is power-averaged over its window, then dB):
  now        L 6 ms, R 6 ms ~79 ms later at a random field phase (scan lock --lock-ms 6: one antenna per read)
  win N      same with N ms windows (N = 20: one whole PAL field each)
  inter S    one window of W ms, the switch alternating L/R every S ms inside it (both from the same capture)
"""
from pathlib import Path
import numpy as np

R = Path(__file__).resolve().parents[2]
FS, NF, BLK = 20e6, 1024, 0.25e-3          # 0.25 ms blocks
f = np.abs(np.fft.fftfreq(NF, 1 / FS)) / 1e6
BAND = (f >= 0.3) & (f <= 5.0)
W = np.hanning(NF).astype(np.float32)


def levels():
    raw = np.memmap(R / "captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8", np.int8, mode="r")
    blk = int(BLK * FS)
    k = max(1, blk // NF)
    out = []
    step = int(FS)
    for s in range(0, int(17 * FS) - step + 1, step):
        r = np.asarray(raw[2 * s:2 * (s + step)], np.float32)
        x = (r[0::2] + 1j * r[1::2]).astype(np.complex64)
        x -= x.mean()
        nb = len(x) // blk
        fr = x[:nb * blk].reshape(nb, blk)[:, :k * NF].reshape(nb, k, NF)
        S = (np.abs(np.fft.fft(fr * W, axis=2)) ** 2).mean(axis=1)
        out.append(S[:, BAND].mean(1))
    return np.concatenate(out)                 # linear band power per 0.25 ms block


def q(d):
    d = np.abs(d)
    return f"median {np.median(d):4.2f}  p90 {np.percentile(d, 90):4.2f}  p99 {np.percentile(d, 99):4.2f} dB"


def main():
    P = levels()
    n, bms = len(P), BLK * 1e3
    rng = np.random.default_rng(1)
    c = np.r_[0.0, np.cumsum(P)]
    win = lambda i, m: (c[i + m] - c[i]) / m
    print(f"E3: {n} blocks of {bms} ms\n")
    for wms in (6, 12, 20, 40):
        m = int(wms / bms)
        i = rng.integers(0, n - m - int(120 / bms), 4000)
        j = i + ((79 + rng.uniform(0, 20, len(i))) / bms).astype(int)
        d = 10 * np.log10(win(i, m) / win(j, m))
        label = "now (6 ms)" if wms == 6 else f"win {wms} ms"
        print(f"  {label:22s} L and R reads ~79 ms apart: {q(d)}")
    for wms, sms in ((6, 0.25), (6, 0.5), (6, 1.0), (6, 1.5), (20, 0.5)):
        m, k = int(wms / bms), int(round(sms / bms))
        i = rng.integers(0, n - m, 4000)
        d = []
        for s in i:
            seg = P[s:s + m // (2 * k) * 2 * k].reshape(-1, 2 * k)
            d.append(10 * np.log10(seg[:, :k].mean() / seg[:, k:].mean()))
        print(f"  inter {sms:4.2f} ms in {wms:2d} ms     L and R in one capture:  {q(np.array(d))}")


if __name__ == "__main__":
    main()
