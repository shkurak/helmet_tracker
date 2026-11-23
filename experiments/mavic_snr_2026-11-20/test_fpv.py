"""FPV (analog PAL FM video) SNR / dDB on 12 ms two-channel pieces.
band: head_app --band (0.3-5 MHz vs 7.5-9.5 MHz). sync: lag-64 product folded over the PAL line (period searched),
the sync/porch bump against the expected noise level. Noise: white, or the real HackRF background recording."""
import sys, numpy as np
fs = 20e6; L = 240000
rng = np.random.default_rng(3)
def load(path, n):
    raw = np.fromfile(path, dtype=np.int8, count=2 * n)
    x = (raw[0::2].astype(np.float32) + 1j * raw[1::2].astype(np.float32)).astype(np.complex64); return x - x.mean()
import os
D = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))) + '/'   # repo root
fpv = load(D + 'captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8', 60_000_000)
bg = load(D + 'captures/fpv_2026-11-12/bg_E3_off_lna40.cs8', 60_000_000); bg /= np.sqrt(np.mean(np.abs(bg) ** 2))
mav = load(D + 'captures/mavic_2026-10-13/mavic_5819M5_20Msps_20261013_134317.cs8', 60_000_000)
P_FPV = np.mean(np.abs(fpv[:4_000_000]) ** 2)
P_MAV_ON = 33.9; N_MAV = 2.27
def piece(src): i = rng.integers(0, len(src) - L); return src[i:i + L]
def white(): return ((rng.normal(size=L) + 1j * rng.normal(size=L)) * np.sqrt(0.5)).astype(np.complex64)
def real(): return piece(bg)
db = lambda v: 10 * np.log10(v) if v > 0 else float('nan')

BAND, NOISE, NF = (0.3, 5.0), (7.5, 9.5), 4096
fb = np.abs(np.fft.fftfreq(NF, 1 / fs)) / 1e6
bm, nm = (fb >= BAND[0]) & (fb <= BAND[1]), (fb >= NOISE[0]) & (fb <= NOISE[1])
win = np.hanning(NF).astype(np.float32)
def band(x1, x2, base=1.0):
    out = []
    for x in (x1, x2):
        k = len(x) // NF
        psd = (np.abs(np.fft.fft(x[:k * NF].reshape(k, NF) * win, axis=1)) ** 2).mean(0)
        out.append((psd[bm].mean() / base, np.median(psd[nm])))
    (p1, n1), (p2, n2) = out
    d = db(p1 - n1) - db(p2 - n2) if p1 > n1 and p2 > n2 else db(p1) - db(p2)
    return dict(stat=max(db(p1 / n1), db(p2 / n2)), snr=db(p1 / n1), ddb=d)

K, W = 64, 100
PS = np.arange(1279.5, 1280.51, 0.05)
IDX = [(np.arange(L - K) % P).astype(np.int64) for P in PS]
def sync(x1, x2):
    c1 = x1[:-K] * np.conj(x1[K:]); c2 = x2[:-K] * np.conj(x2[K:])
    e = 0.5 * (np.mean(np.abs(x1) ** 2) + np.mean(np.abs(x2) ** 2))
    best = None
    for P, idx in zip(PS, IDX):
        n = int(P)
        f = lambda c: (np.bincount(idx, c.real, n + 1) + 1j * np.bincount(idx, c.imag, n + 1))[:n]
        F1, F2 = f(c1), f(c2)
        k = np.ones(W)
        G1 = np.convolve(np.r_[F1, F1[:W - 1]], k, 'valid'); G2 = np.convolve(np.r_[F2, F2[:W - 1]], k, 'valid')
        i = int(np.argmax(np.abs(G1 + G2)))
        if best is None or abs(G1[i] + G2[i]) > best[0]: best = (abs(G1[i] + G2[i]), G1[i], G2[i], P)
    m = W * (L - K) / 1280                    # products in the bump window
    stat = best[0] / (2 * e * np.sqrt(m))     # noise only: ~ Rayleigh(1/sqrt2) per hypothesis
    return dict(stat=stat, snr=float('nan'), ddb=db(abs(best[1])) - db(abs(best[2])), P=best[3])

G6 = 10 ** (-6 / 20)
def fpv_make(snr, noise, mav_inr=None):
    a = np.float32(np.sqrt(10 ** (snr / 10) / P_FPV))
    def make():
        v = piece(fpv) * a
        x1, x2 = v + noise(), G6 * v + noise()
        if mav_inr is not None:                 # Mavic from the other side (its dDB -6), in-burst power over noise
            m = piece(mav) * np.float32(np.sqrt(10 ** (mav_inr / 10) / (P_MAV_ON - N_MAV)))
            x1, x2 = x1 + G6 * m, x2 + m
        return x1, x2
    return make
def mav_make(snr, noise):
    a = np.float32(np.sqrt(10 ** (snr / 10) / (P_MAV_ON - N_MAV)))
    return lambda: (lambda m: (m + noise(), G6 * m + noise()))(piece(mav) * a)
BASE = {}
def methods(noise_name):
    b = BASE.get(noise_name, 1.0)
    return [('band', lambda x1, x2: band(x1, x2)), ('band+base', lambda x1, x2: band(x1, x2, b)), ('sync', sync)]
def run(make, n, noise_name):
    res = {k: [] for k, _ in methods(noise_name)}
    for _ in range(n):
        x1, x2 = make()
        for k, f in methods(noise_name): res[k].append(f(x1, x2))
    return res
THR = {}
def calib(noise_name, noise):
    # band baseline: in-band / noise-ref ratio of the receiver floor alone (what a no-signal calibration would store)
    r = []
    for _ in range(30):
        x = noise(); k = L // NF
        psd = (np.abs(np.fft.fft(x[:k * NF].reshape(k, NF) * win, axis=1)) ** 2).mean(0)
        r.append(psd[bm].mean() / np.median(psd[nm]))
    BASE[noise_name] = float(np.mean(r))
    res = run(lambda: (noise(), noise()), 120, noise_name)
    THR[noise_name] = {k: np.percentile([r['stat'] for r in v], 99) for k, v in res.items()}
    print(f'[{noise_name} noise] floor baseline {db(BASE[noise_name]):+.2f} dB; 99 % noise-only thresholds:',
          {k: round(float(v), 2) for k, v in THR[noise_name].items()})
def report(title, res, noise_name, true_ddb=None):
    print(title)
    for k, v in res.items():
        s = np.array([r['stat'] for r in v]); d = np.array([r['ddb'] for r in v])
        det = np.mean(s > THR[noise_name][k])
        line = f'    {k:9s} detect {det * 100:4.0f} %  stat med {np.median(s):7.2f}  dDB med {np.nanmedian(d):+5.1f} sd {np.nanstd(d):4.1f}'
        if true_ddb is not None: line += f'  |err|<2 dB {np.mean(np.abs(d - true_ddb) < 2) * 100:4.0f} %'
        print(line)
N = 30
for name, noise in (('white', white), ('real', real)):
    print(f'\n======== {name} noise ========')
    calib(name, noise)
    print('FPV alone, RX2 = RX1 - 6 dB (true dDB +6), FPV power over noise in 20 MHz:')
    for snr in (10, 0, -5, -10, -13, -16, -20, -25):
        report(f'  FPV {snr:+d} dB', run(fpv_make(snr, noise), N, name), name, +6)
    print('Mavic alone (should NOT count as FPV), in-burst SNR:')
    for snr in (10, 0):
        report(f'  Mavic {snr:+d} dB', run(mav_make(snr, noise), N, name), name)
    print('FPV (true dDB +6) + co-channel Mavic from the other side (Mavic dDB -6), Mavic in-burst INR:')
    for snr in (0, -10):
        for inr in (0, 10):
            report(f'  FPV {snr:+d}, Mavic INR {inr:+d}', run(fpv_make(snr, noise, inr), N, name), name, +6)
