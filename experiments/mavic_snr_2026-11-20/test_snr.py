"""Mavic SNR / dDB methods on 12 ms two-channel pieces: band (head_app --band), burst (df_live.measure_wideband),
cp (cyclic-prefix correlation folded over the 0.5 ms slot). Mavic recording + added noise, FPV recording alone,
and Mavic with co-channel FPV from another direction."""
import os, sys, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src'))   # df_live
import df_live
fs = 20e6; L = 240000; NCP = 1333; WCP = 94; SLOT = 199997.31 / 20; NSYM = 7
rng = np.random.default_rng(1)
def load(path, n=None):
    raw = np.fromfile(path, dtype=np.int8, count=-1 if n is None else 2 * n)
    x = (raw[0::2].astype(np.float32) + 1j * raw[1::2].astype(np.float32)).astype(np.complex64)
    return x - x.mean()
mav = load('/home/ivan/education/projects/mavic_finder/recordings/mavic_5819M5_20Msps_20261013_134317.cs8')
fpv = load('/home/ivan/education/projects/mavic_finder/captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8', 40_000_000)
# Mavic levels: noise floor from the quietest 10 us bins, signal power inside bursts
b = (np.abs(mav[:20_000_000]) ** 2).reshape(-1, 200).mean(1)
N_REC = np.percentile(b, 5); S_ON = b[b > 2 * N_REC].mean() - N_REC
print(f'Mavic recording: floor {N_REC:.2f}, in-burst signal {S_ON:.1f} -> {10*np.log10(S_ON/N_REC):.1f} dB in-burst SNR')
P_FPV = np.mean(np.abs(fpv[:4_000_000]) ** 2)
def cn(n, var):
    return (rng.normal(size=n) + 1j * rng.normal(size=n)).astype(np.complex64) * np.float32(np.sqrt(var / 2))
def piece(src):
    i = rng.integers(0, len(src) - L); return src[i:i + L]

BAND, NOISE, NF = (0.3, 5.0), (7.5, 9.5), 4096
fb = np.abs(np.fft.fftfreq(NF, 1 / fs)) / 1e6
bm, nm = (fb >= BAND[0]) & (fb <= BAND[1]), (fb >= NOISE[0]) & (fb <= NOISE[1])
win = np.hanning(NF).astype(np.float32)
db = lambda v: 10 * np.log10(v) if v > 0 else float('nan')
def m_band(x1, x2):
    out = []
    for x in (x1, x2):
        k = len(x) // NF
        psd = (np.abs(np.fft.fft(x[:k * NF].reshape(k, NF) * win, axis=1)) ** 2).mean(0)
        out.append((psd[bm].mean(), np.median(psd[nm])))
    (p1, n1), (p2, n2) = out
    d = db(p1 - n1) - db(p2 - n2) if p1 > n1 and p2 > n2 else db(p1) - db(p2)
    return db(p1 / n1), db(p2 / n2), d
def m_burst(x1, x2):
    r = df_live.measure_wideband(x1, x2, fs)
    if not r['ok']: return float('nan'), float('nan'), float('nan')
    return db(r['p1'] / r['n1']), db(r['p2'] / r['n2']), db(r['p1']) - db(r['p2'])
idx = (np.arange(L - NCP) % SLOT).astype(np.int64)
ns = int(np.ceil(SLOT))
def fold(x):
    c = x[:-NCP] * np.conj(x[NCP:]); e = 0.5 * (np.abs(x[:-NCP]) ** 2 + np.abs(x[NCP:]) ** 2)
    F = np.bincount(idx, c.real, ns) + 1j * np.bincount(idx, c.imag, ns); E = np.bincount(idx, e, ns)
    k = np.ones(WCP)
    G = np.convolve(np.r_[F, F[:WCP - 1]], k, 'valid'); H = np.convolve(np.r_[E, E[:WCP - 1]], k, 'valid')
    return G, H
def m_cp(x1, x2):
    """CP bumps only: subtract each channel's slot-flat lag-1333 correlation (analog video correlates at ~1 line too)."""
    G1, H1 = fold(x1); G2, H2 = fold(x2)
    M = np.abs(G1 + G2 - (G1 + G2).mean()); picks = []; far = np.ones(len(M), bool)
    for _ in range(NSYM):                    # 7 symbol starts per slot, at least 1000 samples apart
        p = int(np.argmax(M)); picks.append(p)
        for q in range(p - 1000, p + 1001): M[q % len(M)] = 0
        for q in range(p - 300, p + 301): far[q % len(M)] = False
    B1, B2 = G1[far].mean(), G2[far].mean()            # background: the flat part away from the bumps
    S1, S2 = (G1[picks] - B1).sum(), (G2[picks] - B2).sum()
    E1, E2 = H1[picks].sum(), H2[picks].sum()
    r1, r2 = min(abs(S1) / E1, 0.999), min(abs(S2) / E2, 0.999)
    rho = abs(S1 + S2) / (E1 + E2)
    # contrast: the 7 bumps (same phase, summed) against the spread of the background at 7-pick sums
    bg = (G1 + G2 - B1 - B2)[far]
    contrast = abs(S1 + S2) / (np.sqrt(NSYM) * np.sqrt(np.mean(np.abs(bg) ** 2)))
    return db(r1 / (1 - r1)), db(r2 / (1 - r2)), db(abs(S1)) - db(abs(S2)), rho, contrast
METHODS = [('band', m_band), ('burst', m_burst), ('cp', m_cp), ('cpc', m_cp)]
def stat(name, r):
    """detection statistic per method: band/burst = max SNR (dB), cp = combined rho"""
    return r[4] if name == 'cpc' else r[3] if name == 'cp' else np.nanmax([r[0], r[1]]) if not np.all(np.isnan(r[:2])) else -99

def run(make, n):
    res = {k: [] for k, _ in METHODS}
    for _ in range(n):
        x1, x2 = make()
        cache = {}
        for k, f in METHODS:
            if f not in cache: cache[f] = f(x1, x2)
            res[k].append(cache[f])
    return res

G6 = 10 ** (-6 / 20)                         # Mavic: RX2 6 dB below RX1
def mavic(snr, fpv_inr=None, fpv_db=+6):
    """in-burst SNR on RX1 (dB); optional co-channel FPV at fpv_inr dB over the noise, RX2 fpv_db over RX1"""
    Ntot = S_ON / 10 ** (snr / 10)
    if Ntot < N_REC: raise ValueError
    def make():
        s = piece(mav)
        x1 = s + cn(L, Ntot - N_REC); x2 = G6 * s + cn(L, Ntot - G6 ** 2 * N_REC)
        if fpv_inr is not None:
            v = piece(fpv) * np.float32(np.sqrt(Ntot * 10 ** (fpv_inr / 10) / P_FPV))
            x1 = x1 + v; x2 = x2 + v * np.float32(10 ** (fpv_db / 20))
        return x1, x2
    return make
def noise_only():
    return lambda: (cn(L, 1.0), cn(L, 1.0))
def fpv_only(snr, fpv_db=+6):
    def make():
        v = piece(fpv) * np.float32(np.sqrt(10 ** (snr / 10) / P_FPV))
        return v + cn(L, 1.0), v * np.float32(10 ** (fpv_db / 20)) + cn(L, 1.0)
    return make

N = 40
print('\nnoise only (sets the 99 % detection threshold per method)')
noise = run(noise_only(), 150)
thr = {k: np.nanpercentile([stat(k, r) for r in noise[k]], 99) for k, _ in METHODS}
print('  thresholds:', {k: round(float(v), 3) for k, v in thr.items()}, '(band/burst: max SNR dB, cp: rho)')
def report(title, res, true_ddb=None):
    print(title)
    for k, _ in METHODS:
        a = np.array(res[k], dtype=float)
        det = np.mean([stat(k, r) > thr[k] for r in res[k]])
        d = a[:, 2]; ok = ~np.isnan(d)
        s = f'    {k:5s} detect {det*100:5.0f} %  SNR1 med {np.nanmedian(a[:,0]):6.1f}  dDB med {np.nanmedian(d) if ok.any() else float("nan"):+6.1f} sd {np.nanstd(d) if ok.any() else float("nan"):4.1f}'
        if true_ddb is not None and ok.any():
            s += f'  |err|<2 dB {np.mean(np.abs(d[ok] - true_ddb) < 2) * 100 * ok.mean():4.0f} %'
        print(s)
print('\nMavic alone, RX2 = RX1 - 6 dB (true dDB +6), in-burst SNR on RX1:')
for snr in (10, 5, 0, -5, -8, -10, -12, -15):
    report(f'  SNR {snr:+d} dB', run(mavic(snr), N), +6)
print('\nFPV alone (should NOT count as a Mavic), RX2 = RX1 + 6 dB (FPV dDB -6), FPV power over noise:')
for snr in (0, 10, 20, 30):
    report(f'  FPV {snr:+d} dB', run(fpv_only(snr), N), None)
print('\nMavic (true dDB +6) + co-channel FPV from the other side (FPV dDB -6), FPV power over noise = INR:')
for snr in (5, -5, -10):
    for inr in (0, 10, 20):
        report(f'  Mavic SNR {snr:+d}, FPV INR {inr:+d}', run(mavic(snr, inr), N), +6)
