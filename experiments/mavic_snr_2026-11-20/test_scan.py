"""Simulated 5.8 GHz band scan with a Pluto at 20 MS/s: find every FPV and Mavic, then dwell on each and get dDB.
Sweep: 20 steps of 16 MHz (keep the middle +-8 MHz of each 12 ms capture), 5640-5960 MHz. Each step's two channels =
the recordings shifted to their (random) frequencies, band-limited to the capture, each source with its own dDB,
plus noise (the real HackRF floor recording, or white). Floor shape = median over the steps (no no-signal capture).
Candidates = humps of the smoothed excess over that floor; dwell 12 ms on each: CP contrast > 5 -> Mavic (CP dDB),
else FPV (band dDB)."""
import numpy as np
from scipy.ndimage import uniform_filter1d
fs = 20e6; L = 240000; rng = np.random.default_rng(7)
import os
D = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))) + '/'   # repo root
def load(path, n):
    raw = np.fromfile(path, dtype=np.int8, count=2 * n)
    x = (raw[0::2].astype(np.float32) + 1j * raw[1::2].astype(np.float32)).astype(np.complex64); return x - x.mean()
fpv = load(D + 'captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8', 40_000_000)
bg = load(D + 'captures/fpv_2026-11-12/bg_E3_off_lna40.cs8', 40_000_000); bg /= np.sqrt(np.mean(np.abs(bg) ** 2))
mav = load(D + 'captures/mavic_2026-10-13/mavic_5819M5_20Msps_20261013_134317.cs8', 40_000_000)
P_FPV = np.mean(np.abs(fpv[:4_000_000]) ** 2); P_MAV_ON, N_MAV = 33.9, 2.27
db = lambda v: 10 * np.log10(v) if v > 0 else float('nan')
def piece(src): i = rng.integers(0, len(src) - L); return src[i:i + L]
NOISE = {'real': lambda: piece(bg),
         'white': lambda: ((rng.normal(size=L) + 1j * rng.normal(size=L)) * np.sqrt(0.5)).astype(np.complex64)}
CH = sorted({5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725, 5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866, 5705, 5685,
             5665, 5645, 5885, 5905, 5925, 5945, 5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880, 5658, 5695, 5732, 5769,
             5806, 5843, 5917})
fsh = np.fft.fftshift(np.fft.fftfreq(L, 1 / fs)) / 1e6
def shifted(src, amp, dmhz):
    """src piece moved by dmhz inside the 20 MHz capture, without wrapping (what falls outside is lost)."""
    X = np.fft.fftshift(np.fft.fft(piece(src)))
    k = int(round(dmhz * 1e6 / fs * L))
    Y = np.zeros_like(X)
    if k >= 0: Y[k:] = X[:L - k]
    else: Y[:L + k] = X[-k:]
    Y[np.abs(fsh) > 9.5] = 0                      # Pluto analog filter (20 MHz), crude
    return (np.fft.ifft(np.fft.ifftshift(Y)) * amp).astype(np.complex64)
def capture(fc, sources, noise):
    x1, x2 = noise(), noise()
    for kind, f0, snr, ddb in sources:
        d = f0 - fc
        if abs(d) >= 19: continue
        if kind == 'fpv': src, a = fpv, np.sqrt(10 ** (snr / 10) / P_FPV)
        else: src, a = mav, np.sqrt(10 ** (snr / 10) / (P_MAV_ON - N_MAV))
        y = shifted(src, a, d)
        x1 = x1 + y * 10 ** (ddb / 40); x2 = x2 + y * 10 ** (-ddb / 40)
    return x1, x2
# ---- per-step spectrum, 250 kHz bins, middle +-8 MHz
NF = 4096; win = np.hanning(NF).astype(np.float32)
fo = np.fft.fftshift(np.fft.fftfreq(NF, 1 / fs)) / 1e6
BW = 0.25; keep = np.abs(fo) < 8; bins = np.floor((fo[keep] + 8) / BW).astype(int); NB = int(16 / BW)
bc = -8 + BW * (np.arange(NB) + 0.5); dc = np.abs(bc) < 0.4
def spec(x):
    k = len(x) // NF
    p = np.fft.fftshift((np.abs(np.fft.fft(x[:k * NF].reshape(k, NF) * win, axis=1)) ** 2).mean(0))
    return np.bincount(bins, p[keep], NB) / np.bincount(bins, None, NB)
STEPS = 5648 + 16 * np.arange(20)
def sweep(sources, noise):
    P = np.array([[spec(x) for x in capture(fc, sources, noise)] for fc in STEPS])   # (step, ch, bin)
    E = (P / np.median(P, axis=0) - 1).mean(1)                                        # excess over the floor
    E[:, dc] = np.nan
    f = (STEPS[:, None] + bc[None, :]).ravel(); e = E.ravel()
    e[np.isnan(e)] = np.interp(f[np.isnan(e)], f[~np.isnan(e)], e[~np.isnan(e)])
    return f, uniform_filter1d(e, 16, mode='nearest'), np.median(P, axis=0), uniform_filter1d(e, 4, mode='nearest'), e
def candidates(f, s, thr, n=99):
    out = []; s = s.copy()
    while len(out) < n:
        i = int(np.argmax(s))
        if s[i] < thr: return out
        h = s[i] / 2; lo, hi = i, i
        while lo > 0 and s[lo - 1] > h: lo -= 1
        while hi < len(s) - 1 and s[hi + 1] > h: hi += 1
        out.append(((f[lo] + f[hi]) / 2, f[hi] - f[lo], float(s[i])))
        s[max(lo - 8, 0):hi + 9] = -1             # the whole hump (plus the smoothing) is used up
    return out
# ---- dwell measurements (head_app measure_band / measure_cp, copied)
bf = np.abs(np.fft.fftfreq(NF, 1 / fs)) / 1e6; bm, nm = (bf >= 0.3) & (bf <= 5), (bf >= 7.5) & (bf <= 9.5)
def band_ddb(x1, x2):
    o = []
    for x in (x1, x2):
        k = len(x) // NF; p = (np.abs(np.fft.fft(x[:k * NF].reshape(k, NF) * win, axis=1)) ** 2).mean(0)
        o.append((p[bm].mean(), np.median(p[nm])))
    (p1, n1), (p2, n2) = o
    return db(p1 - n1) - db(p2 - n2) if p1 > n1 and p2 > n2 else db(p1) - db(p2)
sig = (np.abs(bc) >= 0.3) & (np.abs(bc) <= 5)
def floor_ddb(x1, x2, fl):
    p1, p2 = spec(x1)[sig].mean() - fl[0][sig].mean(), spec(x2)[sig].mean() - fl[1][sig].mean()
    return db(p1) - db(p2) if p1 > 0 and p2 > 0 else float('nan')
CN, CW, CS = 1333, 94, 10000; cidx = np.arange(L - CN) % CS
def cp(x1, x2):
    def fold(x):
        x = x - x.mean(); c = x[:-CN] * np.conj(x[CN:])
        F = np.bincount(cidx, c.real, CS) + 1j * np.bincount(cidx, c.imag, CS)
        return np.convolve(np.r_[F, F[:CW - 1]], np.ones(CW), 'valid')
    G1, G2 = fold(x1), fold(x2); M = np.abs(G1 + G2 - (G1 + G2).mean()); far = np.ones(CS, bool); pk = []
    for _ in range(7):
        p = int(np.argmax(M)); pk.append(p)
        M[np.arange(p - 1000, p + 1001) % CS] = 0; far[np.arange(p - 300, p + 301) % CS] = False
    B1, B2 = G1[far].mean(), G2[far].mean(); S1, S2 = (G1[pk] - B1).sum(), (G2[pk] - B2).sum()
    bgv = (G1 + G2 - B1 - B2)[far]
    return abs(S1 + S2) / (np.sqrt(7) * np.sqrt(np.mean(np.abs(bgv) ** 2))), db(abs(S1)) - db(abs(S2))
# ---- hump-centre bias of each signal type (clean, on its own)
def hump_bias(kind):
    src = [(kind, 5800.0, 20, 0)]; f, s, _, _, _ = sweep(src, NOISE['white']); c = candidates(f, s, 0.05 * s.max())[0]
    return c[0] - 5800.0, c[1]
BIAS = {}
for k in ('fpv', 'mav'):
    BIAS[k], w = hump_bias(k); print(f'{k}: hump centre {BIAS[k]:+.2f} MHz from the carrier/centre, half-max width {w:.1f} MHz (smoothed)')
def pick_fpv(exclude, n):
    out = []
    while len(out) < n:
        c = float(rng.choice(CH))
        if 5650 <= c <= 5950 and all(abs(c - e) >= 25 for e in exclude + out): out.append(c)
    return out
def scenario(name):
    m = float(rng.integers(5735 * 2, 5840 * 2)) / 2; dd = lambda: float(rng.uniform(-6, 6))
    if name == 'none': return []
    if name == 'strong': f1, f2 = pick_fpv([m], 2); return [('mav', m, 5, dd()), ('fpv', f1, 10, dd()), ('fpv', f2, 0, dd())]
    if name == 'weak': f1, f2 = pick_fpv([m], 2); return [('mav', m, 0, dd()), ('fpv', f1, -8, dd()), ('fpv', f2, -14, dd())]
    if name == 'limit': f1, f2 = pick_fpv([m], 2); return [('mav', m, -5, dd()), ('fpv', f1, -18, dd()), ('fpv', f2, -22, dd())]
    if name == 'overlap':
        o = m + float(rng.choice([-1, 1])) * float(rng.uniform(8, 15)); f2, = pick_fpv([m, o], 1)
        return [('mav', m, 5, dd()), ('fpv', o, 0, dd()), ('fpv', f2, 0, dd())]
import sys
SCENS = sys.argv[2].split(',') if len(sys.argv) > 2 else ('none', 'strong', 'weak', 'overlap')
for nn in (sys.argv[1].split(',') if len(sys.argv) > 1 else ('real', 'white')):
    noise = NOISE[nn]
    mx = [candidates(*sweep([], noise)[:2], 0)[0][2] for _ in range(40)]
    thr = 1.2 * np.percentile(mx, 99)
    print(f'\n===== {nn} noise: noise-only max smoothed excess p99 {np.percentile(mx, 99) * 100:.2f} %, threshold {thr * 100:.2f} %')
    for scen in SCENS:
        stats = {}; false = 0; ntr = 15; FALSE = []
        for _ in range(ntr):
            src = scenario(scen); f, s, fl, e4, e = sweep(src, noise); used = set(); mavs = []
            for _ in range(12):
                c = candidates(f, s, thr, 1)
                if not c: break
                c0, w, h = c[0]
                x1, x2 = capture(round(c0 * 10) / 10, src, noise); con, cdd = cp(x1, x2)
                win5 = np.abs(f - c0) < 5; peaky = e4[win5].max() / max(e[win5].mean(), 1e-9)
                if w < 3: s[np.abs(f - c0) < 2] = -1; continue          # mask-edge artefact (a real hump is >= ~4 MHz smoothed)
                kind = 'fpv' if w < 10 and peaky > 2.5 else ('mav' if con > 5 else 'wide')
                est = c0 - BIAS[kind]
                est = c0 - BIAS.get(kind, 0)
                if kind != 'fpv':     # flat-top: take its level off its span (an FPV on top stays), clamp the skirts
                    span = np.abs(f - c0) < 8; s[span] -= np.median(s[span]); sk = np.abs(f - c0) < 13; s[sk] = np.minimum(s[sk], 0)
                    ddb = cdd
                    if kind == 'mav' and any(abs(c0 - m) < 20 for m in mavs): continue   # a piece of a Mavic already found
                    if kind == 'mav': mavs.append(c0)
                else:                 # FPV with its FM tails: +-10 MHz
                    s[np.abs(f - (est + BIAS['fpv'])) < 10] = -1
                    xx = capture(round(est * 10) / 10, src, noise); ddb = band_ddb(*xx); fdb = floor_ddb(*xx, fl)
                j = min(range(len(src)), key=lambda j: abs(src[j][1] - est), default=None)
                if j is None or abs(src[j][1] - est) > 8 or j in used:
                    false += 1; FALSE.append((kind, round(est - src[j][1], 1) if j is not None else None, round(h * 100, 1))); continue
                used.add(j); t = src[j]; key = j
                stats.setdefault(key, []).append((kind == t[0], est - t[1], ddb - t[3],
                                                  t[0] == 'fpv' and min(CH, key=lambda q: abs(q - est)) == t[1],
                                                  (fdb - t[3]) if kind == 'fpv' else np.nan))

        print(f'  {scen}: false candidates {false} in {ntr} sweeps')
        if FALSE: print('    false (type, offset from nearest source MHz, height %):', FALSE[:12])
        for j, t in enumerate(scenario(scen) if scen != 'none' else []):
            key = f'{t[0]} {t[2]:+d} dB'; v = stats.get(j, [])
            if not v: print(f'    {key:12s} found 0/{ntr}'); continue
            ok, fe, de, sn, fd = map(np.array, zip(*v))
            print(f'    {key:12s} found {len(v):2d}/{ntr}  type ok {ok.mean() * 100:3.0f} %  freq err med {np.median(np.abs(fe)):.2f} '
                  f'max {np.abs(fe).max():.1f} MHz' + (f'  channel ok {sn.mean() * 100:3.0f} %' if t[0] == 'fpv' else '') +
                  f'  dDB err med {np.nanmedian(np.abs(de)):.1f} max {np.nanmax(np.abs(de)):.1f}' + (f'  with sweep floor: med {np.nanmedian(np.abs(fd)):.1f} max {np.nanmax(np.abs(fd)):.1f}' if t[0] == 'fpv' else ''))
