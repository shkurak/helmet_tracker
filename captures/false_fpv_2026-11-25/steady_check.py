"""25 Nov: the numbers behind band_scan.steady() from this folder's captures. Run from the repo root:
    python3 captures/false_fpv_2026-11-25/steady_check.py"""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, 'src')
import df_live, band_scan as bs

D = Path(__file__).parent
false = [json.loads(l) for l in open(D / 'features.jsonl') if json.loads(l)['fc'] != 5725.0]   # 5725 there: FPV was off
real = [json.loads(l) for l in open(D / 'a8_ref/features.jsonl')]


def lit(r):
    return np.mean(np.array(r['blocks']) >= r['snr'] - 3)


fl, rl = [lit(r) for r in false if r['snr'] >= 6], [lit(r) for r in real if r['snr'] >= 6]
print(f"captures >= 6 dB band SNR: bursts (5797.9 / 5805) n {len(fl)}, lit fraction max {max(fl):.2f}; "
      f"A8 n {len(rl)}, min {min(rl):.2f}")
# the real A8 made weak with added noise, through band_scan.steady itself
R = np.load(D / 'a8_ref/raw_first4.npz')
rng = np.random.default_rng(2)
for target in (6, 8, 10, 14):
    st, S = [], []
    for k in R.files:
        x = (R[k][:, 0] + 1j * R[k][:, 1]).astype(np.complex64) / 2048
        x = x - x.mean()
        for _ in range(4):
            lo, hi = 1e-6, 10.0
            for _ in range(30):                       # noise power for the target band SNR (bisection)
                g = np.sqrt(lo * hi)
                y = x + np.sqrt(g / 2) * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x))).astype(np.complex64)
                s = df_live.measure_band(y, y, bs.FS)['snr1']
                lo, hi = (g, hi) if s > target else (lo, g)
            S.append(s)
            st.append(bs.steady(y, s))
    print(f"A8 + noise, band SNR {np.median(S):4.1f}: steady min {min(st):.2f}")
