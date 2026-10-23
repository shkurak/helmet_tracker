"""Validate a frequency-mode sweep against a calibration sweep: angle from amplitude (dDB) and from RX2/RX1 phase.

Both curves come from the calibration sweep's log (per angle: power averaged over frequencies for dDB, circular mean
for the phase). For each validation reading: the angle from the frequency-averaged values, and the rms error when
each single frequency is used on its own against the same averaged curves.
  python3 experiments/validate_amp_phase.py "<cal label>" "<validation label>" [--phase-range 15]
"""
import json
import sys

import numpy as np


def load(label):
    rows = [json.loads(l) for l in open("logs/pattern_sweep.jsonl") if f'"label": "{label}"' in l]
    by = {}
    for r in rows:
        if r.get("ok"):
            by.setdefault(r["angle"], []).append(r)
    return by


def per_angle(rs):
    """Frequency-averaged dDB and phase, plus per-frequency dDB and phasors (passes averaged)."""
    p1 = np.mean([[q["p1"] for q in r["per"]] for r in rs], 0)
    p2 = np.mean([[q["p2"] for q in r["per"]] for r in rs], 0)
    z = np.mean([np.exp(1j * np.radians([q["phase"] for q in r["per"]])) for r in rs], 0)
    return 10 * np.log10(p1.mean() / p2.mean()), z.mean(), 10 * np.log10(p1 / p2), z


cal_label, val_label = sys.argv[1], sys.argv[2]
prange = float(sys.argv[sys.argv.index("--phase-range") + 1]) if "--phase-range" in sys.argv else 15
cal = {a: per_angle(rs) for a, rs in load(cal_label).items()}
val = {a: per_angle(rs) for a, rs in load(val_label).items()}

# amplitude curve: monotonic stretch around 0 (as df_live.load_cal)
ang = np.array(sorted(cal))
dd = np.array([cal[a][0] for a in ang])
lo = hi = int(np.argmin(np.abs(ang)))
while lo > 0 and dd[lo - 1] < dd[lo]:
    lo -= 1
while hi < len(ang) - 1 and dd[hi + 1] > dd[hi]:
    hi += 1
aa, ad = ang[lo:hi + 1], dd[lo:hi + 1]
# phase curve: within +-prange, unwrapped from 0 deg outwards, relative to the 0 deg phasor
pa = ang[np.abs(ang) <= prange]
z0 = cal[0.0][1]
ph = np.unwrap(np.angle([cal[a][1] / z0 for a in pa]))
order = np.argsort(ph)
print(f"amplitude curve {aa.min():+.0f}..{aa.max():+.0f} deg; phase curve {pa.min():+.0f}..{pa.max():+.0f} deg, "
      f"{np.degrees(np.polyfit(pa, ph, 1)[0]):+.1f} deg phase per deg")


def amp_angle(x):
    return float(np.interp(x, ad, aa)) if ad[0] <= x <= ad[-1] else float("nan")


def ph_angle(z):
    p = np.angle(z / z0)
    p = p + 2 * np.pi * np.round((np.interp(0, pa, ph) - p) / (2 * np.pi))  # wrap nearest the curve's range
    return float(np.interp(p, ph[order], pa[order])) if ph.min() <= p <= ph.max() else float("nan")


print(f"\n{'true':>6} | {'amp':>6} {'err':>5} {'1-freq rms':>10} | {'phase':>6} {'err':>5} {'1-freq rms':>10}")
ea, ep, sa, sp = [], [], [], []
for a in sorted(val):
    d, z, df, zf = val[a]
    a1, p1 = amp_angle(d), ph_angle(z)
    fa = np.array([amp_angle(x) - a for x in df])
    fp = np.array([ph_angle(x) - a for x in zf])
    ra = np.sqrt(np.nanmean(fa ** 2)) if np.isfinite(fa).any() else float("nan")
    rp = np.sqrt(np.nanmean(fp ** 2)) if np.isfinite(fp).any() else float("nan")
    print(f"{a:+6.1f} | {a1:+6.1f} {a1 - a:+5.1f} {ra:7.1f} ({np.isfinite(fa).sum()}) | {p1:+6.1f} {p1 - a:+5.1f} "
          f"{rp:7.1f} ({np.isfinite(fp).sum()})")
    if abs(a) <= prange:
        ea.append(a1 - a); ep.append(p1 - a); sa += list(fa); sp += list(fp)
r = lambda v: np.sqrt(np.nanmean(np.square(v)))
print(f"\nwithin +-{prange:g} deg: rms error amp {r(ea):.2f} deg, phase {r(ep):.2f} deg (freq-averaged); "
      f"single frequency amp {r(sa):.2f}, phase {r(sp):.2f}")
