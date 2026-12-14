"""Field check of the picture effect (26 Nov scan lock logs, cap detail): (1) does a capture's level follow where its
FM energy sits (spectral centroid of the logged 32-bin spectrum)? (2) do az0 and az1 see the same frequency response
(mean of spec_az0 - spec_az1 per bin over a still stretch)? A flat difference = the picture moves both alike, so
reading them together cancels it."""
import json, sys
import numpy as np

BINS = np.arange(32)
FMHZ = -10 + 0.625 * (BINS + 0.5)
IN = np.abs(FMHZ) <= 5.0


def load(path):
    out = []
    for l in open(path):
        r = json.loads(l)
        c = r.get('cap')
        if r.get('mode') != 'scan_lock' or not c or c.get('ant') not in ('az0', 'az1') or 'spec' not in c:
            continue
        imu = r.get('imu') or {}
        if not imu.get('ok') or abs(imu.get('rate', 99)) >= 3 or c['snr'] < 15:
            continue
        out.append((r['cap_t'], c['ant'], c['band_db'], np.array(c['spec'], float)))
    out.sort(key=lambda z: z[0])
    return out


for path in sys.argv[1:]:
    caps = load(path)
    print(f"\n=== {path.split('/')[-1]}: {len(caps)} still captures, SNR >= 15")
    for ant in ('az0', 'az1'):
        t = np.array([c[0] for c in caps if c[1] == ant])
        lv = np.array([c[2] for c in caps if c[1] == ant])
        sp = np.array([c[3] for c in caps if c[1] == ant])
        lin = 10 ** (sp[:, IN] / 10)
        cen = (lin * FMHZ[IN]).sum(1) / lin.sum(1)
        # detrend both against a 3 s running median so slow changes (pointing, distance) drop out
        def hp(v):
            o = np.empty_like(v)
            for i in range(len(v)):
                m = np.abs(t - t[i]) < 1.5
                o[i] = v[i] - np.median(v[m])
            return o
        a, b = hp(lv), hp(cen)
        r = np.corrcoef(a, b)[0, 1]
        k = np.polyfit(b, a, 1)[0]
        res = a - k * b
        print(f"  {ant}: level vs centroid r = {r:+.2f} ({k:+.2f} dB/MHz); level spread (|dev| median/p90) "
              f"{np.median(np.abs(a)):.2f}/{np.percentile(np.abs(a), 90):.2f} -> after removing the centroid part "
              f"{np.median(np.abs(res)):.2f}/{np.percentile(np.abs(res), 90):.2f} dB; centroid sd {cen.std():.2f} MHz")
    # differential response: consecutive az0/az1 pairs
    d = []
    for (t0, a0, _, s0), (t1, a1, _, s1) in zip(caps, caps[1:]):
        if a0 != a1 and t1 - t0 < 0.2:
            d.append((s0 - s1) if a0 == 'az0' else (s1 - s0))
    d = np.array(d)
    m = d.mean(0)
    print(f"  az0 - az1 per 0.625 MHz bin, mean of {len(d)} pairs, bins -5..+5 MHz (dB, re their mean):")
    print("   ", " ".join(f"{v - m[IN].mean():+.1f}" for v in m[IN]))
