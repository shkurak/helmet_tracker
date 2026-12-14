"""How fast does the received FPV level change? Same-antenna level differences at lags from 0.5 ms (blocks inside
one capture) to seconds (between captures), from head_app scan lock logs with cap detail. Offline, read-only."""
import json, sys
import numpy as np

def load(path):
    caps = []
    for l in open(path):
        r = json.loads(l)
        c = r.get('cap')
        if r.get('mode') != 'scan_lock' or not c or c.get('ant') not in ('az0', 'az1', 'el') or 'cap_t' not in r:
            continue
        imu = r.get('imu') or {}
        caps.append(dict(t=r['cap_t'], ant=c['ant'], db=c['band_db'], snr=c['snr'], blocks=np.array(c['blocks']),
                         rate=abs(imu.get('rate', np.nan)) if imu.get('ok') else np.nan, s=r.get('cap_s'), mhz=r.get('mhz')))
    caps.sort(key=lambda c: c['t'])
    return caps

def q(a):
    a = np.abs(np.asarray(a))
    return f"n {len(a):5d}  median {np.median(a):4.2f}  p90 {np.percentile(a, 90):4.2f} dB" if len(a) else "n 0"

for path in sys.argv[1:]:
    caps = [c for c in load(path) if c['snr'] >= 15]
    print(f"\n=== {path.split('/')[-1]}: {len(caps)} captures with SNR >= 15 dB")
    if not caps:
        continue
    nb = len(caps[0]['blocks'])
    dt = np.diff([c['t'] for c in caps])
    print(f"capture spacing median {np.median(dt)*1e3:.0f} ms; blocks per capture {nb}; cap_s median {np.median([c['s'] for c in caps if c['s']]):.3f}")
    for still, name in ((True, 'helmet still (|rate| < 3 deg/s)'), (False, 'helmet moving (|rate| >= 3)')):
        sel = [c for c in caps if (c['rate'] < 3) == still]
        print(f"-- {name}: {len(sel)} captures")
        if len(sel) < 20:
            continue
        B = np.array([c['blocks'] for c in sel if len(c['blocks']) == nb])
        blk_ms = 6.0 / nb
        for k in (1, 2, 4, 6, 11):
            print(f"  inside a capture, lag {k*blk_ms:5.1f} ms: {q((B[:, k:] - B[:, :-k]).ravel())}")
        h = nb // 2
        print(f"  first half vs second half (3 ms each)  : {q(B[:, :h].mean(1) - B[:, h:].mean(1))}")
        abab = B[:, 0::2].mean(1) - B[:, 1::2].mean(1)
        print(f"  alternate 0.5 ms blocks A B A B ...    : {q(abab)}")
        # between captures, same antenna
        by = {}
        for c in sel:
            by.setdefault(c['ant'], []).append(c)
        edges = [0.05, 0.12, 0.25, 0.5, 1, 2, 4, 8]
        for lo, hi in zip(edges[:-1], edges[1:]):
            d = []
            for ant, L in by.items():
                t = np.array([c['t'] for c in L]); v = np.array([c['db'] for c in L])
                for i in range(len(L)):
                    j = np.searchsorted(t, t[i] + lo)
                    while j < len(L) and t[j] - t[i] < hi:
                        d.append(v[j] - v[i]); j += 1
                        break                     # one partner per capture per lag bin
            print(f"  between captures, lag {lo*1e3:5.0f}-{hi*1e3:5.0f} ms: {q(d)}")
