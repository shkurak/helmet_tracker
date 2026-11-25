#!/usr/bin/env python3
"""Tracking test on the calibration table (25 Nov 2026): the user carries the HackRF around, the table turns the
helmet to face it, using the cal grid.

Each update: one capture per antenna (head_app.measure_ants: az0, az1, el), dDB = az0 - az1. The curve is the cal
grid row whose measured table pitch is nearest the pitch now, in TABLE terms and not mirrored: x = pan - src_az, the
table pan relative to the source when that dDB was measured. The helmet sits the same way (upside down) as in the
cal, so no flip is needed here. Source pan = pan now - x. Inside the curve the table goes there; beyond it, a
--side-step towards the side the curve edge says; below --thr (stronger antenna) it holds and waits.

Run on the Pi (files flat in ~/mavic_finder), HackRF tone on fc + tone:
    python3 table_track.py --grid cal/head_grid_20261125_1629.json --host 10.225.187.128 --secs 600
Ctrl-C, kill (SIGTERM) or --secs stops; the table stays where it is.
"""
import json
import os
import signal
import sys
import time

import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [here, os.path.join(here, '..', 'src')]
import df_live      # noqa: E402
import head_app     # noqa: E402


def table_curves(g):
    """[(median pitch, (x, dDB) monotonic, dDB increasing)] per grid row; x = pan - src_az, table frame."""
    out = []
    for tl in sorted({p['tilt'] for p in g['points']}):
        row = sorted((p for p in g['points'] if p['tilt'] == tl), key=lambda p: p['pan'])
        x = np.array([p['pan'] - g['src_az'] for p in row])
        dd = np.convolve(np.pad([p['ddb'] for p in row], 1, mode='edge'), np.ones(3) / 3, mode='valid')
        try:
            c = df_live.monotonic(x, dd, f'row {tl:+.0f}')
        except SystemExit:
            continue
        if c[0].min() <= -10 and c[0].max() >= 10:
            out.append((float(np.median([p['pitch'] for p in row if p.get('pitch') is not None])), tl, c))
    return out


def _stop(*_):
    raise KeyboardInterrupt


def main():
    ap = df_live.make_parser()
    ap.description = __doc__
    ap.add_argument('--grid', required=True, help='cal grid (cal/head_grid_*.json)')
    ap.add_argument('--host', default=None, help='table C3 address')
    ap.add_argument('--switch-rx1', type=int, default=17)
    ap.add_argument('--switch-az', type=int, default=24)
    ap.add_argument('--el-ctrl', type=int, default=0)
    ap.add_argument('--thr', type=float, default=10, help='SNR of the stronger antenna for "source seen", dB')
    ap.add_argument('--deadband', type=float, default=3, help='deg: no move when the source is this close')
    ap.add_argument('--step-gain', type=float, default=0.5,
                    help='move this fraction of the estimate (25 Nov: full steps oscillated +-6 deg: the slope at the '
                         'table was ~2 dB/deg, the cal row ~1.2)')
    ap.add_argument('--side-step', type=float, default=20, help='deg per update when beyond the curve')
    ap.add_argument('--limit', type=float, default=150, help='pan limit, deg')
    ap.add_argument('--v', type=float, default=60)
    ap.add_argument('--a', type=float, default=200)
    ap.add_argument('--arrive-wait', type=float, default=0.5, help='s after arriving before measuring')
    ap.add_argument('--secs', type=float, default=0)
    ap.set_defaults(uri='usb:1.2.5', fc=5819.5, tone=0.5, ms=12, gain=56, search=0.2)
    a = df_live.parse_args(ap)
    a.mavic = a.band = a.fast_cap = False
    a.kbufs = 2
    signal.signal(signal.SIGTERM, _stop)          # kill = stop cleanly (nohup'd Python ignores Ctrl-C / SIGINT)

    g = json.loads(open(a.grid).read())
    curves = table_curves(g)
    print('rows: ' + ', '.join(f'{tl:+.0f} (pitch {p:+.1f}, {c[0][0]:+.0f}..{c[0][-1]:+.0f})' for p, tl, c in curves))
    c3 = head_app.C3('udp', a.host)
    time.sleep(0.5)
    st = c3.state()
    pitch = st['pitch']
    p_row, tl, cal = min(curves, key=lambda r: abs(r[0] - pitch))
    print(f'table pitch now {pitch:+.1f} -> row {tl:+.0f} (pitch {p_row:+.1f}), pan {st["pan"]:+.1f}', flush=True)
    c3.cmd(f'v {a.v:g}')
    c3.cmd(f'a {a.a:g}')
    c3.cmd('e1', wait=1.0)

    df = head_app.DF(a)
    df.get_pan = lambda: c3.pan
    ants = head_app.Antennas(a)
    log = open(os.path.join(here, 'logs', time.strftime('table_track_%Y%m%d_%H%M%S.jsonl')), 'a')
    t0 = time.time()
    n = 0
    try:
        while not a.secs or time.time() - t0 < a.secs:
            c3.check()
            m = head_app.measure_ants(df, ants, False)
            if not m:
                print('no capture', flush=True)
                time.sleep(0.5)
                continue
            s0, s1, d = m
            pan = df.pan_at
            n += 1
            rec = dict(t=round(time.time(), 3), pan=round(pan, 2), snr0=round(s0, 1), snr1=round(s1, 1), ddb=round(d, 2),
                       snr_el=df.extra.get('snr_el'), d_el=df.extra.get('d_el'), pitch=c3.state()['pitch'])
            if max(s0, s1) < a.thr:
                rec['act'] = 'weak'
                print(f'{time.time() - t0:6.1f}s  pan {pan:+7.1f}  snr {s0:5.1f} {s1:5.1f}  weak, holding', flush=True)
            else:
                x, d_lo, d_hi = cal[0], cal[1][0], cal[1][-1]
                if d_lo <= d <= d_hi:
                    off = float(np.interp(d, cal[1], cal[0]))      # table pan - source pan, as in the cal
                    src = pan - off
                    tag = f'source at pan {src:+6.1f} (off {off:+5.1f})'
                else:
                    edge = x[0] if d < d_lo else x[-1]
                    off = float(np.sign(edge)) * max(abs(edge), a.side_step)
                    src = pan - off
                    tag = f'beyond curve ({"low" if d < d_lo else "high"}), step {-off:+.0f}'
                move = abs(src - pan) >= a.deadband
                src = max(-a.limit, min(a.limit, pan - a.step_gain * off))
                rec.update(off=round(off, 2), target=round(src, 2))
                print(f'{time.time() - t0:6.1f}s  pan {pan:+7.1f}  snr {s0:5.1f} {s1:5.1f}  dDB {d:+6.2f}  {tag}'
                      + (f'  -> g {src:+.1f}' if move else '  (on target)'), flush=True)
                if move:
                    rec['act'] = 'move'
                    c3.cmd(f'g {src:.1f}')
                    c3.wait_pan(src, timeout=10)
                    time.sleep(a.arrive_wait)
            log.write(json.dumps(rec) + '\n')
            log.flush()
    except KeyboardInterrupt:
        pass
    finally:
        ants.close()
        log.close()
        print(f'stopped after {n} updates, pan {c3.pan:+.1f}', flush=True)


if __name__ == '__main__':
    main()
