#!/usr/bin/env python3
"""Tone level on RX1 at all four CTRL combinations of the two cascaded RF switches (25 Nov 2026).

Wiring: switch 1 (--sw1, GPIO17) RFC -> Pluto RX1, one port = elevation antenna, the other = switch 2 RFC; switch 2
(--sw2, GPIO24) ports = the azimuth pair. Nobody knows which CTRL level of switch 1 is the elevation antenna. At that
level switch 2 makes no difference, so its two combinations read the same antenna and agree to ~0.1 dB. At the other
level the two combinations are the two azimuth antennas, which differ once the source is off to one side.

Each round sets s1 s2 = 00, 01, 10, 11 in turn and captures RX1 at each (all four captures first, then the maths),
then measures the HackRF tone: level (dBFS) and SNR. Prints every round, and at the end the median per combination
and the difference within each switch-1 pair. --loop runs until Ctrl-C (for the unscrew test: an antenna taken off
must drop its combinations by 15 dB or more; 22 Nov the switch board picked up 10-20 dB on its own).
Log: logs/switch_states_<time>.jsonl. RX2 is not used (dead since 22 Nov).

  python3 bench/switch_states.py --tone 0.5 --rounds 5
  python3 bench/switch_states.py --tone 0.5 --loop --label "elevation antenna unscrewed"
"""
import datetime
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'src'))
import df_live  # noqa: E402

COMBOS = ((0, 0), (0, 1), (1, 0), (1, 1))


def main():
    ap = df_live.make_parser()
    ap.description = __doc__
    ap.add_argument('--sw1', type=int, default=17, help='BCM GPIO of switch 1 CTRL (the one on RX1)')
    ap.add_argument('--sw2', type=int, default=24, help='BCM GPIO of switch 2 CTRL (azimuth pair)')
    ap.add_argument('--rounds', type=int, default=5)
    ap.add_argument('--loop', action='store_true', help='run until Ctrl-C')
    a = df_live.parse_args(ap)
    if a.tone is None:
        ap.error('needs --tone (HackRF tone offset from --fc, MHz)')
    df_live.configure(a)
    fs, n = a.fs * 1e6, int(a.ms * 1e-3 * a.fs * 1e6)
    sw1, sw2 = df_live.RfSwitch(a.sw1, '0'), df_live.RfSwitch(a.sw2, '0')
    Path('logs').mkdir(exist_ok=True)
    log = open(f'logs/switch_states_{datetime.datetime.now():%Y%m%d_%H%M}.jsonl', 'a')
    rows = []
    print(f'RX1 tone at fc {a.fc} + {a.tone} MHz, gain {a.gain}; s1 = GPIO{a.sw1}, s2 = GPIO{a.sw2}', flush=True)
    print('round   ' + '   '.join(f's1 s2 = {c[0]}{c[1]}  level   SNR' for c in COMBOS), flush=True)
    try:
        r = 0
        while a.loop or r < a.rounds:
            r += 1
            xs = []
            for c in COMBOS:
                sw1.set(c[0])
                sw2.set(c[1])
                xs.append(df_live.capture(a, n)[0])
            row = {}
            for c, x in zip(COMBOS, xs):
                m = df_live.measure_tone(x, x, fs, a.tone * 1e6, a.search * 1e6)
                lvl = df_live.db(m['p1'])
                row[f'{c[0]}{c[1]}'] = (round(lvl, 2), round(lvl - df_live.db(m['n1']), 2) if m['n1'] > 0 else None)
            rows.append(row)
            log.write(json.dumps(dict(t=datetime.datetime.now().isoformat(timespec='seconds'), label=a.label, round=r,
                                      fc=a.fc, tone=a.tone, gain=a.gain,
                                      **{f'lvl_{k}': v[0] for k, v in row.items()},
                                      **{f'snr_{k}': v[1] for k, v in row.items()})) + '\n')
            log.flush()
            print(f'{r:5d}   ' + '   '.join(f'{"":>11}{v[0]:6.1f} {v[1] if v[1] is None else round(v[1], 1):>5}'
                                          for v in row.values()), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        sw1.close()
        sw2.close()
    if not rows:
        return
    med = {k: float(np.median([rw[k][0] for rw in rows])) for k in rows[0]}
    snr = {k: float(np.median([rw[k][1] for rw in rows if rw[k][1] is not None] or [np.nan])) for k in rows[0]}
    print(f'\nmedian of {len(rows)} rounds:')
    for k in med:
        print(f'  s1 s2 = {k}   level {med[k]:6.1f} dBFS   SNR {snr[k]:5.1f} dB')
    for s1 in '01':
        d = [rw[f'{s1}0'][0] - rw[f'{s1}1'][0] for rw in rows]
        print(f'  s1 = {s1}: (s2 = 0) - (s2 = 1) = {np.median(d):+5.2f} dB (spread {np.ptp(d):.2f})')
    print('  the s1 level whose pair agrees at every source angle is the elevation antenna')


if __name__ == '__main__':
    main()
