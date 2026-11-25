#!/usr/bin/env python3
"""Load test of the calibration table servos with the helmet on it (24 Nov 2026), over Wi-Fi (src/c3.py).

Moves tilt or pan in stages, records the C3 state frames (table IMU pitch/yaw, 100 Hz) to a jsonl log and prints
per step: command, IMU angle (mean of the last 1 s of the hold), error, drift during the hold, shake (std of the
last 2 s), settle time (to within 0.5 deg of the final value) and overshoot. Stops moving (servos keep the last
command) if the IMU is lost, the C3 reboots, or the platform leaves the allowed band.

    python3 load_test.py tilt                      tilt t 0 +10 +20 0 -10 -20 0 (stops at the platform limits), pan untouched
    python3 load_test.py tilt --seq 0,30,40,0,-30,0
    python3 load_test.py pan --tilt 0              e1 (servo snaps to 0 at full speed!), then g 0 +30 -30 +90 -90 0
    python3 load_test.py pan --seq 0,2,4,6,8,10,0 --v 180 --a 1000    cal-like 2-deg steps at the default ramps

Tilt is ramped in --tilt-step deg every 0.1 s (default 2 = 20 deg/s); pan uses the firmware ramp (v, a).
Empty table (21 Nov): platform pitch ~1.04 x t, play 2-5 deg; pan yaw = +pan.
"""
import argparse
import json
import os
import statistics as st
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', '..', 'src'))
from c3 import C3Udp   # noqa: E402

PITCH_BAND = (-42, 58)      # deg: stop moving outside this (pan test)
# Tilt ramp stops (and holds there) when the platform comes within MARGIN of --lo/--hi (user's platform limits -30/+50).
# 24 Nov 2026 with the helmet: platform ~1.7-1.9 deg per servo deg (empty table 21 Nov: 1.04), rings ~2.2 Hz +-2.7 deg.
MARGIN = 3


class Table:
    def __init__(self, host, log):
        self.c3 = C3Udp(host)
        self.c3.sync()
        self.rows = []          # (t_s C3 clock, pitch, yaw, pan, tiltCmd, flags)
        self.log = open(log, 'a')
        self.last_ms = None
        self.problem = None

    def pump(self, seconds):
        t_end = time.time() + seconds
        while time.time() < t_end:
            for f, text in self.c3._recv():
                if text.strip():
                    print('    c3:', text.strip(), flush=True)
                if not f:
                    continue
                seq, t_ms, pitch, yaw, pan, tilt, fl = f
                if self.last_ms is not None and t_ms < self.last_ms:
                    self.problem = 'C3 rebooted'
                self.last_ms = t_ms
                if not fl & 8:
                    self.problem = 'IMU lost'
                self.rows.append((t_ms / 1000, pitch, yaw, pan, tilt, fl))
                self.log.write(json.dumps(dict(pi=round(time.time(), 3), t=t_ms, pitch=round(pitch, 3),
                                               yaw=round(yaw, 3), pan=round(pan, 2), tilt=round(tilt, 2), fl=fl)) + '\n')

    def cmd(self, line, wait=0.25):
        self.c3.send(line)
        self.log.write(json.dumps(dict(pi=round(time.time(), 3), cmd=line)) + '\n')
        self.pump(wait)

    def now(self):
        return self.rows[-1] if self.rows else None


def settle(ts, xs, final, tol=0.5):
    """Time from ts[0] until x stays within tol of final."""
    for i in range(len(xs) - 1, -1, -1):
        if abs(xs[i] - final) > tol:
            return ts[i] - ts[0] if i + 1 < len(ts) else float('nan')
    return 0.0


def window(rows, t0, t1, k):
    return [r[k] for r in rows if t0 <= r[0] < t1]


def report(name, rows, t_arr, hold, k, want_from, want_to, ref, tilt=False):
    """k: 1 pitch, 2 yaw. ref: subtract from the measured value (yaw at the start)."""
    t_end = rows[-1][0]
    seg = [r for r in rows if r[0] >= t_arr]
    xs = [r[k] - ref for r in seg]
    ts = [r[0] for r in seg]
    fin = st.mean(window(rows, t_end - 1, t_end + 1, k)) - ref
    early = st.mean(window(rows, t_arr + 1, t_arr + 2, k)) - ref
    shake = st.pstdev(window(rows, t_end - 2, t_end + 1, k))
    d = want_to - want_from
    over = (max(xs) - fin if d > 0 else fin - min(xs)) if xs else 0
    head = f'platform/servo {fin / want_to:5.2f}' if tilt and abs(want_to) > 1 else ('' if tilt else f'err {fin - want_to:+6.2f}')
    print(f'  {name:>14}: meas {fin:+7.2f}  {head:>20}  drift {fin - early:+6.2f}  '
          f'shake {shake:.3f}  settle {settle(ts, xs, fin):4.2f} s  overshoot {over:5.2f}', flush=True)
    return dict(name=name, want=want_to, meas=round(fin, 2), err=round(fin - want_to, 2), drift=round(fin - early, 2),
                shake=round(shake, 3), settle=round(settle(ts, xs, fin), 2), over=round(over, 2))


def check(tb, band=PITCH_BAND):
    r = tb.now()
    if tb.problem:
        return tb.problem
    if r and not band[0] < r[1] < band[1]:
        return f'pitch {r[1]:+.1f} outside {band}'
    return None


def tilt_test(tb, seq, hold, step, lo, hi):
    print(f'tilt test: {seq}, ramp {step} deg / 0.1 s, hold {hold} s, platform limits {lo}/{hi} (ramp stops {MARGIN} inside)')
    cur = None
    out = []
    for want in seq:
        if cur is None:
            tb.cmd(f't {want:.1f}', 0.1)
            cur = want
        lim, prev = False, cur
        while abs(want - cur) > 1e-6:
            pitch = tb.now()[1]
            d = want - cur
            if (d > 0 and pitch > hi - MARGIN) or (d < 0 and pitch < lo + MARGIN):
                print(f'  platform limit: pitch {pitch:+.1f} at t {cur:+.1f}, holding there instead of t {want:+.0f}')
                lim = True
                break
            cur = cur + max(-step, min(step, d))
            tb.cmd(f't {cur:.1f}', 0.1)
            p = check(tb, (lo - 6, hi + 6))
            if p:
                print('  STOP:', p)
                return out
        t_arr = tb.now()[0]
        t0 = time.time()
        while time.time() - t0 < hold:
            tb.pump(0.2)
            p = check(tb, (lo - 6, hi + 6))
            if p:
                print('  STOP:', p)
                return out
        r = report(f't {cur:+.0f}' + ('*' if lim else ''), tb.rows, t_arr, hold, 1, prev, cur, 0, tilt=True)
        r['t'] = cur
        out.append(r)
    return out


def pan_test(tb, seq, hold, tilt, v, a, enable):
    print(f'pan test: {seq} at tilt {tilt}, v {v} a {a}, hold {hold} s')
    if tilt is not None:
        tb.cmd(f't {tilt:.1f}', 2.0)
    tb.cmd(f'v {v}')
    tb.cmd(f'a {a}')
    if enable:
        tb.cmd('e1', 3.0)                  # servo snaps to its last pan (0 after boot) at full speed
    r = tb.now()
    # gyro offset: hold the tilt where it is (T = current pitch, so the hold does not move it), h 1 calibrates, h 0 off
    tb.pump(2.0)
    tb.cmd(f'T {tb.now()[1]:.1f}', 0.1)
    tb.cmd('h 1', 0.8)
    tb.cmd('h 0', 0.5)
    if tilt is not None:
        tb.cmd(f't {tilt:.1f}', 1.0)       # back to the plain servo command (h 1 may have nudged it)
    tb.pump(1.0)
    y0, p0 = tb.now()[2], tb.now()[3]
    out = []
    for want in seq:
        tb.cmd(f'g {want:.1f}', 0.1)
        t_go = time.time()
        while True:                         # pan field = firmware ramp position; arrived when it equals the target
            tb.pump(0.1)
            if abs(tb.now()[3] - want) < 0.06 or tb.problem:
                break
            if time.time() - t_go > 20:
                print(f'  STOP: pan did not reach {want} in 20 s (at {tb.now()[3]:+.1f})')
                return out
        t_arr = tb.now()[0]
        t0 = time.time()
        while time.time() - t0 < hold:
            tb.pump(0.2)
            p = check(tb)
            if p:
                print('  STOP:', p)
                return out
        out.append(report(f'g {want:+.0f}', tb.rows, t_arr, hold, 2, 0, want - p0, y0))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['tilt', 'pan'])
    ap.add_argument('--seq', default=None, help='comma-separated angles (deg)')
    ap.add_argument('--hold', type=float, default=5.0)
    ap.add_argument('--tilt-step', type=float, default=1.0)
    ap.add_argument('--lo', type=float, default=-30, help='tilt: platform lower limit (deg, IMU)')
    ap.add_argument('--hi', type=float, default=50, help='tilt: platform upper limit (deg, IMU)')
    ap.add_argument('--tilt', type=float, default=None, help='pan: tilt command during the pan test')
    ap.add_argument('--v', type=float, default=60)
    ap.add_argument('--a', type=float, default=200)
    ap.add_argument('--no-enable', action='store_true', help='pan: skip e1 (pan already on)')
    ap.add_argument('--host', default=None)
    ap.add_argument('--log', default=None)
    args = ap.parse_args()

    root = os.path.join(os.path.dirname(__file__), '..', '..', '..')
    log = args.log or os.path.join(root, 'logs', time.strftime('table_load_%Y%m%d.jsonl'))
    tb = Table(args.host, log)
    tb.pump(1.0)
    r = tb.now()
    print(f'start: pitch {r[1]:+.2f} yaw {r[2]:+.2f} pan {r[3]:+.2f} tilt {r[4]:+.2f} flags {r[5]}  log {log}')
    if args.mode == 'tilt':
        seq = [float(x) for x in (args.seq or '0,10,20,0,-10,-20,0').split(',')]
        res = tilt_test(tb, seq, args.hold, args.tilt_step, args.lo, args.hi)
    else:
        seq = [float(x) for x in (args.seq or '0,30,-30,90,-90,0').split(',')]
        res = pan_test(tb, seq, args.hold, args.tilt, args.v, args.a, not args.no_enable)
    tb.log.write(json.dumps(dict(pi=round(time.time(), 3), mode=args.mode, args=vars(args), result=res)) + '\n')
    c3 = tb.c3
    print(f'link: frames {c3.frames}, lost {c3.lost}, crc {c3.crc_bad}, dropped commands {c3.given_up}')


if __name__ == '__main__':
    main()
