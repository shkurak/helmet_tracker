#!/usr/bin/env python3
"""Helmet IMU (BMI160 on the Pi, imu_pi.py) against the calibration table (C3 IMU over Wi-Fi), 25 Nov 2026.

The helmet sits on the table. The table steps through tilt, then pan. At the end of each hold (mean of the last 1 s)
it prints the table pitch/yaw next to the helmet pitch/roll/heading, as changes from the first hold of that part.
- Tilt: helmet pitch change = table pitch change (helmet facing the table's forward), heading stays put.
- Pan: helmet heading change = minus the table yaw change (table + = left, helmet + = right).

Run on the Pi (files flat in ~/mavic_finder; from the repo it finds src/ too):
    python3 imu_vs_table.py --host 10.225.187.128
    python3 imu_vs_table.py --tilt-seq 30,20,10,0,-3 --pan-seq ''      tilt only
Tilt starts with the servo at the first --tilt-seq value at once (put it where the platform rests), then ramps
1 servo deg per 0.1 s. Pan: e1 snaps the pan servo to its last target (0 after boot) at full speed.
"""
import argparse
import json
import os
import statistics as st
import sys
import time

here = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [here, os.path.join(here, '..', 'src')]
from c3 import C3Udp       # noqa: E402
from imu_pi import PiImu   # noqa: E402

PITCH_BAND = (-36, 56)     # deg, table IMU: stop moving outside (platform limits -30/+50 with the helmet, 24 Nov)


class Bench:
    def __init__(self, host, mount, log):
        self.imu = PiImu(mount=mount)
        print('helmet IMU: KEEP STILL, gyro calibration', flush=True)
        self.imu.start()
        self.c3 = C3Udp(host)
        self.c3.sync()
        self.tb = []           # (Pi time, pitch, yaw, pan, tilt, flags)
        self.h = []            # (Pi time, heading, pitch, roll)
        self.log = open(log, 'a')
        self.problem = None
        self.last_ms = None
        self.t_h = 0.0

    def pump(self, secs):
        t_end = time.time() + secs
        while time.time() < t_end:
            for f, text in self.c3._recv():
                if text.strip():
                    print('    c3:', text.strip(), flush=True)
                if not f:
                    continue
                _, t_ms, pitch, yaw, pan, tilt, fl = f
                if self.last_ms is not None and t_ms < self.last_ms:
                    self.problem = 'C3 rebooted'
                self.last_ms = t_ms
                if not fl & 8:
                    self.problem = 'table IMU lost'
                now = time.time()
                self.tb.append((now, pitch, yaw, pan, tilt, fl))
                self.log.write(json.dumps(dict(pi=round(now, 3), src='table', t=t_ms, pitch=round(pitch, 3),
                                               yaw=round(yaw, 3), pan=round(pan, 2), tilt=round(tilt, 2), fl=fl)) + '\n')
            now = time.time()
            if now - self.t_h >= 0.02:
                self.t_h = now
                s = self.imu.state()
                if not s['ok']:
                    self.problem = 'helmet IMU no data'
                if s['pitch'] is not None:
                    self.h.append((now, s['heading'], s['pitch'], s['roll']))
                    self.log.write(json.dumps(dict(pi=round(now, 3), src='helmet', heading=round(s['heading'], 3),
                                                   pitch=round(s['pitch'], 3), roll=round(s['roll'], 3),
                                                   ovf=s['overflows'], err=s['errors'])) + '\n')

    def cmd(self, line, wait=0.25):
        self.c3.send(line)
        self.log.write(json.dumps(dict(pi=round(time.time(), 3), cmd=line)) + '\n')
        self.pump(wait)

    def table(self):
        return self.tb[-1]

    def check(self):
        if self.problem:
            return self.problem
        p = self.table()[1]
        if not PITCH_BAND[0] < p < PITCH_BAND[1]:
            return f'table pitch {p:+.1f} outside {PITCH_BAND}'
        return None

    def hold(self, secs):
        """Pump for secs; returns the means over the last 1 s, or None if something went wrong."""
        t0 = time.time()
        while time.time() - t0 < secs:
            self.pump(0.2)
            if self.check():
                return None
        t1 = time.time()
        tb = [r for r in self.tb if r[0] >= t1 - 1]
        h = [r for r in self.h if r[0] >= t1 - 1]
        return dict(t_pitch=st.mean(r[1] for r in tb), t_yaw=st.mean(r[2] for r in tb),
                    h_heading=st.mean(r[1] for r in h), h_pitch=st.mean(r[2] for r in h),
                    h_roll=st.mean(r[3] % 360 for r in h),          # upside down: keep roll ~180 away from the wrap
                    t_shake=st.pstdev(r[2] for r in tb), h_shake=st.pstdev(r[1] for r in h))


def tilt_part(b, seq, hold):
    print(f'\nTILT {seq} (servo deg), hold {hold} s')
    print(f'{"":>8} {"table pitch":>16} {"helmet pitch":>16} {"ratio":>6} {"helmet roll":>16} {"heading":>8}')
    out, ref, cur = [], None, None
    for want in seq:
        if cur is None:
            b.cmd(f't {want:.1f}', 0.1)
            cur = want
        while abs(want - cur) > 1e-6:
            cur += max(-1.0, min(1.0, want - cur))
            b.cmd(f't {cur:.1f}', 0.1)
            if b.check():
                print('  STOP:', b.check())
                return out
        m = b.hold(hold)
        if m is None:
            print('  STOP:', b.check())
            return out
        ref = ref or m
        dt, dh = m['t_pitch'] - ref['t_pitch'], m['h_pitch'] - ref['h_pitch']
        ratio = f'{dh / dt:6.3f}' if abs(dt) > 2 else f'{"":>6}'
        print(f't {cur:+5.0f}  {m["t_pitch"]:+7.2f} ({dt:+6.2f})  {m["h_pitch"]:+7.2f} ({dh:+6.2f})  {ratio}  '
              f'{m["h_roll"]:7.2f} ({m["h_roll"] - ref["h_roll"]:+6.2f})  {m["h_heading"] - ref["h_heading"]:+7.2f}',
              flush=True)
        out.append(dict(t=cur, **{k: round(v, 3) for k, v in m.items()}))
    return out


def pan_part(b, seq, hold, v, a):
    print(f'\nPAN {seq}, v {v} a {a}, hold {hold} s')
    b.cmd(f'v {v}')
    b.cmd(f'a {a}')
    b.cmd('e1', 3.0)                      # servo snaps to its last pan (0 after boot) at full speed
    tilt = b.table()[4]
    b.pump(2.0)                            # table gyro offset, as load_test.py: hold here, h 1 calibrates, h 0 off
    b.cmd(f'T {b.table()[1]:.1f}', 0.1)
    b.cmd('h 1', 0.8)
    b.cmd('h 0', 0.5)
    b.cmd(f't {tilt:.1f}', 1.0)
    print(f'{"":>8} {"table yaw":>16} {"helmet heading":>18} {"sum":>6} {"helmet pitch":>13} {"roll":>8}')
    out, ref = [], None
    for want in seq:
        b.cmd(f'g {want:.1f}', 0.1)
        t_go = time.time()
        while abs(b.table()[3] - want) > 0.06:
            b.pump(0.1)
            if b.check() or time.time() - t_go > 20:
                print('  STOP:', b.check() or f'pan did not reach {want} in 20 s')
                return out
        m = b.hold(hold)
        if m is None:
            print('  STOP:', b.check())
            return out
        ref = ref or m
        dy, dh = m['t_yaw'] - ref['t_yaw'], m['h_heading'] - ref['h_heading']
        print(f'g {want:+5.0f}  {m["t_yaw"]:+7.2f} ({dy:+6.2f})  {m["h_heading"]:+8.2f} ({dh:+7.2f})  {dy + dh:+6.2f}  '
              f'{m["h_pitch"]:+7.2f}  {m["h_roll"]:7.2f}', flush=True)
        out.append(dict(g=want, **{k: round(v, 3) for k, v in m.items()}))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', default=None, help='table C3 address (default: wait for its hello)')
    ap.add_argument('--mount', default='-y+x+z', help='helmet IMU mount (25 Nov: -y+x+z)')
    ap.add_argument('--tilt-seq', default='30,20,10,0,-3,-8,-3', help='servo deg; first = where the platform rests')
    ap.add_argument('--pan-seq', default='0,30,-30,90,0')
    ap.add_argument('--hold', type=float, default=5.0)
    ap.add_argument('--v', type=float, default=60)
    ap.add_argument('--a', type=float, default=200)
    ap.add_argument('--log', default=None)
    a = ap.parse_args()

    log = a.log or os.path.join(here, 'logs', time.strftime('imu_vs_table_%Y%m%d_%H%M%S.jsonl'))
    os.makedirs(os.path.dirname(log), exist_ok=True)
    b = Bench(a.host, a.mount, log)
    b.pump(1.0)
    r = b.table()
    print(f'start: table pitch {r[1]:+.2f} yaw {r[2]:+.2f} pan {r[3]:+.2f} tilt {r[4]:+.2f} flags {r[5]}  log {log}')
    res = {}
    seqs = [[float(x) for x in s.split(',')] if s.strip() else [] for s in (a.tilt_seq, a.pan_seq)]
    try:
        if seqs[0]:
            res['tilt'] = tilt_part(b, seqs[0], a.hold)
        if seqs[1] and not b.check():
            res['pan'] = pan_part(b, seqs[1], a.hold, a.v, a.a)
    finally:
        b.log.write(json.dumps(dict(pi=round(time.time(), 3), args=vars(a), result=res)) + '\n')
        b.log.close()
        b.imu.stop()
        s = b.imu.state()
        c3 = b.c3
        print(f'\nlink: frames {c3.frames}, lost {c3.lost}, crc {c3.crc_bad}, dropped commands {c3.given_up}; '
              f'helmet IMU ovf {s["overflows"]} err {s["errors"]}')


if __name__ == '__main__':
    main()
