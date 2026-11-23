#!/usr/bin/env python3
"""Move the tilt servo by hand from the keyboard, through the pan_jog firmware on the ESP32-C3.

Angles are servo degrees from the centre (0 = 1500 us). The DS3218MG measured ~180 deg over 500..2500 us,
so 1 deg = 11.1 us. Moves are ramped in 1 deg steps so the servo never snaps.

    python3 legacy/motor_helmet_2026-11/servo_jog.py [--port /dev/ttyACM0] [--speed 30]

Commands at the prompt:
    <deg>     go to this angle, e.g. 10, -7.5
    r <deg>   move relative to where it is, e.g. r 2, r -1
    c         back to centre (0)
    off       stop the pulses (servo goes limp)
    !<cmd>    send a raw firmware command, e.g. !?
    q         quit (the servo keeps holding its last position)
"""
import argparse
import time

import serial

US_CENTRE = 1500
US_PER_DEG = 2000 / 180   # 500..2500 us = 180 deg, measured 7 Nov 2026
US_MIN, US_MAX = 1111, 2000   # end stops on the head: servo -35 / +45 deg (horizontal = -5)


def to_us(deg):
    return round(US_CENTRE + deg * US_PER_DEG)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--speed', type=float, default=30, help='ramp speed, deg/s')
    args = ap.parse_args()

    s = serial.Serial(args.port, 115200, timeout=0.1)
    time.sleep(0.3)
    s.read(10000)

    def send(cmd):
        s.write((cmd + '\n').encode())

    def ramp(frm, to):
        n = max(1, int(abs(to - frm)))           # 1 deg steps
        for i in range(1, n + 1):
            send(f'p {to_us(frm + (to - frm) * i / n)}')
            time.sleep(1 / args.speed)
        s.read(10000)

    cur = 0.0
    print('Servo assumed at 0 deg (1500 us). Sending centre first.')
    send(f'p {to_us(0)}')
    time.sleep(0.5)
    s.read(10000)

    while True:
        try:
            line = input(f'[{cur:+.1f} deg, {to_us(cur)} us] > ').strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line:
            continue
        if line == 'q':
            break
        if line == 'c':
            ramp(cur, 0)
            cur = 0.0
            continue
        if line == 'off':
            send('p 0')
            print('pulses off, servo limp. Next move starts from the angle shown.')
            continue
        if line.startswith('!'):
            send(line[1:])
            time.sleep(0.3)
            print(s.read(10000).decode(errors='replace'), end='')
            continue
        try:
            if line.startswith('r '):
                target = cur + float(line[2:])
            else:
                target = float(line)
        except ValueError:
            print('type an angle (e.g. 10), r <deg>, c, off, !<cmd> or q')
            continue
        us = to_us(target)
        if not US_MIN <= us <= US_MAX:
            print(f'{target:+.1f} deg = {us} us is outside {US_MIN}..{US_MAX}')
            continue
        ramp(cur, target)
        cur = target

    s.close()
    print(f'Last position: {cur:+.1f} deg = {to_us(cur)} us')


if __name__ == '__main__':
    main()
