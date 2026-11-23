#!/usr/bin/env python3
"""Read the 100 Hz state frames from the ESP32-C3 (pan_jog firmware) over the SPI link and report link health.

Frame format and link: see c3.py.

    python3 legacy/motor_helmet_2026-11/pi_state.py [--secs 10]
"""
import argparse
import time

from c3 import C3Spi


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--secs', type=float, default=10)
    args = ap.parse_args()

    c3 = C3Spi()
    c3.sync()
    good = bad = 0
    last_t = None
    dts = []
    t0 = time.time(); next_print = t0 + 0.5
    for f, _ in c3.stream():
        now = time.time()
        if f is None:
            bad += 1
        else:
            seq, t_ms, pitch, yaw, pan, tilt, flags = f
            if last_t is not None:
                dts.append(t_ms - last_t)
            last_t = t_ms
            good += 1
            if now >= next_print:
                next_print += 0.5
                print(f'pitch {pitch:+6.1f}  yaw {yaw:+7.1f}  pan {pan:+7.1f}  tilt {tilt:+6.1f}  '
                      f'hold {flags & 3}  drv {flags >> 2 & 1}  imu {flags >> 3 & 1}')
        if now - t0 >= args.secs:
            break
    el = time.time() - t0
    print(f'\n{good} frames in {el:.1f} s = {good / el:.1f}/s, crc errors {bad}, lost (seq gaps) {c3.lost}, '
          f'RDY timeouts {c3.timeouts}')
    if dts:
        print(f'C3 frame interval: min {min(dts)} ms, max {max(dts)} ms, mean {sum(dts) / len(dts):.2f} ms')


if __name__ == '__main__':
    main()
