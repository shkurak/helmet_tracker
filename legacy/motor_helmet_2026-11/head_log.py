#!/usr/bin/env python3
"""Log every C3 state frame with the Pi's clock, so it lines up with df_live's log; optionally run a pan sweep.

Drives the C3 SPI link (only one program should): send other C3 commands with c3.py before starting this.

    python3 legacy/motor_helmet_2026-11/head_log.py --log logs/f3_hold_state.jsonl                    until Ctrl-C
    python3 legacy/motor_helmet_2026-11/head_log.py --log logs/f3_sweep_state.jsonl --sweep=-40:40:5 --dwell 3   (= because of the minus)

Log lines (JSON): frames {"t": pi unix time, "seq", "ms": C3 ms, "pitch", "yaw", "pan", "tilt", "fl": flags};
commands sent {"t", "cmd"}; the first line is {"t", "start": args}.
--sweep lo:hi:step sends "g <angle>" for each angle, waits --dwell s at each, ends with "g 0" and stops.
"g" drops heading hold to tilt-only (hold 1) in the firmware.
"""
import argparse
import json
import time

from c3 import C3Spi


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--log', required=True)
    ap.add_argument('--secs', type=float, default=0, help='stop after this many seconds (0 = Ctrl-C, or end of sweep)')
    ap.add_argument('--sweep', help='lo:hi:step in deg')
    ap.add_argument('--dwell', type=float, default=3, help='seconds at each sweep angle')
    args = ap.parse_args()

    plan = []
    if args.sweep:
        lo, hi, step = (float(x) for x in args.sweep.split(':'))
        n = int(round((hi - lo) / step))
        plan = [lo + i * step for i in range(n + 1)] + [0.0]

    c3 = C3Spi()
    c3.sync()
    out = open(args.log, 'w')
    t0 = time.time()
    out.write(json.dumps(dict(t=round(t0, 3), start=vars(args))) + '\n')

    def send(cmd):
        c3.send(cmd)
        out.write(json.dumps(dict(t=round(time.time(), 3), cmd=cmd)) + '\n')
        print(f'{time.time() - t0:6.1f} s  > {cmd}', flush=True)

    i_plan, next_cmd = 0, t0 + 0.5
    good = bad = 0
    next_print = t0 + 1
    try:
        for f, _ in c3.stream():
            now = time.time()
            if f is None:
                bad += 1
            else:
                seq, t_ms, pitch, yaw, pan, tilt, fl = f
                gaps = c3.lost
                good += 1
                out.write(json.dumps(dict(t=round(now, 3), seq=seq, ms=t_ms, pitch=round(pitch, 2), yaw=round(yaw, 2),
                                          pan=round(pan, 2), tilt=round(tilt, 2), fl=fl)) + '\n')
                if now >= next_print:
                    next_print += 1
                    print(f'{now - t0:6.1f} s  pitch {pitch:+6.1f}  yaw {yaw:+7.1f}  pan {pan:+7.1f}  tilt {tilt:+6.1f}  '
                          f'hold {fl & 3} drv {fl >> 2 & 1} imu {fl >> 3 & 1}  lost {gaps} crc {bad}', flush=True)
            if plan and now >= next_cmd:
                if i_plan < len(plan):
                    send(f'g {plan[i_plan]:g}')
                    i_plan += 1
                    next_cmd = now + args.dwell
                else:
                    break
            if args.secs and now - t0 >= args.secs:
                break
    except KeyboardInterrupt:
        pass
    out.close()
    el = time.time() - t0
    print(f'\n{good} frames in {el:.1f} s = {good / el:.1f}/s, crc errors {bad}, lost {c3.lost}  -> {args.log}')


if __name__ == '__main__':
    main()
