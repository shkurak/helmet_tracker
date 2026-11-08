#!/usr/bin/env python3
"""Read the 100 Hz state frames from the ESP32-C3 (pan_jog firmware) on the Pi UART and report link health.

Frame, little-endian, 27 bytes (see sendState() in firmware/pan_jog/pan_jog.ino):
    A5 5A | seq u16 | t_ms u32 | pitch f32 | yaw f32 | pan f32 | tiltCmd f32 | flags u8 | crc u16
crc = CRC-16/XMODEM over everything after the sync bytes.

    python3 pi_state.py [--secs 10] [--port /dev/serial0]
"""
import argparse
import binascii
import struct
import time

import serial

SYNC = b'\xa5\x5a'
BODY = struct.Struct('<HIffffB')        # 23 bytes
FRAME_LEN = 2 + BODY.size + 2           # 27


def frames(s):
    """Yield (seq, t_ms, pitch, yaw, pan, tilt, flags) for good frames, and None for each CRC failure."""
    buf = bytearray()
    while True:
        buf += s.read(s.in_waiting or 1)
        while True:
            k = buf.find(SYNC)
            if k < 0:
                del buf[:-1]
                break
            if len(buf) - k < FRAME_LEN:
                del buf[:k]
                break
            body = bytes(buf[k + 2:k + 2 + BODY.size])
            crc, = struct.unpack_from('<H', buf, k + 2 + BODY.size)
            if binascii.crc_hqx(body, 0) == crc:
                yield BODY.unpack(body)
                del buf[:k + FRAME_LEN]
            else:
                yield None
                del buf[:k + 1]      # resync on the next A5 5A


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/serial0')
    ap.add_argument('--baud', type=int, default=460800)
    ap.add_argument('--secs', type=float, default=10)
    args = ap.parse_args()

    s = serial.Serial(args.port, args.baud, timeout=0.1)
    s.reset_input_buffer()
    good = bad = gaps = 0
    last_seq = last_t = None
    dts = []
    t0 = time.time(); next_print = t0 + 0.5
    for f in frames(s):
        now = time.time()
        if f is None:
            bad += 1
        else:
            seq, t_ms, pitch, yaw, pan, tilt, flags = f
            if last_seq is not None:
                gaps += (seq - last_seq - 1) & 0xFFFF
                dts.append(t_ms - last_t)
            last_seq, last_t = seq, t_ms
            good += 1
            if now >= next_print:
                next_print += 0.5
                print(f'pitch {pitch:+6.1f}  yaw {yaw:+7.1f}  pan {pan:+7.1f}  tilt {tilt:+6.1f}  '
                      f'hold {flags & 3}  drv {flags >> 2 & 1}  imu {flags >> 3 & 1}')
        if now - t0 >= args.secs:
            break
    el = time.time() - t0
    print(f'\n{good} frames in {el:.1f} s = {good / el:.1f}/s, crc errors {bad}, lost (seq gaps) {gaps}')
    if dts:
        print(f'C3 frame interval: min {min(dts)} ms, max {max(dts)} ms, mean {sum(dts) / len(dts):.2f} ms')


if __name__ == '__main__':
    main()
