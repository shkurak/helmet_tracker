#!/usr/bin/env python3
"""Send pan_jog commands to the ESP32-C3 over the Pi UART and print the text replies.

Only one program can read /dev/serial0 at a time: don't run this next to pi_state.py.

The C3 takes the same commands as over USB (see the top of firmware/pan_jog/pan_jog.ino). Its replies come back
mixed with the 100 Hz binary state frames; the frames are cut out here and only the text is printed.

    python3 c3.py '?'                 one command
    python3 c3.py 'l -20 20' e1 z     several, in order
    python3 c3.py --wait 3 'g 10'     wait longer for a reply that comes later ("at 10.00")
"""
import argparse
import binascii
import struct
import time

import serial

SYNC = b'\xa5\x5a'
BODY_LEN = struct.calcsize('<HIffffB')
FRAME_LEN = 2 + BODY_LEN + 2


def strip_frames(buf, seqs=None):
    """Remove every valid state frame from buf. Returns (text bytes, tail): the tail is a frame cut off at the end of
    the read, to be put in front of the next read. The seq of each frame is appended to seqs, if given."""
    out = bytearray()
    i = 0
    tail = b''
    k = buf.rfind(SYNC, max(0, len(buf) - FRAME_LEN + 1))
    if k >= 0:
        buf, tail = buf[:k], bytes(buf[k:])
    while i < len(buf):
        if buf[i:i + 2] == SYNC and i + FRAME_LEN <= len(buf):
            body = bytes(buf[i + 2:i + 2 + BODY_LEN])
            crc, = struct.unpack_from('<H', buf, i + 2 + BODY_LEN)
            if binascii.crc_hqx(body, 0) == crc:
                if seqs is not None:
                    seqs.append(struct.unpack_from('<H', body)[0])
                i += FRAME_LEN
                continue
        out.append(buf[i])
        i += 1
    return bytes(out), tail


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmds', nargs='+')
    ap.add_argument('--port', default='/dev/serial0')
    ap.add_argument('--baud', type=int, default=460800)
    ap.add_argument('--wait', type=float, default=0.3, help='seconds to collect replies after each command')
    args = ap.parse_args()

    s = serial.Serial(args.port, args.baud, timeout=0.05)
    s.reset_input_buffer()
    time.sleep(0.02)
    seqs = []
    t0 = time.time()
    _, tail = strip_frames(bytearray(s.read(4096)))   # drop what came before; keep a frame cut off at the end
    for c in args.cmds:
        s.write((c + '\n').encode())
        buf = bytearray(tail)
        t_end = time.time() + args.wait
        while time.time() < t_end:
            buf += s.read(4096)
        text, tail = strip_frames(buf, seqs)
        text = text.decode(errors='replace')
        text = ''.join(ch for ch in text if ch.isprintable() or ch == '\n').strip()
        print(f'> {c}\n{text}' if text else f'> {c}\n(no reply)')
    if len(seqs) > 1:
        lost = sum((b - a - 1) & 0xFFFF for a, b in zip(seqs, seqs[1:]))
        print(f'[state frames meanwhile: {len(seqs)} in {time.time() - t0:.1f} s, lost {lost}]')


if __name__ == '__main__':
    main()
