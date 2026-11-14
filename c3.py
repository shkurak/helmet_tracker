#!/usr/bin/env python3
"""Talk to the ESP32-C3 (firmware/pan_jog) over the SPI link: commands in, state frames + reply text out.

Wiring (HELMET_WIRING.md): Pi SPI0 CE0 -> C3 SPI slave, Pi GPIO25 (pin 22) <- C3 GPIO20 RDY. Needs dtparam=spi=on
and the user in group spi. Only one program at a time should drive the link (each transfer takes one C3 frame).
Every 10 ms the C3 queues one 64-byte transfer and raises RDY; we clock it out when RDY is high.
    C3 -> Pi: [0..27) state frame | [27] n (0..36) | [28..28+n) reply text
    Pi -> C3: [0] 0xC3 | [1] n (0..62) | [2..2+n) command text
State frame, little-endian (sendState() in the firmware):
    A5 5A | seq u16 | t_ms u32 | pitch f32 | yaw f32 | pan f32 | tiltCmd f32 | flags u8 | crc u16
crc = CRC-16/XMODEM over everything after the sync bytes. flags: bits 0-1 hold, bit 2 pan on, bit 3 IMU ok.

    python3 c3.py '?'                    one command, print the reply
    python3 c3.py 'l -20 20' e1 'g 5'    several, in order
    python3 c3.py --wait 3 'g 10'        wait longer for a reply that comes later ("at 10.00")
    python3 c3.py --stats 10             only count frames for 10 s (rate, lost, crc errors)
"""
import argparse
import binascii
import struct
import threading
import time

import gpiod
import spidev
from gpiod.line import Direction, Edge, Value

SYNC = b'\xa5\x5a'
BODY = struct.Struct('<HIffffB')        # 23 bytes
FRAME_LEN = 2 + BODY.size + 2           # 27
SPI_LEN, TEXT_MAX, CMD_MAX = 64, 36, 62
RDY_PIN = 25


class C3Spi:
    def __init__(self, hz=1_000_000, chip='/dev/gpiochip0'):
        self.spi = spidev.SpiDev()
        self.spi.open(0, 0)
        self.spi.mode = 0
        self.spi.max_speed_hz = hz
        self.rdy = gpiod.request_lines(chip, consumer='c3', config={
            RDY_PIN: gpiod.LineSettings(direction=Direction.INPUT, edge_detection=Edge.RISING)})
        self.lock = threading.Lock()   # send() may come from another thread than transfer()
        self.out = bytearray()         # command bytes not sent yet
        self.frames = self.crc_bad = self.lost = self.timeouts = 0
        self.last_seq = None
        self.st = None                 # last good frame: (seq, t_ms, pitch, yaw, pan, tilt, flags)
        self.t_st = 0                  # Pi time it arrived
        self.ok = False                # whether the last transfer's frame passed the crc

    def send(self, line):
        with self.lock:
            self.out += line.encode() + b'\n'

    def reset_counts(self):
        self.frames = self.crc_bad = self.lost = self.timeouts = 0

    def transfer(self, timeout=0.1):
        """Wait for RDY, do one transfer. Returns the reply text (str), or None if RDY didn't come."""
        if self.rdy.get_value(RDY_PIN) != Value.ACTIVE:
            if not self.rdy.wait_edge_events(timeout):
                self.timeouts += 1
                return None
        if self.rdy.wait_edge_events(0):
            self.rdy.read_edge_events()
        with self.lock:
            n = min(len(self.out), CMD_MAX)
            tx = bytes([0xC3, n]) + bytes(self.out[:n])
            del self.out[:n]
        rx = bytes(self.spi.xfer2(list(tx.ljust(SPI_LEN, b'\0'))))
        self._frame(rx[:FRAME_LEN])
        k = min(rx[FRAME_LEN], TEXT_MAX)
        return rx[FRAME_LEN + 1:FRAME_LEN + 1 + k].decode(errors='replace')

    def _frame(self, f):
        body = f[2:2 + BODY.size]
        crc, = struct.unpack_from('<H', f, 2 + BODY.size)
        self.ok = f[:2] == SYNC and binascii.crc_hqx(body, 0) == crc
        if not self.ok:
            self.crc_bad += 1
            return
        self.st, self.t_st = BODY.unpack(body), time.time()
        seq = self.st[0]
        if self.last_seq is not None:
            self.lost += (seq - self.last_seq - 1) & 0xFFFF
        self.last_seq = seq
        self.frames += 1

    def state(self):
        """Last frame as a dict, or None."""
        if not self.st:
            return None
        seq, t_ms, pitch, yaw, pan, tilt, fl = self.st
        return dict(seq=seq, t_ms=t_ms, pitch=pitch, yaw=yaw, pan=pan, tilt=tilt, hold=fl & 3,
                    pan_on=bool(fl & 4), imu_ok=bool(fl & 8))

    def stream(self):
        """Yield (frame tuple or None for a crc failure, reply text) for every transfer; RDY timeouts are skipped."""
        while True:
            text = self.transfer()
            if text is not None:
                yield (self.st if self.ok else None), text

    def run(self, seconds):
        """Keep transferring for seconds; returns the collected text."""
        text = []
        t_end = time.time() + seconds
        while time.time() < t_end:
            t = self.transfer()
            if t:
                text.append(t)
        return ''.join(text)

    def sync(self):
        """Take the first transfer (its frame may have waited in the C3 since long ago), drop its text, zero counts."""
        self.run(0.05)
        self.reset_counts()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmds', nargs='*')
    ap.add_argument('--wait', type=float, default=0.3, help='seconds to collect replies after each command')
    ap.add_argument('--hz', type=int, default=1_000_000, help='SPI clock')
    ap.add_argument('--stats', type=float, default=0, help='only count frames for this many seconds')
    args = ap.parse_args()

    c3 = C3Spi(args.hz)
    c3.sync()
    t0 = time.time()
    if args.stats:
        c3.run(args.stats)
    for c in args.cmds:
        c3.send(c)
        text = c3.run(args.wait).strip()
        print(f'> {c}\n{text}' if text else f'> {c}\n(no reply)')
    dt = time.time() - t0
    print(f'[frames {c3.frames} in {dt:.1f} s = {c3.frames / dt:.1f}/s, lost {c3.lost}, crc errors {c3.crc_bad}, '
          f'RDY timeouts {c3.timeouts}]')
    s = c3.state()
    if s:
        print(f"[last: pitch {s['pitch']:+.1f} yaw {s['yaw']:+.1f} pan {s['pan']:+.1f} tilt {s['tilt']:+.1f} "
              f"hold {s['hold']} pan_on {s['pan_on']} imu_ok {s['imu_ok']}]")


if __name__ == '__main__':
    main()
