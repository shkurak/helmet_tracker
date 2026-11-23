#!/usr/bin/env python3
"""Talk to the ESP32-C3 (firmware/pan_jog) over Wi-Fi (UDP, default since 18 Nov 2026) or the SPI link: commands in,
state frames + reply text out.

Wi-Fi (C3Udp): the C3 and the Pi on the same network (the C3 tries the home network, then the hotspot). The C3
broadcasts "C3HELLO" to UDP 4211 until a Pi talks to it; the Pi sends "#<n> <command>" to the C3's port 4210 (resent
every 50 ms until the C3 acks n; the C3 runs each n once) and "@" every second (keepalive). Every 20 ms the C3 sends
    'C' '3' | ack u16 | k u8 | k x 27-byte state frames (as below) | text n u16 | text
Frame times come from the C3 clock (t_ms) plus the smallest Pi-minus-C3 offset seen in the last 10 s, so 100 Hz
timing survives Wi-Fi jitter.

Wiring (docs/hardware/helmet_wiring.md): Pi SPI0 CE0 -> C3 SPI slave, Pi GPIO25 (pin 22) <- C3 GPIO20 RDY. Needs dtparam=spi=on
and the user in group spi. Only one program at a time should drive the link (each transfer takes one C3 frame).
Every 10 ms the C3 queues one 64-byte transfer and raises RDY; we clock it out when RDY is high.
    C3 -> Pi: [0..27) state frame | [27] n (0..36) | [28..28+n) reply text
    Pi -> C3: [0] 0xC3 | [1] n (0..62) | [2..2+n) command text
State frame, little-endian (sendState() in the firmware):
    A5 5A | seq u16 | t_ms u32 | pitch f32 | yaw f32 | pan f32 | tiltCmd f32 | flags u8 | crc u16
crc = CRC-16/XMODEM over everything after the sync bytes. flags: bits 0-1 hold, bit 2 pan on, bit 3 IMU ok.

    python3 src/c3.py '?'                    one command, print the reply
    python3 src/c3.py 'l -20 20' e1 'g 5'    several, in order
    python3 src/c3.py --wait 3 'g 10'        wait longer for a reply that comes later ("at 10.00")
    python3 src/c3.py --stats 10             only count frames for 10 s (rate, lost, crc errors)
    python3 src/c3.py --link spi '?'         over the SPI wires instead of Wi-Fi
"""
import argparse
import binascii
import collections
import random
import socket
import struct
import threading
import time

SYNC = b'\xa5\x5a'
BODY = struct.Struct('<HIffffB')        # 23 bytes
FRAME_LEN = 2 + BODY.size + 2           # 27
SPI_LEN, TEXT_MAX, CMD_MAX = 64, 36, 62
RDY_PIN = 25


class C3Spi:
    def __init__(self, hz=1_000_000, chip='/dev/gpiochip0'):
        import gpiod, spidev                     # Pi only, and only for the wired link
        from gpiod.line import Direction, Edge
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
        from gpiod.line import Value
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


def check_frame(f):
    """Frame tuple from 27 bytes, or None if the sync or crc is wrong."""
    body = f[2:2 + BODY.size]
    if len(f) < FRAME_LEN or f[:2] != SYNC:
        return None
    crc, = struct.unpack_from('<H', f, 2 + BODY.size)
    return BODY.unpack(body) if binascii.crc_hqx(body, 0) == crc else None


class C3Udp:
    """Same interface as C3Spi (send, stream, run, sync, state, st, t_st, counters), over Wi-Fi."""
    PORT_C3, PORT_PI = 4210, 4211
    RESEND_S, GIVE_UP_S, KEEPALIVE_S, OFFSET_S = 0.05, 2.0, 1.0, 10.0

    def __init__(self, host=None, find_timeout=15):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.bind(('', self.PORT_PI))
        self.sock.settimeout(0.1)
        self.addr = (socket.gethostbyname(host), self.PORT_C3) if host else None
        self.lock = threading.Lock()
        self.q = collections.deque()           # commands not sent yet
        self.n = random.randrange(1, 65536)     # command number; random so a Pi restart never repeats the C3's last
        self.inflight = None                    # (n, text, first send time, last send time)
        self.ack = None
        self.frames = self.crc_bad = self.lost = self.timeouts = self.given_up = 0
        self.last_seq = self.last_ms = None
        self.offs = collections.deque()         # (Pi time, Pi time - C3 time) per packet, last OFFSET_S
        self.st, self.t_st, self.ok = None, 0, False
        self._off = 0
        t_end = time.time() + find_timeout
        while self.addr is None:                # wait for the C3's hello broadcast
            if time.time() > t_end:
                raise SystemExit(f'no C3HELLO on UDP {self.PORT_PI} in {find_timeout} s: is the C3 on this network?')
            self._recv()
        threading.Thread(target=self._sender, daemon=True).start()

    def send(self, line):
        with self.lock:
            self.q.append(line)

    def _tx(self, data):
        try:
            self.sock.sendto(data, self.addr)
        except OSError:
            pass                                # network down for a moment: the resend tries again

    def _sender(self):
        """One command in flight: resend until acked (or GIVE_UP_S), then the next; keepalive every KEEPALIVE_S."""
        t_alive = 0
        while True:
            now = time.time()
            with self.lock:
                if self.inflight and self.ack == self.inflight[0]:
                    self.inflight = None
                if self.inflight and now - self.inflight[2] > self.GIVE_UP_S:
                    print(f'c3: no ack for "{self.inflight[1]}", dropped', flush=True)
                    self.given_up += 1
                    self.inflight = None
                if not self.inflight and self.q:
                    self.n = self.n % 65535 + 1
                    self.inflight = [self.n, self.q.popleft(), now, 0]
                f = self.inflight
                if f and now - f[3] >= self.RESEND_S:
                    f[3] = now
                    self._tx(f'#{f[0]} {f[1]}'.encode())
            if now - t_alive >= self.KEEPALIVE_S:
                t_alive = now
                self._tx(b'@')
            time.sleep(0.01)

    def _recv(self):
        """One packet: [(frame or None, text)] (empty for a hello or a timeout)."""
        try:
            data, src = self.sock.recvfrom(2048)
        except socket.timeout:
            self.timeouts += 1
            return []
        rx = time.time()
        if data.startswith(b'C3HELLO'):
            if self.addr is None or self.addr[0] != src[0]:
                print(f'c3: found at {src[0]}', flush=True)
                self.addr = (src[0], self.PORT_C3)
            return []
        if self.addr is None or src[0] != self.addr[0] or data[:2] != b'C3' or len(data) < 7:
            return []
        self.ack, k = struct.unpack_from('<HB', data, 2)
        i = 5 + k * FRAME_LEN
        tn, = struct.unpack_from('<H', data, i)
        text = data[i + 2:i + 2 + tn].decode(errors='replace')
        fs = [check_frame(data[5 + j * FRAME_LEN:5 + (j + 1) * FRAME_LEN]) for j in range(k)]
        good = [f for f in fs if f]
        if good:
            ms = good[-1][1]
            if self.last_ms is not None and ms < self.last_ms:
                self.offs.clear()               # C3 rebooted: its clock started again
            self.last_ms = ms
            self.offs.append((rx, rx - ms / 1000))
            while self.offs and rx - self.offs[0][0] > self.OFFSET_S:
                self.offs.popleft()
        off = min(o for _, o in self.offs) if self.offs else 0
        out = []
        for j, f in enumerate(fs):
            last = j == len(fs) - 1
            if f is None:
                self.crc_bad += 1
                out.append((None, text if last else ''))
                continue
            if self.last_seq is not None:
                self.lost += (f[0] - self.last_seq - 1) & 0xFFFF
            self.last_seq = f[0]
            self.frames += 1
            out.append((f, text if last else ''))
        self._off = off
        return out

    def state(self):
        return C3Spi.state(self)

    def stream(self):
        """Yield (frame or None, text) per frame; self.st / self.t_st (Pi time of the frame) are set before each."""
        while True:
            for f, text in self._recv():
                self.ok = f is not None
                if f:
                    self.st, self.t_st = f, f[1] / 1000 + self._off
                yield f, text

    def run(self, seconds):
        text = []
        t_end = time.time() + seconds
        while time.time() < t_end:
            for f, t in self._recv():
                if f:
                    self.st, self.t_st = f, f[1] / 1000 + self._off
                text.append(t)
        return ''.join(text)

    def reset_counts(self):
        self.frames = self.crc_bad = self.lost = self.timeouts = 0

    def sync(self):
        """Wait for the first state packet (the C3 starts sending after our first keepalive), zero the counts."""
        t_end = time.time() + 5
        while not self.st and time.time() < t_end:
            self.run(0.1)
        self.reset_counts()


def open_link(kind='udp', host=None):
    return C3Spi() if kind == 'spi' else C3Udp(host)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmds', nargs='*')
    ap.add_argument('--wait', type=float, default=0.3, help='seconds to collect replies after each command')
    ap.add_argument('--hz', type=int, default=1_000_000, help='SPI clock')
    ap.add_argument('--stats', type=float, default=0, help='only count frames for this many seconds')
    ap.add_argument('--link', choices=['udp', 'spi'], default='udp')
    ap.add_argument('--host', default=None, help='udp: the C3 address (default: found from its hello broadcast)')
    args = ap.parse_args()

    c3 = C3Spi(args.hz) if args.link == 'spi' else C3Udp(args.host)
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
          f'{"RDY " if args.link == "spi" else "receive "}timeouts {c3.timeouts}]')
    s = c3.state()
    if s:
        print(f"[last: pitch {s['pitch']:+.1f} yaw {s['yaw']:+.1f} pan {s['pan']:+.1f} tilt {s['tilt']:+.1f} "
              f"hold {s['hold']} pan_on {s['pan_on']} imu_ok {s['imu_ok']}]")


if __name__ == '__main__':
    main()
