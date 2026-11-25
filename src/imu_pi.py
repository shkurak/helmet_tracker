#!/usr/bin/env python3
"""BMI160 on the helmet Pi's I2C bus (shared with the OLED): heading, pitch and roll of the helmet (20 Nov 2026).

What it is for: when the drone is lost the user scans by turning their head, and the scan needs to know how far
they turned. Heading is relative (0 = where zero() was called, + = right / clockwise from above); no magnetometer,
no north. Pitch + = nose up, roll + = right side down.

How:
- The BMI160 fills its own FIFO at 200 Hz (gyro + accel, 12 bytes a frame, 1 KB = 425 ms). A thread empties it
  every ~20 ms, so a Pi stall (FFT, OLED write, GIL) up to ~0.4 s loses no samples. FIFO full = samples lost: the
  state says so (overflows).
- dt per frame = 1 / the measured FIFO rate (frames counted against the Pi clock). The chip's own clock is only
  ~1 % exact, which would be ~4 deg per full turn.
- Up vector in chip axes: turned with the gyro each frame and pulled 1 %/frame (~0.5 s) towards the accelerometer,
  so a head turn's sideways jolt barely moves it. Heading rate = gyro . up, so heading stays right with the head
  tilted (a plain gyro Z would read cos(tilt) of the turn).
- Gyro offset: measured at start while still (calibrate(); it retries if the head moved).

Wiring: docs/hardware/helmet_wiring.md, "Fixed helmet". Mount: --mount gives the chip axes that point forward, left and up on
the helmet, e.g. "+x+y+z" (default: module flat, chip X forward) or "-y+x+z".

Run on the Pi:
    python3 src/imu_pi.py                 # check chip, calibrate, print heading/pitch/roll 5x a second
    python3 src/imu_pi.py --log logs/imu_drift_still.jsonl --secs 300    # drift test: log 10 Hz for 5 min
    python3 src/imu_pi.py --raw           # chip id + one raw reading, nothing else
Keys while printing: Enter = zero the heading here.
"""
import argparse
import json
import math
import os
import select
import sys
import threading
import time

ADDR = 0x68          # SAO to GND (0x69 with SAO high)
REG_CHIP_ID, REG_PMU, REG_DATA = 0x00, 0x03, 0x0C
REG_FIFO_LEN, REG_FIFO_DATA = 0x22, 0x24
REG_ACC_CONF, REG_ACC_RANGE, REG_GYR_CONF, REG_GYR_RANGE = 0x40, 0x41, 0x42, 0x43
REG_FIFO_CFG1, REG_CMD = 0x47, 0x7E
ODR = 200.0                     # Hz, gyro and accel (headerless FIFO needs them equal)
GYR_LSB = 32.8                  # LSB per deg/s at +-1000 deg/s (head flicks reach ~500)
ACC_LSB = 8192.0                # LSB per g at +-4 g
FRAME = 12                      # FIFO frame: gyro x y z, accel x y z, int16 LE
FIFO_SIZE = 1024
UP_PULL = 0.01                  # per frame towards the accelerometer (200 Hz -> ~0.5 s)


def parse_mount(s):
    """'+x+y+z' -> [(axis index, sign)] for forward, left, up."""
    s = s.replace(' ', '').lower()
    if len(s) != 6:
        raise ValueError('mount like +x+y+z (forward, left, up)')
    out = []
    for i in range(0, 6, 2):
        sign = {'+': 1, '-': -1}[s[i]]
        out.append(('xyz'.index(s[i + 1]), sign))
    if sorted(a for a, _ in out) != [0, 1, 2]:
        raise ValueError('mount must use x, y and z once each')
    f, l, u = ([sign if k == a else 0 for k in range(3)] for a, sign in out)
    cross = [f[1] * l[2] - f[2] * l[1], f[2] * l[0] - f[0] * l[2], f[0] * l[1] - f[1] * l[0]]
    if cross != u:
        raise ValueError(f'mount {s}: forward x left must be up (right-handed axes)')
    return out


def s16(lo, hi):
    v = lo | hi << 8
    return v - 65536 if v & 0x8000 else v


class Bmi160:
    def __init__(self, bus=1, addr=ADDR):
        from smbus2 import SMBus, i2c_msg      # python3-smbus2 (luma.oled pulls it in)
        self.msg = i2c_msg
        self.bus = SMBus(bus)
        self.addr = addr

    def r8(self, reg):
        return self.bus.read_byte_data(self.addr, reg)

    def w8(self, reg, val):
        self.bus.write_byte_data(self.addr, reg, val)

    def read(self, reg, n):
        w, r = self.msg.write(self.addr, [reg]), self.msg.read(self.addr, n)
        self.bus.i2c_rdwr(w, r)
        return bytes(r)

    def setup(self):
        """Same start as the C3 firmware, at 200 Hz, +-1000 deg/s, +-4 g, FIFO gyro + accel headerless."""
        cid = self.r8(REG_CHIP_ID)
        if cid != 0xD1:
            raise RuntimeError(f'BMI160 chip id 0x{cid:02X} at 0x{self.addr:02X}, expected 0xD1')
        self.w8(REG_CMD, 0xB6); time.sleep(0.1)      # soft reset
        self.w8(REG_CMD, 0x11); time.sleep(0.01)     # accel normal mode
        self.w8(REG_CMD, 0x15); time.sleep(0.1)      # gyro normal mode
        self.w8(REG_ACC_CONF, 0x29)                  # accel 200 Hz, normal filter
        self.w8(REG_ACC_RANGE, 0x05)                 # +-4 g
        self.w8(REG_GYR_CONF, 0x29)                  # gyro 200 Hz, normal filter
        self.w8(REG_GYR_RANGE, 0x01)                 # +-1000 deg/s
        self.w8(REG_FIFO_CFG1, 0xC0)                 # FIFO: gyro + accel, no headers
        self.w8(REG_CMD, 0xB0)                       # flush FIFO
        pmu = self.r8(REG_PMU)
        if pmu != 0x14:
            raise RuntimeError(f'BMI160 PMU status 0x{pmu:02X}, expected 0x14 (accel + gyro normal)')

    def raw(self):
        """One reading from the data registers: (gyro deg/s xyz, accel g xyz)."""
        b = self.read(REG_DATA, 12)
        v = [s16(b[i], b[i + 1]) for i in range(0, 12, 2)]
        return [x / GYR_LSB for x in v[:3]], [x / ACC_LSB for x in v[3:]]

    def fifo(self):
        """All whole frames in the FIFO: (list of (gyro, accel), FIFO was full)."""
        b = self.read(REG_FIFO_LEN, 2)
        n = (b[0] | (b[1] & 0x07) << 8)
        full = n >= FIFO_SIZE - FRAME
        n -= n % FRAME
        out = []
        while n > 0:
            k = min(n, 40 * FRAME)                   # 480 B per transfer
            d = self.read(REG_FIFO_DATA, k)
            n -= k
            for i in range(0, k, FRAME):
                v = [s16(d[i + j], d[i + j + 1]) for j in range(0, FRAME, 2)]
                out.append(([x / GYR_LSB for x in v[:3]], [x / ACC_LSB for x in v[3:]]))
        return out, full

    def flush(self):
        self.w8(REG_CMD, 0xB0)


def norm(v):
    m = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    return [x / m for x in v] if m > 1e-9 else v


class Attitude:
    """Up vector + relative heading from gyro (deg/s) and accel (g) frames, chip axes. Pure maths, no I/O."""

    def __init__(self, mount='+x+y+z'):
        self.mount = parse_mount(mount)
        self.bias = [0.0, 0.0, 0.0]
        self.up = None
        self.heading = 0.0       # deg, + = right (clockwise from above), not wrapped
        self.rate = 0.0          # heading rate, deg/s

    def helmet(self, v):
        """Chip-axis vector -> (forward, left, up) helmet components."""
        return [sign * v[a] for a, sign in self.mount]

    def step(self, g, a, dt):
        w = [math.radians(g[i] - self.bias[i]) for i in range(3)]
        if self.up is None:
            self.up = norm(a)
        u = self.up
        # the up vector is fixed in the world, so in chip axes it turns by -w: du = -(w x u) dt
        c = [w[1] * u[2] - w[2] * u[1], w[2] * u[0] - w[0] * u[2], w[0] * u[1] - w[1] * u[0]]
        u = [u[i] - c[i] * dt for i in range(3)]
        an = norm(a)
        mag = math.sqrt(sum(x * x for x in a))
        k = UP_PULL if 0.8 < mag < 1.2 else 0.0     # trust gravity only when the head is not being shaken
        self.up = norm([u[i] + k * (an[i] - u[i]) for i in range(3)])
        # turning left (counter-clockwise from above) is + about up, so heading (+ = right) takes -w . up
        r = -math.degrees(sum(w[i] * self.up[i] for i in range(3)))
        self.rate = r
        self.heading += r * dt

    def angles(self):
        """(pitch + = nose up, roll + = right side down) in deg."""
        if self.up is None:
            return None, None
        f, l, u = self.helmet(self.up)
        return math.degrees(math.asin(max(-1.0, min(1.0, f)))), math.degrees(math.atan2(l, u))


class PiImu:
    """Thread that empties the FIFO and keeps the attitude. state() is safe to call from any thread."""

    def __init__(self, bus=1, addr=ADDR, mount='+x+y+z', gscale=1.0):
        self.dev = Bmi160(bus, addr)
        self.att = Attitude(mount)
        self.gscale = gscale         # heading scale (from a 360 deg turn test), 1.0 = datasheet
        self.lock = threading.Lock()
        self.frames = 0
        self.overflows = 0
        self.errors = 0
        self.odr = ODR
        self.t0 = None
        self.t_last = None
        self.zero_at = 0.0
        self.stop_ev = threading.Event()
        self.th = None

    def start(self, cal=True):
        self.dev.setup()
        if cal:
            self.calibrate()
        self.dev.flush()
        self.t0 = time.monotonic()
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()
        return self

    def calibrate(self, secs=2.0, tries=5, max_std=0.3):
        """Gyro offset = mean over secs while still. Raises if the head never kept still."""
        for i in range(tries):
            self.dev.flush()
            fr, full = [], False             # the FIFO holds only 425 ms: drain it every 50 ms over secs
            t_end = time.monotonic() + secs
            while time.monotonic() < t_end:
                time.sleep(0.05)
                f, fu = self.dev.fifo()
                fr += f
                full |= fu
            if full or len(fr) < secs * ODR * 0.5:
                print(f'gyro cal {i + 1}: FIFO full or short ({len(fr)} frames), again', flush=True)
                continue
            m = [sum(g[k] for g, _ in fr) / len(fr) for k in range(3)]
            sd = max(math.sqrt(sum((g[k] - m[k]) ** 2 for g, _ in fr) / len(fr)) for k in range(3))
            print(f'gyro cal {i + 1}: offset {m[0]:+.2f} {m[1]:+.2f} {m[2]:+.2f} deg/s, noise {sd:.2f}', flush=True)
            if sd < max_std:
                self.att.bias = m
                self.att.up = norm([sum(a[k] for _, a in fr) / len(fr) for k in range(3)])
                return m
        raise RuntimeError('gyro cal: the head did not keep still (KEEP STILL and retry)')

    def _run(self):
        while not self.stop_ev.is_set():
            try:
                fr, full = self.dev.fifo()
            except OSError:
                with self.lock:
                    self.errors += 1
                time.sleep(0.05)
                continue
            now = time.monotonic()
            with self.lock:
                if full:
                    self.overflows += 1
                self.frames += len(fr)
                el = now - self.t0
                if el > 5 and not full and self.overflows == 0:
                    self.odr = self.frames / el      # chip clock vs Pi clock; frozen once frames are lost
                dt = 1.0 / self.odr
                for g, a in fr:
                    self.att.step(g, a, dt)
                if fr:
                    self.t_last = now
            time.sleep(0.02)

    def zero(self):
        with self.lock:
            self.zero_at = self.att.heading

    def state(self):
        with self.lock:
            p, r = self.att.angles()
            age = None if self.t_last is None else time.monotonic() - self.t_last
            return dict(heading=(self.att.heading - self.zero_at) * self.gscale, rate=self.att.rate * self.gscale,
                        pitch=p, roll=r, frames=self.frames, odr=self.odr, overflows=self.overflows,
                        errors=self.errors, age=age, ok=age is not None and age < 0.5)

    def stop(self):
        self.stop_ev.set()
        if self.th:
            self.th.join(1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bus', type=int, default=1)
    ap.add_argument('--addr', type=lambda s: int(s, 0), default=ADDR)
    ap.add_argument('--mount', default='+x+y+z', help='chip axes for helmet forward, left, up (default +x+y+z)')
    ap.add_argument('--gscale', type=float, default=1.0, help='heading scale from a 360 deg turn test')
    ap.add_argument('--raw', action='store_true', help='chip id + one raw reading, then exit')
    ap.add_argument('--log', help='JSONL file, 10 records/s')
    ap.add_argument('--secs', type=float, default=0, help='stop after this many seconds (0 = Ctrl-C)')
    ap.add_argument('--rate', type=float, default=5, help='prints per second')
    a = ap.parse_args()

    if a.raw:
        d = Bmi160(a.bus, a.addr)
        print(f'chip id 0x{d.r8(REG_CHIP_ID):02X} (BMI160 = 0xD1)')
        d.setup()
        time.sleep(0.05)
        g, acc = d.raw()
        print('gyro deg/s ' + ' '.join(f'{x:+7.2f}' for x in g) + '   accel g ' + ' '.join(f'{x:+.3f}' for x in acc)
              + f'   |a| {math.sqrt(sum(x * x for x in acc)):.3f}')
        return

    imu = PiImu(a.bus, a.addr, a.mount, a.gscale)
    print('KEEP STILL: gyro calibration', flush=True)
    imu.start()
    print('running. Enter = zero heading here, Ctrl-C = stop', flush=True)
    log = open(a.log, 'a') if a.log else None
    t_start = time.time()
    next_print = next_log = 0.0
    try:
        while not a.secs or time.time() - t_start < a.secs:
            now = time.time()
            s = imu.state()
            if log and now >= next_log:
                log.write(json.dumps(dict(t=round(now, 3), **{k: round(v, 3) if isinstance(v, float) else v
                                                              for k, v in s.items()})) + '\n')
                log.flush(); os.fsync(log.fileno())
                next_log = now + 0.1
            if now >= next_print:
                p = '   ---' if s['pitch'] is None else f"{s['pitch']:+6.1f}"
                r = '   ---' if s['roll'] is None else f"{s['roll']:+6.1f}"
                print(f"{now - t_start:6.1f} s  heading {s['heading']:+8.1f}  rate {s['rate']:+7.1f} deg/s  "
                      f"pitch {p}  roll {r}  odr {s['odr']:.1f}  ovf {s['overflows']}  err {s['errors']}"
                      + ('' if s['ok'] else '  NO DATA'), flush=True)
                next_print = now + 1.0 / a.rate
            if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()
                imu.zero()
                print('heading zeroed', flush=True)
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        imu.stop()
        if log:
            log.close()


if __name__ == '__main__':
    main()
