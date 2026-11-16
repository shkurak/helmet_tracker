#!/usr/bin/env python3
"""Helmet head on the Pi: self-calibration, search and lock on a CW source (HackRF).

Owns the Pluto, the C3 SPI link (c3.py), the OLED and the FPV OSD (MSP on /dev/serial0, same information as the OLED).
Pan + = left, as the C3 counts it (FT6335M servo, checked 14 Nov); the OLED/OSD show + = right.

    python3 head_app.py cal --src-dist 10 --src-dh 0      pan 0 = base forward (e0, centre by hand, e1, z), source there
    python3 head_app.py run --cal cal/head_curve_X.json   search, then lock; Ctrl-C stops (motors stay as they are)

cal: steps tilt (-10..50 every 10) x pan (src_az-60..src_az+60 every 2), measures each point; writes cal/head_grid_<time>.json
     (all points) and cal/head_curve_<time>.json (dDB vs source angle at the tilt nearest the source elevation, in the
     df_live --cal format: angle = source angle from boresight, + = source to the right).
run: search: at each tilt level, pan sweeps -180..+180 (alternating direction) while measuring; the strongest
     direction of the pass is the source if it passes --thr and beats every reading more than --excl deg away by --margin. Then go to the best pan angle, h 2, and lock: the head stays still
     while the source is within --deadband of boresight and re-centres (C3 command H) beyond it.
     Tilt: hill-climb in --climb-step steps (kept when the SNR gains --climb-db); elevation LOW / MID / HIGH from it. OLED: SEARCH / LOCK and the bearing relative to the base
     (helmet) = pan + residual angle - --pan-base. No good update for --lost s -> search again.
Logs every update to logs/head_<mode>_<time>.jsonl.
"""
import argparse
import datetime
import json
import math
import os
import signal
import threading
import traceback
import time
from pathlib import Path

import numpy as np

import df_live
from c3 import C3Spi


# Field, 8 Nov 2026: with the C3's pan sign the arrows pointed the wrong way (+ pan turns the head left seen from
# behind). The OLED shows SHOW_SIGN * bearing, so + and the right arrows = source to the right of the base.
# The logs keep the C3's sign.
SHOW_SIGN = -1
# C3 pan of the base centre (straight ahead of the helmet): the servo horn sits ~40 deg off (14 Nov, +39.3 deg = 1282 us,
# mechanical; refit the horn later). Bearings shown and logged are from the base centre: C3 pan - PAN_BASE (--pan-base).
PAN_BASE = 39.3
# Tilt + = up, in head_app and on the C3 (T and t). In the field (8 Nov) we flipped it to "C3 + = down" while the IMU
# was failing; the bench check after the IMU fix showed that was wrong. Every tilt goes through set_tilt(), which never
# looks down more than TILT_DOWN (search at +50 once put the antennas onto the board; not yet clear at which pan/tilt).
TILT_SIGN = +1      # bench 8 Nov (IMU fixed): T +20 tilts the antennas up, as the field calibration grid also says
TILT_DOWN = 20
SERVO_PER_PLATFORM = 0.85   # bench 8 Nov: t +10 -> pitch +12, T +20 -> servo +17 (the 1.7x from the field was a bad IMU)


NO_IMU = False   # --no-imu: tilt by servo angle (t, hold 0), pan corrected by the DF only (j), no h commands


def set_tilt(c3, tl, wait=0.05):
    """Platform tilt in deg, + = up; clamped to >= -TILT_DOWN. Returns the tilt actually set.
    With the IMU: tilt hold target (T). Without: servo angle (t), 0 = level as measured on the bench."""
    tl = max(tl, -TILT_DOWN)
    if NO_IMU:   # servo angle: t + = up, same sign as T; the platform turns ~1.2x the servo
        c3.cmd(f't {tl * SERVO_PER_PLATFORM:.1f}', wait=wait)
    else:
        c3.cmd(f'T {TILT_SIGN * tl:g}', wait=wait)
    return tl


def hold(c3, h, wait=0.05):
    if not NO_IMU:
        c3.cmd(f'h {h}', wait=wait)


def settle(c3, timeout=2.0):
    """Wait until the pan stops moving (< 0.3 deg in 0.1 s), at most timeout s."""
    t_end, last = time.time() + timeout, c3.pan
    time.sleep(0.15)
    while time.time() < t_end:
        time.sleep(0.1)
        now = c3.pan
        if abs(now - last) < 0.3:
            return
        last = now


def turn(c3, deg):
    """Lock correction: move the held heading (H) in hold 2; otherwise (--no-imu, or the C3 dropped the hold because the
    IMU was lost) jog the pan (j), which works in any hold mode."""
    use_h = not NO_IMU and c3.state()['hold'] == 2
    c3.cmd(f'{"H" if use_h else "j"} {deg:+.2f}', wait=0)


class C3Reset(Exception):
    """The C3 rebooted or stopped sending state: its pan, holds and gyro offset are gone, start over."""


class C3:
    """SPI transfers in a thread (one per C3 state frame, 100 Hz, also while the Pluto captures); commands as text."""
    STALE_S = 2.0           # no state frame for this long = link lost (the C3 pauses ~0.5 s measuring the gyro)

    def __init__(self):
        self.link = C3Spi()
        self.link.sync()
        self.st = None          # (seq, t_ms, pitch, yaw, pan, tilt, flags)
        self.t_st = 0
        # 15 Nov review: after a C3 reboot the pan servo is off, hold 0, pan 0, and g / j / h 2 are refused; lock went on
        # showing a bearing from pan 0 and search waited forever for the pan. The uptime (t_ms) going back = a reboot.
        self.reboots = self._seen = 0
        self.on_text = None     # called with each text line the C3 sends (replies, "IMU lost", "H: h 2 first"...)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        """State frames update self.st; the reply text is passed on line by line."""
        txt = ''
        for f, text in self.link.stream():
            if f is not None:
                if self.st and f[1] < self.st[1]:
                    self.reboots += 1
                self.st, self.t_st = f, self.link.t_st
            txt += text
            while '\n' in txt:
                line, _, txt = txt.partition('\n')
                line = line.strip()
                if line:
                    print(f'C3: {line}', flush=True)
                    if self.on_text:
                        self.on_text(line)

    def state(self):
        """For the logs: hold mode, IMU flag, age of the last state frame (s), and (15 Nov, after a tilt dive that left
        no trace) the C3's pitch, yaw, pan, servo tilt command (deg) and uptime (ms: a drop = the C3 rebooted)."""
        if not self.st:
            return dict(hold=None, imu=None, age=None)
        _, t_ms, pitch, yaw, pan, tilt_cmd, fl = self.st
        return dict(hold=fl & 3, imu=fl >> 3 & 1, age=round(time.time() - self.t_st, 2), c3_ms=t_ms,
                    pitch=round(pitch, 2), yaw=round(yaw, 2), pan=round(pan, 2), tilt_cmd=round(tilt_cmd, 2))

    def check(self):
        """Raise C3Reset if the C3 rebooted since the last check or its state is stale."""
        if self.reboots != self._seen:
            self._seen = self.reboots
            raise C3Reset('C3 rebooted')
        if time.time() - self.t_st > self.STALE_S:
            raise C3Reset(f'no C3 state for {time.time() - self.t_st:.1f} s')

    def cmd(self, c, wait=0.05):
        self.link.send(c)
        time.sleep(wait)

    @property
    def pan(self):
        return self.st[4] if self.st else float('nan')

    def wait_pan(self, target, tol=0.3, timeout=15):
        t_end = time.time() + timeout
        while time.time() < t_end:
            self.check()
            if abs(self.pan - target) <= tol:
                return True
            time.sleep(0.02)
        return False


class Oled:
    def __init__(self):
        try:
            from luma.core.interface.serial import i2c
            from luma.oled.device import ssd1306
            from luma.core.render import canvas
            self.dev, self.canvas = ssd1306(i2c(port=1, address=0x3C)), canvas
            self.dev.persist = True
        except Exception as e:      # run without a display rather than not at all
            print('OLED off:', e)
            self.dev = None
        # Drawing takes ~105 ms of I2C; a thread does it so the DF loop doesn't wait. Only the newest screen is kept:
        # if several arrive while one is being drawn, the older ones are skipped.
        self._req, self._busy = None, False
        self._cv = threading.Condition()
        if self.dev:
            threading.Thread(target=self._draw_loop, daemon=True).start()

    def _post(self, fn, *args):
        if not self.dev:
            return
        with self._cv:
            self._req = (fn, args)
            self._cv.notify()

    def _draw_loop(self):
        while True:
            with self._cv:
                while self._req is None:
                    self._cv.wait()
                (fn, args), self._req, self._busy = self._req, None, True
            try:
                fn(*args)
            except Exception as e:
                print('OLED:', e, flush=True)
            with self._cv:
                self._busy = False
                self._cv.notify_all()

    def flush(self, timeout=1.0):
        """Wait until the last posted screen is on the display (before the program exits)."""
        if not self.dev:
            return
        with self._cv:
            self._cv.wait_for(lambda: self._req is None and not self._busy, timeout)

    def show(self, *lines):
        self._post(self._show, *lines)

    def big(self, text, small=''):
        self._post(self._big, text, small)

    def final(self, text, small=''):
        self._post(self._big, text, small)

    def lock(self, brg, small='', el='', elev=None):
        self._post(self._lock, brg, small)

    def _show(self, *lines):
        with self.canvas(self.dev) as d:
            for i, l in enumerate(lines[:5]):
                d.text((0, i * 13), l, fill='white')

    # Two-colour SSD1306: rows 0-15 yellow (status text), 16-63 blue (bearing / big word, arrows at the bottom).
    def _big(self, text, small=''):
        """Small status in the yellow strip, one word in a large font below (SEARCH, WEAK...)."""
        from PIL import ImageFont
        f = ImageFont.load_default(size=24)
        with self.canvas(self.dev) as d:
            d.text((0, 2), small, fill='white')
            w = d.textlength(text, font=f)
            d.text(((128 - w) / 2, 22), text, font=f, fill='white')

    def _lock(self, brg, small=''):
        """Yellow strip: small status. Blue: the bearing, large; bottom row: turn arrows (one triangle 5..30 deg, two
        beyond 30, "ON" within 5), left arrows at the left edge, right arrows at the right edge."""
        from PIL import ImageFont
        f = ImageFont.load_default(size=30)
        brg = SHOW_SIGN * brg
        n = 0 if abs(brg) < 5 else 1 if abs(brg) < 30 else 2
        with self.canvas(self.dev) as d:
            d.text((0, 2), small, fill='white')
            t = f'{brg:+.0f}\u00b0'
            w = d.textlength(t, font=f)
            d.text(((128 - w) / 2, 8), t, font=f, fill='white')
            for i in range(n):
                if brg > 0:
                    x = 127 - i * 26
                    d.polygon([(x, 53), (x - 22, 43), (x - 22, 63)], fill='white')
                else:
                    x = i * 26
                    d.polygon([(x, 53), (x + 22, 43), (x + 22, 63)], fill='white')
            if n == 0:
                d.text((56, 48), 'ON', fill='white')


class Osd:
    """The same information on the FPV OSD module (OSD_CONTROL.md on the Pi): MSP v1 at 115200 on /dev/serial0.
    Text = the OSD name element (cmd 11, max 16 chars, upper case + digits + <>^-+.:), pointer = the crosshair element
    (cmd 85, index 2), placed at the source's position in the 90 deg camera picture in lock (height from the servo tilt, the camera
    looks CAM_UP above the helmet) and centred otherwise. Both live in the module's RAM
    only (never EEPROM_WRITE). A thread sends only what changed: at most 5 texts per second, and the crosshair walks
    one column and row every 250 ms towards its target (smooth instead of jumping)."""
    TEXT_S, CROSS_S = 0.2, 0.25
    CROSS, ROW, MID = 2, 7, 13          # crosshair element, row and centre column (PAL 30x16, crosshair 3 chars wide)
    ARROWS = (1, 7, 15, 30)             # user, 15 Nov: ON within 1 deg, then < << <<< <<<< (lock wobble: fix later)
    FOV_HALF = 45                       # camera field of view 90 deg (user, 15 Nov): +-45 deg = screen edge
    CAM_UP = 30                         # the FPV camera looks 30 deg up from the helmet (user, 15 Nov)
    DEG_ROW = 4.6                       # 90 deg wide 4:3 picture = ~74 deg tall over 16 rows
    ROW_MAX = 12                        # lowest crosshair row: just above the text (row 13)
    OK = set('ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 <>^-+.:')

    def __init__(self, dev='/dev/serial0'):
        self.port = None
        if dev:
            try:
                import serial
                self.port = serial.Serial(dev, 115200, timeout=0)
            except Exception as e:      # run without the OSD rather than not at all
                print('OSD off:', e)
        self.text, self.col, self.row = 'START', self.MID, self.ROW
        self.snap = False               # final screen: put the crosshair there at once instead of walking
        self.tilt = lambda: None        # main() sets it: (IMU pitch, servo tilt) in deg from the C3 state, or None
        self.errors = 0
        self._cv = threading.Condition()
        if self.port:
            threading.Thread(target=self._loop, daemon=True).start()

    @staticmethod
    def _frame(cmd, data):
        crc = len(data) ^ cmd
        for b in data:
            crc ^= b
        return b'$M<' + bytes([len(data), cmd]) + data + bytes([crc])

    def _send_text(self, t):
        self.port.write(self._frame(11, t.encode('ascii')))

    def _send_cross(self, col, row):
        pos = 0x3800 | (row << 5) | col
        self.port.write(self._frame(85, bytes([self.CROSS, pos & 0xFF, pos >> 8])))

    def _loop(self):
        sent_t, sent_c, t_t, t_c = None, None, 0, 0
        while True:
            with self._cv:
                self._cv.wait(0.05)
                text, col = self.text, (self.col, self.row)
            now = time.monotonic()
            try:
                if text != sent_t and now - t_t >= self.TEXT_S:
                    self._send_text(text)
                    sent_t, t_t = text, now
                if col != sent_c and now - t_c >= self.CROSS_S:
                    step = lambda want, now: now + (want > now) - (want < now)    # one column / row per step
                    c = col if sent_c is None or self.snap else (step(col[0], sent_c[0]), step(col[1], sent_c[1]))
                    self._send_cross(*c)
                    sent_c, t_c = c, now
                self.errors += self.port.read(256).count(b'$M!')
            except Exception as e:
                print('OSD:', e, flush=True)
                time.sleep(1)

    def _set(self, text, col=None, row=None):
        if not self.port:
            return
        text = ''.join(c if c in self.OK else ' ' for c in text.upper())[:16].rstrip() or ' '
        with self._cv:
            self.text, self.col = text, self.MID if col is None else col
            self.row = self.ROW if row is None else row
            self._cv.notify()

    def show(self, *lines):
        self._set(lines[0] if lines else '')

    def big(self, text, small=''):
        self._set(text)

    def final(self, text, small=''):
        """Last screen before exit (STOPPED / ERROR): crosshair to the centre at once, not one column per step."""
        self.snap = True
        self._set(text)

    def lock(self, brg, small='', el='', elev=None):
        """Like the OLED: bearing (+ = right), arrows on the side to turn to (1..4, ARROWS), ON within 1.
        The crosshair sits where the source is in the camera picture (FOV_HALF to each side = screen edge, columns
        0..27 for the 3-character crosshair); further out it stays at the edge and the text gives the angle."""
        brg = SHOW_SIGN * brg
        n = sum(abs(brg) > t for t in self.ARROWS)        # 0 = ON, 1..4 arrows
        left, right = ('<' * n, '') if brg < 0 else ('', '>' * n)
        x = max(-1.0, min(1.0, brg / self.FOV_HALF))
        col = self.MID + round(x * (27 - self.MID if x > 0 else self.MID))
        # Height: the camera looks at helmet pitch + CAM_UP, helmet pitch = IMU pitch - servo tilt, and the source is
        # at elev (the held tilt, the elevation estimate), so it is (pitch - tilt_cmd + CAM_UP) - elev below the
        # picture centre; nodding changes tilt_cmd, the row follows. 15 Nov review: with the servo tilt alone
        # (CAM_UP - tilt_cmd, i.e. elev = live pitch) every 10 deg tilt probe moved the pointer ~2 rows and back.
        # Without elev (or --no-imu: pitch not trusted) the head's own pitch stands in for it, as before.
        t = self.tilt()
        if t is None:
            row = self.ROW
        else:
            pitch, tilt_cmd = t
            off = pitch - tilt_cmd + self.CAM_UP - (pitch if elev is None or NO_IMU else elev)
            row = max(0, min(self.ROW_MAX, self.ROW + round(off / self.DEG_ROW)))
        e = el[:1]                                      # L / M / H (elevation): 16 characters are full
        self._set(f'ON {brg:+.0f}     {e}' if n == 0 else f'{left:<4} {brg:+4.0f} {right:<4} {e}', col, row)

    def flush(self, timeout=1.0):
        """Give the thread time to send the last text and crosshair (before the program exits)."""
        if self.port:
            time.sleep(min(timeout, max(self.TEXT_S, self.CROSS_S) + 0.1))


class Screens:
    """The OLED and the OSD get the same calls."""

    def __init__(self, *outs):
        self.outs = outs

    def __getattr__(self, name):
        return lambda *a, **k: [getattr(o, name)(*a, **k) for o in self.outs]


class DF:
    def __init__(self, a):
        self.a = a
        self.fs = a.fs * 1e6
        self.n = int(a.ms * 1e-3 * self.fs)
        df_live.configure(a)
        self.get_pan, self.pan_at = None, None   # get_pan: callable; pan_at = pan right after the last capture


    # --band (analog FPV video: continuous FM ~+-4 MHz, no gaps, so neither the tone nor the wideband on/off mode fits).
    # Power density over BAND (|f - fc|, MHz; the centre is left out: Pluto DC + a HackRF replay's LO leak), noise
    # density from NOISE near the edges of the 20 MS/s capture, same capture and channel (pluto_band.py idea).
    BAND, NOISE, NF = (0.3, 5.0), (7.5, 9.5), 4096

    def measure_band(self, x1, x2):
        f = np.abs(np.fft.fftfreq(self.NF, 1 / self.fs)) / 1e6
        band = (f >= self.BAND[0]) & (f <= self.BAND[1])
        noise = (f >= self.NOISE[0]) & (f <= self.NOISE[1])
        win = np.hanning(self.NF).astype(np.float32)
        out = []
        for x in (x1, x2):
            k = len(x) // self.NF
            psd = (np.abs(np.fft.fft(x[:k * self.NF].reshape(k, self.NF) * win, axis=1)) ** 2).mean(axis=0)
            out.append((psd[band].mean(), np.median(psd[noise])))
        (p1, n1), (p2, n2) = out
        db = df_live.db
        s1, s2 = db(p1 / n1), db(p2 / n2)
        # signal power without the noise; if a channel is at the noise floor, fall back to the raw ratio
        d = db(p1 - n1) - db(p2 - n2) if p1 > n1 and p2 > n2 else db(p1) - db(p2)
        return s1, s2, d

    def measure(self):
        """(snr1, snr2, dDB) in dB, or None if the Pluto didn't answer."""
        try:
            x1, x2 = df_live.capture(self.a, self.n)
        except Exception:
            return None
        # 15 Nov review: iio_readdev takes the samples at the end of its run (process start-up first), so the pan
        # right after it returns is the pan of the samples, not the pan before measure() or after the ~0.3 s of maths.
        self.pan_at = self.get_pan() if self.get_pan else None
        if self.a.band:
            return self.measure_band(x1, x2)
        r = df_live.measure_tone(x1, x2, self.fs, self.a.tone * 1e6, self.a.search * 1e6)
        db = df_live.db
        s1 = db(r['p1']) - db(r['n1']) if r['n1'] > 0 else float('nan')
        s2 = db(r['p2']) - db(r['n2']) if r['n2'] > 0 else float('nan')
        return s1, s2, db(r['p1']) - db(r['p2'])


def stamp():
    return datetime.datetime.now().strftime('%Y%m%d_%H%M')


STATE_LOG_S = 0.1   # {"mode": "state"} record rate, s


def logger(name, c3=None):
    """JSONL log; with c3, every record also carries the C3 state (C3.state(): hold, IMU, pitch, tilt command...),
    each C3 text line is logged as {"mode": "c3", "text": ...}, and a thread writes {"mode": "state"} every
    STATE_LOG_S, so moves between DF updates (start-up, search turns) are on record too. The file is fsynced every
    second: a power cut on 15 Nov lost a whole new log that was only in the page cache."""
    f = open(f'logs/head_{name}_{stamp()}.jsonl', 'w')
    lk = threading.Lock()
    t_sync = [time.time()]

    def w(**k):
        k['t'] = round(time.time(), 3)
        if c3 is not None and k.get('mode') != 'c3':
            # 15 Nov review: k.update(state) overwrote the caller's pan (the pan at capture, used for the bearing) with
            # the pan at log time. The caller's keys win; a C3 value under the same name is kept as c3_<name>.
            for key, v in c3.state().items():
                k['c3_' + key if key in k else key] = v
        with lk:
            f.write(json.dumps(k) + '\n')
            f.flush()
            if k['t'] - t_sync[0] >= 1:
                os.fsync(f.fileno())
                t_sync[0] = k['t']

    def state_loop():
        while True:
            time.sleep(STATE_LOG_S)
            w(mode='state')

    if c3 is not None:
        c3.on_text = lambda line: w(mode='c3', text=line)
        threading.Thread(target=state_loop, daemon=True).start()
    with lk:                    # the file itself survives a power cut from the start (data + directory entry)
        os.fsync(f.fileno())
        d = os.open('logs', os.O_RDONLY)
        os.fsync(d)
        os.close(d)
    return w


def start_head(c3, oled, msg):
    """Driver on, gyro offset measured (keep still), tilt hold on."""
    oled.show(msg, 'keep still...')
    c3.cmd('e1')
    if NO_IMU:
        set_tilt(c3, 0, wait=0.5)
        return
    # 15 Nov: after a C3 power cut, e1 swung the head from where it physically was to the C3's pan at full speed, and
    # the gyro offset (measured by h 0 -> h 1) was taken during the swing: yaw ran at -209 deg/s and heading hold
    # pinned the pan at +180. So: let the head arrive first, then check the offset (yaw still = it is right).
    time.sleep(1.5)
    for i in range(3):
        c3.cmd('h 0')
        c3.cmd('h 1', wait=1.0)
        y0, t0 = c3.state()['yaw'], time.time()
        time.sleep(0.5)
        rate = (c3.state()['yaw'] - y0) / (time.time() - t0)
        print(f'gyro offset check {i + 1}: yaw {rate:+.2f} deg/s', flush=True)
        if abs(rate) < 2:              # good offsets read < 1 (the tilt lifting the head adds ~0.8), bad was 209
            return
        oled.show('KEEP STILL', msg, f'gyro {rate:+.0f} deg/s')
        time.sleep(1.0)
    print('GYRO BAD: yaw still turning after 3 offset measurements', flush=True)
    oled.show('GYRO BAD', f'yaw {rate:+.0f} deg/s')
    time.sleep(2)


def recover(c3, oled, log, why):
    """After a C3 reboot or link loss: wait for fresh state frames, then start the head again (driver, gyro offset)."""
    print(f'C3 RESET: {why}', flush=True)
    log(mode='c3_reset', why=why)
    oled.show('C3 RESET', why)
    while time.time() - c3.t_st > c3.STALE_S:
        oled.show('C3 LOST', f'no state {time.time() - c3.t_st:.0f} s')
        time.sleep(0.5)
    time.sleep(0.5)                 # let a rebooting C3 finish its start-up
    c3._seen = c3.reboots           # a reboot seen while waiting is this same reset
    start_head(c3, oled, 'RESTART')


def do_cal(a, c3, df, oled):
    log = logger('cal', c3)
    start_head(c3, oled, 'CALIBRATE')
    tilts = np.arange(max(a.tilt_lo, -TILT_DOWN), a.tilt_hi + 0.1, a.tilt_step)
    pans = a.src_az + np.arange(-a.pan_span, a.pan_span + 0.1, a.pan_step)
    pts = []
    t0 = time.time()
    for i, tl in enumerate(tilts):
        set_tilt(c3, tl, wait=0.8)
        row = pans if i % 2 == 0 else pans[::-1]        # serpentine
        for p in row:
            c3.cmd(f'g {p:g}')
            c3.wait_pan(p)
            time.sleep(a.cal_settle)
            ms = [m for m in (df.measure() for _ in range(a.avg)) if m]
            if not ms:
                continue
            s1, s2, d = (float(np.mean([m[k] for m in ms])) for k in range(3))
            pitch = TILT_SIGN * c3.st[2] if c3.st else None
            pts.append(dict(tilt=float(tl), pan=float(p), pitch=pitch, snr1=s1, snr2=s2, ddb=d))
            log(**pts[-1])
            print(f'tilt {tl:+5.0f} pan {p:+6.1f}  snr {s1:5.1f} {s2:5.1f}  dDB {d:+6.2f}', flush=True)
            oled.show('CALIBRATE', f'tilt {tl:+.0f} pan {p:+.0f}', f'SNR {s1:.0f} {s2:.0f}', f'dDB {d:+.1f}',
                      f'{len(pts)}/{len(tilts) * len(pans)} {time.time() - t0:.0f}s')
    c3.cmd('g 0')
    set_tilt(c3, 0)
    ts = stamp()
    elev = math.degrees(math.atan2(a.src_dh, a.src_dist))
    Path('cal').mkdir(exist_ok=True)
    Path(f'cal/head_grid_{ts}.json').write_text(json.dumps(dict(
        src_az=a.src_az, src_dist=a.src_dist, src_dh=a.src_dh, src_elev=elev, fc=a.fc, tone=a.tone, gain=a.gain, points=pts)))
    # curve at the tilt nearest the source elevation; source angle from boresight = src_az - pan
    tl = min(tilts, key=lambda x: abs(x - elev))
    ang, dd, snr = grid_row(pts, tl, a.src_az)
    curve = f'cal/head_curve_{ts}.json'
    Path(curve).write_text(json.dumps(dict(angle_deg=ang, delta_db=dd.tolist(), tilt=float(tl), src_elev=elev,
                                           peak_snr=max(snr), grid=f'cal/head_grid_{ts}.json')))
    c = df_live.load_cal(curve)
    print(f'\nsaved {curve}: tilt {tl:+.0f} (source elevation {elev:+.1f}), monotonic {c[0][0]:+.0f}..{c[0][-1]:+.0f} deg, '
          f'dDB {c[1][0]:+.1f}..{c[1][-1]:+.1f}, peak SNR {max(snr):.1f} dB, {time.time() - t0:.0f} s')
    oled.show('CAL DONE', f'{c[0][0]:+.0f}..{c[0][-1]:+.0f} deg', f'peak SNR {max(snr):.0f}')


def grid_row(pts, tl, src_az):
    """One tilt row of a cal grid: (source angle from boresight = src_az - pan, dDB 3-point smoothed, SNR)."""
    row = sorted((p for p in pts if p['tilt'] == tl), key=lambda p: src_az - p['pan'])
    ang = [src_az - p['pan'] for p in row]
    dd = np.array([p['ddb'] for p in row])
    dd = np.convolve(np.pad(dd, 1, mode='edge'), np.ones(3) / 3, mode='valid')     # 3-point smoothing
    return ang, dd, [max(p['snr1'], p['snr2']) for p in row]


def load_curves(path):
    """{tilt: curve} from the cal grid the curve file names (15 Nov, drone grid: the tilt-0 curve read a straight-ahead
    source +4.5 deg off at tilt +10, +7.7 at +20, +14.5 at +30), or {curve tilt: curve} without a grid."""
    c = json.loads(Path(path).read_text())
    g = c.get('grid')
    if not g or not Path(g).exists():
        print(f'no cal grid ({g}): one curve for all tilts', flush=True)
        return {float(c.get('tilt', 0)): df_live.load_cal(path)}
    g = json.loads(Path(g).read_text())
    out = {}
    for tl in sorted({p['tilt'] for p in g['points']}):
        ang, dd, _ = grid_row(g['points'], tl, g['src_az'])
        try:
            c = df_live.monotonic(ang, dd, f'tilt {tl:+.0f}')
        except SystemExit:
            continue
        if c[0].min() <= -10 and c[0].max() >= 10:  # usable: covers at least -10..+10 (at +40/+50 it was ~10 wide)
            out[float(tl)] = c
    print('curves per tilt: ' + ', '.join(f'{t:+.0f} ({v[0][0]:+.0f}..{v[0][-1]:+.0f})' for t, v in out.items()), flush=True)
    return out


def curve_at(curves, tl):
    return curves[min(curves, key=lambda t: abs(t - tl))]


def search(a, c3, df, oled, log):
    """Sweep the full pan pass at each tilt level and take the strongest direction. Accept it when it passes --thr
    and beats the strongest reading more than --excl deg away (reflections, side lobes) by --margin dB.
    A fixed threshold alone fails: at 3 m the beam was 22 dB and strays reached 15 (sweep 15 Nov).
    Returns (pan, tilt) of the middle of the strong plateau, or None."""
    hold(c3, 1)
    c3.cmd(f'v {a.search_speed:g}')
    for i, tl in enumerate(a.search_tilts):
        start = -180 if i % 2 == 0 else 180          # alternate, so the next pass starts where this one ended
        set_tilt(c3, tl)
        c3.cmd(f'g {start:g}')
        c3.wait_pan(start, tol=1, timeout=30)
        c3.cmd(f'g {-start:g}')
        pts = []
        t_end = time.time() + 360 / a.search_speed * 1.5 + 5     # a pan that never arrives must not hang the search
        while abs(c3.pan + start) > 1:
            c3.check()
            if time.time() > t_end:
                print(f'search: pan stuck at {c3.pan:+.0f} (wanted {-start:+.0f}), pass dropped', flush=True)
                log(mode='search_stuck', tilt=tl, want=-start)
                pts = []
                break
            m = df.measure()
            if not m:
                continue
            s = max(m[0], m[1])
            pan = df.pan_at                     # at the capture: the sweep moves on during the maths
            pts.append((s, pan))
            log(mode='search', tilt=tl, pan=pan, snr1=m[0], snr2=m[1], ddb=m[2])
            oled.big('SEARCH', f'tilt {tl:+.0f} pan {pan:+.0f} snr {s:.0f}')
        if not pts:
            continue
        best = max(pts)
        far = [s for s, p in pts if abs((p - best[1] + 180) % 360 - 180) > a.excl]
        second = max(far) if far else float('-inf')
        ok = best[0] >= a.thr and best[0] - second >= a.margin
        # The two panels make a ~70 deg wide plateau, not a peak; its middle is nearer the source than the strongest
        # point (15 Nov: strongest -118, middle -98, dDB = 0 at -101). Middle of the readings within 3 dB of the best
        # and within --excl of it (not a contiguous run: one dip in the middle would cut it):
        near = [p for v, p in pts if v >= best[0] - 3 and abs((p - best[1] + 180) % 360 - 180) <= a.excl]
        d = [(p - best[1] + 180) % 360 - 180 for p in near]
        lo, hi = best[1] + min(d), best[1] + max(d)
        mid = (best[1] + (min(d) + max(d)) / 2 + 180) % 360 - 180
        log(mode='search_pass', tilt=tl, best_snr=best[0], best_pan=best[1], second_snr=second, ok=ok,
            plateau=[lo, hi], pan=mid)
        print(f'pass tilt {tl:+.0f}: best SNR {best[0]:.1f} at pan {best[1]:+.1f}, plateau {lo:+.0f}..'
              f'{hi:+.0f} -> pan {mid:+.0f}; next (>{a.excl:g} deg away) {second:.1f} -> '
              f'{"found" if ok else "no clear source"}', flush=True)
        if ok:
            c3.cmd('s', wait=0.5)
            return mid, tl
    return None


def elevation(tl):
    """Coarse elevation from the held tilt (user, 15 Nov: low / mid / high is enough; the beam is ~40 deg wide)."""
    return 'LOW' if tl < 10 else 'MID' if tl < 30 else 'HIGH'


def lock(a, c3, df, oled, log, curves, pan, tl):
    c3.cmd(f'v 180')
    c3.cmd(f'g {pan:g}')
    c3.wait_pan(pan, tol=1)
    hold(c3, 2, wait=0.1)
    tl = set_tilt(c3, tl, wait=0.3)
    # Tilt hill-climb (15 Nov): the elevation beam is ~40 deg wide (cal grid: -0.5 dB at 10 deg off, -3 at 20), so
    # steps of --climb-step (10) and a --climb-db (1 dB) win; every --climb-s, while the pan is settled, try one step
    # (3 readings there) against the last 3 readings here, keep it if better, else go back and try the other way next.
    here, probe, t_climb, climb_dir = [], None, time.time(), 1     # probe = (tilt, readings) while trying a step
    last_good = time.time()
    t_rehold = 0
    brgs = []                                   # recent bearings from the base (helmet frame: our own moves don't change it)
    angs = []                                   # angles since the last re-centre
    t_moved, prev = 0, None                     # time of the last re-centre (0 = settled), previous bearing while settling
    while time.time() - last_good < a.lost:
        c3.check()
        m = df.measure()
        if not m:
            continue
        p = df.pan_at                           # pan at the capture (measure() captures, then ~0.3 s of maths)
        s1, s2, d = m
        imu_note = ''
        if not NO_IMU:
            # The C3 drops the hold when the IMU is lost and finds the IMU again by itself, but leaves the hold off:
            # put heading hold back once the IMU flag returns (h 2 from hold 0 re-measures the gyro offset, ~0.5 s).
            st = c3.state()
            if st['imu'] == 0:
                imu_note = 'NO IMU '
            elif st['hold'] != 2 and time.time() - t_rehold > 2:
                t_rehold = time.time()
                log(mode='rehold', pan=p, was=st['hold'])
                print(f'REHOLD  hold {st["hold"]} -> 2 (IMU back)', flush=True)
                hold(c3, 2, wait=0.1)
                continue
        if max(s1, s2) < a.thr - a.hyst:          # lock keeps a weaker source than search needs to find it
            log(mode='lock', pan=p, snr1=s1, snr2=s2, ddb=d, weak=True)
            oled.big('WEAK', f'{imu_note}snr {max(s1, s2):.0f}  {time.time() - last_good:.1f}s')
            continue
        last_good = time.time()
        snr = max(s1, s2)
        if probe:
            probe[1].append(snr)
            if len(probe[1]) == 3:
                gain = float(np.mean(probe[1]) - np.mean(here[-3:]))
                keep = gain >= a.climb_db
                log(mode='climb', tilt=tl, probe=probe[0], gain=gain, keep=keep)
                print(f'CLIMB  tilt {tl:+.0f} -> {probe[0]:+.0f}: {gain:+.1f} dB -> {"keep" if keep else "back"}', flush=True)
                if keep:
                    tl, here = probe[0], probe[1]
                else:
                    set_tilt(c3, tl, wait=0.3)
                    climb_dir = -climb_dir
                probe, t_climb = None, time.time()
        else:
            here = (here + [snr])[-3:]
            if len(here) == 3 and not t_moved and time.time() - t_climb > a.climb_s:
                to = min(a.tilt_hi, max(a.tilt_lo, tl + climb_dir * a.climb_step))
                if to == tl:                    # at the end of the range: the other way
                    climb_dir = -climb_dir
                    to = tl + climb_dir * a.climb_step
                probe = (set_tilt(c3, to, wait=0.3), [])
        cal = curve_at(curves, tl)              # the curve of the tilt we are at (the probe's while probing)
        if probe:
            cal = curve_at(curves, probe[0])
        ang, side = df_live.angle_from(cal, d)
        edge = max(abs(cal[0][0]), abs(cal[0][-1])) + 5     # beyond the curve: at least this far off
        want = p + (ang if ang is not None else (edge if side == 'R' else -edge))
        if abs(want) > 180 + a.wrap_margin:
            # the source is past the cable limit: swing a full turn the other way to the same direction, lock again
            new = want - math.copysign(360, want)
            log(mode='wrap', pan=p, want=want, to=new)
            print(f'WRAP  pan {p:+.0f} -> {new:+.0f}', flush=True)
            oled.big('WRAP', f'pan {p:+.0f} -> {new:+.0f}')
            c3.cmd('v 180')
            c3.cmd(f'g {new:.1f}')
            c3.wait_pan(new, tol=2, timeout=8)
            hold(c3, 2, wait=0.1)
            last_good = time.time()
            continue
        if ang is None:
            step = a.side_step if side == 'R' else -a.side_step
            turn(c3, step)
            log(mode='lock', pan=p, snr1=s1, snr2=s2, ddb=d, side=side)
            oled.lock(p - a.pan_base + (a.side_step if side == 'R' else -a.side_step), f'{imu_note or "LOCK "}edge {side}  snr {max(s1, s2):.0f}')
            continue
        # The bearing comes from the calibration, the antenna needn't point at the source: the head stays still while
        # the source is within --deadband and only re-centres (by the median of the last angles) beyond it, then waits
        # for the servo to stop, so no correction is chasing the previous one (the old 0.7-per-update loop overshot).
        brg = (p + ang - a.pan_base + 180) % 360 - 180      # from the base centre, C3 sign (+ = left)
        if t_moved:
            # After a re-centre the first readings can be off by 10-15 deg for ~1 s (15 Nov: the reported pan is the
            # command, the head lags/rings): use readings again once two in a row agree, at most --settle-max s after
            # the move (3 s was far too long for a moving drone: two readings of a moving source never agree).
            ok = prev is not None and abs((brg - prev + 180) % 360 - 180) < 2 or time.time() - t_moved > a.settle_max
            prev = brg
            if not ok:
                log(mode='lock', pan=p, snr1=s1, snr2=s2, ddb=d, angle=ang, bearing=brg, settling=True)
                print(f'SETTLE bearing {brg:+6.1f}  pan {p:+6.1f}  off {ang:+5.1f}', flush=True)
                continue
            t_moved = 0
        brgs = (brgs + [brg])[-a.brg_avg:]
        angs = (angs + [ang])[-3:]
        show = brgs[-1] + float(np.median([(b - brgs[-1] + 180) % 360 - 180 for b in brgs]))
        show = (show + 180) % 360 - 180
        mid = float(np.median(angs))
        # Far off: one reading is enough, the source is leaving the beam. Also when one channel hears nothing: the side
        # is then certain (user, 15 Nov), only the size of the turn is rough.
        jump = abs(ang) > a.jump
        if jump:
            mid = ang
        move = (len(angs) == 3 or jump) and abs(mid) > a.deadband
        log(mode='lock', pan=p, tilt=tl, snr1=s1, snr2=s2, ddb=d, angle=ang, bearing=brg, shown=show,
            move=mid if move else 0)
        print(f'LOCK  bearing {show:+6.1f} ({brg:+6.1f})  pan {p:+6.1f}  off {ang:+5.1f}  tilt {tl:+3.0f}  SNR {s1:4.1f} {s2:4.1f}'
              f'{f"  -> recentre {mid:+.1f}" if move else ""}', flush=True)
        el = elevation(tl)
        oled.lock(show, f'{imu_note or "LOCK "}off {ang:+.0f} snr {snr:.0f} {el}', el=el, elev=tl)
        if move:
            if probe:                           # a pan move spoils the comparison: back to the tilt we had
                set_tilt(c3, tl, wait=0.1)
                probe, t_climb = None, time.time()
            turn(c3, mid)
            settle(c3)
            # 15 Nov: while the wearer turns, heading hold keeps the pan moving, so settle() always ran its full 2 s and
            # the lock dropped to search as "lost" (--lost 2) with SNR 33. Waiting for our own move is not lost.
            last_good = time.time()
            angs, t_moved, prev, here = [], time.time(), None, []
    print('lost', flush=True)


def fixed(a, c3, df, oled, log, curves):
    """User, 15 Nov: tracking was too slow for a flying drone, so try the head held still: pan fixed to the helmet
    (--fix-pan, default the helmet front), tilt held level-referenced (--fix-tilt), bearing from the curve alone.
    Inside the curve (about +-28 deg) a number; beyond it only the side, shown at the curve edge as > or <."""
    pan = a.pan_base if a.fix_pan is None else a.fix_pan
    tl = set_tilt(c3, a.fix_tilt)
    c3.cmd(f'g {pan:g}')
    c3.wait_pan(pan, tol=1)
    cal = curve_at(curves, tl)
    edge = max(abs(cal[0][0]), abs(cal[0][-1])) + 5
    brgs = []
    print(f'FIXED  pan {pan:+.1f}  tilt {tl:+.0f}  curve {cal[0][0]:+.0f}..{cal[0][-1]:+.0f}', flush=True)
    while True:
        c3.check()
        m = df.measure()
        if not m:
            continue
        s1, s2, d = m
        p = df.pan_at
        snr = max(s1, s2)
        if snr < a.thr - a.hyst:
            brgs = []
            log(mode='fixed', pan=p, tilt=tl, snr1=s1, snr2=s2, ddb=d, weak=True)
            oled.big('WEAK', f'snr {snr:.0f}')
            continue
        ang, side = df_live.angle_from(cal, d)
        if ang is None:                         # past the curve: only the side is known
            ang = edge if side == 'R' else -edge
        brg = (p + ang - a.pan_base + 180) % 360 - 180      # from the helmet front, C3 sign (+ = left)
        brgs = (brgs + [brg])[-a.brg_avg:]
        show = float(np.median(brgs))
        log(mode='fixed', pan=p, tilt=tl, snr1=s1, snr2=s2, ddb=d, angle=ang, bearing=brg, shown=show, side=side)
        print(f'FIXED  bearing {show:+6.1f} ({brg:+6.1f})  {"edge " + side if side else ""}  SNR {s1:4.1f} {s2:4.1f}',
              flush=True)
        el = elevation(tl)
        oled.lock(show, f'FIXED {"edge " + side if side else ""} snr {snr:.0f} {el}', el=el, elev=tl)


def main():
    ap = df_live.make_parser()
    ap.description = __doc__
    ap.add_argument('mode', choices=['cal', 'run', 'fixed'])
    ap.add_argument('--fix-tilt', type=float, default=10, help='fixed: tilt hold, deg (+ = up)')
    ap.add_argument('--fix-pan', type=float, default=None, help='fixed: C3 pan, deg (default --pan-base = helmet front)')
    ap.add_argument('--src-dist', type=float, default=10, help='cal: distance to the source, m')
    ap.add_argument('--src-az', type=float, default=0, help='cal: source direction from the base forward (pan 0), deg, + = right')
    ap.add_argument('--src-dh', type=float, default=0, help='cal: source height above the head, m')
    ap.add_argument('--pan-span', type=float, default=60)
    ap.add_argument('--pan-step', type=float, default=2)
    ap.add_argument('--tilt-lo', type=float, default=-10)
    ap.add_argument('--tilt-hi', type=float, default=50)
    ap.add_argument('--tilt-step', type=float, default=10)
    ap.add_argument('--cal-settle', type=float, default=0.15, help='cal: s after each move before measuring')
    ap.add_argument('--thr', type=float, default=12, help='run: SNR (stronger channel) for "source seen", dB')
    ap.add_argument('--pan-base', type=float, default=PAN_BASE, help='C3 pan of the base centre (horn offset), deg')
    ap.add_argument('--margin', type=float, default=4, help='run: search peak must beat the best far reading by this, dB')
    ap.add_argument('--excl', type=float, default=75, help='run: "far" = more than this from the search peak, deg')
    ap.add_argument('--search-tilts', type=lambda s: [float(x) for x in s.split(',')], default=[0, 20])
    ap.add_argument('--search-speed', type=float, default=30, help='deg/s')
    ap.add_argument('--hyst', type=float, default=6, help='lock: weak below thr - hyst, dB')
    ap.add_argument('--wrap-margin', type=float, default=20,
                    help='lock: swing a full turn when the source is this far past +-180 deg')
    ap.add_argument('--climb-step', type=float, default=10, help='lock: tilt hill-climb step, deg')
    ap.add_argument('--climb-db', type=float, default=1, help='lock: a tilt step is kept when it gains this, dB')
    ap.add_argument('--climb-s', type=float, default=2, help='lock: s between tilt hill-climb steps')
    ap.add_argument('--lost', type=float, default=2, help='s without a good update -> search')
    ap.add_argument('--deadband', type=float, default=8,
                    help='lock: the head stays still while the source is within this many deg (bearing from the curve)')
    ap.add_argument('--brg-avg', type=int, default=5, help='lock: shown bearing = median of this many updates')
    ap.add_argument('--side-step', type=float, default=30, help='deg per update when beyond the calibrated range')
    ap.add_argument('--jump', type=float, default=16, help='lock: re-centre on a single reading this far off, deg')
    ap.add_argument('--settle-max', type=float, default=0.7, help='lock: s at most to ignore readings after a re-centre')
    ap.set_defaults(uri='usb:1.2.5', fc=5800, tone=0.25, ms=12, gain=50, search=0.2)
    ap.add_argument('--no-imu', action='store_true', help='IMU unreliable: tilt by servo angle, pan by DF only')
    ap.add_argument('--osd', default='/dev/serial0', help='serial port of the FPV OSD module (MSP); "" = no OSD')
    ap.add_argument('--band', action='store_true',
                    help='analog FPV video instead of a CW tone: band power 0.3-5 MHz from fc vs noise at 7.5-9.5 MHz '
                         '(set --fc to the channel, e.g. 5725 for A8; needs --fs 20)')
    a = df_live.parse_args(ap)
    global NO_IMU
    NO_IMU = a.no_imu
    if a.mode in ('run', 'fixed') and not a.cal:
        ap.error(f'{a.mode} needs --cal')
    if a.band and a.fs < 20:
        ap.error('--band needs --fs 20 (the noise reference is at 7.5-9.5 MHz)')

    osd = Osd(a.osd)
    oled = Screens(Oled(), osd)
    # 15 Nov review: started with `nohup ... &` from ssh (or head_web started that way) Python ignores SIGINT, and a
    # SIGTERM / kill ended it with the last LOCK screen frozen in the goggles. Both now stop like Ctrl-C.
    def _stop(sig, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    c3 = None
    try:
        c3 = C3()
        osd.tilt = lambda: (lambda s: (s['pitch'], s['tilt_cmd']) if s.get('pitch') is not None else None)(c3.state())
        time.sleep(0.3)
        if not c3.st:
            raise SystemExit('no state frames from the C3')
        df = DF(a)
        df.get_pan = lambda: c3.pan
        if a.mode == 'cal':
            try:
                do_cal(a, c3, df, oled)
            except C3Reset as e:   # the grid so far is useless without the pan it was measured at
                print(f'calibration stopped: {e}', flush=True)
                oled.show('CAL STOPPED', str(e))
                oled.flush()
        elif a.mode == 'fixed':
            cal = load_curves(a.cal)
            log = logger('fixed', c3)
            start_head(c3, oled, 'START')
            while True:
                try:
                    fixed(a, c3, df, oled, log, cal)
                except C3Reset as e:
                    recover(c3, oled, log, str(e))
        else:
            cal = load_curves(a.cal)
            log = logger('run', c3)
            start_head(c3, oled, 'START')
            while True:
                try:
                    f = search(a, c3, df, oled, log)
                    if f:
                        lock(a, c3, df, oled, log, cal, *f)
                except C3Reset as e:
                    recover(c3, oled, log, str(e))
    except KeyboardInterrupt:
        if c3:
            c3.cmd('s')
        oled.final('STOPPED')
        oled.flush()
    except BaseException as e:      # a crash (or SystemExit) must not leave a bearing on the screen
        if not isinstance(e, SystemExit):
            traceback.print_exc()
        if c3:
            c3.cmd('s')
        oled.final('ERROR', str(e)[:21])
        oled.flush()
        raise


if __name__ == '__main__':
    main()
