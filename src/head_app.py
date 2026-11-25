#!/usr/bin/env python3
"""Helmet head on the Pi: self-calibration, search and lock on a CW source (HackRF).

Owns the Pluto, the C3 SPI link (c3.py), the OLED and the FPV OSD (MSP on /dev/serial0, same information as the OLED).
Pan + = left, as the C3 counts it (FT6335M servo, checked 14 Nov); the OLED/OSD show + = right.

    python3 src/head_app.py cal --src-dist 10 --src-dh 0      pan 0 = base forward (e0, centre by hand, e1, z), source there
    python3 src/head_app.py run --cal cal/head_curve_X.json   search, then lock; Ctrl-C stops (motors stay as they are)
    python3 src/head_app.py fixed --cal cal/head_curve_X.json --mavic --fc 5819.5   fixed helmet on a Mavic 3 (O3) video link
    python3 src/head_app.py fixed --cal cal/head_curve_20261122_1355_switch.json --switch-rx1 17 --mavic --fc 5819.5
                                                                    same, both antennas on RX1 through the RF switch
    python3 src/head_app.py cal --no-imu --switch-rx1 17 --switch-az 24 --el-ctrl 0 --fc 5819.5 --tone 0.5 --gain 56
            --tilt-lo -5 --tilt-hi 15 --tilt-step 5 --src-dist 1 --upside-down --c3-host 10.225.187.128 --osd ""
                                                                    25 Nov, 3 antennas: azimuth pair on switch 2 (GPIO24)
                                                                    behind switch 1 (GPIO17), elevation antenna on switch 1;
                                                                    helmet upside down on the table; writes the azimuth
                                                                    curve and cal/head_el_<time>.json
    python3 src/head_app.py cal --regrid cal/head_grid_X.json      rebuild the curve files from a saved grid (no hardware)
    python3 src/head_app.py fixed --cal cal/head_curve_X.json --switch-rx1 17 --switch-az 24 --el-ctrl 0
                              --el-cal cal/head_el_X.json --mavic --fc 5819.5    bearing + elevation, 3 captures per update
    python3 src/head_app.py scan --cal cal/head_curve_X.json --panel /dev/serial0   fixed helmet, frequency unknown: sweep,
                                                                    B1 = next source (radio SF, CH10), B2 in = lock (SE, CH5) (scan_lock())
    python3 src/head_app.py scan --cal cal/head_curve_X.json --panel /dev/serial0 --switch-rx1 17 --switch-az 24 --el-ctrl 0
            --gain 56                                               same, az0 / az1 through the switches on RX1 (SwitchedRx)
    python3 src/head_app.py scan --cal cal/head_curve_X.json --panel keys --sim "fpv:5806:5:+3,mav:5780:0:-2"   laptop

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
import collections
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
import c3 as c3link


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


REBOOT_DROP_MS = 2000   # C3 uptime going back by this much = a reboot; less = a stale (resent / reordered) frame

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
    """C3 link in a thread (Wi-Fi by default since 18 Nov, or SPI: one state frame per 10 ms, also while the Pluto
    captures); commands as text."""
    STALE_S = 2.0           # no state frame for this long = link lost (the C3 pauses ~0.5 s measuring the gyro)

    def __init__(self, link='udp', host=None):
        self.link = c3link.open_link(link, host)
        self.link.sync()
        self.st = None          # (seq, t_ms, pitch, yaw, pan, tilt, flags)
        self.t_st = 0
        # 15 Nov review: after a C3 reboot the pan servo is off, hold 0, pan 0, and g / j / h 2 are refused; lock went on
        # showing a bearing from pan 0 and search waited forever for the pan. The uptime (t_ms) going back = a reboot.
        self.reboots = self._seen = 0
        self.on_text = None     # called with each text line the C3 sends (replies, "IMU lost", "H: h 2 first"...)
        self.hist = collections.deque(maxlen=500)   # (Pi time, pitch, yaw) of each state frame, 5 s at 100 Hz
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        """State frames update self.st; the reply text is passed on line by line."""
        txt = ''
        for f, text in self.link.stream():
            if f is not None:
                # 22 Nov: a cal stopped on "C3 rebooted" with the uptime running on without a break: a UDP frame a
                # little older than the last one (resent or reordered) counted as a reboot. A real reboot drops the
                # uptime by seconds; a frame older by less is stale and skipped.
                stale = self.st and 0 < self.st[1] - f[1] < REBOOT_DROP_MS
                if self.st and self.st[1] - f[1] >= REBOOT_DROP_MS:
                    self.reboots += 1
                if not stale:
                    self.st, self.t_st = f, self.link.t_st
                    self.hist.append((self.t_st, f[2], f[3]))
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

    def shake(self, t0, t1):
        """IMU shake over [t0, t1]: RMS of yaw and of pitch around a straight line (a steady sweep is not shake), deg.
        18 Nov (user): the antennas shook during calibration; this puts a number on it."""
        h = np.array([x for x in list(self.hist) if t0 <= x[0] <= t1])
        if len(h) < 5:
            return None, None
        t = h[:, 0] - h[0, 0]
        rms = lambda y: float(np.sqrt(np.mean((y - np.polyval(np.polyfit(t, y, 1), t)) ** 2)))
        return round(rms(h[:, 2]), 3), round(rms(h[:, 1]), 3)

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
    Text = the OSD name element (cmd 11, max 16 chars, upper case + digits + <>^-+.:?), pointer = the crosshair element
    (cmd 85, index 2), placed at the source's position in the 90 deg camera picture in lock (height from the servo tilt, the camera
    looks CAM_UP above the helmet) and centred otherwise. Both live in the module's RAM
    only (never EEPROM_WRITE). A thread sends only what changed: at most 5 texts per second, and the crosshair walks
    one column and row every 250 ms towards its target (smooth instead of jumping)."""
    TEXT_S, CROSS_S = 0.2, 0.25
    WAIT = 0.05                         # s between passes of the sending thread (Panel: shorter, it polls buttons)
    CROSS, ROW, MID = 2, 7, 13         # crosshair element, row and centre column (PAL 30x16, crosshair 3 chars wide)
    ARROWS = (1, 7, 15, 30)             # user, 15 Nov: ON within 1 deg, then < << <<< <<<< (lock wobble: fix later)
    FOV_HALF = 45                       # camera field of view 90 deg (user, 15 Nov): +-45 deg = screen edge
    CAM_UP = 30                         # the FPV camera looks 30 deg up from the helmet (user, 15 Nov)
    DEG_ROW = 4.6                       # 90 deg wide 4:3 picture = ~74 deg tall over 16 rows
    ROW_MAX = 12                        # lowest crosshair row: just above the text (row 13)
    OK = set('ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 <>^-+.:?')    # ? (25 Nov): scan's "missed by the last sweep"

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
                self._cv.wait(self.WAIT)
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
                self._read(now)
            except Exception as e:
                print('OSD:', e, flush=True)
                time.sleep(1)

    def _read(self, now):
        self.errors += self.port.read(256).count(b'$M!')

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


class Panel(Osd):
    """The OSD plus the two scan buttons (scan mode). 25 Nov: the OSD is a SpeedyBee F405 V3 with Betaflight on the
    Pi's /dev/serial0 (MSP, 115200); its CRSF receiver brings the radio switches as RC channels. B1 = SF on CH10, a
    press = one rising edge; B2 = SE on CH5, its level: on = lock, off = search. The thread sends the text and the
    crosshair as Osd does and asks for MSP_RC (105) every RC_S. A press as in the Pi's ~/fpv_osd/osd_direction_test.py
    (Button): on above ON us, off below OFF, it counts only after RELEASE_S off (a bounce is no new press), and a
    switch already on at the start is no press. Replaces the 21 Nov line protocol (S / B lines) of a button box
    that was never built. dev 'keys' = laptop stand-in: key 1 = B1 press, key 2 = B2 in/out, the OSD is printed."""
    WAIT, RC_S, LOST_S = 0.01, 0.02, 1.5
    B1_CH, B2_CH = 9, 4                 # 0-based: CH10 (SF), CH5 (SE)
    ON, OFF, RELEASE_S = 1700, 1300, 0.1

    def __init__(self, dev):
        self.keys = dev == 'keys'
        if self.keys:
            import sys
            self.port = sys.stdin
            if sys.stdin.isatty():      # single keys without Enter; restored at exit
                import atexit, termios, tty
                old = termios.tcgetattr(sys.stdin)
                tty.setcbreak(sys.stdin)
                atexit.register(termios.tcsetattr, sys.stdin, termios.TCSADRAIN, old)
        else:
            import serial
            self.port = serial.Serial(dev, 115200, timeout=0)     # no panel = no buttons: fail, not run without
        self.text, self.col, self.row = 'START', self.MID, self.ROW
        self.snap, self.tilt, self.errors = False, lambda: None, 0
        self.n1, self.b2, self._warned, self._n1_used = 0, 0, False, 0
        self.seen = time.monotonic()                   # LOST_S grace for the first reply
        self._down, self._off_since, self._buf, self._t_rc, self._eof = None, None, b'', 0.0, False
        self._shown = ['', (self.MID, self.ROW)]       # keys: what the OSD would show
        self._cv = threading.Condition()
        threading.Thread(target=self._loop, daemon=True).start()

    def buttons(self):
        """(B1 presses since the last call, B2 state, link ok). Link lost: the last B2 state is kept."""
        with self._cv:
            n1, b2, seen = self.n1, self.b2, self.seen
        new, self._n1_used = n1 - self._n1_used, n1
        ok = self.keys or time.monotonic() - seen < self.LOST_S
        if ok == self._warned:
            print('panel: link ' + ('back' if ok else 'lost (keeping the last B2)'), flush=True)
            self._warned = not ok
        return new, b2, ok

    def _rc(self, rc, now):
        """One MSP_RC reply (channel values, us): B1 press edges, B2 level."""
        if len(rc) <= max(self.B1_CH, self.B2_CH):
            return
        v1, v2 = rc[self.B1_CH], rc[self.B2_CH]
        with self._cv:
            self.seen = now
            self.b2 = 1 if v2 > self.ON else 0 if v2 < self.OFF else self.b2
            if self._down is None:                      # first reading: on now = held at the start, no press
                self._down = v1 > self.ON
            elif v1 > self.ON:
                self.n1 += not self._down               # off long enough before: a new press
                self._down, self._off_since = True, None
            else:
                if v1 < self.OFF and self._off_since is None:
                    self._off_since = now
                if self._off_since is not None and now - self._off_since >= self.RELEASE_S:
                    self._down = False

    def _feed(self, data, now):
        """Split the bytes from the flight controller into MSP v1 replies ($M> ok, $M! error)."""
        self._buf += data
        while True:
            i = self._buf.find(b'$M')
            if i < 0:
                self._buf = self._buf[-1:]              # keep a possible '$'
                return
            self._buf = self._buf[i:]
            if len(self._buf) < 6:
                return
            kind, size, cmd = self._buf[2:3], self._buf[3], self._buf[4]
            if kind not in (b'>', b'!'):
                self._buf = self._buf[2:]
                continue
            if len(self._buf) < 6 + size:
                return
            payload, crc = self._buf[5:5 + size], self._buf[5 + size]
            self._buf = self._buf[6 + size:]
            check = size ^ cmd
            for b in payload:
                check ^= b
            if kind == b'!' or check != crc:
                self.errors += 1
            elif cmd == 105:
                self._rc([payload[k] | payload[k + 1] << 8 for k in range(0, size - 1, 2)], now)

    def _read(self, now):
        if not self.keys:
            if now - self._t_rc >= self.RC_S:
                self.port.write(self._frame(105, b''))
                self._t_rc = now
            self._feed(self.port.read(512), now)
            return
        import select
        while not self._eof and select.select([self.port], [], [], 0)[0]:
            k = os.read(self.port.fileno(), 1).decode('ascii', 'replace')   # unbuffered: select sees it
            if not k:                   # stdin closed (piped test input): no more keys
                self._eof = True
                return
            with self._cv:
                if k == '1':
                    self.n1 += 1
                elif k == '2':
                    self.b2 ^= 1
            if k in '12':
                print(f'[keys] B1 {self.n1}  B2 {self.b2}', flush=True)

    def _send_text(self, t):
        if not self.keys:
            return super()._send_text(t)
        self._shown[0] = t
        print(f'[osd] {t:<16} | {self._shown[1][0]:2d} {self._shown[1][1]:2d}', flush=True)

    def _send_cross(self, col, row):
        if not self.keys:
            return super()._send_cross(col, row)
        self._shown[1] = (col, row)
        print(f'[osd] {self._shown[0]:<16} | {col:2d} {row:2d}', flush=True)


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
        self.t_at = None                          # Pi time right after the last capture
        self.t_first = None                       # measure_ants: Pi time right after its first capture
        self.extra = {}                           # mode extras of the last measure() (--mavic: contrast, cfo_hz)
        self.cap = None                           # --fast-cap: df_live.FastCapture, opened on the first grab()


    # --band (analog FPV video) and --mavic (DJI O3, cyclic prefix): df_live.measure_band / measure_cp.
    def measure_band(self, x1, x2):
        r = df_live.measure_band(x1, x2, self.fs)
        return r['snr1'], r['snr2'], r['ddb']

    def measure_cp(self, x1, x2):
        r = df_live.measure_cp(x1, x2, self.fs)
        self.extra = dict(contrast=round(r['contrast'], 2), cfo_hz=round(r['cfo_hz']), p1=round(r['p1'], 2))
        return r['snr1'], r['snr2'], r['ddb']

    def grab(self):
        """(x1, x2) of one capture, or None if the Pluto didn't answer. --fast-cap: from the open buffer, samples taken
        after the call (the stale blocks are thrown away)."""
        try:
            if self.a.fast_cap:
                if self.cap is None:
                    self.cap = df_live.FastCapture(self.a.uri, self.n, self.a.kbufs,
                                                   rx1_only=getattr(self.a, 'switch_rx1', None) is not None)
                x = self.cap.read()
            else:
                x = df_live.capture(self.a, self.n)
        except Exception:
            self.cap = None                       # reopen next time
            return None
        # 15 Nov review: iio_readdev takes the samples at the end of its run (process start-up first), so the pan
        # right after it returns is the pan of the samples, not the pan before measure() or after the ~0.3 s of maths.
        self.pan_at = self.get_pan() if self.get_pan else None
        self.t_at = time.time()
        return x

    def measure(self, x=None):
        """(snr1, snr2, dDB) in dB, or None if the Pluto didn't answer. Mode extras (--mavic: contrast) in self.extra.
        x: samples from grab() (default: capture now)."""
        self.extra = {}
        if x is None:
            x = self.grab()
        if x is None:
            return None
        x1, x2 = x
        if x2 is None and (self.a.band or self.a.mavic):     # --fast-cap RX1 only: those maths want two channels
            x2 = x1
        if self.a.band:
            return self.measure_band(x1, x2)
        if self.a.mavic:
            return self.measure_cp(x1, x2)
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
    # 25 Nov, boot service: the Pi has no clock battery; a boot without Wi-Fi starts at the last NTP time, so two boots
    # can give the same minute: a new name (_2, _3...) instead of overwriting the earlier log
    base = f'logs/head_{name}_{stamp()}'
    path, k = f'{base}.jsonl', 1
    while os.path.exists(path):
        k += 1
        path = f'{base}_{k}.jsonl'
    f = open(path, 'x')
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


# Pan speed / acceleration on the C3 (v, a): firmware defaults, and the gentle ones for moves between cal rows
C3_V, C3_A = 180, 1000
MOVE_V, MOVE_A = 30, 60
SHAKE_WIN = 0.4     # s of IMU frames before each capture for the shake number


STILL_WIN = 0.2     # s of IMU frames before a capture that must be still (2 periods of the 7-10 Hz servo ring)


def measure_still(a, c3, df, sw, levels, tl, t_arr):
    """18 Nov: a 2 deg pan step overshoots ~60 % and rings at 7-10 Hz; still (< 0.01 deg) 0.7-0.95 s after the command.
    The Pluto measurement takes ~0.45 s, mostly iio_readdev start-up, the 12 ms capture at its end. So start it --lead s
    after arriving, while the head still settles, check the IMU at the capture and measure again if it shook, until
    --cal-settle s after arriving. Returns (readings, tries)."""
    time.sleep(a.lead)
    tries = 0
    while True:
        tries += 1
        res = cal_measure(a, c3, df, sw, levels, tl, win=STILL_WIN)
        # yaw only: pitch is the C3's complementary filter (accelerometer blended over ~0.5 s), a pan step's sideways
        # jolt shifts it and it creeps back: 0.008 deg ~1 s after a step, 0.002 after 3 s, yaw 0.001-0.002 meanwhile
        ok = res and all(pt['shake_yaw'] is not None and pt['shake_yaw'] < a.still for _, pt in res)
        if ok or time.time() - t_arr > a.cal_settle:
            return res, tries


def cal_measure(a, c3, df, sw, levels, tl, win=None):
    """One reading per switch level at the current pan: [(level, point)] with the pan at capture and the IMU shake.
    sw = Antennas (--switch-rx1): one point per call (levels = (None,)), all antennas, ddb = az0 - az1, the shake over
    all the captures."""
    out = []
    for lv in levels:
        if isinstance(sw, Antennas):
            m = measure_ants(df, sw, a.mavic)
        else:
            if sw:
                sw.set(lv)
            m = df.measure()
            df.t_first = df.t_at
        if not m:
            continue
        s1, s2, d = m
        shy, shp = c3.shake(df.t_first - (win or SHAKE_WIN), df.t_at)
        pitch = TILT_SIGN * c3.st[2] if c3.st else None
        out.append((lv, dict(tilt=float(tl), pan=float(df.pan_at), pitch=pitch, snr1=s1, snr2=s2, ddb=d,
                             shake_yaw=shy, shake_pitch=shp, **df.extra)))
    return out


def bin_row(raw, pans, step):
    """Sweep readings of one row averaged into pan bins of width step around each grid pan (empty bins left out)."""
    out = []
    for c in pans:
        b = [r for r in raw if abs(r['pan'] - c) <= step / 2]
        if not b:
            continue
        mean = lambda k: float(np.mean([r[k] for r in b if r[k] is not None])) if any(r[k] is not None for r in b) else None
        out.append(dict(tilt=b[0]['tilt'], pan=float(c), pitch=mean('pitch'), snr1=mean('snr1'), snr2=mean('snr2'),
                        ddb=mean('ddb'), n=len(b), shake_yaw=mean('shake_yaw'), shake_pitch=mean('shake_pitch')))
    return out


def do_cal(a, c3, df, oled):
    """18 Nov (user): the antennas shook in the step-and-stop calibration. Default now: each tilt row is swept at a slow
    constant --sweep-speed out and back (servo lag and backlash cancel), measuring on the move at the pan of each
    capture; readings are averaged into --pan-step bins, so the grid and curve files keep their format.
    Default (--sweep-speed 0): steps, each followed by a wait until the IMU says still (--still, at most --cal-settle), then
    the measurement: on the bench it shook 75x less than the sweep. Every reading logs the IMU shake (deg RMS)."""
    log = logger('cal', c3)
    start_head(c3, oled, 'CALIBRATE')
    tilts = np.arange(max(a.tilt_lo, -TILT_DOWN), a.tilt_hi + 0.1, a.tilt_step)
    pans = a.src_az + np.arange(-a.pan_span, a.pan_span + 0.1, a.pan_step)
    # --switch-gpio: RF switch in front of RX2; every point is measured at CTRL 0 and at CTRL 1 (one grid each).
    # --switch-rx1 (25 Nov): the switches in front of RX1 (Antennas), one grid with ddb = az0 - az1 (+ d_el)
    if a.switch_rx1 is not None:
        sw, levels = Antennas(a), (None,)
    else:
        sw = df_live.RfSwitch(a.switch_gpio, '0') if a.switch_gpio is not None else None
        levels = (0, 1) if sw else (None,)
    pts = {lv: [] for lv in levels}
    shakes = []
    t0 = time.time()

    def show(lv, pt, done):
        print(('' if lv is None else f'sw {lv}  ') +
              f'tilt {pt["tilt"]:+5.0f} pan {pt["pan"]:+6.1f}  snr {pt["snr1"]:5.1f} {pt["snr2"]:5.1f}  '
              f'dDB {pt["ddb"]:+6.2f}' + (f'  el {pt["snr_el"]:5.1f} dEl {pt["d_el"]:+6.2f}' if 'd_el' in pt else '')
              + f'  shake yaw {pt["shake_yaw"]} pitch {pt["shake_pitch"]}', flush=True)
        oled.show('CALIBRATE' + ('' if lv is None else f' sw{lv}'), f'tilt {pt["tilt"]:+.0f} pan {pt["pan"]:+.0f}',
                  f'SNR {pt["snr1"]:.0f} {pt["snr2"]:.0f}', f'dDB {pt["ddb"]:+.1f}', f'{done} {time.time() - t0:.0f}s')

    try:
        for i, tl in enumerate(tilts):
            set_tilt(c3, tl, wait=0.8)
            row = pans if i % 2 == 0 else pans[::-1]        # serpentine
            if a.sweep_speed > 0:
                c3.cmd(f'v {MOVE_V}')
                c3.cmd(f'a {MOVE_A}')
                c3.cmd(f'g {row[0]:g}')
                c3.wait_pan(row[0], timeout=2 * 360 / MOVE_V)
                time.sleep(1.0)                             # ring out, tilt hold settles
                c3.cmd(f'v {a.sweep_speed:g}')
                c3.cmd(f'a {a.sweep_acc:g}')
                raw = {lv: [] for lv in levels}
                for leg, end in enumerate((row[-1], row[0])):   # out and back
                    c3.cmd(f'g {end:g}')
                    t_end = time.time() + abs(row[-1] - row[0]) / a.sweep_speed * 1.5 + 5
                    time.sleep(0.2)
                    while abs(c3.pan - end) > 0.3 and time.time() < t_end:
                        c3.check()
                        for lv, pt in cal_measure(a, c3, df, sw, levels, tl):
                            raw[lv].append(dict(pt, leg=leg))
                            shakes.append((tl, pt['shake_yaw'], pt['shake_pitch']))
                            log(**pt, leg=leg, raw=True, **({'sw': lv} if sw else {}))
                            show(lv, pt, f'row {i + 1}/{len(tilts)} leg {leg + 1}')
                for lv in levels:
                    b = bin_row(raw[lv], pans, a.pan_step)
                    pts[lv] += b
                    for pt in b:
                        log(**pt, **({'sw': lv} if sw else {}))
                c3.cmd(f'v {MOVE_V}')
                c3.cmd(f'a {MOVE_A}')
            else:
                c3.cmd(f'v {a.step_v:g}')
                c3.cmd(f'a {a.step_a:g}')
                for p in row:
                    c3.cmd(f'g {p:g}')
                    c3.wait_pan(p)
                    t_arr = time.time()
                    if a.still > 0:
                        res, tries = measure_still(a, c3, df, sw, levels, tl, t_arr)
                    else:
                        time.sleep(a.cal_settle)
                        res, tries = cal_measure(a, c3, df, sw, levels, tl), 1
                    for lv, pt in res:
                        pt['pan'] = float(p)
                        pt['wait'] = round(time.time() - t_arr, 2)
                        pt['tries'] = tries
                        pts[lv].append(pt)
                        shakes.append((tl, pt['shake_yaw'], pt['shake_pitch']))
                        log(**pt, **({'sw': lv} if sw else {}))
                        show(lv, pt, f'{len(pts[lv])}/{len(tilts) * len(pans)}')
    finally:
        if sw:
            sw.close()
        c3.cmd('g 0')
        set_tilt(c3, 0)
        c3.wait_pan(0, timeout=2 * 360 / MOVE_V)
        c3.cmd(f'v {C3_V}')
        c3.cmd(f'a {C3_A}')
    print('\nIMU shake per tilt row, deg RMS (median / 90 %):', flush=True)
    for tl in tilts:
        sy = [x[1] for x in shakes if x[0] == tl and x[1] is not None]
        sp = [x[2] for x in shakes if x[0] == tl and x[2] is not None]
        if sy:
            print(f'  tilt {tl:+4.0f}  yaw {np.median(sy):.3f} / {np.percentile(sy, 90):.3f}   '
                  f'pitch {np.median(sp):.3f} / {np.percentile(sp, 90):.3f}   ({len(sy)} readings)', flush=True)
    ts = stamp()
    for lv in levels:
        save_cal(a, tilts, pts[lv], ts if lv is None else f'{ts}_sw{lv}', t0, oled)
    if isinstance(sw, Antennas) and sw.sw2:
        save_el_cal(a, pts[None], ts)


def save_el_cal(a, pts, ts):
    """25 Nov: elevation curve, cal/head_el_<ts>.json in the df_live --cal format: angle_deg = source elevation above the
    helmet front (source elevation - table pitch from the IMU, the tilt command without it), delta_db = d_el (elevation
    antenna minus the azimuth pair mean). One point per tilt row: medians over the pans within --el-az of the source."""
    elev = math.degrees(math.atan2(a.src_dh, a.src_dist))
    rows = {}
    for p in pts:
        if p.get('d_el') is not None and abs(a.src_az - p['pan']) <= a.el_az:
            e = elev - (p['tilt'] if p['pitch'] is None else p['pitch'])
            rows.setdefault(p['tilt'], []).append((-e if a.upside_down else e, p['d_el']))   # upside down: helmet up = down
    if len(rows) < 2:
        print(f'\nno elevation curve: needs 2+ tilt rows with points within {a.el_az:g} deg of the source', flush=True)
        return
    row = sorted((float(np.median([x for x, _ in r])), float(np.median([y for _, y in r]))) for r in rows.values())
    path = f'cal/head_el_{ts}.json'
    Path(path).write_text(json.dumps(dict(angle_deg=[x for x, _ in row], delta_db=[y for _, y in row], src_elev=elev,
                                          el_az=a.el_az, grid=f'cal/head_grid_{ts}.json',
                                          ddb_def='d_el: elevation antenna level minus the az0/az1 mean (RX1, dB)')))
    print('\nelevation rows (source above the helmet front, dEl): '
          + ', '.join(f'{x:+.0f} {y:+.1f}' for x, y in row), flush=True)
    try:
        c = df_live.load_cal(path)
        print(f'saved {path}: monotonic {c[0][0]:+.0f}..{c[0][-1]:+.0f} deg, dEl {c[1][0]:+.1f}..{c[1][-1]:+.1f}', flush=True)
    except SystemExit as e:
        print(f'saved {path}: {e}', flush=True)


def row_keys(pts, flip, elev, measured=True):
    """{tilt row (the command it was measured at): key}. The key is the boresight elevation the row stands for, with
    the source at elev: an upright row's table pitch. 25 Nov: rows are keyed by the MEASURED table pitch (median over the
    row) when the points have it: with the helmet on the table the platform sat 3-10 deg off the command (weight +
    linkage play), so row 0 was really -10 deg. measured=False (grids from before 25 Nov): the command, as before.
    Upside down (flip): the source looks (pitch - elev) above the helmet front, like an upright helmet at 2 elev - pitch."""
    out = {}
    for tl in sorted({p['tilt'] for p in pts}):
        ps = [p['pitch'] for p in pts if p['tilt'] == tl and p.get('pitch') is not None]
        x = float(np.median(ps)) if measured and ps else float(tl)
        out[tl] = 2 * elev - x if flip else x
    return out


def row_curve(pts, tl, src_az, flip):
    """Monotonic curve of one row, or None if it has none or covers less than -10..+10 (at +40/+50 it was ~10 wide)."""
    ang, dd, _ = grid_row(pts, tl, src_az, flip)
    try:
        c = df_live.monotonic(ang, dd, f'tilt {tl:+.0f}')
    except SystemExit:
        return None
    return c if c[0].min() <= -10 and c[0].max() >= 10 else None


def save_cal(a, tilts, pts, ts, t0, oled):
    """Write cal/head_grid_<ts>.json (all points) and cal/head_curve_<ts>.json (the usable row whose measured pitch is
    nearest the source elevation, i.e. boresight on the source)."""
    elev = math.degrees(math.atan2(a.src_dh, a.src_dist))
    flip = a.upside_down
    keys = row_keys(pts, flip, elev)
    Path('cal').mkdir(exist_ok=True)
    Path(f'cal/head_grid_{ts}.json').write_text(json.dumps(dict(
        src_az=a.src_az, src_dist=a.src_dist, src_dh=a.src_dh, src_elev=elev, fc=a.fc, tone=a.tone, gain=a.gain,
        upside_down=flip, row_by='pitch', row_keys={str(k): round(v, 2) for k, v in keys.items()}, points=pts)))
    if not keys:                                 # 18 Nov: the Pluto dropped off USB, no readings
        print('\nno readings: grid saved, no curve', flush=True)
        return
    print('\nrows (servo command -> key = boresight elevation from the measured pitch): '
          + ', '.join(f'{tl:+.0f} -> {k:+.1f}' for tl, k in keys.items()), flush=True)
    # source angle from boresight = src_az - pan (upside down: pan - src_az)
    usable = [tl for tl in keys if row_curve(pts, tl, a.src_az, flip) is not None]
    tl = min(usable or list(keys), key=lambda x: abs(keys[x] - elev))
    ang, dd, snr = grid_row(pts, tl, a.src_az, flip)
    curve = f'cal/head_curve_{ts}.json'
    Path(curve).write_text(json.dumps(dict(angle_deg=ang, delta_db=dd.tolist(), tilt=round(keys[tl], 2), row=float(tl),
                                           src_elev=elev, peak_snr=max(snr), grid=f'cal/head_grid_{ts}.json')))
    try:
        c = df_live.load_cal(curve)
    except SystemExit as e:  # no monotonic stretch (e.g. a dead switch port): the grid is still worth keeping
        print(f'\nsaved {curve}: {e}', flush=True)
        return
    print(f'\nsaved {curve}: row {tl:+.0f} = boresight {keys[tl]:+.1f} (source elevation {elev:+.1f}), '
          f'monotonic {c[0][0]:+.0f}..{c[0][-1]:+.0f} deg, dDB {c[1][0]:+.1f}..{c[1][-1]:+.1f}, peak SNR {max(snr):.1f} dB, '
          f'{time.time() - t0:.0f} s' + ('' if tl in usable else '  (NO row covers -10..+10: nearest taken)'))
    oled.show('CAL DONE', f'{c[0][0]:+.0f}..{c[0][-1]:+.0f} deg', f'peak SNR {max(snr):.0f}')


def regrid(a, oled):
    """cal --regrid GRID: rebuild the curve (and elevation) files from a saved grid, no hardware. Source, tone and
    upside-down come from the grid; new files get a new time stamp, the old ones stay."""
    g = json.loads(Path(a.regrid).read_text())
    for k in ('src_az', 'src_dist', 'src_dh', 'fc', 'tone', 'gain'):
        setattr(a, k, g[k])
    a.upside_down = bool(g.get('upside_down'))
    pts = g['points']
    ts = stamp()
    print(f'regrid {a.regrid}: {len(pts)} points, upside down {a.upside_down}', flush=True)
    save_cal(a, sorted({p['tilt'] for p in pts}), pts, ts, time.time(), oled)
    if any(p.get('d_el') is not None for p in pts):
        save_el_cal(a, pts, ts)


def grid_row(pts, tl, src_az, flip=False):
    """One tilt row of a cal grid: (source angle from boresight = src_az - pan, dDB 3-point smoothed, SNR).
    flip (25 Nov, helmet upside down on the table): its left and right are swapped, so the angle is pan - src_az."""
    s = -1 if flip else 1
    row = sorted((p for p in pts if p['tilt'] == tl), key=lambda p: s * (src_az - p['pan']))
    ang = [s * (src_az - p['pan']) for p in row]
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
    flip = bool(g.get('upside_down'))    # 25 Nov: grid taken with the helmet upside down; table nose up = helmet looks down
    keys = row_keys(g['points'], flip, g.get('src_elev', 0), g.get('row_by') == 'pitch')   # older grids: by command
    out = {}
    for tl, k in keys.items():
        c = row_curve(g['points'], tl, g['src_az'], flip)
        if c is not None:
            out[k] = c
    print('curves per tilt: ' + ', '.join(f'{t:+.0f} ({v[0][0]:+.0f}..{v[0][-1]:+.0f})' for t, v in sorted(out.items())),
          flush=True)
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


class Antennas:
    """HMC849A RF switches in front of RX1 (RX2 input dead since 22 Nov), CTRL on Pi GPIOs, EN grounded.
    22 Nov: one switch (--switch-rx1) with the azimuth pair on it: az0 = CTRL 0, az1 = CTRL 1.
    25 Nov: two, cascaded (--switch-az as well): SW1 (--switch-rx1, GPIO17) takes the elevation antenna (mounted
    20 deg up) at CTRL --el-ctrl, SW2 at the other level; SW2 (--switch-az, GPIO24) takes az0 (CTRL 0) or az1 (CTRL 1)."""

    def __init__(self, a):
        self.sw1 = df_live.RfSwitch(a.switch_rx1, '0')
        self.sw2 = df_live.RfSwitch(a.switch_az, '0') if a.switch_az is not None else None
        self.el_ctrl = a.el_ctrl
        self.names = ('az0', 'az1', 'el') if self.sw2 else ('az0', 'az1')

    def select(self, name):
        if self.sw2 is None:
            self.sw1.set(int(name[2]))
        elif name == 'el':
            self.sw1.set(self.el_ctrl)
        else:
            self.sw1.set(1 - self.el_ctrl)
            self.sw2.set(int(name[2]))

    def close(self):
        for s in (self.sw1, self.sw2):
            if s:
                s.close()


SUFFIX = {'az0': '0', 'az1': '1', 'el': 'el'}   # log keys of each antenna's extras (snr_0, p1_el...)


def measure_ants(df, ants, mavic, names=None):
    """22 Nov (RX2 input dead): the antennas on RX1 through the switches (Antennas). One update = one capture per
    antenna, az0 and az1 back to back; dDB = RX1 level at az0 minus at az1, as in cal/head_curve_*_switch.json. Level:
    tone / band SNR over the noise (same path, same noise each time), --mavic the CP correlation level p1 (its snr
    reads low non-linearly). 25 Nov, elevation antenna: d_el = its level minus the mean of the az0 and az1 levels in dB
    (for beams of the same width the azimuth dependence cancels to first order; the cal checks it).
    Returns (snr az0, snr az1, dDB) like DF.measure(), or None. df.extra: every capture's extras with suffix _0 / _1 /
    _el, contrast = the highest one (seen in any is seen), with the elevation antenna also snr_el and d_el.
    df.t_first = time of the first capture (df.t_at stays the last one). names: these antennas only (default all;
    fixed --el-every leaves the elevation antenna out of some updates: then no snr_el / d_el)."""
    # 23 Nov: all captures first, then the maths, so the antennas are sampled as close in time as the capture
    # allows (head turns and source power changes between them go straight into dDB). --fast-cap: ~40 ms apart.
    names = names or ants.names
    xs = []
    for name in names:
        ants.select(name)
        x = df.grab()
        if x is None:
            return None
        if not xs:
            df.t_first = df.t_at
        xs.append(x)
    snr, lvl, ext = {}, {}, {}
    for name, x in zip(names, xs):
        m = df.measure(x)
        if not m:
            return None
        snr[name] = m[0]
        lvl[name] = df.extra['p1'] if mavic else m[0]
        ext.update({f'{k}_{SUFFIX[name]}': v for k, v in df.extra.items()})
    df.extra = ext
    if mavic:
        df.extra['contrast'] = max(ext[f'contrast_{SUFFIX[n]}'] for n in names)
    if 'el' in lvl:
        df.extra['snr_el'] = round(snr['el'], 2)
        df.extra['d_el'] = round(lvl['el'] - (lvl['az0'] + lvl['az1']) / 2, 2)
    return snr['az0'], snr['az1'], lvl['az0'] - lvl['az1']


def fixed(a, df, oled, log, curves):
    """User, 18 Nov: fixed antennas on the helmet, no motors and no C3 (turning the head is faster than the pan motor).
    The antennas sit at the mount elevation --fix-tilt; the bearing from the helmet front is the curve angle alone.
    Inside the curve (about +-28 deg) a number; beyond it only the side, shown at the curve edge as > or <."""
    tl = a.fix_tilt
    cal = curve_at(curves, tl)
    edge = max(abs(cal[0][0]), abs(cal[0][-1])) + 5
    brgs, els = [], []
    last_el = None                              # --el-every: the last elevation, shown on the updates without it
    n_upd = 0
    ants = Antennas(a) if a.switch_rx1 is not None else None
    el_cal = df_live.load_cal(a.el_cal) if a.el_cal else None
    print(f'FIXED  tilt {tl:+.0f}  curve {cal[0][0]:+.0f}..{cal[0][-1]:+.0f}'
          + (f'  switch on RX1, CTRL GPIO{a.switch_rx1}' if ants else '')
          + (f', azimuth pair on GPIO{a.switch_az}, elevation antenna at CTRL {a.el_ctrl}'
             + (f', elevation curve {el_cal[0][0]:+.0f}..{el_cal[0][-1]:+.0f}' if el_cal else ', no --el-cal: dEl in dB only')
             if ants and ants.sw2 else ''), flush=True)
    while True:
        # --el-every N (user, 25 Nov: 2): the elevation antenna on every Nth update only, az0 + az1 on the others
        names = None if not ants or not ants.sw2 or n_upd % a.el_every == 0 else ('az0', 'az1')
        n_upd += 1
        m = measure_ants(df, ants, a.mavic, names) if ants else df.measure()
        if not m:
            continue
        s1, s2, d = m
        snr = max(s1, s2, df.extra.get('snr_el', s1))
        # --mavic: the CP SNR reads low, so "seen" is the bump contrast instead (noise: 99 % below 4.6)
        weak = df.extra['contrast'] < a.cp_thr if a.mavic else snr < a.thr - a.hyst
        q = f"c {df.extra['contrast']:.0f}" if a.mavic else f'snr {snr:.0f}'
        if weak:
            brgs, els = [], []
            log(mode='fixed', tilt=tl, snr1=s1, snr2=s2, ddb=d, weak=True, **df.extra)
            print(f'FIXED           WEAK   {q}', flush=True)       # no OLED any more (25 Nov): the web page reads this
            oled.big('WEAK', q)
            continue
        ang, side = df_live.angle_from(cal, d)
        if ang is None:                         # past the curve: only the side is known
            ang = edge if side == 'R' else -edge
        brg = ang                               # from the helmet front, C3 sign (+ = left), as the logs always had it
        brgs = (brgs + [brg])[-a.brg_avg:]
        show = float(np.median(brgs))
        # Elevation: from the elevation antenna (25 Nov) through --el-cal, above (+) / below the helmet front; past
        # the curve the edge value with > / <. Without the antenna, the mount tilt as before.
        el, elev, el_txt, el_deg = elevation(tl), tl, None, None
        if 'd_el' in df.extra:
            if el_cal:
                e, eside = df_live.angle_from(el_cal, df.extra['d_el'])
                if e is None:
                    e = float(el_cal[0][-1] if eside == 'R' else el_cal[0][0])
                els = (els + [e])[-a.brg_avg:]
                el_deg = elev = float(np.median(els))
                el = elevation(elev)
                el_txt = f'E{">" if eside == "R" else "<" if eside else ""}{elev:+.0f}'
            else:
                el, el_txt = '', f'DE{df.extra["d_el"]:+.0f}'
            last_el = el, elev, el_txt, el_deg
        elif last_el and ants and ants.sw2:
            el, elev, el_txt, el_deg = last_el
        log(mode='fixed', tilt=tl, snr1=s1, snr2=s2, ddb=d, angle=ang, bearing=brg, shown=show, side=side,
            el_deg=el_deg, **df.extra)
        # 25 Nov: the side in words for the worn check; side set = past the curve, so "or more"
        word = 'AHEAD' if abs(show) < 3 else f'{abs(show):.0f} {"LEFT" if show > 0 else "RIGHT"}' + (' or more' if side else '')
        # user, 25 Nov: up / straight / down as an approximate check, the elevation cal is to be redone later
        if el_deg is not None:
            word += ' / ' + ('UP' if el_deg > 5 else 'DOWN' if el_deg < -5 else 'STRAIGHT')
        print(f'FIXED  {word:>13}   bearing {show:+6.1f} ({brg:+6.1f}, + = left)  SNR {s1:4.1f} {s2:4.1f}'
              + (f"  el {df.extra['snr_el']:4.1f}  dEl {df.extra['d_el']:+5.1f}" if 'd_el' in df.extra else '')
              + (f'  elevation {el_deg:+5.1f}' if el_deg is not None else '')
              + (f"  contrast {df.extra['contrast']:.1f}" if a.mavic else ''), flush=True)
        oled.lock(show, f'FIXED {"edge " + side if side else ""} {q} {el_txt or el}', el=el, elev=elev)


class Line:
    """The one OSD line (and the OLED) for scan mode: posts only changes; a flash (LOCK.., ONLY 1, NOTHING TO LOCK) stays up for
    its time and the normal lines wait behind it."""

    def __init__(self, oled):
        self.oled, self.last, self.until = oled, None, 0.0

    def _out(self, what):
        if what != self.last:
            self.last = what
            if what[0] == 'show':
                self.oled.show(what[1])
            else:
                self.oled.lock(what[1], what[2], el=what[3])

    def flash(self, text, s=1.0):
        self.until = time.monotonic() + s
        self._out(('show', text))

    def show(self, text):
        if time.monotonic() >= self.until:
            self._out(('show', text))

    def lock(self, brg, small, el):
        if time.monotonic() >= self.until:
            self._out(('lock', round(brg), small, el))


class SwitchedRx:
    """scan with --switch-rx1 (user, 25 Nov; RX2 dead): every capture of the sweep, its dwells and the lock is two
    captures on RX1, az0 then az1 through the switches, handed on as the two channels (x1 = az0, x2 = az1). So the
    sweep floor, band_scan.find and the lock compare az0 with az1, as the cal curve does. apart: the two were not
    captured together (band_scan.cp measures the Mavic CP of each on its own). one(): a single antenna, for the
    lock (az0, az1 and the elevation antenna one at a time).
    --sim: no GPIOs; the sim's channel i stands for antenna i (a fresh capture for each, as on the Pluto)."""
    apart = True

    def __init__(self, rx, ants):
        self.rx, self.ants = rx, ants

    def get(self, fc):
        return self.one(fc, 'az0'), self.one(fc, 'az1')

    def one(self, fc, name):
        """One capture on antenna name (az0 / az1 / el; scan's lock takes them one at a time). --sim: a fresh sim
        capture, its channel 1 for az1, channel 0 for az0 and el."""
        if self.ants:
            self.ants.select(name)
        return self.rx.get(fc)[int(not self.ants and name == 'az1')]

    def check(self):
        self.rx.check()


def peak(x):
    """The level all but 1 in 10 000 samples of x stay under, as a fraction of the Pluto's full scale (|I|, |Q| <= 1,
    where the 12-bit ADC clips)."""
    m = np.maximum(np.abs(x.real), np.abs(x.imag))
    k = len(m) - max(1, len(m) // 10000)
    return float(np.partition(m, k)[k])


class AutoGain:
    """scan's receiver with auto gain (user, 25 Nov: drop the gain when a signal gets too strong). It notes the peak of
    every capture through it (sweep steps, dwells, lock, elevation antenna); adjust(), after a sweep or a lock update,
    sets the gain for the next ones: STEP dB down when a capture reached DROP_AT of full scale, STEP up (to --gain at
    most) when none came within STEP + 4 dB of DROP_AT, so the step up does not drop again at once. The gain changes
    only between updates, so the az0 / az1 captures of one dDB always share it. 25 Nov room data (Pi, gain 56,
    captures/false_fpv_2026-11-25): empty band -38 dBFS, the A8 FPV a few metres away peaks at 0.70 (3 dB from
    clipping), bursts near the Mavic at 0.95."""
    STEP, DROP_AT = 10, 0.5
    RAISE_BELOW = DROP_AT / 10 ** ((STEP + 4) / 20)

    def __init__(self, rx, base, top, bottom):
        self.rx, self.base, self.top, self.bottom = rx, base, top, bottom
        self.gain, self.peak = top, 0.0
        base.set_gain(top)

    def __getattr__(self, k):                   # apart, ...
        return getattr(self.rx, k)

    def _see(self, xs):
        for x in xs:
            self.peak = max(self.peak, peak(x))
        return xs

    def get(self, fc):
        return self._see(self.rx.get(fc))

    def one(self, fc, name):
        return self._see([self.rx.one(fc, name)])[0]

    def check(self):
        self.rx.check()

    def adjust(self):
        """-> dict(gain = the one the captures since the last call had, peak = their highest, new = the next gain)."""
        p, self.peak = self.peak, 0.0
        g = self.gain - self.STEP if p >= self.DROP_AT else self.gain + self.STEP if p < self.RAISE_BELOW else self.gain
        g = max(self.bottom, min(self.top, g))
        r = dict(gain=self.gain, peak=round(p, 3), new=g)
        if g != self.gain:
            self.base.set_gain(g)
            self.gain = g
        return r


def start_imu(a):
    """--imu (user, 26 Nov: log the helmet IMU in the lock): the BMI160 on the Pi (imu_pi.PiImu, mount --imu-mount),
    started in a thread so the scan never waits for it. Its gyro calibration needs the helmet still for 2 s; it is
    retried every 10 s until it gets that. -> a dict that holds 'imu' once it runs."""
    held = {}

    def run():
        imu = None
        while True:
            try:
                if imu is None:
                    from imu_pi import PiImu
                    imu = PiImu(mount=a.imu_mount)
                print('IMU: keep the helmet still (gyro calibration)', flush=True)
                held['imu'] = imu.start()
                print('IMU running', flush=True)
                return
            except Exception as ex:
                print('IMU:', ex, flush=True)
                time.sleep(10)

    threading.Thread(target=run, daemon=True).start()
    return held


def scan_lock(a, oled, panel, log, curves):
    """User, 21 Nov: fixed helmet, frequency unknown. Two buttons on the panel (--panel): B1 = next source, B2 =
    latching switch, in = lock, out = search. Search: the Pluto sweeps the band (band_scan) over and over, one step per
    loop so a button never waits for a sweep; the list holds FPV and Mavic sources in frequency order (no "wide"), a
    source drops out after 2 sweeps without it, the selection stays on its frequency and starts on the strongest.
    Lock: the Pluto stays on the selected source (FPV: band SNR, Mavic: CP) and shows the bearing like fixed mode,
    with --el-cal also the elevation (user, 25 Nov: direction and elevation in the lock, not in the search).
    Auto gain (AutoGain, --no-agc to keep --gain) in both.
    No hop logic: a Mavic that changed frequency is just WEAK; B2 out drops it from the list (if it was weak), the
    next sweep finds it again, B2 in locks it."""
    import argparse as _ap
    import band_scan as bs
    cal = curve_at(curves, a.fix_tilt)
    edge = max(abs(cal[0][0]), abs(cal[0][-1])) + 5
    sa = _ap.Namespace(uri=a.uri, gain=a.gain, fs=a.fs, rfbw=a.rfbw, n=int(round(a.ms * 1e-3 * bs.FS)),
                       settle=a.scan_settle, start=a.scan_start, step=a.scan_step, thr=a.scan_thr, peaky=a.peaky,
                       cp_thr=a.cp_thr, max_src=a.max_src, fc=None)
    steps = a.scan_start + a.scan_step / 2 + a.scan_step * np.arange(int(np.ceil((a.scan_stop - a.scan_start) / a.scan_step)))
    bins = bs.Bins(a.scan_step / 2)
    rx = base = bs.Sim(a.sim, sa.n) if a.sim else bs.Pluto(sa)
    if a.switch_rx1 is not None:
        rx = SwitchedRx(rx, None if a.sim else Antennas(a))
    agc = None
    if a.agc:
        rx = agc = AutoGain(rx, base, a.gain, a.agc_min)
    # user, 25 Nov: elevation in the lock (the search shows none): the elevation antenna on every --el-every-th update
    el_cal = df_live.load_cal(a.el_cal) if a.el_cal else None
    imu = start_imu(a) if a.imu else {}

    def imu_now():
        return imu['imu'].state() if 'imu' in imu else None

    TOL = {'fpv': 2, 'mav': 10}             # MHz: the same source in the next sweep
    LETTER = {'fpv': 'F', 'mav': 'M'}
    line = Line(oled)
    srcs, sel = [], None                    # sel: the selected source (a dict in srcs)
    P, sweeps = [], 0
    tgt, brgs, was_weak = None, [], False
    els, last_el, n_upd = [], None, 0       # lock elevation: the last el_every degrees, the last shown, update count
    last_cap = {}                           # lock: antenna -> (gain, its measurement) of its latest capture
    switched = a.switch_rx1 is not None
    cycle = ['az0', 'az1'] * (a.el_every if el_cal else 1) + (['el'] if el_cal else [])
    print(f'SCAN  {len(steps)} steps {steps[0]:.0f}..{steps[-1]:.0f} MHz, tilt {a.fix_tilt:+.0f}, '
          f'curve {cal[0][0]:+.0f}..{cal[0][-1]:+.0f}'
          + (f'  az0 / az1 on RX1 through the switch(es), GPIO{a.switch_rx1}'
             + (f' + GPIO{a.switch_az}' if a.switch_az is not None else '') + ', 2 captures per step'
             if a.switch_rx1 is not None else '')
          + f', lock bearing median of {a.brg_avg}'
          + (f', lock elevation {el_cal[0][0]:+.0f}..{el_cal[0][-1]:+.0f} every {a.el_every}, median of {a.el_avg}'
             if el_cal else '')
          + (f'  gain {a.gain} auto down to {a.agc_min}' if agc else f'  gain {a.gain} fixed')
          + (f'  IMU {a.imu_mount}' if a.imu else '')
          + ('  (simulated)' if a.sim else ''), flush=True)

    def gain_step():
        """Auto gain after a sweep (its steps and dwells) or a lock update: the next gain from their strongest capture;
        what the log records get ({} with --no-agc)."""
        if not agc:
            return {}
        r = agc.adjust()
        if r['new'] != r['gain']:
            print(f"gain {r['gain']} -> {r['new']} dB (peak {r['peak']:.2f} of full scale)", flush=True)
            log(mode='scan_gain', **r)
        return dict(gain=r['gain'], peak=r['peak'])

    def weak(kind, band_snr=None, contrast=None):
        """The lock's "no good reading" test; the list shows only sources that pass it (user, 21 Nov: list only what
        can be locked). FPV: band SNR (stronger channel) below --thr - --hyst; Mavic: CP contrast below --cp-thr
        (the scan's Mavic test, so every listed Mavic passes it)."""
        return band_snr < a.thr - a.hyst if kind == 'fpv' else contrast < a.cp_thr

    def angle(ddb):
        """Curve angle (C3 sign, + = left, as fixed mode logs it), past the curve the edge; None without a dDB."""
        if ddb is None or not np.isfinite(ddb):
            return None
        ang, side = df_live.angle_from(cal, ddb)
        return ang if ang is not None else (edge if side == 'R' else -edge)

    def item(s, tick):
        """The search line, always 16 characters: '2:3 F 5806  9 ?.' = place in the list, kind, MHz, level dB, then
        (user, 25 Nov) ? = the last sweep missed it (the next miss drops it) and the sweep tick, . and : in turn at each
        sweep step (the search is running). No side (user, 25 Nov: the search shows strength and frequency only, the
        direction and elevation are for the lock)."""
        lvl = int(max(0, min(99, round(s['level']))))
        age = '?' if s['miss'] else ' '
        return f"{srcs.index(s) + 1}:{len(srcs)} {LETTER[s['kind']]} {s['mhz']:.0f} {lvl:2d} {age}{tick}"

    def after(s):
        """The next source up in frequency from s (wrapping)."""
        up = [q for q in srcs if q['mhz'] > s['mhz']]
        return up[0] if up else srcs[0]

    def merge(found):
        nonlocal sel
        for s in srcs:
            s['miss'] += 1
        for r in found:
            if r['kind'] not in TOL or weak(r['kind'], r.get('band_snr'), r.get('contrast')):
                continue                                # "wide" / "burst", or seen but not lockable: a miss
            same = [s for s in srcs if s['kind'] == r['kind'] and abs(s['mhz'] - r['mhz']) <= TOL[r['kind']]]
            new = dict(kind=r['kind'], mhz=r['mhz'], level=r['level'], ddb=r.get('ddb'), miss=0)
            if same:
                same[0].update(new)
            else:
                srcs.append(new)
        gone = sel is not None and sel['miss'] >= 2
        srcs[:] = sorted((s for s in srcs if s['miss'] < 2), key=lambda s: s['mhz'])
        if (sel is None or gone) and srcs:      # user, 25 Nov: no GONE flash, it just leaves the list
            sel = max(srcs, key=lambda s: s['level'])
        elif not srcs:
            sel = None

    def start_lock(s):
        nonlocal tgt, brgs, was_weak, P, els, last_el, n_upd, last_cap
        tgt, brgs, was_weak, P = s, [], False, []
        els, last_el, n_upd, last_cap = [], None, 0, {}
        if agc:
            agc.peak = 0.0                      # the gain for the lock from the lock's own captures
        line.flash(f"LOCK {LETTER[s['kind']]} {s['mhz']:.0f}")
        log(mode='scan_lock_on', kind=s['kind'], mhz=s['mhz'], level=s['level'])
        print(f"LOCK  {s['kind']} {s['mhz']:.1f} MHz", flush=True)

    b2_was = 0
    while True:
        n1, b2, ok = panel.buttons()
        if tgt is None:                                         # ---- search
            if b2 and srcs:
                start_lock(sel)
                continue
            if b2 and not b2_was and sweeps:
                line.flash('NOTHING TO LOCK')                   # stays armed: locks when a sweep finds something
            if n1 and srcs:
                if len(srcs) == 1:
                    line.flash('ONLY 1', 0.5)
                for _ in range(n1):
                    sel = after(sel)
            b2_was = b2
            try:
                if not P:
                    rx.check()
                P.append([bins.spec(x) for x in rx.get(float(steps[len(P)]))])
                if a.sim and a.scan_settle:
                    time.sleep(a.scan_settle)                   # the sim is much faster than the Pluto
                if len(P) == len(steps):
                    t0 = time.time()
                    f, s, floor, e1, e, _ = bs.analyse(np.array(P), steps, bins)
                    found, resid = bs.find(rx, sa, f, s, e1, e, floor, bins)
                    P, sweeps = [], sweeps + 1
                    merge(found)
                    log(mode='scan_sweep', sweep=sweeps, residual_pct=round(100 * resid, 2), sources=found,
                        listed=[dict(kind=q['kind'], mhz=q['mhz'], level=q['level']) for q in srcs],
                        find_s=round(time.time() - t0, 2), **gain_step())
                    print(f'sweep {sweeps}: ' + (', '.join(f"{q['kind']} {q['mhz']:.1f} ({q['level']:.0f} dB)"
                                                           for q in srcs) or 'nothing'), flush=True)
            except Exception as ex:                             # Pluto gone: say so, keep trying
                print('scan:', ex, flush=True)
                line.show('NO PLUTO')
                P = []
                time.sleep(1)
                continue
            prog = f'SCAN {len(P) + 1}:{len(steps)}'
            line.show(item(sel, '.:'[len(P) % 2]) if sel else prog if sweeps == 0 else 'NONE  ' + prog)
            continue
        # ---- lock
        if not b2:
            if was_weak:                                            # probably moved (Mavic hop): let the sweep re-find it
                if tgt in srcs:
                    srcs.remove(tgt)
                if sel not in srcs:
                    sel = max(srcs, key=lambda s: s['level']) if srcs else None
            log(mode='scan_lock_off', kind=tgt['kind'], mhz=tgt['mhz'], weak=was_weak)
            print('SEARCH', flush=True)
            tgt, P, b2_was = None, [], 0
            if agc:
                agc.peak = 0.0                  # the next sweep's gain from that sweep's own captures
            continue
        if n1 and len(srcs) < 2:
            line.flash('ONLY 1', 0.5)
        elif n1 and tgt in srcs:
            nxt = tgt
            for _ in range(n1):
                nxt = after(nxt)
            sel = nxt
            start_lock(nxt)
        # One capture per loop (user, 25 Nov: the bearing on every antenna capture, the elevation when its antenna is
        # read). With the switches: az0 and az1 in turn, with --el-cal the elevation antenna after every --el-every
        # pairs. A new az capture pairs with the other one's latest for dDB and the bearing (only if both had the same
        # gain); the elevation capture updates the elevation only, shown with the next bearing. Without the switches
        # one capture gives both channels at once.
        fc = float(tgt['mhz'])
        name = cycle[n_upd % len(cycle)] if switched else None
        h0, t_c0 = imu_now(), time.time()
        try:
            caps = [(name, rx.one(fc, name))] if switched else list(zip(('az0', 'az1'), rx.get(fc)))
        except Exception as ex:
            print('lock:', ex, flush=True)
            line.show('NO PLUTO')
            time.sleep(1)
            continue
        t_c1, h1 = time.time(), imu_now()
        n_upd += 1
        g = agc.gain if agc else a.gain                 # the gain these captures had
        # auto gain once per pair (az0, az1 and an elevation capture before them): the next ones at the new gain
        extra = gain_step() if not switched or name == 'az1' else dict(gain=g) if agc else {}
        fpv = tgt['kind'] == 'fpv'
        # Every capture in detail (user, 26 Nov): band power and noise density (dB, uncalibrated, at this gain), its
        # band SNR, peak (of full scale), band SNR per 1 ms block, a 32-bin spectrum over the 20 MHz (dB over the
        # noise, low to high), the Mavic CP numbers; when it was taken and how long it took; the IMU (heading + =
        # right, mean over the capture, and the turn during it; pitch + = nose up, roll + = right side down).
        det = []
        for nm, x in caps:
            pn, blocks, spec = df_live.band_detail(x, bs.FS)
            m = pn if fpv else df_live.measure_cp(x, x, bs.FS)
            last_cap[nm] = (g, m)
            d = dict(ant=nm, band_db=round(df_live.db(pn[0]), 2), noise_db=round(df_live.db(pn[1]), 2),
                     snr=round(df_live.db(pn[0] / pn[1]), 2), peak=round(peak(x), 3),
                     blocks=[round(v, 1) for v in blocks], spec=[int(round(v)) for v in spec])
            if not fpv:
                d.update(contrast=round(m['contrast'], 2), cp_p1=round(m['p1'], 2), cfo_hz=round(m['cfo_hz']))
            det.append(d)
        extra.update(cap=det[0] if switched else det, cap_t=round(t_c0, 3), cap_s=round(t_c1 - t_c0, 3))
        if h1:
            r1 = lambda v: None if v is None else round(v, 1)
            extra['imu'] = dict(heading=round((h0['heading'] + h1['heading']) / 2 if h0 else h1['heading'], 2),
                                turn=round(h1['heading'] - h0['heading'], 2) if h0 else None, rate=r1(h1['rate']),
                                pitch=r1(h1['pitch']), roll=r1(h1['roll']), ok=h1['ok'])
        L = LETTER[tgt['kind']]
        c0, c1 = last_cap.get('az0'), last_cap.get('az1')
        if not (c0 and c1 and c0[0] == c1[0]):          # the first capture, or the gain changed in between
            log(mode='scan_lock', kind=tgt['kind'], mhz=tgt['mhz'], ant=name, wait=True, **extra)
            continue
        # Each antenna's level for dEl as fixed mode / the el cal take it (measure_ants): FPV the band SNR, Mavic the
        # CP level p1; dEl = elevation antenna minus the mean of az0 and az1, dB (all three at the same gain).
        level = (lambda m: df_live.db(m[0] / m[1])) if fpv else (lambda m: m['p1'])
        if name == 'el':
            ce = last_cap['el']
            if was_weak or ce[0] != c0[0]:
                log(mode='scan_lock', kind=tgt['kind'], mhz=tgt['mhz'], ant='el', wait=True, **extra)
                continue
            lve = level(ce[1])
            d_el = lve - (level(c0[1]) + level(c1[1])) / 2
            e, eside = df_live.angle_from(el_cal, d_el)   # + = above the helmet front; past the curve its end
            if e is None:
                e = float(el_cal[0][-1] if eside == 'R' else el_cal[0][0])
            els = (els + [e])[-a.el_avg:]
            last_el = float(np.median(els))
            log(mode='scan_lock', kind=tgt['kind'], mhz=tgt['mhz'], ant='el', level_el=round(lve, 2),
                d_el=round(d_el, 2), el_deg=round(e, 1), el_shown=round(last_el, 1), **extra)
            continue
        if fpv:
            r = df_live.band_pair(c0[1], c1[1])
            snr = max(r['snr1'], r['snr2'])
            bad, q = weak('fpv', band_snr=snr), f'snr {snr:.0f}'
        else:
            r = bs.cp_pair(c0[1], c1[1])
            bad, q = weak('mav', contrast=r['contrast']), f"c {r['contrast']:.0f}"
            extra.update(contrast=round(r['contrast'], 2), cfo_hz=round(r['cfo_hz']))
        s1, s2, d = r['snr1'], r['snr2'], r['ddb']
        was_weak = bad
        if bad:
            brgs, els, last_el = [], [], None
            log(mode='scan_lock', kind=tgt['kind'], mhz=tgt['mhz'], ant=name, snr1=s1, snr2=s2, ddb=d, weak=True,
                **extra)
            line.show(f"WEAK {L} {tgt['mhz']:.0f}")
            continue
        ang = angle(d)
        brgs = (brgs + [ang])[-a.brg_avg:]
        show = float(np.median(brgs))
        log(mode='scan_lock', kind=tgt['kind'], mhz=tgt['mhz'], ant=name, snr1=s1, snr2=s2, ddb=d, angle=ang,
            shown=show, el_shown=None if last_el is None else round(last_el, 1), **extra)
        # OSD: the last character U / - / D = up / straight / down (+-5 deg, as the fixed page), the kind without --el-cal
        ew = L if last_el is None else 'U' if last_el > 5 else 'D' if last_el < -5 else '-'
        line.lock(show, f"{L} {tgt['mhz']:.0f} {q}" + ('' if last_el is None else f' E{last_el:+.0f}'), ew)


def main():
    ap = df_live.make_parser()
    ap.description = __doc__
    ap.add_argument('mode', choices=['cal', 'run', 'fixed', 'scan'])
    ap.add_argument('--fix-tilt', type=float, default=0, help='fixed: elevation of the antenna mount, deg (+ = up)')
    ap.add_argument('--switch-rx1', type=int, help='fixed / cal / scan: both antennas on RX1 through the RF switch, its CTRL on '
                    'this BCM GPIO; dDB = RX1 at CTRL 0 minus at CTRL 1 (RX2 unused), --cal a *_switch.json curve')
    ap.add_argument('--switch-az', type=int, help='fixed / cal / scan, with --switch-rx1: the azimuth pair is on a second '
                    'switch with CTRL on this BCM GPIO (24), behind the first one, which takes the elevation antenna '
                    'at --el-ctrl; dDB = az0 (CTRL 0) minus az1')
    ap.add_argument('--el-ctrl', type=int, choices=(0, 1),
                    help='--switch-az: CTRL level of the first switch that selects the elevation antenna')
    ap.add_argument('--el-cal', help='fixed / scan (its lock), --switch-az: elevation curve (cal/head_el_*.json '
                    'from cal mode)')
    ap.add_argument('--el-every', type=int, default=1,
                    help='fixed / scan lock, --el-cal: the elevation antenna on every Nth update only (2 captures '
                         'instead of 3 on the others, 0.27 s instead of 0.40 with --fast-cap)')
    ap.add_argument('--no-agc', dest='agc', action='store_false',
                    help=f'scan: keep --gain fixed. Default: auto gain, {AutoGain.STEP} dB down after a sweep or lock '
                         f'update with a capture at {AutoGain.DROP_AT} of full scale, back up to --gain when all stay '
                         f'{AutoGain.STEP + 4} dB below that')
    ap.add_argument('--agc-min', type=int, default=0, help='scan, auto gain: the lowest gain, dB')
    ap.add_argument('--imu', action='store_true', help='scan: log the helmet IMU (BMI160 on the Pi I2C, '
                    'src/imu_pi.py) with every lock capture; keep the helmet still ~2 s after the start')
    ap.add_argument('--imu-mount', default='-y+x+z', help='--imu: chip axes pointing forward, left, up on the '
                    'helmet (imu_pi --mount; -y+x+z found 25 Nov)')
    ap.add_argument('--el-az', type=float, default=10,
                    help='cal, --switch-az: elevation curve from the pans within this of the source, deg')
    ap.add_argument('--fast-cap', action='store_true',
                    help='fixed: keep one libiio buffer open (python3-libiio) instead of an iio_readdev per capture '
                         '(25 Nov, Pi: 43 ms instead of ~170 per capture; RX1 only with --switch-rx1)')
    ap.add_argument('--kbufs', type=int, default=1,
                    help='--fast-cap: kernel buffers; kbufs - 1 stale ones are thrown away before each capture')
    ap.add_argument('--src-dist', type=float, default=10, help='cal: distance to the source, m')
    ap.add_argument('--src-az', type=float, default=0, help='cal: source direction from the base forward (pan 0), deg, + = right')
    ap.add_argument('--src-dh', type=float, default=0, help='cal: source height above the head, m')
    ap.add_argument('--upside-down', action='store_true',
                    help='cal: helmet upside down on the table (25 Nov): curves mirrored left/right, elevation inverted')
    ap.add_argument('--regrid', help='cal: rebuild the curve and elevation files from this saved grid, no hardware')
    ap.add_argument('--pan-span', type=float, default=60)
    ap.add_argument('--pan-step', type=float, default=2)
    ap.add_argument('--tilt-lo', type=float, default=-10)
    ap.add_argument('--tilt-hi', type=float, default=50)
    ap.add_argument('--tilt-step', type=float, default=10)
    ap.add_argument('--cal-settle', type=float, default=3,
                    help='cal, --sweep-speed 0: s after each step before measuring (with --still: the longest wait)')
    # bench 18 Nov, one row +-60: old steps + 0.15 s shook 0.71 deg RMS (yaw), 3 deg/s sweep 0.15 (the servo shakes at
    # constant speed too), steps + wait until still 0.002 (still head: 0.001); the wait is ~1 s, 95 s per row
    ap.add_argument('--still', type=float, default=0.01,
                    help='cal, --sweep-speed 0: after each step wait until the IMU shake is below this, deg RMS (0 = fixed wait)')
    ap.add_argument('--lead', type=float, default=0.5,
                    help='cal, --still: s after arriving before starting the Pluto measurement (it settles meanwhile)')
    ap.add_argument('--step-v', type=float, default=C3_V, help='cal, --sweep-speed 0: pan speed of the steps, deg/s')
    ap.add_argument('--step-a', type=float, default=C3_A, help='cal, --sweep-speed 0: pan acceleration of the steps, deg/s^2')
    ap.add_argument('--sweep-speed', type=float, default=0,
                    help='cal: pan sweep speed, deg/s, measuring on the move (0 = steps, wait until still, measure)')
    ap.add_argument('--sweep-acc', type=float, default=20, help='cal: pan acceleration of the sweep, deg/s^2')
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
    ap.add_argument('--brg-avg', type=int, default=5, help='lock: shown bearing = median of this many updates '
                    '(1 = none; scan with the switches: one per az0 / az1 capture, ~0.25 s each on the Pi)')
    ap.add_argument('--el-avg', type=int, default=3,
                    help='scan lock, --el-cal: shown elevation = median of this many elevation readings (1 = none)')
    ap.add_argument('--side-step', type=float, default=30, help='deg per update when beyond the calibrated range')
    ap.add_argument('--jump', type=float, default=16, help='lock: re-centre on a single reading this far off, deg')
    ap.add_argument('--settle-max', type=float, default=0.7, help='lock: s at most to ignore readings after a re-centre')
    ap.set_defaults(uri='usb:1.2.5', fc=5800, tone=0.25, ms=12, gain=50, search=0.2)
    ap.add_argument('--c3-link', choices=['udp', 'spi'], default='udp', help='C3 link: Wi-Fi (default) or the SPI wires')
    ap.add_argument('--c3-host', default=None, help='C3 address on Wi-Fi (default: found from its hello broadcast)')
    ap.add_argument('--no-imu', action='store_true', help='IMU unreliable: tilt by servo angle, pan by DF only')
    ap.add_argument('--osd', default='/dev/serial0', help='serial port of the FPV OSD module (MSP); "" = no OSD')
    ap.add_argument('--panel', default='',
                    help='OSD flight controller with the radio buttons (Betaflight MSP: B1 = CH10, B2 = CH5; serial '
                         'port, replaces --osd); "keys" = keyboard stand-in (1 = B1, 2 = B2 in/out)')
    ap.add_argument('--band', action='store_true',
                    help='analog FPV video instead of a CW tone: band power 0.3-5 MHz from fc vs noise at 7.5-9.5 MHz '
                         '(set --fc to the channel, e.g. 5725 for A8; needs --fs 20)')
    ap.add_argument('--mavic', action='store_true',
                    help='DJI O3 video link (Mavic 3) instead of a CW tone: cyclic-prefix correlation of its OFDM '
                         '(set --fc to its channel, e.g. 5819.5; needs --fs 20; fixed and cal modes)')
    ap.add_argument('--scan-start', type=float, default=5640, help='scan: band low edge, MHz')
    ap.add_argument('--scan-stop', type=float, default=5925,
                    help='scan: band high edge, MHz (user, 25 Nov: 5925, was 5960; the steps cover up to the next 16 MHz '
                         'boundary, 5928)')
    ap.add_argument('--scan-step', type=float, default=16, help='scan: MHz per sweep step (band_scan --step)')
    ap.add_argument('--scan-thr', type=float, default=0.03, help='scan: smoothed excess for a source (band_scan --thr)')
    ap.add_argument('--peaky', type=float, default=2.5, help='scan: FPV hump peakiness (band_scan --peaky)')
    ap.add_argument('--max-src', type=int, default=8, help='scan: sources per sweep at most')
    ap.add_argument('--scan-settle', type=float, default=0, help='scan: s after each retune (with --sim: per sweep step)')
    ap.add_argument('--sim', help='scan: no Pluto, band_scan --sim sources kind:MHz:SNR:dDB,... (fpv / mav)')
    ap.add_argument('--cp-thr', type=float, default=5,
                    help='--mavic: "seen" when the CP bump contrast reaches this (pure noise: 99 %% below 4.6)')
    a = df_live.parse_args(ap)
    global NO_IMU
    NO_IMU = a.no_imu
    if a.mode in ('run', 'fixed', 'scan') and not a.cal:
        ap.error(f'{a.mode} needs --cal')
    if a.switch_rx1 is not None and a.mode not in ('fixed', 'cal', 'scan'):
        ap.error('--switch-rx1: fixed, cal or scan mode only')
    if a.switch_rx1 is not None and a.switch_gpio is not None:
        ap.error('--switch-rx1 and --switch-gpio: one or the other')
    if a.switch_az is not None and (a.switch_rx1 is None or a.el_ctrl is None):
        ap.error('--switch-az needs --switch-rx1 and --el-ctrl (the first switch level that selects the elevation '
                 'antenna; check: unscrew it, the "el" SNR must drop)')
    if a.el_cal and a.switch_az is None:
        ap.error('--el-cal needs --switch-az (the elevation antenna)')
    if a.fast_cap and a.mode != 'fixed':   # scan / cal retune or use iio_readdev elsewhere: not with an open buffer
        ap.error('--fast-cap: fixed mode only')
    if a.mode == 'scan' and (not a.panel or a.fs != 20 or a.band or a.mavic):
        ap.error('scan needs --panel (a port, or keys on the laptop) and --fs 20; the kind comes from the scan, '
                 'so no --band / --mavic')
    if a.band and a.fs < 20:
        ap.error('--band needs --fs 20 (the noise reference is at 7.5-9.5 MHz)')
    if a.mavic and (a.band or a.fs != 20 or a.mode == 'run'):
        ap.error('--mavic: needs --fs 20 (CP lag 1333 samples), not with --band, fixed or cal mode only')

    osd = Panel(a.panel) if a.panel else Osd(a.osd)
    oled = Screens(Oled(), osd)
    # 15 Nov review: started with `nohup ... &` from ssh (or head_web started that way) Python ignores SIGINT, and a
    # SIGTERM / kill ended it with the last LOCK screen frozen in the goggles. Both now stop like Ctrl-C.
    def _stop(sig, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    c3 = None
    try:
        if a.mode == 'cal' and a.regrid:
            regrid(a, oled)
            return
        if a.mode == 'scan':            # fixed helmet, unknown frequency, two buttons on the panel
            scan_lock(a, oled, osd, logger('scan'), load_curves(a.cal))
        if a.mode == 'fixed':           # no C3 on the helmet: Pluto, OLED and OSD only
            cal = load_curves(a.cal)
            fixed(a, DF(a), oled, logger('fixed'), cal)
        c3 = C3(a.c3_link, a.c3_host)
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
