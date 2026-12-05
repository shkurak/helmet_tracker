"""Quantized goggles OSD renderer (`VirtualPanel`) and realistic OSD-only human pilot (`OsdQuantizedPilot`).

Uses the EXACT production `head_app.Osd._format_lock()` math:
  - Integer degrees, +-edge clamp, 1..4 turn arrows (`<..<<<<`, `>..>>>>`, `ON`)
  - 28 discrete horizontal crosshair columns (`0..27`, `MID = 13`, `FOV_HALF = 45`)
  - 3 discrete vertical elevation rows (`U` row 3, `-` row 7, `D` row 11)
  - `SIDE`, `UP`, `WEAK` status screens, `row2`, and `1.0 s` `Line.flash()` lockouts
  - Scripted `B1` (next source, rising edge) and `B2` (lock/search latch) CRSF button schedules

Canonical sign conventions (matching AGENTS.md & src/head_app.py):
  - `head_app` internal bearing `brg`: `+` = target to helmet LEFT
  - Rendered OSD (`Osd._format_lock` multiplies by `SHOW_SIGN = -1`):
      `+` and `>` = target to the RIGHT (pilot turns RIGHT -> `heading_deg` INCREASES)
      `-` and `<` = target to the LEFT  (pilot turns LEFT  -> `heading_deg` DECREASES)
  - Elevation `U` = target > +5 deg ABOVE -> pilot pitches UP (`pitch_deg` INCREASES)
  - Elevation `D` = target < -5 deg BELOW -> pilot pitches DOWN (`pitch_deg` DECREASES)
"""
from __future__ import annotations

import collections
import math
import re
import sys
import time
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

import head_app
from sim.world import HelmetPose, SimClock, wrap180

_SIGNED_INT_RE = re.compile(r"[+-]\d+")


@dataclass
class ParsedOsd:
    """Everything a human operator can read from one rendered goggles OSD frame `(text, col, row)`."""
    mode: str                    # "LOCK", "WEAK", "SIDE", "UP", "FLASH", "SEARCH"
    arrows: int                  # -4..+4 (+ = right `>`, - = left `<`, 0 = ON or non-lock)
    angle_osd_int: int | None    # integer degrees in OSD sign (+ = right, - = left)
    col_angle_deg: float | None  # quantized horizontal angle implied by discrete crosshair col 0..27
    edge_clamped: bool           # True if crosshair is pinned to edge col 0 or 27 (|brg| >= 45 deg)
    el_cue: str | None           # discrete "U", "-", "D", or None


@dataclass
class OsdFrame:
    """One recorded goggles OSD frame at timestamp `t_s`."""
    t_s: float
    text: str
    col: int
    row: int
    row2: str
    parsed: ParsedOsd
    flash_active: bool
    true_az_h: float | None = None
    true_el_h: float | None = None


def parse_osd_frame(text: str, col: int, row: int) -> ParsedOsd:
    """Parse ONLY what is visible on the rendered goggles OSD `(text, col, row)`.

    Never accesses any continuous bearing or elevation float.
    """
    t_raw = text or ""
    t_s = t_raw.strip().upper()
    col_i = int(col)
    row_i = int(row)

    # Discrete vertical cue from crosshair row and trailing letter
    tokens = t_s.split()
    last_tok = tokens[-1] if tokens else ""

    if t_s.startswith("LOCK ") or t_s.startswith("ONLY ") or t_s.startswith("NOTHING"):
        return ParsedOsd("FLASH", 0, None, None, False, None)
    if t_s == "UP" or t_s.startswith("UP "):
        return ParsedOsd("UP", 0, None, None, False, "U")
    if t_s.startswith("SIDE"):
        return ParsedOsd("SIDE", 0, None, None, False, None)
    if t_s.startswith("WEAK"):
        return ParsedOsd("WEAK", 0, None, None, False, None)

    is_lock_text = t_s.startswith("ON ") or ("<" in t_raw) or (">" in t_raw)
    m_num = _SIGNED_INT_RE.search(t_raw) if is_lock_text else None
    if is_lock_text and m_num is not None:
        ang_int = int(m_num.group(0))
        arrows = t_raw.count(">") - t_raw.count("<")
        mid = head_app.Osd.MID
        fov = float(head_app.Osd.FOV_HALF)
        if col_i >= mid:
            col_ang = ((col_i - mid) / float(27 - mid)) * fov
        else:
            col_ang = ((col_i - mid) / float(mid)) * fov
        edge_clamped = (col_i <= 0) or (col_i >= 27) or (abs(ang_int) >= 45)

        if row_i <= head_app.Osd.ROW - 2 or last_tok == "U":
            el_cue = "U"
        elif row_i >= head_app.Osd.ROW + 2 or last_tok == "D":
            el_cue = "D"
        elif last_tok == "-":
            el_cue = "-"
        else:
            el_cue = None

        return ParsedOsd("LOCK", arrows, ang_int, col_ang, edge_clamped, el_cue)

    return ParsedOsd("SEARCH", 0, None, None, False, None)


class VirtualPanel(head_app.Osd):
    """In-memory goggles OSD + scripted CRSF radio panel using exact `head_app.Osd._format_lock()`.

    Duck-types `head_app.Panel` / `head_app.Osd` completely without opening any serial port or
    background thread, and supports deterministic virtual time via `SimClock`.
    """

    def __init__(self, clock: SimClock | None = None, hz: float = 50.0,
                 cross_snap: bool | None = None, b2_init: int = 0):
        # Do NOT call serial/thread startup in Osd.__init__; initialize exact Osd fields directly.
        self.port = None
        self.clock = clock
        self.text_s = (1.0 / float(hz)) if (hz and hz > 0) else self.TEXT_S
        self.cross_s = (1.0 / float(hz)) if (hz and hz > 0) else self.CROSS_S
        self.cross_snap = bool((hz and hz > 15) if cross_snap is None else cross_snap)

        # Target state set by show()/lock()/big()/final()
        self.text, self.col, self.row = "START", self.MID, self.ROW
        self.row2 = self.ROW2
        self.snap = False
        self.tilt = lambda: None
        self.live_fn = None
        self.errors = 0

        # Actually displayed (rate-limited / crosshair-walked) goggles state
        self.shown_text = self.text
        self.shown_col = self.col
        self.shown_row = self.row
        self.shown_row2 = self.row2
        self._t_sent_text = -1e9
        self._t_sent_cross = -1e9
        self._t_sent_row2 = -1e9

        # Flash lockout (mirrors head_app.Line.flash 1.0 s lockout in virtual time)
        self.flash_until = -1e9
        self._flash_text: str | None = None

        # Scripted B1 (rising-edge press) and B2 (latching 0/1) radio button schedules
        self._b1_events: list[float] = []
        self._b1_fired = 0
        self._b1_consumed = 0
        self._b2_events: list[tuple[float, int]] = []
        self._b2_state = int(bool(b2_init))
        self._link_ok = True

        # Recorded goggles frame history for OsdUxMetrics
        self.history: list[OsdFrame] = []

    def _now(self, now: float | None = None) -> float:
        if now is not None:
            return float(now)
        if self.clock is not None:
            return float(self.clock.t_s)
        return float(time.monotonic())

    # ---- Scripted CRSF radio buttons ----

    def schedule_b1(self, t_s: float):
        """Schedule a rising-edge B1 (SF / CH10, next source) press at `t_s`."""
        self._b1_events.append(float(t_s))
        self._b1_events.sort()

    def schedule_b2(self, t_s: float, val: int):
        """Schedule B2 (SE / CH5, 1=lock / 0=search) switch transition to `val` at `t_s`."""
        self._b2_events.append((float(t_s), 1 if val else 0))
        self._b2_events.sort(key=lambda item: item[0])

    def press_b1(self, now: float | None = None):
        """Immediately trigger one B1 rising-edge press at current virtual time."""
        self.schedule_b1(self._now(now))

    def set_b2(self, val: int, now: float | None = None):
        """Immediately set B2 latching level (1=lock, 0=search) at current virtual time."""
        self.schedule_b2(self._now(now), val)

    def set_link_ok(self, ok: bool):
        self._link_ok = bool(ok)

    def buttons(self, now: float | None = None) -> tuple[int, int, bool]:
        """Exact `head_app.Panel.buttons()` contract -> `(new_b1_presses, b2_state, link_ok)`."""
        t = self._now(now)
        while self._b1_fired < len(self._b1_events) and self._b1_events[self._b1_fired] <= t + 1e-9:
            self._b1_fired += 1
        new_b1 = self._b1_fired - self._b1_consumed
        self._b1_consumed = self._b1_fired

        b2 = self._b2_state
        for ev_t, ev_val in self._b2_events:
            if ev_t <= t + 1e-9:
                b2 = ev_val
            else:
                break
        return new_b1, b2, self._link_ok

    # ---- Exact Osd rendering methods (overriding only serial-port guard) ----

    def _set(self, text, col=None, row=None):
        self.text = self._clean(text)
        self.col = self.MID if col is None else int(col)
        self.row = self.ROW if row is None else int(row)

    def set_row2(self, text=None):
        self.row2 = self._clean(self.ROW2 if text is None else text)

    def show(self, *lines, el=""):
        row = self.ROW + {"U": -self.EL_ROWS, "D": self.EL_ROWS}.get(el[:1], 0) if el else None
        self._set(lines[0] if lines else "", row=row)

    def big(self, text, small=""):
        self._set(text)

    def final(self, text, small=""):
        self.snap = True
        self._set(text)

    def lock(self, brg, small="", el="", elev=None):
        text, col, row = self._format_lock(brg, el, elev)
        self._set(text, col, row)

    def flash(self, text: str, s: float = 1.0, now: float | None = None):
        """Hold a flash banner (`LOCK F 5806`, `ONLY 1`, etc.) for `s` seconds, locking out normal OSD."""
        t = self._now(now)
        self.flash_until = t + float(s)
        self._flash_text = self._clean(text)
        self._set(self._flash_text)

    def is_flashing(self, now: float | None = None) -> bool:
        return self._now(now) < self.flash_until - 1e-9

    def flush(self, timeout: float = 1.0):
        pass

    def tick(self, t_s: float | None = None, true_az_h: float | None = None,
             true_el_h: float | None = None, record: bool = True) -> OsdFrame:
        """Advance OSD rendering to time `t_s`, poll `live_fn` if active, and return the displayed frame."""
        t = self._now(t_s)
        flashing = (t < self.flash_until - 1e-9)

        if flashing and self._flash_text is not None:
            self._set(self._flash_text)
        elif self.live_fn is not None:
            live = self.live_fn()
            if live is not None:
                self._apply_lock(*live)

        # Mirror head_app.Osd._loop() rate-limiting and crosshair walking
        if self.text != self.shown_text and (t - self._t_sent_text) >= self.text_s - 1e-9:
            self.shown_text = self.text
            self._t_sent_text = t
        if self.row2 != self.shown_row2 and (t - self._t_sent_row2) >= self.text_s - 1e-9:
            self.shown_row2 = self.row2
            self._t_sent_row2 = t
        if (self.col, self.row) != (self.shown_col, self.shown_row) and (t - self._t_sent_cross) >= self.cross_s - 1e-9:
            if self.snap or self.cross_snap or self._t_sent_cross < -1e8:
                self.shown_col, self.shown_row = self.col, self.row
            else:
                dc = (self.col > self.shown_col) - (self.col < self.shown_col)
                dr = (self.row > self.shown_row) - (self.row < self.shown_row)
                self.shown_col += dc
                self.shown_row += dr
            self._t_sent_cross = t

        parsed = parse_osd_frame(self.shown_text, self.shown_col, self.shown_row)
        frame = OsdFrame(
            t_s=t,
            text=self.shown_text,
            col=self.shown_col,
            row=self.shown_row,
            row2=self.shown_row2,
            parsed=parsed,
            flash_active=bool(flashing or parsed.mode == "FLASH"),
            true_az_h=true_az_h,
            true_el_h=true_el_h,
        )
        if record:
            self.history.append(frame)
        return frame


class VirtualLine:
    """Virtual-clock drop-in equivalent of `head_app.Line` with exact `1.0 s` flash lockout and `round(brg)`."""

    def __init__(self, panel: VirtualPanel, clock: SimClock | None = None):
        self.oled = panel
        self.clock = clock or panel.clock
        self.last = None
        self.until = -1e9

    def _now(self) -> float:
        return float(self.clock.t_s) if self.clock is not None else float(time.monotonic())

    def _out(self, what):
        if what != self.last:
            self.last = what
            if what[0] == "show":
                if len(what) > 2 and what[2]:
                    self.oled.show(what[1], el=what[2])
                else:
                    self.oled.show(what[1])
            else:
                self.oled.lock(what[1], what[2], el=what[3])

    def flash(self, text: str, s: float = 1.0):
        t = self._now()
        self.until = t + float(s)
        self.oled.flash(text, s=s, now=t)
        self.last = ("show", text)

    def show(self, text: str, el: str = ""):
        if self._now() >= self.until - 1e-9:
            self._out(("show", text, el) if el else ("show", text))

    def lock(self, brg: float, small: str = "", el: str = ""):
        if self._now() >= self.until - 1e-9:
            self._out(("lock", round(brg), small, el))

    def row2(self, text: str | None = None):
        self.oled.set_row2(text)


class OsdQuantizedPilot:
    """Realistic human wearer controller observing ONLY rendered goggles OSD `(text, col, row)`.

    Features:
      - Zero access to continuous RF/world bearing or elevation floats.
      - Reads ONLY discrete arrows (`-4..+4`), integer OSD degrees, edge-clamp (`col 0/27`),
        and 3 discrete elevation cues (`U` / `-` / `D`).
      - Human reaction lag (`0.22–0.28 s`), saccadic head turns up to `200 deg/s`,
        `10–15 deg` head roll coupling during turns.
      - Configurable wrong-direction initial search pan (e.g., pans RIGHT first when target is LEFT,
        then reverses after `reverse_after_deg` when goggles still read `WEAK`/`SIDE`).
    """

    def __init__(
        self,
        pose: HelmetPose,
        lag_s: float = 0.24,
        kp_az: float = 3.2,
        max_rate_dps: float = 200.0,
        max_accel_dps2: float = 950.0,
        el_step_dps: float = 24.0,
        max_el_accel_dps2: float = 220.0,
        search_rate_dps: float = 70.0,
        initial_search_dir: float = +1.0,       # +1 = pan right first, -1 = pan left first
        reverse_after_deg: float = 75.0,        # reverse search pan after sweeping this many deg without lock
        roll_from_turn: float = 9.0,            # deg of roll per 100 dps yaw turn (~10-15 deg on saccades)
        roll_bias_deg: float = 2.5,
        max_roll_deg: float = 16.0,
        search_enabled: bool = True,
        pitch_relax_deg: float = 8.0,
    ):
        self.pose = pose
        self.lag_s = float(lag_s)
        self.kp_az = float(kp_az)
        self.max_rate_dps = float(max_rate_dps)
        self.max_accel_dps2 = float(max_accel_dps2)
        self.el_step_dps = float(el_step_dps)
        self.max_el_accel_dps2 = float(max_el_accel_dps2)
        self.search_rate_dps = float(search_rate_dps)
        self.initial_search_dir = 1.0 if initial_search_dir >= 0 else -1.0
        self.reverse_after_deg = float(reverse_after_deg)
        self.roll_from_turn = float(roll_from_turn)
        self.roll_bias_deg = float(roll_bias_deg)
        self.max_roll_deg = float(max_roll_deg)
        self.search_enabled = bool(search_enabled)
        self.pitch_relax_deg = float(pitch_relax_deg)

        self._rate_h = 0.0
        self._rate_p = 0.0
        self._cur_search_dir = self.initial_search_dir
        self._search_swept_deg = 0.0
        self._search_reversals = 0
        self._in_search = False
        self._up_hold_s = 0.0
        self._obs_hist: collections.deque[tuple[float, ParsedOsd]] = collections.deque(maxlen=4000)

    def push_osd_frame(self, t_s: float, text: str, col: int, row: int):
        """Feed ONLY the rendered goggles OSD `(text, col, row)` at `t_s`."""
        self._obs_hist.append((float(t_s), parse_osd_frame(text, col, row)))

    def _delayed_obs(self, t_s: float) -> ParsedOsd | None:
        t_want = t_s - self.lag_s
        if not self._obs_hist or t_want < self._obs_hist[0][0]:
            return None
        for i in range(len(self._obs_hist) - 1, -1, -1):
            if self._obs_hist[i][0] <= t_want:
                return self._obs_hist[i][1]
        return None

    def step(self, t_s: float, dt_s: float):
        """Advance head heading, pitch, and roll over `dt_s` reacting ONLY to delayed quantized OSD."""
        if dt_s <= 0.0:
            return
        obs = self._delayed_obs(t_s)
        if obs is None:
            self._up_hold_s = 0.0
            cmd_h = 0.0
            cmd_p = 0.0
        elif obs.mode == "LOCK":
            self._in_search = False
            self._search_swept_deg = 0.0
            self._up_hold_s = 0.0
            if obs.arrows == 0:
                cmd_h = 0.0
            else:
                # Combine only the visible quantized cues: integer text degrees + 28-col crosshair position
                if obs.edge_clamped:
                    # Crosshair is pinned at edge col 0/27: turn decisively in the arrow direction
                    ang_osd = float(obs.angle_osd_int) if obs.angle_osd_int is not None else (45.0 if obs.arrows > 0 else -45.0)
                    cue_deg = math.copysign(min(55.0, max(42.0, abs(ang_osd))), obs.arrows)
                else:
                    a_int = float(obs.angle_osd_int) if obs.angle_osd_int is not None else 0.0
                    a_col = float(obs.col_angle_deg) if obs.col_angle_deg is not None else a_int
                    cue_deg = 0.6 * a_int + 0.4 * a_col
                # OSD + = RIGHT -> turn RIGHT -> heading_deg INCREASES (+)
                cmd_h = max(-self.max_rate_dps, min(self.max_rate_dps, self.kp_az * cue_deg))

            # Discrete 3-state elevation control ONLY (`U` / `-` / `D`): blind stepping until `-` appears!
            if obs.el_cue == "U":
                cmd_p = +self.el_step_dps
            elif obs.el_cue == "D":
                cmd_p = -self.el_step_dps
            else:
                cmd_p = 0.0
        elif obs.mode == "UP":
            # Overhead `UP` banner: pitch up when UP persists; avoid stalling horizontal search on 1-frame flicker
            self._up_hold_s += dt_s
            sustained_up = (self._up_hold_s >= 0.25) or (not self._in_search)
            cmd_p = +1.15 * self.el_step_dps if (sustained_up and self.pose.pitch_deg < 42.0) else 0.0
            if self.search_enabled:
                yaw_scale = 0.35 if sustained_up else 1.0
                cmd_h = yaw_scale * self._cur_search_dir * self.search_rate_dps
                if self._in_search:
                    self._search_swept_deg += abs(self._rate_h) * dt_s
            else:
                cmd_h = 0.0
        elif obs.mode == "FLASH":
            # Blind during 1.0 s flash lockout: decelerate smoothly to hold pose
            self._up_hold_s = 0.0
            cmd_h = 0.0
            cmd_p = 0.0
        else:
            # WEAK / SIDE / SEARCH: human search pan with configurable wrong-way initial sweep & reversal
            self._up_hold_s = 0.0
            if self.search_enabled:
                if not self._in_search:
                    self._in_search = True
                    self._search_swept_deg = 0.0
                if self.reverse_after_deg > 0.0 and self._search_swept_deg >= self.reverse_after_deg:
                    self._cur_search_dir = -self._cur_search_dir
                    self._search_swept_deg = 0.0
                    self._search_reversals += 1
                    # After first wrong-way sweep, sweep full 360 in the reverse direction
                    self.reverse_after_deg = 320.0
                cmd_h = self._cur_search_dir * self.search_rate_dps
                self._search_swept_deg += abs(self._rate_h) * dt_s
            else:
                cmd_h = 0.0
            cmd_p = max(-18.0, min(18.0, 1.0 * (self.pitch_relax_deg - self.pose.pitch_deg)))

        max_dh = self.max_accel_dps2 * dt_s
        self._rate_h += max(-max_dh, min(max_dh, cmd_h - self._rate_h))
        self.pose.heading_deg = wrap180(self.pose.heading_deg + self._rate_h * dt_s)

        max_dp = self.max_el_accel_dps2 * dt_s
        self._rate_p += max(-max_dp, min(max_dp, cmd_p - self._rate_p))
        self.pose.pitch_deg = max(-30.0, min(55.0, self.pose.pitch_deg + self._rate_p * dt_s))

        # Realistic head roll coupling during saccadic yaw turns (10-15 deg)
        target_roll = self.roll_bias_deg + self.roll_from_turn * (self._rate_h / 100.0)
        target_roll = max(-self.max_roll_deg, min(self.max_roll_deg, target_roll))
        alpha_r = min(1.0, dt_s / 0.10)
        self.pose.roll_deg = self.pose.roll_deg + alpha_r * (target_roll - self.pose.roll_deg)


@dataclass
class OsdUxMetrics:
    """Operator goggles UX metrics computed strictly from rendered OSD frame history."""
    flicker_rate_hz: float
    sign_flips: int
    wrong_sign_frames: int
    el_chatter_hz: float
    flash_blind_s: float
    duration_s: float
    active_lock_s: float
    lock_frac: float
    weak_frac: float
    side_frac: float
    up_frac: float
    n_frames: int


def compute_osd_ux_metrics(history: list[OsdFrame], off_center_deg: float = 8.0) -> OsdUxMetrics:
    """Compute real operator UX metrics from recorded `VirtualPanel.history`."""
    if len(history) < 2:
        return OsdUxMetrics(0.0, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, len(history))

    t_tot = max(1e-6, history[-1].t_s - history[0].t_s)
    active_modes = {"LOCK", "WEAK", "SIDE", "UP"}

    mode_flips = 0
    prev_active_mode: str | None = None
    active_s = 0.0
    locked_s = 0.0
    weak_s = 0.0
    side_s = 0.0
    up_s = 0.0
    flash_blind_s = 0.0

    sign_flips = 0
    wrong_sign_frames = 0
    prev_off_center_sign: int | None = None

    el_flips = 0
    prev_el_cue: str | None = None

    for i, fr in enumerate(history):
        dt = (history[i].t_s - history[i - 1].t_s) if i > 0 else (history[1].t_s - history[0].t_s)
        dt = max(0.0, min(dt, 0.5))
        m = fr.parsed.mode

        if fr.flash_active or m == "FLASH":
            flash_blind_s += dt
            prev_off_center_sign = None
            continue

        if m in active_modes:
            active_s += dt
            if prev_active_mode is not None and m != prev_active_mode:
                mode_flips += 1
            prev_active_mode = m

        if m == "LOCK":
            locked_s += dt
            if fr.true_az_h is not None and abs(fr.true_az_h) > off_center_deg:
                cur_sign = 1 if fr.parsed.arrows > 0 else (-1 if fr.parsed.arrows < 0 else 0)
                want_osd_sign = 1 if (head_app.SHOW_SIGN * fr.true_az_h) > 0 else -1
                if cur_sign != 0:
                    if cur_sign != want_osd_sign:
                        wrong_sign_frames += 1
                    if prev_off_center_sign is not None and cur_sign != prev_off_center_sign:
                        sign_flips += 1
                    prev_off_center_sign = cur_sign
            else:
                prev_off_center_sign = None
        else:
            prev_off_center_sign = None
            if m == "WEAK":
                weak_s += dt
            elif m == "SIDE":
                side_s += dt
            elif m == "UP":
                up_s += dt

        if m in ("LOCK", "UP") and fr.parsed.el_cue in ("U", "-", "D"):
            if prev_el_cue is not None and fr.parsed.el_cue != prev_el_cue:
                el_flips += 1
            prev_el_cue = fr.parsed.el_cue

    flicker_hz = mode_flips / max(active_s, 1e-6) if active_s > 0.0 else 0.0
    el_chatter_hz = el_flips / max(locked_s + up_s, 1e-6) if (locked_s + up_s) > 0.0 else 0.0

    return OsdUxMetrics(
        flicker_rate_hz=float(flicker_hz),
        sign_flips=int(sign_flips),
        wrong_sign_frames=int(wrong_sign_frames),
        el_chatter_hz=float(el_chatter_hz),
        flash_blind_s=float(flash_blind_s),
        duration_s=float(t_tot),
        active_lock_s=float(locked_s),
        lock_frac=float(locked_s / max(active_s, 1e-6)) if active_s > 0.0 else 0.0,
        weak_frac=float(weak_s / max(active_s, 1e-6)) if active_s > 0.0 else 0.0,
        side_frac=float(side_s / max(active_s, 1e-6)) if active_s > 0.0 else 0.0,
        up_frac=float(up_s / max(active_s, 1e-6)) if active_s > 0.0 else 0.0,
        n_frames=len(history),
    )
