"""3D world kinematics, moving helmet pose, BMI160 IMU model, and closed-loop pilot controller.

Canonical sign conventions (matching AGENTS.md & src/head_app.py):
  - World frame: +x = forward (North), +y = left (West), +z = up
  - World/helmet azimuth `az_deg`: + = target to the LEFT
  - BMI160 `heading_deg`: + = helmet turned RIGHT (CW from above) -> az_helmet = wrap180(az_world + heading_deg)
  - BMI160 `pitch_deg`:   + = helmet nose UP                      -> el_helmet = el_world - pitch_deg
  - BMI160 `roll_deg`:    + = right side down
"""
from __future__ import annotations

import collections
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable
import numpy as np

_ROOT = Path(__file__).resolve().parent.parent
if str(_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_ROOT / "src"))

import imu_pi


def wrap180(deg: float) -> float:
    return (float(deg) + 180.0) % 360.0 - 180.0


def fspl_db(range_m: float, freq_mhz: float = 5800.0) -> float:
    """Free-space path loss (dB) at `range_m` and `freq_mhz`."""
    d = max(float(range_m), 1.0)
    return 32.44 + 20.0 * math.log10(d / 1000.0) + 20.0 * math.log10(freq_mhz)


# Measured 6 Dec 2026 PlutoSky R2 + active helmet C-port link budget at R1 5658 MHz band-edge
# (C-port boresight reference: R=+0.10, L=+2.08 -> 12.1 dBi, U=+3.48 -> 13.5 dBi; sys_loss_db
# combines ~2.5 dB HMC7992+coax, ~2.5 dB pol/tilt mismatch, and ~8.1 dB R1 band-edge VTX/system margin).
PLUTOSKY_R2_5658_LINK: dict[str, float] = {
    "tx_ant_dbi": 1.0,
    "rx_ant_dbi": 10.0,
    "sys_loss_db": 13.1,
}


class SimClock:
    """Deterministic virtual clock advanced by realistic hardware capture/DSP times."""

    def __init__(self, t0_s: float = 0.0):
        self.t_s = float(t0_s)

    def advance(self, dt_s: float) -> float:
        self.t_s += max(0.0, float(dt_s))
        return self.t_s


@dataclass
class DroneTarget:
    """One RF-emitting drone (or interferer) moving in 3D world coordinates (`z` = height above helmet in m)."""
    name: str
    kind: str                                   # "fpv", "mav", "burst", "wide"
    fc_mhz: float
    signal: object                              # PalFmSignal / RealIqReplay / WifiBurstInterferer
    pos_fn: Callable[[float], tuple[float, float, float]]  # returns (x_fwd, y_left, z_above_helmet) in m
    tx_power_dbm: float = 26.0                  # 400 mW default (+26 dBm)
    tx_ant_dbi: float = 2.0
    rx_ant_dbi: float = 14.0                    # Maple 14 dBi patch boresight
    sys_loss_db: float = 4.5                    # HMC7992 + coax + mismatch
    occlusion_fn: Callable[[float], float] | None = None   # returns extra path loss dB (>= 0)
    k_db: float = 7.0
    speed_mps: float = 35.0
    prop_dip_db: float = 1.5
    bank_deg: float = 25.0
    body_shadow_db: float = 0.0                 # carbon frame / LiPo shadowing dip during maneuvers

    def state_at(self, t_s: float) -> dict:
        x, y, z = self.pos_fn(t_s)
        horiz = math.hypot(x, y)
        rng = max(1.0, math.hypot(horiz, z))
        az_world = math.degrees(math.atan2(y, x))       # +y = left -> +az = left
        el_world = math.degrees(math.atan2(z, max(horiz, 1e-6)))
        occ = float(self.occlusion_fn(t_s)) if self.occlusion_fn else 0.0
        pr_dbm = (
            self.tx_power_dbm + self.tx_ant_dbi + self.rx_ant_dbi
            - self.sys_loss_db - fspl_db(rng, self.fc_mhz) - occ
        )
        return dict(
            x=x, y=y, z=z, range_m=rng,
            az_world=az_world, el_world=el_world,
            occlusion_db=occ, pr_dbm=pr_dbm,
        )


def _rot_wb(heading_deg: float, pitch_deg: float, roll_deg: float) -> np.ndarray:
    """Exact SO(3) body-to-world rotation matrix matching canonical helmet signs.

    - heading_deg (+ = turned RIGHT / CW from above): R_z(-h)
    - pitch_deg   (+ = nose UP):                      R_y(-p)
    - roll_deg    (+ = right side DOWN):              R_x(+r)
    """
    ch, sh = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
    cp, sp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    cr, sr = math.cos(math.radians(roll_deg)), math.sin(math.radians(roll_deg))
    rz = np.array([[ch, sh, 0.0], [-sh, ch, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    ry = np.array([[cp, 0.0, -sp], [0.0, 1.0, 0.0], [sp, 0.0, cp]], dtype=np.float64)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    return rz @ ry @ rx


@dataclass
class HelmetPose:
    """True physical orientation of the wearer's helmet in world coordinates."""
    heading_deg: float = 0.0     # + = turned RIGHT (CW from above, matches BMI160)
    pitch_deg: float = 0.0       # + = nose UP (matches BMI160)
    roll_deg: float = 0.0        # + = right side down
    walk_bob_hz: float = 0.0     # >0 adds walking pitch/roll oscillation
    walk_bob_deg: float = 2.5
    exact_3d: bool = True        # True: exact SO(3) 3D rotation (spherical pitch/roll coupling)

    def at(self, t_s: float) -> tuple[float, float, float]:
        pitch = self.pitch_deg
        roll = self.roll_deg
        if self.walk_bob_hz > 0.0:
            pitch += self.walk_bob_deg * math.sin(2.0 * math.pi * self.walk_bob_hz * t_s)
            roll += 0.8 * self.walk_bob_deg * math.cos(2.0 * math.pi * self.walk_bob_hz * t_s)
        return self.heading_deg, pitch, roll

    def rot_wb(self, t_s: float) -> np.ndarray:
        h, p, r = self.at(t_s)
        return _rot_wb(h, p, r)

    def target_angles(self, az_world: float, el_world: float, t_s: float) -> tuple[float, float]:
        """Convert world (az, el) into helmet-frame (az_helmet, el_helmet)."""
        h, p, r = self.at(t_s)
        if self.exact_3d:
            azr, elr = math.radians(az_world), math.radians(el_world)
            u_w = np.array([math.cos(elr) * math.cos(azr), math.cos(elr) * math.sin(azr), math.sin(elr)])
            u_b = _rot_wb(h, p, r).T @ u_w
            az_h = math.degrees(math.atan2(float(u_b[1]), float(u_b[0])))
            el_h = math.degrees(math.atan2(float(u_b[2]), math.hypot(float(u_b[0]), float(u_b[1]))))
            return wrap180(az_h), max(-89.5, min(89.5, el_h))
        az_rel = wrap180(az_world + h)
        el_rel = el_world - p
        if abs(r) > 0.1:
            rr = math.radians(r)
            az_r = az_rel * math.cos(rr) + el_rel * math.sin(rr)
            el_r = -az_rel * math.sin(rr) + el_rel * math.cos(rr)
            return wrap180(az_r), max(-89.0, min(89.0, el_r))
        return az_rel, max(-89.0, min(89.0, el_rel))


class SimBmi160:
    """Realistic Pi BMI160 200 Hz IMU model with gyro drift, noise, mount bias, and timestamp skew."""

    def __init__(self, pose: HelmetPose, clock: SimClock,
                 drift_dps: float = 0.2, noise_deg: float = 0.08,
                 pitch_bias_deg: float = 0.0, skew_ms: float = 8.0, seed: int = 31):
        self.pose = pose
        self.clock = clock
        self.drift_dps = float(drift_dps)
        self.noise_deg = float(noise_deg)
        self.pitch_bias_deg = float(pitch_bias_deg)
        self.skew_s = float(skew_ms) * 1e-3
        self.rng = np.random.default_rng(seed)
        self._history: collections.deque[tuple[float, float, float, float]] = collections.deque(maxlen=4000)
        self._h_unwrapped: float | None = None
        self.record(clock.t_s)

    def record(self, t_s: float):
        h, p, r = self.pose.at(t_s)
        if self._h_unwrapped is None:
            self._h_unwrapped = float(h)
        else:
            self._h_unwrapped += wrap180(float(h) - self._h_unwrapped)
        self._history.append((float(t_s), float(self._h_unwrapped), float(p), float(r)))

    def _pose_and_rate_at_skewed(self, t_query: float) -> tuple[float, float, float, float]:
        t_want = t_query - self.skew_s
        if not self._history:
            h, p, r = self.pose.at(max(0.0, t_want))
            return float(h), float(p), float(r), 0.0
        if t_want >= self._history[-1][0]:
            t_last, h_last, _, _ = self._history[-1]
            h_cur, p_cur, r_cur = self.pose.at(max(0.0, t_want))
            dh_cur = wrap180(float(h_cur) - h_last)
            h_u = h_last + dh_cur
            dt_live = t_want - t_last
            if dt_live > 1e-4:
                rate = dh_cur / dt_live
            else:
                rate = 0.0
                for i in range(len(self._history) - 2, -1, -1):
                    dt = t_last - self._history[i][0]
                    if dt > 1e-4:
                        rate = (h_last - self._history[i][1]) / dt
                        break
            return h_u, float(p_cur), float(r_cur), float(rate)
        if t_want <= self._history[0][0]:
            _, h, p, r = self._history[0]
            return h, p, r, 0.0
        # Walk backwards from newest (typically within last 2-5 entries)
        for i in range(len(self._history) - 1, 0, -1):
            t1, h1, p1, r1 = self._history[i]
            t0, h0, p0, r0 = self._history[i - 1]
            if t0 <= t_want <= t1:
                dt = t1 - t0
                u = (t_want - t0) / max(dt, 1e-9)
                h_interp = h0 + u * (h1 - h0)
                if dt > 1e-4:
                    rate = (h1 - h0) / dt
                else:
                    rate = 0.0
                    for j in range(i - 1, -1, -1):
                        dt2 = t1 - self._history[j][0]
                        if dt2 > 1e-4:
                            rate = (h1 - self._history[j][1]) / dt2
                            break
                return h_interp, p0 + u * (p1 - p0), r0 + u * (r1 - r0), float(rate)
        h, p, r = self.pose.at(max(0.0, t_want))
        return float(h), float(p), float(r), 0.0

    def read(self, t_s: float | None = None) -> dict:
        """Return dict matching src/imu_pi.py PiImu.state() (unwrapped `heading`, `pitch`, `roll`, `rate`, `ok`)."""
        t = self.clock.t_s if t_s is None else float(t_s)
        h, p, r, rate = self._pose_and_rate_at_skewed(t)
        h_meas = h + self.drift_dps * t + float(self.rng.normal(0.0, self.noise_deg))
        p_meas = p + self.pitch_bias_deg + float(self.rng.normal(0.0, self.noise_deg))
        r_meas = r + float(self.rng.normal(0.0, self.noise_deg))
        return dict(heading=h_meas, pitch=p_meas, roll=r_meas, rate=rate + self.drift_dps, ok=True)


class RealBmi160Sim:
    """High-fidelity 200 Hz BMI160 simulator running the EXACT production `src/imu_pi.py` `Attitude` filter.

    Models:
      - Exact SO(3) rigid-body angular velocity from helmet pose history
      - Neck-pivot lever arm (`r_neck_m`) -> centripetal + tangential linear accel during fast head flicks
      - Walking vertical/lateral bob acceleration (pushes `UP_PULL` when 0.8 < |a| < 1.2 g!)
      - Inverse `--mount` transform (default `-y+x+z`, matching active helmet), gyro bias drift, white rate noise,
        gyro scale error (`gscale_err`, e.g. 1.015), accel noise, and 20 ms FIFO drain quantization
    """

    def __init__(self, pose: HelmetPose, clock: SimClock, mount: str = "-y+x+z",
                 odr_hz: float = 200.0, fifo_drain_s: float = 0.020,
                 gyro_bias_dps: tuple[float, float, float] = (0.08, -0.05, 0.20),
                 gyro_noise_dps: float = 0.12, gscale_err: float = 1.012,
                 acc_noise_g: float = 0.012, r_neck_m: tuple[float, float, float] = (0.04, 0.0, 0.14),
                 skew_ms: float = 4.0, seed: int = 37):
        self.pose = pose
        self.clock = clock
        self.mount_str = mount
        self.mount = imu_pi.parse_mount(mount)
        self.att = imu_pi.Attitude(mount=mount)
        self.dt = 1.0 / float(odr_hz)
        self.fifo_drain_s = float(fifo_drain_s)
        self.gyro_bias_dps = np.array(gyro_bias_dps, dtype=np.float64)
        self.gyro_noise_dps = float(gyro_noise_dps)
        self.gscale_err = float(gscale_err)
        self.acc_noise_g = float(acc_noise_g)
        self.r_neck = np.array(r_neck_m, dtype=np.float64)
        self.skew_s = float(skew_ms) * 1e-3
        self.rng = np.random.default_rng(seed)

        # Initialize Attitude up vector from true initial gravity in chip axes (matching calibrate())
        t0 = float(clock.t_s)
        R0 = self.pose.rot_wb(t0)
        g_body0 = R0.T @ np.array([0.0, 0.0, 1.0])
        self.att.up = imu_pi.norm(self._body_to_chip(g_body0).tolist())

        self._t0 = t0
        self._t_last = t0
        self._R_last = R0
        self._R_sample = R0
        self._w_last = np.zeros(3, dtype=np.float64)
        self._sample_idx = 0
        self._t_next_sample = t0 + self.dt
        self._drain_idx = 0
        self._t_next_drain = t0 + self.fifo_drain_s
        self._fifo: list[tuple[list[float], list[float]]] = []
        p0, r0 = self.att.angles()
        self._states: collections.deque[tuple[float, float, float, float, float]] = collections.deque(maxlen=4000)
        self._states.append((t0, self.att.heading, float(p0), float(r0), 0.0))

    def _body_to_chip(self, v_body: np.ndarray) -> np.ndarray:
        """Inverse of `imu_pi.Attitude.helmet()`: helmet (f, l, u) -> chip (x, y, z)."""
        out = np.zeros(3, dtype=np.float64)
        for k, (axis_idx, sign) in enumerate(self.mount):
            out[axis_idx] = sign * float(v_body[k])
        return out

    @staticmethod
    def _so3_omega(R0: np.ndarray, R1: np.ndarray, dt: float) -> np.ndarray:
        """Exact body-frame angular velocity (rad/s) rotating R0 -> R1 over dt."""
        Rd = R0.T @ R1
        sx = 0.5 * (Rd[2, 1] - Rd[1, 2])
        sy = 0.5 * (Rd[0, 2] - Rd[2, 0])
        sz = 0.5 * (Rd[1, 0] - Rd[0, 1])
        s = np.array([sx, sy, sz], dtype=np.float64)
        sn = float(np.linalg.norm(s))
        cs = max(-1.0, min(1.0, 0.5 * (float(np.trace(Rd)) - 1.0)))
        if sn < 1e-9:
            return s / max(dt, 1e-9)
        theta = math.atan2(sn, cs)
        return (theta / (max(dt, 1e-9) * sn)) * s

    @staticmethod
    def _so3_exp(rotvec: np.ndarray) -> np.ndarray:
        """Exact Rodrigues exponential map so(3) -> SO(3)."""
        ang = float(np.linalg.norm(rotvec))
        if ang < 1e-12:
            return np.eye(3, dtype=np.float64)
        ax = rotvec / ang
        K = np.array([[0.0, -ax[2], ax[1]], [ax[2], 0.0, -ax[0]], [-ax[1], ax[0], 0.0]], dtype=np.float64)
        return np.eye(3, dtype=np.float64) + math.sin(ang) * K + (1.0 - math.cos(ang)) * (K @ K)

    def _drain_fifo(self, t_drain: float):
        for gf, af in self._fifo:
            self.att.step(gf, af, self.dt)
        self._fifo.clear()
        p_est, r_est = self.att.angles()
        self._states.append((float(t_drain), float(self.att.heading), float(p_est), float(r_est), float(self.att.rate)))
        while self._t_next_drain <= t_drain + 1e-9:
            self._drain_idx += 1
            self._t_next_drain = self._t0 + (self._drain_idx + 1) * self.fifo_drain_s

    def record(self, t_s: float):
        """Advance persistent 200 Hz BMI160 sample clock up to `t_s` and drain FIFO every `fifo_drain_s`."""
        t_target = float(t_s)
        if t_target <= self._t_last + 1e-12:
            return
        t_prev = self._t_last
        R_prev = self._R_last
        R_end = self.pose.rot_wb(t_target)
        dt_seg = t_target - t_prev
        w_seg = self._so3_omega(R_prev, R_end, dt_seg)

        # Emit hardware FIFO frames strictly on exact 1/odr_hz ticks via SO(3) interpolation along [t_prev, t_target]
        while self._t_next_sample <= t_target + 1e-9:
            t_tick = self._t_next_sample
            R_tick = R_prev @ self._so3_exp(w_seg * max(0.0, t_tick - t_prev))
            w_tick = self._so3_omega(self._R_sample, R_tick, self.dt)
            alpha = (w_tick - self._w_last) / self.dt

            # Specific force in body frame (in g): gravity + neck-pivot accel + walking impact
            g_body = R_tick.T @ np.array([0.0, 0.0, 1.0])
            a_lin = np.cross(alpha, self.r_neck) + np.cross(w_tick, np.cross(w_tick, self.r_neck))
            if self.pose.walk_bob_hz > 0.0:
                wb = 2.0 * math.pi * self.pose.walk_bob_hz
                a_lin = a_lin + np.array([0.0, 0.08 * 9.81 * math.cos(wb * t_tick), 0.18 * 9.81 * math.sin(2.0 * wb * t_tick)])
            a_body = g_body + a_lin / 9.80665

            g_chip = (
                self._body_to_chip(np.degrees(w_tick)) * self.gscale_err
                + self.gyro_bias_dps
                + self.rng.normal(0.0, self.gyro_noise_dps, size=3)
            )
            a_chip = self._body_to_chip(a_body) + self.rng.normal(0.0, self.acc_noise_g, size=3)
            self._fifo.append((g_chip.tolist(), a_chip.tolist()))

            self._R_sample = R_tick
            self._w_last = w_tick
            self._sample_idx += 1
            self._t_next_sample = self._t0 + (self._sample_idx + 1) * self.dt

            if t_tick >= self._t_next_drain - 1e-9:
                self._drain_fifo(t_tick)

        if self._fifo and t_target >= self._t_next_drain - 1e-9:
            self._drain_fifo(t_target)

        self._t_last = t_target
        self._R_last = R_end

    def read(self, t_s: float | None = None) -> dict:
        """Return dict matching exact `src/imu_pi.py PiImu.state()` (unwrapped heading, pitch, roll, rate, ok)."""
        t = self.clock.t_s if t_s is None else float(t_s)
        t_want = t - self.skew_s
        # Latest drained FIFO state at or before t_want
        st = self._states[0]
        for i in range(len(self._states) - 1, -1, -1):
            if self._states[i][0] <= t_want + 1e-9:
                st = self._states[i]
                break
        _, h, p, r, rate = st
        return dict(heading=h, pitch=p, roll=r, rate=rate, ok=True)


class PilotController:
    """Closed-loop human head-turn model chasing the live OSD crosshair (or scanning when WEAK).

    Models reaction lag (`lag_s`), smooth angular acceleration, max head turn rate (`max_rate_dps`),
    optional search pan, realistic head roll coupling, and optional rapid head-flick disturbances.
    """

    def __init__(self, pose: HelmetPose, lag_s: float = 0.22, kp: float = 2.6,
                 max_rate_dps: float = 90.0, max_accel_dps2: float = 320.0,
                 search_rate_dps: float = 55.0, search_dir: float = -1.0,
                 track_el: bool = True, roll_from_turn: float = 0.0,
                 roll_bias_deg: float = 0.0,
                 flick_events: list[tuple[float, float, float]] | None = None):
        self.pose = pose
        self.lag_s = float(lag_s)
        self.kp = float(kp)
        self.max_rate_dps = float(max_rate_dps)
        self.max_accel_dps2 = float(max_accel_dps2)
        self.search_rate_dps = float(search_rate_dps)
        self.search_dir = float(search_dir)  # -1 = pan left (heading decreases), +1 = pan right
        self.track_el = bool(track_el)
        self.roll_from_turn = float(roll_from_turn)  # deg of roll per 100 dps yaw turn
        self.roll_bias_deg = float(roll_bias_deg)
        # Optional list of (t_start, t_end, yaw_rate_dps) rapid head flicks (e.g. 220 dps look-away)
        self.flick_events = list(flick_events) if flick_events else []
        self._rate_h = 0.0
        self._rate_p = 0.0
        self._osd_hist: collections.deque[tuple[float, float | None, float | None]] = collections.deque(maxlen=2000)

    def push_osd(self, t_s: float, brg_left_deg: float | None, el_up_deg: float | None):
        """Record OSD cue (`brg_left_deg`: head_app internal + = left; None = WEAK / searching)."""
        self._osd_hist.append((float(t_s), brg_left_deg, el_up_deg))

    def _delayed_cue(self, t_s: float) -> tuple[float | None, float | None]:
        t_want = t_s - self.lag_s
        if not self._osd_hist or t_want < self._osd_hist[0][0]:
            return None, None
        for i in range(len(self._osd_hist) - 1, -1, -1):
            if self._osd_hist[i][0] <= t_want:
                return self._osd_hist[i][1], self._osd_hist[i][2]
        return None, None

    def step(self, t_s: float, dt_s: float, searching: bool = False):
        """Advance head heading, pitch, and optional roll over `dt_s` chasing delayed OSD cues."""
        if dt_s <= 0.0:
            return
        # Check if a scripted rapid human head flick is active right now
        flick_rate = None
        for t0, t1, r_dps in self.flick_events:
            if t0 <= t_s <= t1:
                flick_rate = float(r_dps)
                break

        brg, el = self._delayed_cue(t_s)
        if flick_rate is not None:
            cmd_h = flick_rate
            cmd_p = 0.0
        elif searching or brg is None:
            cmd_h = self.search_dir * self.search_rate_dps if searching else 0.0
            cmd_p = -1.0 * self.pose.pitch_deg  # relax pitch gently toward horizon
        else:
            # brg > 0 means source is to the LEFT -> pilot turns head LEFT -> heading_deg DECREASES!
            cmd_h = max(-self.max_rate_dps, min(self.max_rate_dps, -self.kp * brg))
            if abs(brg) < 1.0:
                cmd_h = 0.0
            if self.track_el and el is not None:
                # el > 0 means source is ABOVE -> pilot pitches UP -> pitch_deg INCREASES
                cmd_p = max(-35.0, min(35.0, 1.4 * el))
            else:
                cmd_p = 0.0

        max_dv = self.max_accel_dps2 * dt_s
        dh = max(-max_dv, min(max_dv, cmd_h - self._rate_h))
        self._rate_h += dh
        self.pose.heading_deg = wrap180(self.pose.heading_deg + self._rate_h * dt_s)

        dp = max(-max_dv, min(max_dv, cmd_p - self._rate_p))
        self._rate_p += dp
        self.pose.pitch_deg = max(-30.0, min(45.0, self.pose.pitch_deg + self._rate_p * dt_s))

        if self.roll_from_turn != 0.0 or self.roll_bias_deg != 0.0:
            target_roll = self.roll_bias_deg + self.roll_from_turn * (self._rate_h / 100.0)
            target_roll = max(-25.0, min(25.0, target_roll))
            alpha_r = min(1.0, dt_s / 0.12)
            self.pose.roll_deg = self.pose.roll_deg + alpha_r * (target_roll - self.pose.roll_deg)


def make_flyby_trajectory(dist_m: float = 500.0, speed_mps: float = 35.0,
                          x0_m: float = -420.0, z_start: float = 20.0,
                          vz_mps: float = 5.0) -> Callable[[float], tuple[float, float, float]]:
    """Cross-FOV linear flyby at `dist_m` forward, moving from right (-y) to left (+y) or vice versa."""
    def pos(t_s: float) -> tuple[float, float, float]:
        # World: +x = forward, +y = left. Moving from y = +420 (left) -> -420 (right)
        y = -(x0_m + speed_mps * t_s)
        z = z_start + vz_mps * t_s
        return (dist_m, y, z)
    return pos


def make_close_flyby_trajectory(min_dist_m: float = 25.0, start_dist_m: float = 500.0,
                                speed_mps: float = 40.0, pass_t_s: float = 12.0,
                                alt_m: float = 18.0) -> Callable[[float], tuple[float, float, float]]:
    """Inbound -> 25 m close pass -> outbound trajectory producing a ~+26 dB RF power swing."""
    def pos(t_s: float) -> tuple[float, float, float]:
        dt = t_s - pass_t_s
        # Drone flies along a line skewed slightly off nose so it stays inside front FOV during the pass
        x = max(min_dist_m, min_dist_m + abs(dt) * speed_mps * 0.96)
        y = -dt * speed_mps * 0.25  # gentle lateral sweep across FOV
        z = alt_m + 0.04 * x
        return (min(start_dist_m + 50.0, x), y, z)
    return pos
