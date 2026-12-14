"""2D measured Maple 14 dBi patch antenna pattern, 3D helmet array, and simulated table calibration.

Coordinate & sign conventions (matching AGENTS.md & src/head_app.py):
  - Helmet frame: +x = forward, +y = left, +z = up
  - Azimuth `az_deg`: + = target to the LEFT (matches head_app internal bearing / C3 pan)
  - Elevation `el_deg`: + = target ABOVE helmet front
  - Inverted-T ports (HMC7992 RF1..RF4 = R, U, C, L): az0 (R) at -splay, el (U) at (0, +el_tilt), c (C) at 0, az1 (L) at +splay
"""
from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

import df_live
import head_app

# Wide-angle + backlobe envelope from cal/df_pattern_20261024_1406.json (Maple 14 dBi, 0..115 deg)
# plus realistic rear-hemisphere backlobe (-18..-24 dB from 120..180 deg).
_CANON_THETA = np.array([
    0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0,
    55.0, 60.0, 70.0, 80.0, 90.0, 105.0, 120.0, 150.0, 180.0,
])
_CANON_GAIN_DB = np.array([
    0.0, -0.3, -1.0, -2.0, -3.2, -5.0, -7.8, -11.8, -16.5, -18.0, -14.8,
    -12.6, -12.0, -13.5, -15.5, -16.8, -17.5, -19.5, -22.0, -24.0,
])


def _unit_vec(az_deg: float, el_deg: float) -> np.ndarray:
    az = math.radians(az_deg)
    el = math.radians(el_deg)
    ce = math.cos(el)
    return np.array([ce * math.cos(az), ce * math.sin(az), math.sin(el)], dtype=np.float64)


class MaplePatch2D:
    """Single Maple 14 dBi patch radiation pattern in antenna-local (az_loc, el_loc, theta).

    Supports:
      - `canonical()`: clean symmetric pattern derived from our measured Maple 14 dBi sweeps
        (~36 deg HPBW, -18 dB first null at 45 deg, -12 dB sidelobe at 60 deg, -17..-24 dB backlobe).
      - `from_measured()`: authentic 2D (az, el) measured helmet grid from
        cal/head_grid_20261126_0921.json (with real sidelobe asymmetry & az/el coupling),
        blended cleanly into the wide-angle/backlobe envelope beyond 50 deg.
    """

    def __init__(self, az_grid: np.ndarray | None = None, el_grid: np.ndarray | None = None,
                 gain_2d: np.ndarray | None = None, name: str = "canonical"):
        self.name = name
        self.az_grid = az_grid
        self.el_grid = el_grid
        self.gain_2d = gain_2d

    @classmethod
    def canonical(cls) -> "MaplePatch2D":
        return cls(name="canonical_maple_14dbi")

    @classmethod
    def from_measured(cls, grid_path: Path | str | None = None) -> "MaplePatch2D":
        """Extract 2D (az, el) single-patch pattern from cal/head_grid_20261126_0921.json (`snr_el`)."""
        p = Path(grid_path) if grid_path else (ROOT / "cal" / "head_grid_20261126_0921.json")
        if not p.exists():
            return cls.canonical()
        g = json.loads(p.read_text())
        pts = g["points"]
        src_az = float(g.get("src_az", 0.0))
        src_elev = float(g.get("src_elev", 0.0))
        upside = bool(g.get("upside_down", False))

        def _pt_az(pt: dict) -> float:
            pan = float(pt["pan"])
            return round((pan - src_az) if upside else (src_az - pan), 1)

        tilts = sorted(set(round(float(pt["tilt"]), 1) for pt in pts))
        azs = np.array(sorted(set(_pt_az(pt) for pt in pts)), dtype=np.float64)
        el_rows = []
        mat = []
        for t in tilts:
            sub = {_pt_az(pt): pt for pt in pts if round(float(pt["tilt"]), 1) == t}
            els = [-(src_elev - float(pt["pitch"])) if upside else (src_elev - float(pt["pitch"]))
                   for pt in sub.values()]
            el_rows.append(float(np.median(els)))
            mat.append([float(sub[a]["snr_el"]) for a in azs])

        el_arr = np.array(el_rows, dtype=np.float64)
        order = np.argsort(el_arr)
        el_arr = el_arr[order]
        grid = np.array(mat, dtype=np.float64)[order]

        # Center azimuth on the main-lobe centroid (within +-20 deg) and normalize each el row's
        # boresight peak to the true far-field vertical pattern (removing the 1 m table lever-arm
        # distance swing on the top-mounted snr_el patch, while preserving all real 2D azimuth
        # sidelobes, null depths, and el-dependent horizontal asymmetry from the measured grid).
        mid_row = int(np.argmin(np.abs(el_arr - 5.0)))
        near = np.abs(azs) <= 20.0
        w = 10.0 ** ((grid[mid_row, near] - float(np.max(grid[mid_row, near]))) / 10.0)
        az_center = float(np.sum(azs[near] * w) / np.sum(w))
        az_centered = azs - az_center
        el_centered = el_arr - 10.0  # nominal el_ant tilt relative to helmet front

        for r_i, el_loc in enumerate(el_centered):
            row_peak = float(np.max(grid[r_i, near]))
            target_peak = float(np.interp(abs(el_loc), _CANON_THETA, _CANON_GAIN_DB))
            grid[r_i, :] = (grid[r_i, :] - row_peak) + target_peak
        inst = cls(az_grid=az_centered, el_grid=el_centered, gain_2d=grid, name=f"measured_2d:{p.name}")
        # Re-normalize strictly so boresight gain_db(0, 0, 0) == 0.0 dB while preserving relative 2D shape
        g0 = inst.gain_db(0.0, 0.0, 0.0)
        inst.gain_2d = inst.gain_2d - g0
        return inst

    def gain_db(self, az_loc_deg: float, el_loc_deg: float, theta_deg: float) -> float:
        """Return single-patch gain (dB relative to boresight = 0 dB)."""
        env = float(np.interp(theta_deg, _CANON_THETA, _CANON_GAIN_DB))
        if self.gain_2d is None:
            return env

        # Bilinear lookup inside measured 2D box, smoothly blending to wide-angle envelope outside
        az_lo, az_hi = float(self.az_grid[0]), float(self.az_grid[-1])
        el_lo, el_hi = float(self.el_grid[0]), float(self.el_grid[-1])

        az_c = min(max(az_loc_deg, az_lo), az_hi)
        el_c = min(max(el_loc_deg, el_lo), el_hi)
        i_el = int(np.searchsorted(self.el_grid, el_c)) - 1
        i_el = max(0, min(i_el, len(self.el_grid) - 2))
        i_az = int(np.searchsorted(self.az_grid, az_c)) - 1
        i_az = max(0, min(i_az, len(self.az_grid) - 2))

        t_el = (el_c - self.el_grid[i_el]) / max(self.el_grid[i_el + 1] - self.el_grid[i_el], 1e-6)
        t_az = (az_c - self.az_grid[i_az]) / max(self.az_grid[i_az + 1] - self.az_grid[i_az], 1e-6)
        g00 = self.gain_2d[i_el, i_az]
        g01 = self.gain_2d[i_el, i_az + 1]
        g10 = self.gain_2d[i_el + 1, i_az]
        g11 = self.gain_2d[i_el + 1, i_az + 1]
        g_meas = (1 - t_el) * ((1 - t_az) * g00 + t_az * g01) + t_el * ((1 - t_az) * g10 + t_az * g11)

        # Compute margin outside measured box (in degrees); blend smoothly over 12 deg
        d_az = max(0.0, az_lo - az_loc_deg, az_loc_deg - az_hi)
        d_el = max(0.0, el_lo - el_loc_deg, el_loc_deg - el_hi)
        d_out = math.hypot(d_az, d_el)
        if theta_deg > 90.0:
            d_out = max(d_out, theta_deg - 70.0)
        blend = min(1.0, d_out / 12.0)
        return float((1.0 - blend) * g_meas + blend * env)


@dataclass
class AntennaPort:
    """One physical patch antenna on the helmet."""
    name: str              # "az0" (R), "c" (C), "az1" (L), "el" (U)
    az_squint_deg: float   # + = pointed left (az1), - = pointed right (az0)
    el_tilt_deg: float     # + = tilted up
    gain_offset_db: float = 0.0   # coax/switch insertion loss mismatch
    pos_m: tuple[float, float, float] = (0.0, 0.0, 0.0)  # relative position (x_fwd, y_left, z_up) in meters
    bw_scale: float = 1.0         # per-patch beamwidth manufacturing tolerance (e.g. 0.96..1.04)
    freq_slope_db_per_100mhz: float = 0.0  # per-port VSWR/coax slope across 5.64-5.96 GHz

    def __post_init__(self):
        az = math.radians(self.az_squint_deg)
        el = math.radians(self.el_tilt_deg)
        self._ef = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
        self._el = np.array([-math.sin(az), math.cos(az), 0.0])
        self._eu = np.cross(self._ef, self._el)
        self._pos = np.array(self.pos_m, dtype=np.float64)

    def local_angles(self, u_tgt: np.ndarray) -> tuple[float, float, float]:
        """Return (az_loc_deg, el_loc_deg, theta_deg) in this patch's local frame."""
        x = float(np.dot(u_tgt, self._ef))
        y = float(np.dot(u_tgt, self._el))
        z = float(np.dot(u_tgt, self._eu))
        az_loc = math.degrees(math.atan2(y, x))
        el_loc = math.degrees(math.atan2(z, math.hypot(x, y)))
        theta = math.degrees(math.acos(max(-1.0, min(1.0, x))))
        return az_loc, el_loc, theta

    def steering_phase(self, u_tgt: np.ndarray, freq_mhz: float = 5800.0) -> complex:
        """Exact plane-wave spatial phase exp(+j * 2*pi/lambda * dot(u_tgt, pos_m)) at this patch."""
        lam = 299.792458 / max(float(freq_mhz), 100.0)
        ph = (2.0 * math.pi / lam) * float(np.dot(u_tgt, self._pos))
        return complex(math.cos(ph), math.sin(ph))


class AntennaArray:
    """Multi-antenna helmet array with 3D geometry, head shadowing, frequency tilt, and simulated table cal."""

    def __init__(self, ports: list[AntennaPort], pattern: MaplePatch2D | None = None,
                 head_shadow: bool = True, rear_ripple_db: float = 1.5,
                 rear_c_shadow_db: float = 0.0, rear_seed: int | None = None):
        self.ports = {p.name: p for p in ports}
        self.port_order = [p.name for p in ports]
        self.pattern = pattern or MaplePatch2D.canonical()
        self.head_shadow = head_shadow
        self.rear_ripple_db = float(rear_ripple_db)
        self.rear_c_shadow_db = float(rear_c_shadow_db)
        # Optional randomized multi-harmonic rear/sidelobe diffraction perturbations (for 360-deg Monte Carlo)
        self._rear_harmonics: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}
        if rear_seed is not None:
            rng = np.random.default_rng(rear_seed)
            for p in ports:
                freqs = np.array([2.0, 3.0, 5.0])
                amps = rng.uniform(0.3, 1.0, size=3)
                amps *= self.rear_ripple_db / max(float(np.sum(amps)), 1e-6)
                phases = rng.uniform(0.0, 2.0 * math.pi, size=3)
                self._rear_harmonics[p.name] = (freqs, amps, phases)

    def gains_db(self, az_deg: float, el_deg: float, freq_mhz: float = 5800.0) -> dict[str, float]:
        """Return {port_name: gain_db} for a target at helmet-frame (az_deg, el_deg) and `freq_mhz`."""
        u = _unit_vec(az_deg, el_deg)
        az_wrap = ((az_deg + 180.0) % 360.0) - 180.0
        # 3D angle from helmet forward +x: continuous everywhere on S^2, identical to |az_wrap| at el=0,
        # and vanishing cleanly near zenith/nadir (u[0] -> 0 -> rear_ang -> 90 deg -> rear_frac = 0).
        rear_ang = math.degrees(math.acos(max(-1.0, min(1.0, float(u[0])))))
        rear_frac = 0.0
        if self.head_shadow and rear_ang > 100.0:
            rear_frac = min(1.0, (rear_ang - 100.0) / 40.0)
        rear_loss = -8.0 * rear_frac
        f_scale = float(freq_mhz) / 5800.0  # higher freq -> slightly narrower physical patch beam
        df_100 = (float(freq_mhz) - 5800.0) / 100.0

        out = {}
        for nm, port in self.ports.items():
            az_loc, el_loc, theta = port.local_angles(u)
            sc = f_scale * port.bw_scale
            g = self.pattern.gain_db(az_loc * sc, el_loc * sc, min(180.0, theta * sc))
            g += port.gain_offset_db + port.freq_slope_db_per_100mhz * df_100
            # Rear/temple diffraction asymmetry when target is behind helmet
            if rear_frac > 0.0:
                if nm in self._rear_harmonics:
                    freqs, amps, phases = self._rear_harmonics[nm]
                    rad = math.radians(az_wrap)
                    asym = float(np.sum(amps * np.sin(freqs * rad + phases)))
                else:
                    asym = self.rear_ripple_db * math.sin(math.radians(az_wrap * 2.0 + port.az_squint_deg * 3.0))
                # Optional deeper skull shadow on center patch C (temples diffract around edges to L & R)
                c_extra = -self.rear_c_shadow_db * rear_frac if nm == "c" else 0.0
                g += rear_loss + c_extra + asym * rear_frac
            out[nm] = float(g)
        return out

    def build_analytic_cals(self, az_span: float = 65.0, az_step: float = 1.0,
                            el_span: tuple[float, float] = (-20.0, 45.0),
                            cal_el_deg: float = 0.0):
        """Build ideal (noiseless) calibration curves matching head_app.load_cal_4ant & df_live."""
        angs = np.arange(-az_span, az_span + 1e-6, az_step)
        if "c" in self.ports:
            g_r = np.array([self.gains_db(float(a), cal_el_deg)["az0"] for a in angs])
            g_c = np.array([self.gains_db(float(a), cal_el_deg)["c"] for a in angs])
            g_l = np.array([self.gains_db(float(a), cal_el_deg)["az1"] for a in angs])
            cal4 = _trim_cal4(angs, g_r - g_c, g_l - g_c)
            els = np.arange(el_span[0], el_span[1] + 1e-6, 1.0)
            d_el = np.array([self.gains_db(0.0, float(e))["el"] - self.gains_db(0.0, float(e))["c"] for e in els])
            cal_el = df_live.monotonic_increasing(els, d_el, "sim_el_4ant")
            return cal4, cal_el
        else:
            g_r = np.array([self.gains_db(float(a), cal_el_deg)["az0"] for a in angs])
            g_l = np.array([self.gains_db(float(a), cal_el_deg)["az1"] for a in angs])
            cal2 = df_live.monotonic(angs, g_r - g_l, "sim_2ant")
            els = np.arange(el_span[0], el_span[1] + 1e-6, 1.0)
            d_el = np.array([
                self.gains_db(0.0, float(e))["el"] - 0.5 * (self.gains_db(0.0, float(e))["az0"] + self.gains_db(0.0, float(e))["az1"])
                for e in els
            ])
            cal_el = df_live.monotonic_increasing(els, d_el, "sim_el_3ant")
            return cal2, cal_el

    def simulate_table_cal(self, az_step: float = 5.0, el_rows: tuple[float, ...] = (-10.0, 0.0, 10.0, 20.0, 30.0),
                           snr_noise_db: float = 0.6, pitch_bias_deg: float = 1.5,
                           isolation_db: float = 99.0, seed: int = 7):
        """Simulate an imperfect bench table calibration and extract curves via real head_app logic.

        Includes measurement noise, finite grid step, switch leakage during cal, and a slight
        table pitch offset — matching what happens on the C3 calibration table.
        """
        rng = np.random.default_rng(seed)
        angs = np.arange(-60.0, 60.0 + 1e-6, az_step)
        leak_lin = 10.0 ** (-isolation_db / 20.0) if isolation_db < 90.0 else 0.0
        leak_ph = rng.uniform(0.0, 2.0 * math.pi, size=(4, 4))

        def meas_point(az: float, el: float) -> dict[str, float]:
            gs = self.gains_db(az, el)
            # Apply switch leakage coherently with random RF path phase (worst-case realistic bench)
            names = self.port_order
            amps = {nm: 10.0 ** (gs[nm] / 20.0) * np.exp(1j * rng.uniform(0, 2 * math.pi)) for nm in names}
            out = {}
            for i, nm in enumerate(names):
                v = amps[nm]
                if leak_lin > 0.0:
                    for j, onm in enumerate(names):
                        if i != j:
                            v = v + leak_lin * np.exp(1j * leak_ph[i, j]) * amps[onm]
                db = 20.0 * math.log10(max(abs(v), 1e-6)) + float(rng.normal(0.0, snr_noise_db))
                out[nm] = db
            return out

        # Azimuth row taken near el = pitch_bias_deg
        rc_list, lc_list, ddb_list = [], [], []
        for a in angs:
            m = meas_point(float(a), pitch_bias_deg)
            ddb_list.append(m["az0"] - m["az1"])
            if "c" in self.ports:
                rc_list.append(m["az0"] - m["c"])
                lc_list.append(m["az1"] - m["c"])

        # Elevation rows averaged across |az| <= 10 deg (matching head_app.save_el_cal)
        el_vals = []
        el_angs = []
        for e in el_rows:
            pts_e = [meas_point(float(a), float(e) + pitch_bias_deg) for a in (-10.0, -5.0, 0.0, 5.0, 10.0)]
            if "c" in self.ports:
                d_e = float(np.median([p["el"] - p["c"] for p in pts_e]))
            else:
                d_e = float(np.median([p["el"] - 0.5 * (p["az0"] + p["az1"]) for p in pts_e]))
            el_angs.append(float(e))
            el_vals.append(d_e)

        cal_el = df_live.monotonic_increasing(np.array(el_angs), np.array(el_vals), "sim_table_el")
        if "c" in self.ports:
            cal4 = _trim_cal4(angs, np.array(rc_list), np.array(lc_list))
            return cal4, cal_el
        return df_live.monotonic(angs, np.array(ddb_list), "sim_table_2ant"), cal_el


def _trim_cal4(angs: np.ndarray, rc: np.ndarray, lc: np.ndarray):
    """Exact same sidelobe-foldback trimming as head_app.load_cal_4ant."""
    order = np.argsort(angs)
    angs, rc, lc = angs[order], rc[order], lc[order]
    i0 = int(np.argmin(np.abs(angs)))
    lo = int(np.argmax(rc[:i0 + 1])) if i0 > 0 else 0
    hi = i0 + int(np.argmax(lc[i0:])) if i0 < len(angs) - 1 else len(angs) - 1
    if hi - lo >= 2:
        angs, rc, lc = angs[lo:hi + 1], rc[lo:hi + 1], lc[lo:hi + 1]
    dense = np.arange(float(angs[0]), float(angs[-1]) + 1e-6, 0.5)
    return (dense, np.interp(dense, angs, rc), np.interp(dense, angs, lc))


_PORT_ALIASES: dict[str, str] = {
    "r": "az0",
    "az0": "az0",
    "l": "az1",
    "az1": "az1",
    "c": "c",
    "u": "el",
    "el": "el",
}
_DEFAULT_INVERTED_T_ORDER: tuple[str, ...] = ("az0", "el", "c", "az1")


def _parse_port_order(port_order: str | tuple[str, ...] | list[str] | None) -> list[str]:
    """Parse an HMC7992 RF1..RF4 port order (e.g. 'U,R,L,C' or ('el', 'az0', 'az1', 'c'))."""
    if port_order is None:
        return list(_DEFAULT_INVERTED_T_ORDER)
    if isinstance(port_order, str):
        s = port_order.strip()
        if "," in s:
            raw = [tok.strip() for tok in s.split(",") if tok.strip()]
        elif len(s) == 4 and set(s.lower()).issubset({"r", "l", "c", "u"}):
            raw = list(s)
        else:
            raw = s.split()
    else:
        raw = [str(tok).strip() for tok in port_order]
    out: list[str] = []
    for tok in raw:
        key = tok.lower()
        if key not in _PORT_ALIASES:
            raise ValueError(f"Unknown antenna port token: {tok!r} (expected R/az0, L/az1, C/c, U/el)")
        out.append(_PORT_ALIASES[key])
    if len(out) != 4 or set(out) != set(_DEFAULT_INVERTED_T_ORDER):
        raise ValueError(f"port_order must contain all 4 ports once, got {port_order!r} -> {out}")
    return out


def inverted_t_array(splay_deg: float = 30.0, el_tilt_deg: float = 25.0,
                     pattern: MaplePatch2D | None = None,
                     gain_offsets: dict[str, float] | None = None,
                     squint_errors: dict[str, float] | None = None,
                     bw_scales: dict[str, float] | None = None,
                     freq_slopes: dict[str, float] | None = None,
                     head_shadow: bool = True,
                     rear_ripple_db: float = 1.5,
                     rear_c_shadow_db: float = 0.0,
                     rear_seed: int | None = None,
                     port_order: str | tuple[str, ...] | list[str] | None = None) -> AntennaArray:
    """Build 4-antenna Inverted-T array in HMC7992 RF1..RF4 order.

    Default `port_order=None` uses `R,U,C,L` (`az0, el, c, az1`), matching `head_app.DEFAULT_SP4T_MAP`
    (`docs/HMC7992.pdf` Fig. 4 & 8-12). Pass e.g. `port_order="U,R,L,C"` or `("el", "az0", "az1", "c")`
    to match a helmet wired with a different HMC7992 RF1..RF4 pin order so `asymmetric_iso=True`
    models true adjacent-pin QFN coupling.
    """
    go = gain_offsets or {}
    se = squint_errors or {}
    bs = bw_scales or {}
    fs = freq_slopes or {}
    ports_by_name = {
        "az0": AntennaPort("az0", -splay_deg + se.get("az0", 0.0), 0.0, go.get("az0", 0.0), (0.00, -0.075, 0.00),
                           bw_scale=bs.get("az0", 1.0), freq_slope_db_per_100mhz=fs.get("az0", 0.0)),
        "el":  AntennaPort("el",   0.0       + se.get("el",  0.0), el_tilt_deg, go.get("el", 0.0), (0.01, 0.000, 0.085),
                           bw_scale=bs.get("el",  1.0), freq_slope_db_per_100mhz=fs.get("el",  0.0)),
        "c":   AntennaPort("c",    0.0       + se.get("c",   0.0), 0.0, go.get("c",   0.0), (0.02,  0.000, 0.00),
                           bw_scale=bs.get("c",   1.0), freq_slope_db_per_100mhz=fs.get("c",   0.0)),
        "az1": AntennaPort("az1", +splay_deg + se.get("az1", 0.0), 0.0, go.get("az1", 0.0), (0.00, +0.075, 0.00),
                           bw_scale=bs.get("az1", 1.0), freq_slope_db_per_100mhz=fs.get("az1", 0.0)),
    }
    order = _parse_port_order(port_order)
    ports = [ports_by_name[nm] for nm in order]
    return AntennaArray(
        ports, pattern=pattern, head_shadow=head_shadow,
        rear_ripple_db=rear_ripple_db, rear_c_shadow_db=rear_c_shadow_db, rear_seed=rear_seed,
    )


def field_helmet_20261206_array(freq_band: str = "r1_5658",
                                pattern: MaplePatch2D | None = None,
                                splay_deg: float = 30.0,
                                el_tilt_deg: float = 25.0,
                                port_order: str | tuple[str, ...] | list[str] = "U,R,L,C",
                                gain_offsets: dict[str, float] | None = None,
                                bw_scales: dict[str, float] | None = None,
                                **kwargs) -> AntennaArray:
    """Active 6 Dec 2026 4-antenna helmet build (HMC7992 `U,R,L,C` order + field-fitted port gains/beamwidths).

    Measured from 2026-12-06 GPS outdoor flights (Pack 1 LOG00019 + Pack 2 LOG00020 at R1 5658 MHz):
      - Port order: `U,R,L,C` (`el, az0, az1, c`)
      - Relative port gain offsets vs C: `R=+0.10`, `C=0.00`, `L=+2.08`, `U=+3.48` dB
      - Beamwidth scales at `freq_band="r1_5658"`: `R=0.88`, `C=0.92`, `L=0.92`, `U=1.00`
        (use `freq_band="nominal"` for unity 5.8 GHz band-center beamwidth scales).
    """
    pat = pattern if pattern is not None else MaplePatch2D.from_measured()
    go = {"az0": +0.10, "c": 0.0, "az1": +2.08, "el": +3.48} if gain_offsets is None else dict(gain_offsets)
    if bw_scales is not None:
        bs = dict(bw_scales)
    elif freq_band == "r1_5658":
        bs = {"az0": 0.88, "c": 0.92, "az1": 0.92, "el": 1.00}
    elif freq_band in ("nominal", "5800", "band_center"):
        bs = {"az0": 1.0, "c": 1.0, "az1": 1.0, "el": 1.0}
    else:
        raise ValueError(f"Unknown freq_band: {freq_band!r} (expected 'r1_5658' or 'nominal')")
    return inverted_t_array(
        splay_deg=splay_deg,
        el_tilt_deg=el_tilt_deg,
        pattern=pat,
        gain_offsets=go,
        bw_scales=bs,
        port_order=port_order,
        **kwargs,
    )


def legacy_3ant_array(splay_deg: float = 20.0, el_tilt_deg: float = 20.0,
                      pattern: MaplePatch2D | None = None,
                      head_shadow: bool = True) -> AntennaArray:
    """Build legacy 3-antenna array: R (-splay), L (+splay), U (0 az, +el_tilt)."""
    ports = [
        AntennaPort("az0", -splay_deg, 0.0, 0.0, (0.0, -0.07, 0.0)),
        AntennaPort("az1", +splay_deg, 0.0, 0.0, (0.0, +0.07, 0.0)),
        AntennaPort("el",   0.0, el_tilt_deg, 0.0, (0.0, 0.0, 0.08)),
    ]
    return AntennaArray(ports, pattern=pattern, head_shadow=head_shadow)
