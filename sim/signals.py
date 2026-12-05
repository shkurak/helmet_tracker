"""Baseband 20 MS/s signal sources: synthetic dynamic PAL FM, real IQ replay, and interferers."""
from __future__ import annotations

import math
from pathlib import Path
import numpy as np

FS_HZ = 20_000_000.0
ROOT = Path(__file__).resolve().parent.parent

DEFAULT_REAL_FPV = ROOT / "captures" / "fpv_2026-11-12" / "E3_500mW_2m_clean17s.cs8"
DEFAULT_REAL_FPV_ROT = ROOT / "captures" / "fpv_2026-11-12" / "E3_500mW_2m_rotA.cs8"
DEFAULT_REAL_MAVIC = ROOT / "captures" / "mavic_2026-10-13" / "mavic_5819M5_20Msps_20261013_134317.cs8"
DEFAULT_REAL_A8 = ROOT / "captures" / "false_fpv_2026-11-25" / "a8_ref" / "raw_first4.npz"
DEFAULT_REAL_CLUTTER = ROOT / "captures" / "false_fpv_2026-11-25" / "raw_first4.npz"


def freq_shift(x: np.ndarray, df_mhz: float, t0_s: float = 0.0) -> np.ndarray:
    """Shift complex baseband waveform `x` by `df_mhz` MHz (phase continuous in `t0_s`, exact float64 phase)."""
    xc = np.asarray(x, dtype=np.complex64)
    n = len(xc)
    if abs(df_mhz) < 1e-9 or n == 0:
        return xc
    df_hz = float(df_mhz) * 1e6
    tau = 2.0 * math.pi
    dph = tau * df_hz / FS_HZ
    ph0 = tau * ((df_hz * float(t0_s)) % 1.0)
    B = 1024
    if n <= B:
        ph = np.remainder(ph0 + dph * np.arange(n, dtype=np.float64), tau)
        rot = (np.cos(ph) + 1j * np.sin(ph)).astype(np.complex64)
        return (xc * rot).astype(np.complex64)
    q, rem = divmod(n, B)
    c_ph = np.remainder(dph * np.arange(B, dtype=np.float64), tau)
    c_rot = (np.cos(c_ph) + 1j * np.sin(c_ph)).astype(np.complex64)
    r_ph = np.remainder(ph0 + (dph * B) * np.arange(q + (1 if rem else 0), dtype=np.float64), tau)
    r_rot = (np.cos(r_ph) + 1j * np.sin(r_ph)).astype(np.complex64)
    out = np.empty(n, dtype=np.complex64)
    out[:q * B] = ((xc[:q * B].reshape(q, B) * c_rot[None, :]) * r_rot[:q, None]).reshape(-1)
    if rem:
        out[q * B:] = xc[q * B:] * (r_rot[q] * c_rot[:rem])
    return out


def cw_tone(n_samples: int, df_mhz: float, amp: float = 1.0, ph0_rad: float = 0.0) -> np.ndarray:
    """Generate a phase-accurate complex CW tone at `df_mhz` (float64 phase, >150 dB SFDR)."""
    n = int(n_samples)
    if n == 0:
        return np.zeros(0, dtype=np.complex64)
    tau = 2.0 * math.pi
    dph = tau * (float(df_mhz) * 1e6) / FS_HZ
    ph0 = float(ph0_rad) % tau
    B = 1024
    if n <= B:
        ph = np.remainder(ph0 + dph * np.arange(n, dtype=np.float64), tau)
        return (float(amp) * (np.cos(ph) + 1j * np.sin(ph))).astype(np.complex64)
    q, rem = divmod(n, B)
    c_ph = np.remainder(dph * np.arange(B, dtype=np.float64), tau)
    c_rot = (np.cos(c_ph) + 1j * np.sin(c_ph)).astype(np.complex64)
    r_ph = np.remainder(ph0 + (dph * B) * np.arange(q + (1 if rem else 0), dtype=np.float64), tau)
    r_rot = (float(amp) * (np.cos(r_ph) + 1j * np.sin(r_ph))).astype(np.complex64)
    out = np.empty(n, dtype=np.complex64)
    out[:q * B] = (r_rot[:q, None] * c_rot[None, :]).reshape(-1)
    if rem:
        out[q * B:] = r_rot[q] * c_rot[:rem]
    return out


_FFTFREQ_MHZ_CACHE: dict[int, np.ndarray] = {}


def _fftfreq_mhz(n: int) -> np.ndarray:
    f = _FFTFREQ_MHZ_CACHE.get(n)
    if f is None:
        f = np.fft.fftfreq(n, 1.0 / FS_HZ) / 1e6
        if len(_FFTFREQ_MHZ_CACHE) < 32:
            _FFTFREQ_MHZ_CACHE[n] = f
    return f


def shift_anti_alias_2x(x_base: np.ndarray, df_mhz: float, t0_s: float = 0.0) -> np.ndarray:
    """Anti-aliased baseband shift of `x_base` by `df_mhz` with brickwall |f| <= 10 MHz.

    Pre-masks `X(f)` to `{f in [-10, +10] : |f + df_mhz| <= 10}` before shifting by `df_mhz`
    in float64 phase — mathematically equivalent to 2x (40 MS/s) upsample -> shift -> brickwall
    `|f2| <= 10 MHz` -> 2x decimate (>-150 dB OOB rejection) at ~3.5x lower FFT cost.
    The single AD9363 analog 3rd-order Butterworth baseband LPF is applied once downstream.
    """
    n = len(x_base)
    if n == 0 or abs(df_mhz) < 1e-9:
        return x_base.astype(np.complex64, copy=False)
    if abs(df_mhz) >= 19.999:
        return np.zeros(n, dtype=np.complex64)
    f = _fftfreq_mhz(n)
    mask = np.abs(f + float(df_mhz)) <= 10.0
    if not np.any(mask):
        return np.zeros(n, dtype=np.complex64)
    x_pre = np.fft.ifft(np.fft.fft(x_base) * mask)
    return freq_shift(x_pre, float(df_mhz), t0_s=t0_s)


def periodic_duty_frac(t0_s: float, dur_s: float, period_s: float, duty_s: float,
                       phase_offset_s: float = 0.0) -> float:
    """Exact fraction of `[t0_s, t0_s + dur_s]` where `(t + phase_offset_s) % period_s < duty_s`."""
    d_eff = max(0.0, min(float(duty_s), float(period_s)))
    if d_eff <= 0.0 or period_s <= 0.0:
        return 0.0
    if d_eff >= period_s:
        return 1.0
    if dur_s <= 0.0:
        return 1.0 if ((t0_s + phase_offset_s) % period_s) < d_eff else 0.0
    a = float(t0_s) + float(phase_offset_s)
    b = a + float(dur_s)
    k0 = math.floor(a / period_s)
    k1 = math.floor(b / period_s)
    on = 0.0
    if k1 - k0 > 2:
        on += (k1 - k0 - 1) * d_eff
        ks = (k0, k1)
    else:
        ks = range(k0, k1 + 1)
    for k in ks:
        s0 = k * period_s
        s1 = s0 + d_eff
        lo = max(a, s0)
        hi = min(b, s1)
        if hi > lo:
            on += hi - lo
    return max(0.0, min(1.0, on / float(dur_s)))


def _periodic_intervals(t0_s: float, t1_s: float, period_s: float, duty_s: float,
                        phase_offset_s: float = 0.0) -> list[tuple[float, float]]:
    d_eff = max(0.0, min(float(duty_s), float(period_s)))
    if d_eff <= 0.0 or period_s <= 0.0 or t1_s <= t0_s:
        return []
    k0 = math.floor((t0_s + phase_offset_s) / period_s)
    k1 = math.floor((t1_s + phase_offset_s) / period_s)
    out = []
    for k in range(k0, k1 + 1):
        s0 = k * period_s - phase_offset_s
        s1 = s0 + d_eff
        lo = max(t0_s, s0)
        hi = min(t1_s, s1)
        if hi > lo:
            out.append((lo, hi))
    return out


class PalFmSignal:
    """Synthetic 20 MS/s dynamic PAL composite FM FPV video signal.

    Models H-sync (-4.0 MHz), back porch (-2.0 MHz), active video (-2.0..+3.8 MHz) across
    4 dynamically changing scenes, non-ideal VTX passband ripple, and VTX frequency drift.
    """
    half_bw_mhz: float = 4.5

    def __init__(self, freq_drift_mhz: float = 0.0, vtx_ripple_db: float = 0.8,
                 scene_period_s: float = 0.25, realistic_pal: bool = False,
                 drift_rate_mhz_per_s: float = 0.0, seed: int = 11):
        self.freq_drift_mhz = float(freq_drift_mhz)
        self.vtx_ripple_db = float(vtx_ripple_db)
        self.scene_period_s = float(scene_period_s)
        self.realistic_pal = bool(realistic_pal)
        self.drift_rate_mhz_per_s = float(drift_rate_mhz_per_s)
        self._rng = np.random.default_rng(seed)

    def sample(self, t0_s: float, n_samples: int, lo_offset_mhz: float = 0.0) -> np.ndarray:
        t = t0_s + np.arange(n_samples, dtype=np.float64) / FS_HZ
        line_t = np.mod(t, 64e-6)
        field_p = np.mod(t, 20e-3) / 20e-3

        n_scenes = 5 if self.realistic_pal else 4
        scene = int(t0_s / self.scene_period_s) % n_scenes
        if scene == 0:
            horizon = 0.45 + 0.15 * math.sin(2.0 * math.pi * 1.3 * t0_s)
            luma = np.where(field_p < horizon, 0.90, 0.12)
        elif scene == 1:
            luma = 0.5 + 0.45 * np.sin(2.0 * math.pi * (field_p * 3.0 + line_t / 15e-6 + t0_s * 7.0))
        elif scene == 2:
            luma = 0.15 + 0.15 * np.sin(2.0 * math.pi * field_p)
        elif scene == 3:
            luma = 0.80 + 0.15 * np.cos(2.0 * math.pi * 2.0 * field_p)
        else:
            # Mid-grey overcast sky/ground band (luma ~ 0.345 -> f_dev ~ 0.0 MHz, hits zero-IF DC notch!)
            luma = np.where((field_p > 0.25) & (field_p < 0.55), 0.345, 0.78)

        f_dev_mhz = -2.0 + 5.8 * luma
        if self.realistic_pal:
            # Add 4.43 MHz PAL chroma subcarrier modulation (+-0.6 MHz) during active video
            chroma = 0.55 * np.sin(2.0 * math.pi * 4.43361875e6 * t)
            f_dev_mhz = f_dev_mhz + np.where(line_t >= 10.5e-6, chroma, 0.0)
        f_dev_mhz = np.where(line_t < 4.7e-6, -4.0, np.where(line_t < 10.5e-6, -2.0, f_dev_mhz))
        if self.realistic_pal:
            # 1.6 ms PAL vertical blanking interval (VSYNC + equalizing pulses) every 20 ms
            f_dev_mhz = np.where(field_p < 0.08, np.where(line_t < 27e-6, -4.0, -2.0), f_dev_mhz)

        drift = self.freq_drift_mhz + self.drift_rate_mhz_per_s * t0_s
        # Baseband frequency: (f_carrier + f_drift + f_dev) - (f_carrier + lo_offset)
        # Accumulate & wrap phase modulo 2*pi in float64 (zero drift), then evaluate trig in float32
        tau = 2.0 * math.pi
        f_bb_hz = (f_dev_mhz + drift - float(lo_offset_mhz)).astype(np.float64) * 1e6
        ph0 = float(self._rng.uniform(0.0, tau))
        phase = np.remainder(ph0 + (tau / FS_HZ) * np.cumsum(f_bb_hz, dtype=np.float64), tau).astype(np.float32)

        amp = (10.0 ** (0.5 * self.vtx_ripple_db * np.sin(f_dev_mhz * 0.7) / 20.0)).astype(np.float32)
        x = amp * (np.cos(phase) + 1j * np.sin(phase))
        # Normalize to unit RMS power
        rms = float(np.sqrt(np.mean(np.abs(x) ** 2)))
        return (x / np.float32(max(rms, 1e-9))).astype(np.complex64)


class RealIqReplay:
    """Zero-copy replay of real 20 MS/s IQ captures (.cs8 HackRF or .npz Pluto) with freq shift."""
    half_bw_mhz: float = 9.2

    def __init__(self, path: Path | str, npz_key: str | None = None,
                 freq_drift_mhz: float = 0.0, strip_dc: bool = True,
                 preload_s: float = 2.0):
        self.path = Path(path)
        if not self.path.exists():
            raise FileNotFoundError(f"IQ capture not found: {self.path}")
        self.freq_drift_mhz = float(freq_drift_mhz)
        self.strip_dc = bool(strip_dc)

        if self.path.suffix == ".cs8":
            n_max = int(preload_s * FS_HZ)
            raw = np.fromfile(self.path, dtype=np.int8, count=n_max * 2)
            x = (raw[0::2].astype(np.float32) + 1j * raw[1::2].astype(np.float32)) / 128.0
        elif self.path.suffix == ".npz":
            z = np.load(self.path)
            key = npz_key or sorted(z.keys())[0]
            arr = z[key]
            if arr.ndim == 2 and arr.shape[1] == 2:
                x = (arr[:, 0].astype(np.float32) + 1j * arr[:, 1].astype(np.float32)) / 2048.0
            else:
                x = arr.astype(np.complex64)
        else:
            raise ValueError(f"Unsupported IQ format: {self.path.suffix}")

        if self.strip_dc:
            x = x - np.mean(x)
        rms = float(np.sqrt(np.mean(np.abs(x) ** 2)))
        self._buf = (x / max(rms, 1e-9)).astype(np.complex64)
        self.n_total = len(self._buf)

    def sample(self, t0_s: float, n_samples: int, lo_offset_mhz: float = 0.0) -> np.ndarray:
        start = int(round(t0_s * FS_HZ)) % self.n_total
        if start + n_samples <= self.n_total:
            seg = self._buf[start:start + n_samples]
        else:
            idx = start + np.arange(n_samples, dtype=np.int64)
            seg = np.take(self._buf, idx, mode="wrap")
        df = self.freq_drift_mhz - lo_offset_mhz
        return freq_shift(seg, df, t0_s=t0_s)


class AdjacentFpvInterferer:
    """Second FPV VTX operating at `fc + offset_mhz` (e.g. +10, +15, +20, +37 MHz above target)."""
    half_bw_mhz: float = 4.5

    def __init__(self, offset_mhz: float, rel_power_db: float = 0.0,
                 az_deg: float = 0.0, el_deg: float = 0.0, seed: int = 99):
        self.offset_mhz = float(offset_mhz)
        self.rel_power_db = float(rel_power_db)
        self.az_deg = float(az_deg)
        self.el_deg = float(el_deg)
        self._sig = PalFmSignal(freq_drift_mhz=offset_mhz, vtx_ripple_db=0.6, scene_period_s=0.31, seed=seed)

    def sample(self, t0_s: float, n_samples: int, lo_offset_mhz: float = 0.0) -> np.ndarray:
        # Beyond ~18.5 MHz from LO, AD9363 analog+HB filters attenuate skirts completely
        f_bb = self.offset_mhz - float(lo_offset_mhz)
        if abs(f_bb) > 18.5:
            return np.zeros(n_samples, dtype=np.complex64)
        # If shifted signal approaches Nyquist edge, shift on 2x grid with |f| <= 10 MHz brickwall only
        # (downstream receiver front end applies the single AD9363 3rd-order Butterworth LPF)
        if abs(f_bb) + self.half_bw_mhz > 9.8:
            x0 = self._sig.sample(t0_s, n_samples, lo_offset_mhz=self.offset_mhz)
            return shift_anti_alias_2x(x0, f_bb, t0_s=t0_s)
        return self._sig.sample(t0_s, n_samples, lo_offset_mhz=lo_offset_mhz)


class WifiBurstInterferer:
    """Periodic broadband burst (e.g. 0.5 ms pulse every 5 ms like A8 room capture, or Wi-Fi OFDM)."""
    native_anti_alias: bool = True

    def __init__(self, rel_power_db: float = 2.0, period_ms: float = 5.0,
                 duty_ms: float = 0.6, bw_mhz: float = 16.0, offset_mhz: float = 0.0, seed: int = 77):
        self.rel_power_db = float(rel_power_db)
        self.period_s = period_ms * 1e-3
        self.duty_s = duty_ms * 1e-3
        self.bw_mhz = float(bw_mhz)
        self.half_bw_mhz = 0.5 * self.bw_mhz
        self.offset_mhz = float(offset_mhz)
        self._rng = np.random.default_rng(seed)

    def active_frac(self, t0_s: float, dur_s: float) -> float:
        return periodic_duty_frac(t0_s, dur_s, self.period_s, self.duty_s)

    def sample(self, t0_s: float, n_samples: int, lo_offset_mhz: float = 0.0) -> np.ndarray:
        t = t0_s + np.arange(n_samples, dtype=np.float64) / FS_HZ
        active = (np.mod(t, self.period_s) < self.duty_s)
        if not np.any(active):
            return np.zeros(n_samples, dtype=np.complex64)
        w = (self._rng.standard_normal(n_samples) + 1j * self._rng.standard_normal(n_samples)).astype(np.complex64) / math.sqrt(2.0)
        # Bandlimit to bw_mhz centered at offset_mhz - lo_offset_mhz
        f = np.fft.fftfreq(n_samples, 1.0 / FS_HZ) / 1e6
        fc_bb = self.offset_mhz - lo_offset_mhz
        mask = (np.abs(f - fc_bb) <= 0.5 * self.bw_mhz).astype(np.float32)
        if np.sum(mask) == 0:
            return np.zeros(n_samples, dtype=np.complex64)
        x = np.fft.ifft(np.fft.fft(w) * mask).astype(np.complex64)
        # Normalize by nominal full occupied BW fraction so partial Nyquist clipping preserves constant in-band PSD
        eff_bw_mhz = max(self.bw_mhz, 0.1)
        x *= np.float32(math.sqrt((FS_HZ / 1e6) / eff_bw_mhz))
        x[~active] = 0.0
        return x


class WifiOfdmInterferer:
    """Realistic 5 GHz UNII-3 802.11a/n/ac 20 MHz OFDM traffic (beacons + bursty data frames).

    Produces flat-top 16.6 MHz occupied OFDM spectra with intermittent frame duty cycles,
    testing band_scan.py's 'wide' vs 'fpv'/'mav' classification and max_src budget.
    """
    native_anti_alias: bool = True

    def __init__(self, bw_mhz: float = 16.6, duty_frac: float = 0.35,
                 frame_ms: float = 1.8, seed: int = 88):
        self.bw_mhz = float(bw_mhz)
        self.half_bw_mhz = 0.5 * self.bw_mhz
        self.duty_frac = float(duty_frac)
        self.frame_s = float(frame_ms) * 1e-3
        self.period_s = self.frame_s / max(self.duty_frac, 0.05)
        self._rng = np.random.default_rng(seed)

    def active_frac(self, t0_s: float, dur_s: float) -> float:
        if dur_s <= 0.0:
            b = (t0_s % 0.1024) < 0.0008
            d = ((t0_s + 0.0013) % self.period_s) < self.frame_s
            return 1.0 if (b or d) else 0.0
        t1_s = float(t0_s) + float(dur_s)
        segs = (
            _periodic_intervals(t0_s, t1_s, 0.1024, 0.0008, 0.0)
            + _periodic_intervals(t0_s, t1_s, self.period_s, self.frame_s, 0.0013)
        )
        if not segs:
            return 0.0
        segs.sort()
        total = 0.0
        cur_lo, cur_hi = segs[0]
        for lo, hi in segs[1:]:
            if lo <= cur_hi:
                cur_hi = max(cur_hi, hi)
            else:
                total += cur_hi - cur_lo
                cur_lo, cur_hi = lo, hi
        total += cur_hi - cur_lo
        return max(0.0, min(1.0, total / float(dur_s)))

    def sample(self, t0_s: float, n_samples: int, lo_offset_mhz: float = 0.0) -> np.ndarray:
        t = t0_s + np.arange(n_samples, dtype=np.float64) / FS_HZ
        # Periodic beacons (0.8 ms every 102.4 ms) + regular data bursts
        beacon = np.mod(t, 0.1024) < 0.0008
        data = np.mod(t + 0.0013, self.period_s) < self.frame_s
        active = beacon | data
        if not np.any(active):
            return np.zeros(n_samples, dtype=np.complex64)
        w = (self._rng.standard_normal(n_samples) + 1j * self._rng.standard_normal(n_samples)).astype(np.complex64) / math.sqrt(2.0)
        f = np.fft.fftfreq(n_samples, 1.0 / FS_HZ) / 1e6
        fc_bb = -float(lo_offset_mhz)
        # 802.11 20 MHz OFDM has 52 active subcarriers across +-8.3 MHz with a DC subcarrier null
        mask = ((np.abs(f - fc_bb) <= 0.5 * self.bw_mhz) & (np.abs(f - fc_bb) >= 0.15)).astype(np.float32)
        n_on = float(np.sum(mask))
        if n_on < 1.0:
            return np.zeros(n_samples, dtype=np.complex64)
        x = np.fft.ifft(np.fft.fft(w) * mask).astype(np.complex64)
        # Normalize by nominal full occupied BW (excluding 0.30 MHz DC null) so partial clipping preserves PSD
        eff_bw_mhz = max(self.bw_mhz - 0.30, 0.1)
        x *= np.float32(math.sqrt((FS_HZ / 1e6) / eff_bw_mhz))
        x[~active] = 0.0
        return x
