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
    """Shift complex baseband waveform `x` by `df_mhz` MHz (phase continuous in `t0_s`)."""
    if abs(df_mhz) < 1e-9:
        return x.astype(np.complex64, copy=False)
    n = len(x)
    df_hz = df_mhz * 1e6
    ph0 = 2.0 * math.pi * ((df_hz * t0_s) % 1.0)
    ph = (ph0 + (2.0 * math.pi * df_hz / FS_HZ) * np.arange(n, dtype=np.float64)).astype(np.float32)
    rot = np.cos(ph) + 1j * np.sin(ph)
    return (x * rot).astype(np.complex64)


class PalFmSignal:
    """Synthetic 20 MS/s dynamic PAL composite FM FPV video signal.

    Models H-sync (-4.0 MHz), back porch (-2.0 MHz), active video (-2.0..+3.8 MHz) across
    4 dynamically changing scenes, non-ideal VTX passband ripple, and VTX frequency drift.
    """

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
        f_bb_hz = (f_dev_mhz + drift - lo_offset_mhz).astype(np.float32) * np.float32(1e6)
        ph0 = np.float32(self._rng.uniform(0.0, 2.0 * math.pi))
        phase = np.float32(2.0 * math.pi / FS_HZ) * np.cumsum(f_bb_hz, dtype=np.float32) + ph0

        amp = (10.0 ** (0.5 * self.vtx_ripple_db * np.sin(f_dev_mhz * 0.7) / 20.0)).astype(np.float32)
        x = amp * (np.cos(phase) + 1j * np.sin(phase))
        # Normalize to unit RMS power
        rms = float(np.sqrt(np.mean(np.abs(x) ** 2)))
        return (x / max(rms, 1e-9)).astype(np.complex64)


class RealIqReplay:
    """Zero-copy replay of real 20 MS/s IQ captures (.cs8 HackRF or .npz Pluto) with freq shift."""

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
            rem = self.n_total - start
            seg = np.concatenate([self._buf[start:], self._buf[:n_samples - rem]])
        df = self.freq_drift_mhz - lo_offset_mhz
        return freq_shift(seg, df, t0_s=t0_s)


class AdjacentFpvInterferer:
    """Second FPV VTX operating at `fc + offset_mhz` (e.g. +10, +15, +20, +37 MHz above target)."""

    def __init__(self, offset_mhz: float, rel_power_db: float = 0.0,
                 az_deg: float = 0.0, el_deg: float = 0.0, seed: int = 99):
        self.offset_mhz = float(offset_mhz)
        self.rel_power_db = float(rel_power_db)
        self.az_deg = float(az_deg)
        self.el_deg = float(el_deg)
        self._sig = PalFmSignal(freq_drift_mhz=offset_mhz, vtx_ripple_db=0.6, scene_period_s=0.31, seed=seed)

    def sample(self, t0_s: float, n_samples: int, lo_offset_mhz: float = 0.0) -> np.ndarray:
        # Beyond ~16 MHz from LO, AD9363 analog+HB filters attenuate by >45 dB (avoid Nyquist wrap aliasing)
        f_bb = self.offset_mhz - lo_offset_mhz
        if abs(f_bb) > 15.0:
            return np.zeros(n_samples, dtype=np.complex64)
        # If center is in [9.5, 15.0] MHz, keep only the portion inside [-10, +10] MHz via 2x oversampling
        if abs(f_bb) > 6.0:
            # Generate baseband FM at 0 MHz (bandlimited to +-4.5 MHz), then shift on 2x grid & decimate
            x0 = self._sig.sample(t0_s, n_samples, lo_offset_mhz=self.offset_mhz)
            # Upsample 2x via zero-padded FFT, shift to f_bb on 40 MS/s grid, apply 18 MHz LPF, decimate 2x
            n = len(x0)
            X = np.fft.fft(x0)
            X2 = np.zeros(2 * n, dtype=np.complex64)
            half = n // 2
            X2[:half] = X[:half]
            X2[-half:] = X[-half:]
            x2 = np.fft.ifft(X2) * 2.0
            ph = (2.0 * math.pi * (f_bb * 1e6) / (2.0 * FS_HZ)) * np.arange(2 * n, dtype=np.float64)
            x2s = x2 * (np.cos(ph) + 1j * np.sin(ph)).astype(np.complex64)
            # 3rd-order analog Butterworth LPF at 9.0 MHz on 40 MS/s grid prevents aliasing
            f2 = np.fft.fftfreq(2 * n, 1.0 / (2.0 * FS_HZ)) / 1e6
            H2 = (1.0 / np.sqrt(1.0 + (np.abs(f2) / 9.0) ** 6)).astype(np.float32)
            # Steep digital HB anti-alias beyond 10 MHz
            H2 *= (np.abs(f2) <= 10.0).astype(np.float32)
            x2f = np.fft.ifft(np.fft.fft(x2s) * H2)
            return x2f[::2].astype(np.complex64)
        return self._sig.sample(t0_s, n_samples, lo_offset_mhz=lo_offset_mhz)


class WifiBurstInterferer:
    """Periodic broadband burst (e.g. 0.5 ms pulse every 5 ms like A8 room capture, or Wi-Fi OFDM)."""

    def __init__(self, rel_power_db: float = 2.0, period_ms: float = 5.0,
                 duty_ms: float = 0.6, bw_mhz: float = 16.0, offset_mhz: float = 0.0, seed: int = 77):
        self.rel_power_db = float(rel_power_db)
        self.period_s = period_ms * 1e-3
        self.duty_s = duty_ms * 1e-3
        self.bw_mhz = float(bw_mhz)
        self.offset_mhz = float(offset_mhz)
        self._rng = np.random.default_rng(seed)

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
        x *= math.sqrt(n_samples / max(float(np.sum(mask)), 1.0))
        x[~active] = 0.0
        return x


class WifiOfdmInterferer:
    """Realistic 5 GHz UNII-3 802.11a/n/ac 20 MHz OFDM traffic (beacons + bursty data frames).

    Produces flat-top 16.6 MHz occupied OFDM spectra with intermittent frame duty cycles,
    testing band_scan.py's 'wide' vs 'fpv'/'mav' classification and max_src budget.
    """

    def __init__(self, bw_mhz: float = 16.6, duty_frac: float = 0.35,
                 frame_ms: float = 1.8, seed: int = 88):
        self.bw_mhz = float(bw_mhz)
        self.duty_frac = float(duty_frac)
        self.frame_s = float(frame_ms) * 1e-3
        self.period_s = self.frame_s / max(self.duty_frac, 0.05)
        self._rng = np.random.default_rng(seed)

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
        x *= math.sqrt(n_samples / n_on)
        x[~active] = 0.0
        return x
