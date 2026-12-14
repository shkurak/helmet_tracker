"""Full-stack drop-in virtual PlutoSky R2 + HMC7992 receiver for band_scan.py & head_app.py.

Implements the exact `PlutoSnrScanRx` interface (`sweep_step`, `dwell_fpv`, `dwell_mavic`,
`lock_burst`, `set_gain`, `check`, `peak`) backed by:
  - 3D moving world targets & live helmet pose (`sim.world`)
  - 2D measured Maple 14 dBi antenna array & HMC7992 SP4T complex leakage (`sim.antennas`)
  - Real AD9363 18 MHz baseband LPF, Pluto gain-dependent noise floor, and 12-bit ADC clipping
  - Exact compiled C DSP from `src/pluto_snr/pluto_snr.c` (`sim.dsp_bridge.PlutoDspC`)
"""
from __future__ import annotations

import math
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from pluto_snr.client import FPV_LO_OFFSET_MHZ, slice_spec_for_bins
from sim.antennas import AntennaArray
from sim.dsp_bridge import CMD_FPV, CMD_FPV_OFF, CMD_FPV_OFF_NEG, CMD_MAVIC, CMD_SPEC, PlutoDspC
from sim.frontend import (
    CHANNEL_PRESETS,
    FlightChannel,
    GeometricChannel,
    SpecularReflector,
    make_hmc7992_isolation_matrix,
    quantize_pluto_i16,
)
from sim.signals import FS_HZ, cw_tone, shift_anti_alias_2x
from sim.world import PLUTOSKY_R2_5658_LINK, DroneTarget, HelmetPose, SimClock

_P1DB_K = 10.0 ** 0.1 - 1.0  # exact 1 dB gain compression factor (~0.2589254)


def _signal_drift_mhz(sig, t0_s: float = 0.0) -> float:
    return (
        float(getattr(sig, "freq_drift_mhz", 0.0))
        + float(getattr(sig, "drift_rate_mhz_per_s", 0.0)) * float(t0_s)
    )


def _signal_half_bw_mhz(sig, t0_s: float = 0.0) -> float:
    """Estimate one-sided occupied baseband bandwidth (MHz) to guard against 20 MS/s Nyquist wrap."""
    if hasattr(sig, "half_bw_mhz"):
        hb = float(sig.half_bw_mhz)
    elif hasattr(sig, "bw_mhz"):
        hb = 0.5 * float(sig.bw_mhz)
    else:
        hb = 0.5
    return hb + abs(_signal_drift_mhz(sig, t0_s)) + abs(float(getattr(sig, "offset_mhz", 0.0)))

# Measured 26 Nov PlutoSky R2 internal 40 MHz XO harmonics / fixed spurs: (freq_mhz, power_vs_20MHz_noise_db)
# Reproduces the 18-128% sweep excess & 0 dB dwell SNR seen in logs/head_scan_20261126_1324 & 1335.
DEFAULT_PLUTO_SPURS: tuple[tuple[float, float], ...] = (
    (5658.5, -15.5),
    (5706.5, -11.5),
    (5760.0, -10.5),  # 40 MHz x 144
    (5866.7, -11.0),  # 40 MHz x 440/3
    (5906.0, -14.5),
    (5920.0, -9.5),   # 40 MHz x 148
)

# Measured 6 Dec 2026 PlutoSky R2 bare-AD9363 receiver profile (52 in-flight AutoGain transitions
# + bench logs/snr_test.jsonl): NF = 10.9 dB at gain=56 dB, empty-band floor -39.5 dBFS, and
# piecewise-linear gain-step NF degradation relative to gain=56 dB while ADC peak steps exact 1:1.
PLUTOSKY_R2_NF_AT56_DB: float = 10.9
PLUTOSKY_R2_NOISE_DBFS_AT56: float = -39.5
PLUTOSKY_R2_GAIN_NF_TABLE: dict[float, float] = {
    16.0: +25.5,
    26.0: +16.68,
    36.0: +8.62,
    46.0: +4.26,
    56.0: 0.0,
    62.0: -3.57,
}


class VirtualPlutoSnrRx:
    """Drop-in `PlutoSnrScanRx` replacement running exact C `pluto_snr` DSP over a 3D physics world.

    RF power & gain calibration (matching 25 Nov PlutoSky R2 measurements in `head_app.AutoGain`):
      - Receiver thermal noise in 20 MHz BW: `kTB + NF` ≈ `-174 + 73 + 5 = -96 dBm`.
      - At `gain = 56 dB`, empty band sits at `-38 dBFS` (0 dBFS ≈ `-58 dBm` at gain 56, `-2 dBm` at gain 0).
      - Signal amplitude scales linearly with `gain_db` and clips cleanly at ±2047 (12-bit ADC).
      - Thermal noise scales with `gain_db` above a `-66 dBFS` ADC quantization floor.

    Phase 3A hardware/RF realism options (all opt-in so Phase 2 baselines stay reproducible):
      - `geometric=True`: angle-resolved 3D GeometricChannel (2-ray Fresnel ground bounce + specular
        reflectors + 3D patch-spacing steering phases + diffuse 3D scatterers)
      - `asymmetric_iso=True`: HMC7992 QFN adjacent-pin isolation asymmetry (-4/+4 dB)
      - `iq_image_dbc`: AD9363 quadrature imbalance mirror (`y + alpha * conj(y)`, e.g. -28 dBc)
      - `pluto_spurs`: fixed internal RF spurs (e.g. `DEFAULT_PLUTO_SPURS`: 5760, 5866.7, 5920 MHz)
      - `lo_tilt_db`: LO-frequency-dependent passband gain tilt across 5.64-5.96 GHz
      - `lna_p1db_dbm_at56`: out-of-band AD9363 LNA soft compression / desense (before baseband LPF)
      - `jitter_ms`, `stall_prob`, `stall_ms`: realistic Pi/USB/UDP capture timing jitter & stalls
      - `hw_profile="plutosky_r2"` (+ optional `gain_nf_table`, `noise_dbfs_at56`): measured 6 Dec 2026
        bare-AD9363 NF (10.9 dB @ g=56, -39.5 dBFS floor, piecewise-linear gain-step NF degradation)
      - `channel_preset`: named `CHANNEL_PRESETS` site profile (`"suburban"`, `"open_field_worn"`,
        `"open_field_road_tripod"`)
    """
    apart = True

    def __init__(self, dsp: PlutoDspC, array: AntennaArray, pose: HelmetPose,
                 targets: list[DroneTarget], clock: SimClock,
                 sweep_ants: tuple[str, ...] = ("az0", "az1", "c"),
                 gain: int = 56, n_sweep: int = 240000, nfft_sweep: int = 512,
                 isolation_db: float = 28.0, asymmetric_iso: bool = False,
                 rf_bw_mhz: float = 18.0, noise_figure_db: float | None = None,
                 dc_lsb: complex = 15.0 - 11.0j,
                 geometric: bool | None = None, ground_bounce: bool = True,
                 ground_eps_r: float | None = None, ground_roughness_m: float | None = None,
                 rx_height_m: float | None = None,
                 reflectors: list[SpecularReflector] | None = None,
                 iq_image_dbc: float = -100.0,
                 pluto_spurs: tuple[tuple[float, float], ...] | list[tuple[float, float]] | None = None,
                 lo_tilt_db: float = 0.0,
                 lna_p1db_dbm_at56: float | None = None,
                 jitter_ms: float = 0.0, stall_prob: float = 0.0, stall_ms: float = 350.0,
                 on_step: callable | None = None, seed: int = 404,
                 hw_profile: str = "ideal",
                 gain_nf_table: dict[float, float] | None = None,
                 noise_dbfs_at56: float | None = None,
                 channel_preset: str | None = None):
        if hw_profile not in ("ideal", "plutosky_r2"):
            raise ValueError(f"Unknown hw_profile: {hw_profile!r} (expected 'ideal' or 'plutosky_r2')")
        self.hw_profile = str(hw_profile)
        self.channel_preset = channel_preset
        preset_cfg = None
        if channel_preset is not None:
            if channel_preset not in CHANNEL_PRESETS:
                raise ValueError(
                    f"Unknown channel_preset: {channel_preset!r} "
                    f"(expected one of {sorted(CHANNEL_PRESETS)})"
                )
            preset_cfg = CHANNEL_PRESETS[channel_preset]

        if noise_figure_db is None:
            nf_db = PLUTOSKY_R2_NF_AT56_DB if self.hw_profile == "plutosky_r2" else 5.0
        else:
            nf_db = float(noise_figure_db)

        if noise_dbfs_at56 is None:
            ndbfs_56 = PLUTOSKY_R2_NOISE_DBFS_AT56 if self.hw_profile == "plutosky_r2" else -38.0
        else:
            ndbfs_56 = float(noise_dbfs_at56)

        if gain_nf_table is not None:
            if not gain_nf_table:
                raise ValueError("gain_nf_table must not be empty")
            nf_tbl = {float(k): float(v) for k, v in gain_nf_table.items()}
        elif self.hw_profile == "plutosky_r2":
            nf_tbl = dict(PLUTOSKY_R2_GAIN_NF_TABLE)
        else:
            nf_tbl = None

        self.dsp = dsp
        self.array = array
        self.pose = pose
        self.targets = list(targets)
        self.clock = clock
        self.sweep_ants = tuple(sweep_ants)
        self.gain = int(gain)
        self.n_sweep = int(n_sweep)
        self.nfft_sweep = int(nfft_sweep)
        self.isolation_db = float(isolation_db)
        self.asymmetric_iso = bool(asymmetric_iso)
        self.rf_bw_mhz = float(rf_bw_mhz)
        self.noise_figure_db = nf_db
        self.noise_dbfs_at56 = ndbfs_56
        self.gain_nf_table = nf_tbl
        if nf_tbl is not None:
            items = sorted(nf_tbl.items())
            self._gain_nf_keys = np.array([k for k, _ in items], dtype=np.float64)
            self._gain_nf_vals = np.array([v for _, v in items], dtype=np.float64)
        else:
            self._gain_nf_keys = None
            self._gain_nf_vals = None
        self.noise_dbm = -174.0 + 10.0 * math.log10(FS_HZ) + nf_db  # ~ -96 dBm (ideal) or -90.1 dBm (plutosky_r2)
        self.dc_lsb = dc_lsb
        self.geometric = (preset_cfg is not None) if geometric is None else bool(geometric)
        self.ground_eps_r = (
            float(ground_eps_r) if ground_eps_r is not None
            else float(preset_cfg["ground_eps_r"] if preset_cfg is not None else 12.0)
        )
        self.ground_roughness_m = (
            float(ground_roughness_m) if ground_roughness_m is not None
            else float(preset_cfg["ground_roughness_m"] if preset_cfg is not None else 0.035)
        )
        self.rx_height_m = (
            float(rx_height_m) if rx_height_m is not None
            else float(preset_cfg["rx_height_m"] if preset_cfg is not None else 1.75)
        )
        self.iq_image_dbc = float(iq_image_dbc)
        self.pluto_spurs = list(pluto_spurs) if pluto_spurs else []
        self.lo_tilt_db = float(lo_tilt_db)
        self.lna_p1db_dbm_at56 = lna_p1db_dbm_at56
        self.jitter_ms = float(jitter_ms)
        self.stall_prob = float(stall_prob)
        self.stall_ms = float(stall_ms)
        self.on_step = on_step  # optional hook called with (t_s, dt_s) whenever virtual time advances
        self.rng = np.random.default_rng(seed)
        self.peak = 0.0

        self._iq_img_coeff = (
            complex(10.0 ** (self.iq_image_dbc / 20.0) * np.exp(1j * self.rng.uniform(0.0, 2.0 * math.pi)))
            if self.iq_image_dbc > -90.0 else 0.0j
        )
        self._leak_mat = make_hmc7992_isolation_matrix(
            array.port_order, self.isolation_db, asymmetric=self.asymmetric_iso, rng=self.rng,
        )
        sub_def = CHANNEL_PRESETS["suburban"]
        if self.geometric:
            self._channels = {
                t.name: GeometricChannel(
                    k_db=(preset_cfg["k_db"] if (preset_cfg is not None and t.k_db == sub_def["k_db"]) else t.k_db),
                    speed_mps=t.speed_mps,
                    prop_dip_db=(preset_cfg["prop_dip_db"] if (preset_cfg is not None and t.prop_dip_db == sub_def["prop_dip_db"]) else t.prop_dip_db),
                    bank_deg=(preset_cfg["bank_deg"] if (preset_cfg is not None and t.bank_deg == sub_def["bank_deg"]) else t.bank_deg),
                    body_shadow_db=t.body_shadow_db,
                    ground_bounce=ground_bounce, ground_eps_r=self.ground_eps_r,
                    ground_roughness_m=self.ground_roughness_m, rx_height_m=self.rx_height_m,
                    reflectors=reflectors, seed=seed + 17 * (i + 1),
                )
                for i, t in enumerate(self.targets)
            }
        else:
            self._channels = {
                t.name: FlightChannel(
                    k_db=(preset_cfg["k_db"] if (preset_cfg is not None and t.k_db == sub_def["k_db"]) else t.k_db),
                    speed_mps=t.speed_mps,
                    prop_dip_db=(preset_cfg["prop_dip_db"] if (preset_cfg is not None and t.prop_dip_db == sub_def["prop_dip_db"]) else t.prop_dip_db),
                    bank_deg=(preset_cfg["bank_deg"] if (preset_cfg is not None and t.bank_deg == sub_def["bank_deg"]) else t.bank_deg),
                    seed=seed + 17 * (i + 1),
                )
                for i, t in enumerate(self.targets)
            }
        self._lpf_cache: dict[int, np.ndarray] = {}

    def _lpf_mask(self, n: int) -> np.ndarray:
        H = self._lpf_cache.get(n)
        if H is None:
            f_mhz = np.abs(np.fft.fftfreq(n, 1.0 / FS_HZ)) / 1e6
            fc = 0.5 * self.rf_bw_mhz
            H = (1.0 / np.sqrt(1.0 + (f_mhz / fc) ** 6)).astype(np.float32)
            self._lpf_cache[n] = H
        return H

    def _advance(self, dt_s: float):
        self.clock.advance(dt_s)
        if self.on_step is not None:
            self.on_step(self.clock.t_s, dt_s)

    def set_gain(self, g: int):
        self.gain = int(g)

    def check(self):
        return True

    def _gain_nf_delta_db(self, gain: float | None = None) -> float:
        """Piecewise-linear NF delta (dB relative to gain=56 dB) when a gain-step NF table is active."""
        if self._gain_nf_keys is None:
            return 0.0
        g = float(self.gain if gain is None else gain)
        return float(np.interp(g, self._gain_nf_keys, self._gain_nf_vals))

    def _noise_dbfs(self, lo_tilt: float = 0.0) -> float:
        if self._gain_nf_keys is not None:
            dnf = self._gain_nf_delta_db(self.gain)
            return self.noise_dbfs_at56 + (self.gain - 56.0) + dnf + float(lo_tilt)
        # Ideal profile: at gain=56 dB, noise floor = -38 dBFS; drops with gain down to -66 dBFS ADC floor
        therm = self.noise_dbfs_at56 + (self.gain - 56.0) + float(lo_tilt)
        adc_floor = -66.0
        return 10.0 * math.log10(10.0 ** (therm / 10.0) + 10.0 ** (adc_floor / 10.0))

    def _port_voltage(self, tgt: DroneTarget, port_name: str, st: dict, t_s: float) -> complex:
        ch = self._channels[tgt.name]
        if self.geometric:
            v_ports = ch.port_voltages(self.array, self.pose, st, t_s, freq_mhz=tgt.fc_mhz)
        else:
            az_h, el_h = self.pose.target_angles(st["az_world"], st["el_world"], t_s)
            gs = self.array.gains_db(az_h, el_h, freq_mhz=tgt.fc_mhz)
            u = np.array([
                math.cos(math.radians(el_h)) * math.cos(math.radians(az_h)),
                math.cos(math.radians(el_h)) * math.sin(math.radians(az_h)),
                math.sin(math.radians(el_h)),
            ])
            v_ports = {}
            for nm, port in self.array.ports.items():
                _, _, theta = port.local_angles(u)
                h_ch = ch.complex_gain(t_s, nm, off_axis_deg=theta)
                v_ports[nm] = (10.0 ** (gs[nm] / 20.0)) * h_ch
        v_sel = v_ports[port_name]
        if self._leak_mat:
            for onm, v_other in v_ports.items():
                if onm != port_name:
                    coeff = self._leak_mat.get((port_name, onm))
                    if coeff:
                        v_sel = v_sel + coeff * v_other
        return v_sel

    def _capture_slot(self, port_name: str, tune_fc_mhz: float, n_samples: int,
                      cmd: int, nfft: int, slot_dur_s: float, imu_fn=None) -> dict:
        imu0 = imu_fn() if imu_fn else None
        t0 = self.clock.t_s
        dur_s = n_samples / FS_HZ
        t_mid = t0 + 0.5 * dur_s

        # Accumulate all targets within +-18.5 MHz of tune_fc_mhz
        y_sig = None
        # Thermal noise power in 20 MHz at current gain (referenced to unit thermal noise before quantize)
        lo_tilt = self.lo_tilt_db * ((tune_fc_mhz - 5800.0) / 160.0)
        if self._gain_nf_keys is not None:
            # Signal ADC amplitude still shifts by exact (gain - 56), while effective noise floor
            # shifts by (gain - 56) + dnf(gain), matching measured bare-AD9363 PlutoSky R2 hardware.
            dnf = self._gain_nf_delta_db(self.gain)
            eff_noise_dbfs = self.noise_dbfs_at56 + (self.gain - 56.0) + dnf + lo_tilt
            noise_penalty_db = dnf
        else:
            therm_dbfs = self.noise_dbfs_at56 + (self.gain - 56.0) + lo_tilt
            eff_noise_dbfs = 10.0 * math.log10(10.0 ** (therm_dbfs / 10.0) + 10.0 ** (-66.0 / 10.0))
            noise_penalty_db = eff_noise_dbfs - therm_dbfs  # >= 0 dB when gain is very low

        # Optional out-of-band AD9363 LNA soft compression / desense (exact P1dB, weighted by active burst frac)
        lna_comp = 1.0
        if self.lna_p1db_dbm_at56 is not None:
            p_wb_mw = 0.0
            for tgt in self.targets:
                hop_sig = getattr(tgt, "_hop_sig", None)
                if hop_sig is not None and t0 < hop_sig.hop_t_s < (t0 + dur_s):
                    f1 = ((hop_sig.hop_t_s - t0) / dur_s) if abs(hop_sig.fc1_mhz - tune_fc_mhz) <= 60.0 else 0.0
                    f2 = ((t0 + dur_s - hop_sig.hop_t_s) / dur_s) if abs(hop_sig.fc2_mhz - tune_fc_mhz) <= 60.0 else 0.0
                    act = f1 + f2
                else:
                    if abs(tgt.fc_mhz - tune_fc_mhz) > 60.0:
                        continue
                    af_fn = getattr(tgt.signal, "active_frac", None)
                    act = float(af_fn(t0, dur_s)) if callable(af_fn) else 1.0
                if act <= 0.0:
                    continue
                st_t = tgt.state_at(t_mid)
                v_t = self._port_voltage(tgt, port_name, st_t, t_mid)
                p_dbm = st_t["pr_dbm"] + 20.0 * math.log10(max(abs(v_t), 1e-6))
                p_wb_mw += act * (10.0 ** (p_dbm / 10.0))
            p1db_now = self.lna_p1db_dbm_at56 - (self.gain - 56.0)
            p1db_mw = 10.0 ** (p1db_now / 10.0)
            if p_wb_mw > 0.0:
                lna_comp = 1.0 / math.sqrt(1.0 + _P1DB_K * p_wb_mw / p1db_mw)

        for tgt in self.targets:
            df_mhz = tgt.fc_mhz - tune_fc_mhz
            hop_sig = getattr(tgt, "_hop_sig", None)
            straddles_hop = (hop_sig is not None and t0 < hop_sig.hop_t_s < (t0 + dur_s))
            if straddles_hop:
                if abs(hop_sig.fc1_mhz - tune_fc_mhz) > 18.5 and abs(hop_sig.fc2_mhz - tune_fc_mhz) > 18.5:
                    continue
            elif abs(df_mhz) > 18.5:
                continue

            st = tgt.state_at(t_mid)
            v_sel = self._port_voltage(tgt, port_name, st, t_mid)
            # True SNR relative to 20 MHz thermal noise (at boresight = 0 dB)
            snr_20mhz_db = (st["pr_dbm"] - self.noise_dbm) - noise_penalty_db

            if straddles_hop:
                # Hopping signal splits capture across hop_t_s and anti-aliases each half cleanly
                x = tgt.signal.sample(t0, n_samples, lo_offset_mhz=-df_mhz)
            elif getattr(tgt.signal, "native_anti_alias", False):
                # Frequency-domain bandlimited interferers already mask directly on [-10, +10] MHz without wrap
                x = tgt.signal.sample(t0, n_samples, lo_offset_mhz=-df_mhz)
            else:
                half_bw = _signal_half_bw_mhz(tgt.signal, t0)
                if abs(df_mhz) + half_bw > 9.8:
                    # Single call at baseband + brickwall anti-alias shift (no double sample, no double LPF)
                    drift_now = _signal_drift_mhz(tgt.signal, t0) + float(getattr(tgt.signal, "offset_mhz", 0.0))
                    x_base = tgt.signal.sample(t0, n_samples, lo_offset_mhz=drift_now)
                    if np.any(x_base):
                        x = shift_anti_alias_2x(x_base, df_mhz + drift_now, t0_s=t0)
                    else:
                        x = x_base
                else:
                    x = tgt.signal.sample(t0, n_samples, lo_offset_mhz=-df_mhz)
            amp = (10.0 ** (snr_20mhz_db / 20.0)) * v_sel * lna_comp
            term = (amp * x).astype(np.complex64)
            y_sig = term if y_sig is None else (y_sig + term)

        # Optional Pluto internal 40 MHz XO harmonics / fixed RF spurs (port-independent!)
        if self.pluto_spurs:
            tau = 2.0 * math.pi
            for f_spur, p_db in self.pluto_spurs:
                df_sp = f_spur - tune_fc_mhz
                if abs(df_sp) < 9.6:
                    amp_sp = 10.0 ** (p_db / 20.0)
                    ph0 = float(self.rng.uniform(0.0, tau))
                    spur_w = cw_tone(n_samples, df_sp, amp=amp_sp, ph0_rad=ph0)
                    y_sig = spur_w if y_sig is None else (y_sig + spur_w)

        # AD9363 analog baseband LPF acts on RF signal + front-end analog noise together (single FFT/IFFT),
        # plus ~15% flat ADC quantization/digital noise floor added after the analog filter.
        s_ana = np.float32(math.sqrt(0.85 / 2.0))
        s_adc = np.float32(math.sqrt(0.15 / 2.0))
        n_ana = (self.rng.standard_normal(n_samples, dtype=np.float32) * s_ana) + 1j * (self.rng.standard_normal(n_samples, dtype=np.float32) * s_ana)
        n_adc = (self.rng.standard_normal(n_samples, dtype=np.float32) * s_adc) + 1j * (self.rng.standard_normal(n_samples, dtype=np.float32) * s_adc)
        y_ana = n_ana if y_sig is None else (y_sig + n_ana)
        if 0.0 < self.rf_bw_mhz < 19.9:
            H = self._lpf_mask(n_samples)
            y_ana = np.fft.ifft(np.fft.fft(y_ana) * H).astype(np.complex64)

        # AD9363 quadrature I/Q imbalance image mirror (-f mirrored onto +f -> hits Offset-LO noise window!)
        if self._iq_img_coeff != 0.0j:
            y_ana = (y_ana + np.complex64(self._iq_img_coeff) * np.conj(y_ana)).astype(np.complex64)

        y_tot = y_ana + n_adc

        iq = quantize_pluto_i16(y_tot, noise_dbfs=eff_noise_dbfs, dc_lsb=self.dc_lsb)
        rep = self.dsp.run(iq, cmd, nfft=nfft)

        actual_dur = float(slot_dur_s)
        if self.jitter_ms > 0.0:
            actual_dur += max(0.0, float(self.rng.normal(0.0, self.jitter_ms * 1e-3)))
        if self.stall_prob > 0.0 and float(self.rng.random()) < self.stall_prob:
            actual_dur += float(self.rng.uniform(0.5 * self.stall_ms, 1.3 * self.stall_ms)) * 1e-3

        self._advance(actual_dur)
        imu1 = imu_fn() if imu_fn else None
        if rep["peak"] > self.peak:
            self.peak = float(rep["peak"])

        rep["ant"] = port_name
        rep["t_cap"] = t_mid
        rep["imu0"] = imu0
        rep["imu1"] = imu1
        # Keep cap_us near Pluto DMA duration; put Pi/USB jitter & stall overhead in slot_ms (matching PlutoSnrClient)
        rep["cap_us"] = int(round(dur_s * 1e6))
        rep["slot_ms"] = round(actual_dur * 1e3, 2)
        if "spec" in rep:
            rep["spec"] = np.asarray(rep["spec"], dtype=np.float64)
        return rep

    def sweep_step(self, fc_mhz: float, bins):
        """Capture `sweep_ants` at `fc_mhz` using exact C `CMD_SPEC` (~35 ms per port on Pluto)."""
        out = []
        for nm in self.sweep_ants:
            r = self._capture_slot(nm, float(fc_mhz), self.n_sweep, CMD_SPEC, self.nfft_sweep, slot_dur_s=0.035)
            out.append(slice_spec_for_bins(r["spec"], bins))
        return out

    def dwell_fpv(self, fc_mhz: float, bins):
        out = []
        for nm in self.sweep_ants:
            r = self._capture_slot(nm, float(fc_mhz), self.n_sweep, CMD_SPEC, self.nfft_sweep, slot_dur_s=0.035)
            out.append(dict(
                spec=slice_spec_for_bins(r["spec"], bins),
                band_snr=float(r["snr_db"]),
                steady=float(r["contrast"]),
                peak=float(r["peak"]),
            ))
        return out

    def dwell_mavic(self, fc_mhz: float, bins):
        cp_reps = [
            self._capture_slot(nm, float(fc_mhz), self.n_sweep, CMD_MAVIC, 512, slot_dur_s=0.030)
            for nm in self.sweep_ants
        ]
        sp_reps = [
            self._capture_slot(nm, float(fc_mhz), self.n_sweep, CMD_SPEC, self.nfft_sweep, slot_dur_s=0.030)
            for nm in self.sweep_ants
        ]
        return [
            dict(
                contrast=float(c["contrast"]),
                cfo_hz=float(c["cfo_hz"]),
                snr1=float(c["snr_db"]),
                p1=float(c["cp_p1"]),
                spec=slice_spec_for_bins(s["spec"], bins),
            )
            for c, s in zip(cp_reps, sp_reps)
        ]

    def lock_burst(self, ant_names, kind: str, fc_mhz: float, n_samples: int,
                   nfft: int = 512, imu_fn=None, fpv_offset_mhz: float = FPV_LO_OFFSET_MHZ):
        """Exact match to `PlutoSnrScanRx.lock_burst` timing & Offset-LO behavior."""
        if kind == "fpv" and fpv_offset_mhz > 0:
            cmd = CMD_FPV_OFF
            tune_fc = float(fc_mhz) + abs(float(fpv_offset_mhz))
            slot_s = 0.0031  # measured live on PlutoSky R2: 38.1 ms / 12 caps = 3.17 ms/cap
        elif kind == "fpv" and fpv_offset_mhz < 0:
            cmd = CMD_FPV_OFF_NEG
            tune_fc = float(fc_mhz) - abs(float(fpv_offset_mhz))
            slot_s = 0.0031
        elif kind == "fpv":
            cmd = CMD_FPV
            tune_fc = float(fc_mhz)
            slot_s = 0.0031
        else:
            cmd = CMD_MAVIC
            tune_fc = float(fc_mhz)
            slot_s = 0.0305  # measured live on PlutoSky R2: 122.3 ms / 4 caps = 30.6 ms/cap

        return [
            self._capture_slot(nm, tune_fc, int(n_samples), cmd, int(nfft), slot_dur_s=slot_s, imu_fn=imu_fn)
            for nm in ant_names
        ]
