"""5.8 GHz geometric multipath channel, HMC7992 switch leakage, AD9363 baseband LPF, and 12-bit ADC."""
from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np

from .antennas import AntennaArray, _unit_vec
from .signals import FS_HZ


# Named 5.8 GHz site/channel presets calibrated against Nov/Dec 2026 field measurements:
#   - "suburban":               default cluttered field / suburban baseline (worn helmet at 1.75 m over grass)
#   - "open_field_worn":        clean open-field LOS (high K-factor, gentle banking, worn helmet at 1.75 m)
#   - "open_field_road_tripod": 6 Dec 2026 open road tripod benchmark (h_rx=0.65 m, asphalt/verge eps_r=5,
#                               Rayleigh roughness 0.015 m preserving exact U-before-C 2-ray null crossing)
CHANNEL_PRESETS: dict[str, dict[str, float]] = {
    "suburban": {
        "k_db": 7.0,
        "rx_height_m": 1.75,
        "ground_eps_r": 12.0,
        "ground_roughness_m": 0.035,
        "bank_deg": 25.0,
        "prop_dip_db": 1.5,
    },
    "open_field_worn": {
        "k_db": 18.0,
        "rx_height_m": 1.75,
        "ground_eps_r": 8.0,
        "ground_roughness_m": 0.018,
        "bank_deg": 10.0,
        "prop_dip_db": 1.0,
    },
    "open_field_road_tripod": {
        "k_db": 18.0,
        "rx_height_m": 0.65,
        "ground_eps_r": 5.0,
        "ground_roughness_m": 0.015,
        "bank_deg": 10.0,
        "prop_dip_db": 1.0,
    },
}


def fresnel_rhcp_ground(graze_deg: float, eps_r: float = 12.0,
                        roughness_m: float = 0.035, freq_mhz: float = 5800.0,
                        xpd_db: float = 14.0) -> complex:
    """Complex 5.8 GHz ground reflection coefficient seen by an RHCP patch (co-pol + XPD cross-pol + roughness).

    At low grazing angles (<15 deg), both TE and TM Fresnel coefficients approach -1 so RHCP stays
    mostly co-polar (strong ground bounce); at steep angles, reflection flips to LHCP and is attenuated
    by the patch XPD and Rayleigh surface roughness.
    """
    psi = math.radians(max(0.2, min(89.5, abs(float(graze_deg)))))
    s = math.sin(psi)
    c = math.cos(psi)
    root = math.sqrt(max(eps_r - c * c, 1e-6))
    g_te = (s - root) / (s + root)
    g_tm = (eps_r * s - root) / (eps_r * s + root)
    g_co = 0.5 * (g_te + g_tm)
    g_x = 0.5 * (g_te - g_tm)
    lam = 299.792458 / max(float(freq_mhz), 100.0)
    # Rayleigh surface roughness attenuation factor (grass/soil sigma_h ~ 3-5 cm)
    rough = math.exp(-2.0 * (2.0 * math.pi * roughness_m * s / lam) ** 2)
    xpd_lin = 10.0 ** (-xpd_db / 20.0)
    return complex((g_co + xpd_lin * g_x) * rough, 0.0)


@dataclass
class SpecularReflector:
    """One world-frame specular RF reflector (e.g. building wall, hangar, car, tree line)."""
    az_world_deg: float       # world azimuth of the reflector from the wearer (+ = left)
    el_world_deg: float = 2.0 # world elevation of the reflector from the wearer
    refl_db: float = -14.0    # reflected field amplitude relative to free-space LOS (dB, negative)
    doppler_scale: float = 0.4
    phase0_rad: float = 0.8


def make_hmc7992_isolation_matrix(port_order: list[str], isolation_db: float,
                                  asymmetric: bool = False,
                                  rng: np.random.Generator | None = None) -> dict[tuple[str, str], complex]:
    """Build complex port-to-port leakage coupling matrix `{ (sel, other): complex_coeff }`.

    When `asymmetric=True`, models HMC7992 QFN pin adjacency: adjacent pairs (0-1, 2-3) have
    4 dB worse isolation than `isolation_db`, while diagonal/opposite pairs have 4 dB better isolation.
    """
    if rng is None:
        rng = np.random.default_rng(202)
    out: dict[tuple[str, str], complex] = {}
    if isolation_db >= 90.0:
        return out
    for i, a in enumerate(port_order):
        for j, b in enumerate(port_order):
            if i == j:
                continue
            iso = float(isolation_db)
            if asymmetric and len(port_order) == 4:
                # Adjacent QFN RF ports: (0,1) and (2,3)
                if (i // 2) == (j // 2):
                    iso = max(6.0, iso - 4.0)
                elif abs(i - j) == 3:
                    iso = iso + 4.0
            amp = 10.0 ** (-iso / 20.0)
            ph = float(rng.uniform(0.0, 2.0 * math.pi))
            out[(a, b)] = complex(amp * math.cos(ph), amp * math.sin(ph))
    return out


def quantize_pluto_i16(y_complex: np.ndarray, noise_dbfs: float = -35.0,
                       dc_lsb: complex = 15.0 - 11.0j) -> np.ndarray:
    """Scale complex baseband signal (unit thermal noise) to Pluto 12-bit int16 (N, 2) with DC + clipping."""
    scale = 10.0 ** (noise_dbfs / 20.0) * 2048.0
    re = np.clip(np.rint(y_complex.real * scale + dc_lsb.real), -2047.0, 2047.0).astype(np.int16)
    im = np.clip(np.rint(y_complex.imag * scale + dc_lsb.imag), -2047.0, 2047.0).astype(np.int16)
    out = np.empty((len(y_complex), 2), dtype=np.int16)
    out[:, 0] = re
    out[:, 1] = im
    return out


class FlightChannel:
    """5.8 GHz Rician Doppler multipath + prop-blade AM + banking polarization fade.

    Models:
      - Common-mode ground-bounce rays (shared phase across horizontal L/C/R, slightly decorrelated on U)
      - Spatially decorrelated lateral multipath rays at Doppler f_D = v / lambda
      - 3-blade prop AM modulation (~913 Hz)
      - Optional drone banking polarization mismatch (common-mode + off-boresight patch axial ratio)
    """

    def __init__(self, k_db: float = 8.0, speed_mps: float = 35.0, prop_dip_db: float = 1.5,
                 bank_deg: float = 0.0, seed: int = 42):
        self.rng = np.random.default_rng(seed)
        self.k_lin = 10.0 ** (k_db / 10.0)
        self.f_doppler = speed_mps / (3e8 / 5.8e9)
        self.prop_dip_db = float(prop_dip_db)
        self.bank_deg = float(bank_deg)

        n_rays = 12
        self.ray_doppler = self.f_doppler * np.cos(self.rng.uniform(0.0, 2.0 * math.pi, n_rays))
        self.ray_phase0 = self.rng.uniform(0.0, 2.0 * math.pi, n_rays)
        self.ray_amp = np.ones(n_rays) / math.sqrt(n_rays)
        self.ant_phase = {}
        self.los_phase = {}
        for ant in ("az0", "az1", "c", "el"):
            ph = np.zeros(n_rays)
            ph[4:] = self.rng.uniform(0.0, 2.0 * math.pi, n_rays - 4)
            if ant == "el":
                ph[:4] = self.rng.uniform(0.0, 2.0 * math.pi, 4)
            self.ant_phase[ant] = ph
            self.los_phase[ant] = float(self.rng.uniform(0.0, 2.0 * math.pi))

    def complex_gain(self, t_s: float, ant_name: str, off_axis_deg: float = 0.0) -> complex:
        """Complex voltage fading factor for `ant_name` at time `t_s`."""
        los = math.sqrt(self.k_lin / (self.k_lin + 1.0)) * np.exp(1j * self.los_phase.get(ant_name, 0.0))
        scat_scale = math.sqrt(1.0 / (self.k_lin + 1.0))
        ph = 2.0 * math.pi * self.ray_doppler * t_s + self.ray_phase0 + self.ant_phase.get(ant_name, np.zeros(12))
        scat = complex(np.sum(self.ray_amp * np.exp(1j * ph)))
        h = los + scat_scale * scat

        # Common-mode 3-blade prop modulation (~913 Hz)
        prop_db = -0.5 * self.prop_dip_db * (1.0 - math.cos(2.0 * math.pi * 913.0 * t_s))
        gain = 10.0 ** (prop_db / 20.0)

        # Optional drone banking polarization fade: linear VTX dipole vs RHCP patch whose axial ratio
        # degrades off-boresight (~0.5 dB on boresight -> ~2.5 dB at 45 deg off-axis)
        if self.bank_deg > 0.0:
            roll_rad = math.radians(self.bank_deg) * math.sin(2.0 * math.pi * 0.45 * t_s)
            ar_db = 0.5 + 2.0 * min(1.0, (off_axis_deg / 45.0) ** 2)
            pol_db = -ar_db * (math.sin(roll_rad) ** 2)
            gain *= 10.0 ** (pol_db / 20.0)

        return h * gain


class RfFrontend:
    """Models HMC7992 SP4T switch isolation, AD9363 analog baseband LPF, thermal noise, and 12-bit ADC."""

    def __init__(self, array: AntennaArray, channel: FlightChannel,
                 isolation_db: float = 99.0, rf_bw_mhz: float = 18.0,
                 noise_dbfs: float = -35.0, dc_lsb: complex = 15.0 - 11.0j,
                 seed: int = 202):
        self.array = array
        self.channel = channel
        self.isolation_db = float(isolation_db)
        self.rf_bw_mhz = float(rf_bw_mhz)
        self.noise_dbfs = float(noise_dbfs)
        self.dc_lsb = dc_lsb
        self.rng = np.random.default_rng(seed)

        # Fixed physical switch leakage coupling phases between unselected ports and RFC
        self._leak_lin = 10.0 ** (-self.isolation_db / 20.0) if self.isolation_db < 90.0 else 0.0
        self._leak_phase = {
            (a, b): complex(np.exp(1j * self.rng.uniform(0.0, 2.0 * math.pi)))
            for a in array.port_order for b in array.port_order
        }
        self._lpf_cache: dict[int, np.ndarray] = {}

    def _lpf_mask(self, n: int) -> np.ndarray:
        """3rd-order Butterworth baseband low-pass response matching AD9363 rf_bandwidth."""
        H = self._lpf_cache.get(n)
        if H is None:
            f_mhz = np.abs(np.fft.fftfreq(n, 1.0 / FS_HZ)) / 1e6
            fc = 0.5 * self.rf_bw_mhz
            H = (1.0 / np.sqrt(1.0 + (f_mhz / fc) ** 6)).astype(np.float32)
            self._lpf_cache[n] = H
        return H

    def _port_complex_voltage(self, port_name: str, az_deg: float, el_deg: float, t_s: float) -> complex:
        gs = self.array.gains_db(az_deg, el_deg)
        u = np.array([
            math.cos(math.radians(el_deg)) * math.cos(math.radians(az_deg)),
            math.cos(math.radians(el_deg)) * math.sin(math.radians(az_deg)),
            math.sin(math.radians(el_deg)),
        ])
        # Compute complex voltage at every port, then apply HMC7992 switch leakage into selected port
        v_ports = {}
        for nm, port in self.array.ports.items():
            _, _, theta = port.local_angles(u)
            h_ch = self.channel.complex_gain(t_s, nm, off_axis_deg=theta)
            v_ports[nm] = (10.0 ** (gs[nm] / 20.0)) * h_ch

        v_sel = v_ports[port_name]
        if self._leak_lin > 0.0:
            for onm, v_other in v_ports.items():
                if onm != port_name:
                    v_sel = v_sel + self._leak_lin * self._leak_phase[(port_name, onm)] * v_other
        return v_sel

    def capture_i16(self, port_name: str, x_sig: np.ndarray, az_deg: float, el_deg: float,
                    t_s: float, snr_ref_db: float, lo_offset_mhz: float = 0.0,
                    interferers: list | None = None, sig_bw_cal_db: float = -3.4) -> np.ndarray:
        """Generate exact Pluto 12-bit int16 (N, 2) capture for one antenna port slot.

        `snr_ref_db`: boresight band SNR (dB) on a 9 MHz FPV band (`sig_bw_cal_db = -3.4` calibrates
        unit-RMS FM signal to match measured C `pluto_snr` band SNR = `snr_ref_db` at 0 dB gain).
        """
        n = len(x_sig)
        v_sel = self._port_complex_voltage(port_name, az_deg, el_deg, t_s)
        sig_amp = (10.0 ** ((snr_ref_db + sig_bw_cal_db) / 20.0)) * v_sel
        y = (sig_amp * x_sig).astype(np.complex64)

        if interferers:
            for intf in interferers:
                xi = intf.sample(t_s, n, lo_offset_mhz=lo_offset_mhz)
                if np.any(xi):
                    # Apply interferer's arrival angle through the antenna array if it has az/el
                    i_az = getattr(intf, "az_deg", az_deg)
                    i_el = getattr(intf, "el_deg", el_deg)
                    gs_i = self.array.gains_db(i_az, i_el)
                    i_amp = 10.0 ** ((snr_ref_db + sig_bw_cal_db + intf.rel_power_db + gs_i[port_name]) / 20.0)
                    y = y + (i_amp * xi).astype(np.complex64)

        # Apply AD9363 analog baseband RX filter skirt (before ADC quantization & thermal noise)
        if self.rf_bw_mhz > 0.0 and self.rf_bw_mhz < 19.9:
            y = np.fft.ifft(np.fft.fft(y) * self._lpf_mask(n)).astype(np.complex64)

        # Receiver thermal noise (front-end noise figure + baseband filter rolloff)
        noise = (self.rng.standard_normal(n) + 1j * self.rng.standard_normal(n)).astype(np.complex64) / math.sqrt(2.0)
        if self.rf_bw_mhz > 0.0 and self.rf_bw_mhz < 19.9:
            # AD9363 analog noise also rolls off gently at the edge of rf_bandwidth,
            # while ADC quantization + digital noise stays flat (~10% floor).
            H = self._lpf_mask(n)
            noise = np.fft.ifft(np.fft.fft(noise) * np.sqrt(0.85 * H * H + 0.15)).astype(np.complex64)

        return quantize_pluto_i16(y + noise, noise_dbfs=self.noise_dbfs, dc_lsb=self.dc_lsb)


class GeometricChannel:
    """Angle-resolved 3D geometric 5.8 GHz multipath channel.

    Unlike the scalar per-port Rician approximation, every ray (direct LOS, 2-ray Fresnel
    ground bounce, discrete specular reflectors, and 3D diffuse scatterers) is evaluated
    through the true 3D antenna array gain `array.gains_db(az_ray, el_ray, freq_mhz)` AND
    exact physical patch-spacing steering phase `exp(+j * k . pos_m)`.
    """

    @classmethod
    def from_preset(cls, preset: str, **overrides) -> "GeometricChannel":
        """Construct a `GeometricChannel` from a named `CHANNEL_PRESETS` entry with optional overrides."""
        if preset not in CHANNEL_PRESETS:
            raise ValueError(
                f"Unknown channel preset: {preset!r} (expected one of {sorted(CHANNEL_PRESETS)})"
            )
        kw = dict(CHANNEL_PRESETS[preset])
        kw.update(overrides)
        return cls(**kw)

    def __init__(self, k_db: float = 8.0, speed_mps: float = 35.0, prop_dip_db: float = 1.5,
                 bank_deg: float = 25.0, body_shadow_db: float = 0.0,
                 ground_bounce: bool = True, ground_eps_r: float = 12.0,
                 ground_roughness_m: float = 0.035, rx_height_m: float = 1.75,
                 reflectors: list[SpecularReflector] | None = None,
                 n_scat: int = 10, scat_az_spread_deg: float = 35.0,
                 scat_el_spread_deg: float = 10.0, seed: int = 42):
        self.rng = np.random.default_rng(seed)
        self.k_lin = 10.0 ** (float(k_db) / 10.0)
        self.f_doppler = float(speed_mps) / (3e8 / 5.8e9)
        self.prop_dip_db = float(prop_dip_db)
        self.bank_deg = float(bank_deg)
        self.body_shadow_db = float(body_shadow_db)
        self.ground_bounce = bool(ground_bounce)
        self.ground_eps_r = float(ground_eps_r)
        self.ground_roughness_m = float(ground_roughness_m)
        self.rx_height_m = float(rx_height_m)
        self.reflectors = list(reflectors) if reflectors else []

        self.n_scat = int(n_scat)
        self.scat_daz = self.rng.normal(0.0, scat_az_spread_deg, self.n_scat)
        self.scat_del = self.rng.normal(0.0, scat_el_spread_deg, self.n_scat)
        self.scat_doppler = self.f_doppler * np.cos(self.rng.uniform(0.0, 2.0 * math.pi, self.n_scat))
        self.scat_phase0 = self.rng.uniform(0.0, 2.0 * math.pi, self.n_scat)
        self.scat_amp = np.ones(self.n_scat) / math.sqrt(max(self.n_scat, 1))
        self.los_phase0 = float(self.rng.uniform(0.0, 2.0 * math.pi))

    def port_voltages(self, array: AntennaArray, pose, tgt_state: dict,
                      t_s: float, freq_mhz: float = 5800.0) -> dict[str, complex]:
        """Compute complex RF voltage `{port_name: V}` across all ports from all 3D rays."""
        az_w = float(tgt_state["az_world"])
        el_w = float(tgt_state["el_world"])
        az_h, el_h = pose.target_angles(az_w, el_w, t_s)
        lam = 299.792458 / max(float(freq_mhz), 100.0)

        # Common-mode 3-blade prop AM + optional airframe/LiPo shadowing during flight maneuvers
        prop_db = -0.5 * self.prop_dip_db * (1.0 - math.cos(2.0 * math.pi * 913.0 * t_s))
        if self.body_shadow_db > 0.0:
            # Smooth maneuver-timescale battery/carbon-arm dip (~0.35 Hz + 1.1 Hz harmonic)
            w = 0.5 * (1.0 + math.sin(2.0 * math.pi * 0.35 * t_s + 0.7))
            sh_db = -self.body_shadow_db * (w ** 3)
        else:
            sh_db = 0.0
        tx_gain = 10.0 ** ((prop_db + sh_db) / 20.0)

        los_scale = math.sqrt(self.k_lin / (self.k_lin + 1.0)) * tx_gain
        scat_scale = math.sqrt(1.0 / (self.k_lin + 1.0)) * tx_gain

        v_ports = {nm: 0.0j for nm in array.port_order}

        # 1. Direct LOS ray
        u_los = _unit_vec(az_h, el_h)
        gs_los = array.gains_db(az_h, el_h, freq_mhz=freq_mhz)
        los_ph = complex(math.cos(self.los_phase0), math.sin(self.los_phase0))
        roll_rad = math.radians(self.bank_deg) * math.sin(2.0 * math.pi * 0.45 * t_s) if self.bank_deg > 0.0 else 0.0
        for nm, port in array.ports.items():
            _, _, theta = port.local_angles(u_los)
            pol = 1.0
            if self.bank_deg > 0.0:
                ar_db = 0.5 + 2.0 * min(1.0, (theta / 45.0) ** 2)
                pol = 10.0 ** ((-ar_db * (math.sin(roll_rad) ** 2)) / 20.0)
            st_ph = port.steering_phase(u_los, freq_mhz=freq_mhz)
            v_ports[nm] += los_scale * pol * (10.0 ** (gs_los[nm] / 20.0)) * st_ph * los_ph

        # 2. 2-ray Fresnel RHCP ground bounce (arrives at -psi below horizon; z is height above helmet)
        z_rel = float(tgt_state.get("z", 0.0))
        h_rx = self.rx_height_m
        if self.ground_bounce and (z_rel + h_rx) > 0.2:
            x, y = float(tgt_state["x"]), float(tgt_state["y"])
            d_h = max(1.0, math.hypot(x, y))
            z_ground = max(0.2, z_rel + h_rx)
            psi_deg = math.degrees(math.atan2(z_ground + h_rx, d_h))
            d_dir = math.hypot(d_h, z_rel)
            d_ref = math.hypot(d_h, z_ground + h_rx)
            delta_d = d_ref - d_dir
            gnd_ph_ang = self.los_phase0 - (2.0 * math.pi * delta_d / lam)
            gamma = fresnel_rhcp_ground(
                psi_deg, eps_r=self.ground_eps_r,
                roughness_m=self.ground_roughness_m, freq_mhz=freq_mhz,
            )
            gnd_coeff = los_scale * gamma * complex(math.cos(gnd_ph_ang), math.sin(gnd_ph_ang))
            az_g_h, el_g_h = pose.target_angles(az_w, -psi_deg, t_s)
            u_gnd = _unit_vec(az_g_h, el_g_h)
            gs_gnd = array.gains_db(az_g_h, el_g_h, freq_mhz=freq_mhz)
            for nm, port in array.ports.items():
                v_ports[nm] += gnd_coeff * (10.0 ** (gs_gnd[nm] / 20.0)) * port.steering_phase(u_gnd, freq_mhz=freq_mhz)

        # 3. Discrete world-frame specular reflectors (e.g. building/tree-line in front of wearer)
        for ref in self.reflectors:
            az_r_h, el_r_h = pose.target_angles(ref.az_world_deg, ref.el_world_deg, t_s)
            u_ref = _unit_vec(az_r_h, el_r_h)
            gs_ref = array.gains_db(az_r_h, el_r_h, freq_mhz=freq_mhz)
            r_amp = tx_gain * (10.0 ** (ref.refl_db / 20.0))
            r_ph_ang = ref.phase0_rad + 2.0 * math.pi * (self.f_doppler * ref.doppler_scale) * t_s
            r_coeff = r_amp * complex(math.cos(r_ph_ang), math.sin(r_ph_ang))
            for nm, port in array.ports.items():
                v_ports[nm] += r_coeff * (10.0 ** (gs_ref[nm] / 20.0)) * port.steering_phase(u_ref, freq_mhz=freq_mhz)

        # 4. Diffuse 3D lateral/horizon scatterers (spatially coherent via true patch coordinates)
        if self.n_scat > 0 and scat_scale > 1e-4:
            for k in range(self.n_scat):
                az_k = ((az_h + float(self.scat_daz[k]) + 180.0) % 360.0) - 180.0
                el_k = max(-45.0, min(65.0, el_h + float(self.scat_del[k])))
                u_k = _unit_vec(az_k, el_k)
                gs_k = array.gains_db(az_k, el_k, freq_mhz=freq_mhz)
                ph_k = float(self.scat_phase0[k] + 2.0 * math.pi * self.scat_doppler[k] * t_s)
                c_k = scat_scale * float(self.scat_amp[k]) * complex(math.cos(ph_k), math.sin(ph_k))
                for nm, port in array.ports.items():
                    v_ports[nm] += c_k * (10.0 ** (gs_k[nm] / 20.0)) * port.steering_phase(u_k, freq_mhz=freq_mhz)

        return v_ports
