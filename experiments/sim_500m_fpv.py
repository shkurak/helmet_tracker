#!/usr/bin/env python3
"""Synthetic 500 m high-speed FPV drone flyby simulator (stationary helmet).

Models realistic 5.8 GHz flight physics + dynamic changing PAL FM video to test whether
our 4-antenna Inverted-T helmet + pluto_snr Offset-LO (+4 MHz) + 3-pass median can
reliably measure bearing & elevation at 500 m and top speed (~35 m/s = 126 km/h).

Physics modeled:
  1. Kinematics: drone flying at 500 m range, 35 m/s across FOV (-45..+45 deg az, climbing el).
  2. True PAL composite FM video at 20 MS/s: 64 us lines (H-sync, back porch, active video
     sweeping full black <-> white + scene cuts + moving horizon + V-sync) + non-ideal VTX
     passband AM ripple + Pluto DC offset + 12-bit ADC quantization.
  3. Measured Maple 14 dBi antenna pattern (~34 deg HPBW, deep ~-18 dB null near 42 deg,
     -11 dB sidelobe) arranged as both legacy +-20 deg pair and 4-antenna Inverted-T
     (L=-30, C=0, R=+30, U=+25 deg el).
  4. Fast flight channel: prop-blade AM modulation (900 Hz, 1.5 dB p-p, common-mode) +
     Rician multipath fading at Doppler f_D = v/lambda = 677 Hz (common-mode ground bounce
     + spatially decorrelated lateral scatterers) + optional 5 ms co-channel bursts.
  5. Exact `pluto_snr` FFT math (512-pt Hann Welch PSD, zero-IF vs Offset-LO +4 MHz) and
     exact `head_app.angle_from_4ant` / `df_live.angle_from` bearing estimators.

Run:
    python3 experiments/sim_500m_fpv.py
"""
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

import df_live
import head_app

FS = 20e6
NFFT = 512
W_HANN = np.hanning(NFFT).astype(np.float32)
FREQ_SIGNED = np.fft.fftfreq(NFFT, 1.0 / FS) / 1e6
FREQ_ABS = np.abs(FREQ_SIGNED)

# Exact masks matching src/pluto_snr/pluto_snr.c
MASK_ZERO_BAND = (FREQ_ABS >= 0.3) & (FREQ_ABS <= 5.0)
MASK_ZERO_NOISE = (FREQ_ABS >= 7.5) & (FREQ_ABS <= 9.5)
MASK_OFF_BAND = (FREQ_SIGNED >= -8.5) & (FREQ_SIGNED <= 0.5) & (FREQ_ABS >= 0.12)
MASK_OFF_NOISE = (FREQ_SIGNED >= 3.5) & (FREQ_SIGNED <= 9.0)


_MAPLE_ANG = np.array([0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 75.0, 90.0])
_MAPLE_DB  = np.array([0.0, -0.3, -1.1, -2.0, -3.4, -4.1, -4.8, -5.6, -7.2, -10.5, -15.7, -21.0, -16.0, -17.0, -20.0])


def maple_gain_db(az_off_deg, el_off_deg=0.0):
    """Measured Maple 14 dBi patch pattern (from cal/head_grid_20261126_0921.json):
    ~40 deg HPBW (-3.4 dB at 20 deg, -4.8 dB at 30 deg), deep -21 dB null at 55 deg, -16 dB sidelobe at 60 deg."""
    theta = np.hypot(az_off_deg, el_off_deg)
    return np.interp(theta, _MAPLE_ANG, _MAPLE_DB)


def synth_pal_fm_slot(t0_s, n_samples, lo_offset_mhz, rng, vtx_ripple_db=0.8):
    """Generate `n_samples` (at 20 MS/s) of realistic changing PAL composite FM video.

    Instantaneous frequency varies rapidly with H-sync (-4.0 MHz), back porch (-2.0 MHz),
    and active video (-2.0 .. +4.0 MHz) whose brightness changes both within each 20 ms
    PAL field (sky/ground gradient + moving stripes) and across scene cuts every ~0.25 s.
    """
    t = t0_s + np.arange(n_samples, dtype=np.float64) / FS
    # PAL line phase (64 us line) and field phase (20 ms field)
    line_t = np.mod(t, 64e-6)
    field_p = np.mod(t, 20e-3) / 20e-3  # 0 (top of frame) -> 1 (bottom of frame)

    # Dynamic scene: changes sharply every 0.25 s + continuous motion
    scene = int(t0_s / 0.25) % 4
    if scene == 0:
        # Bright sky top half, dark ground bottom half, scrolling horizon
        horizon = 0.45 + 0.15 * math.sin(2.0 * math.pi * 1.3 * t0_s)
        luma = np.where(field_p < horizon, 0.90, 0.12)
    elif scene == 1:
        # High-contrast moving vertical/diagonal bars (worst-case rapid brightness swings)
        luma = 0.5 + 0.45 * np.sin(2.0 * math.pi * (field_p * 3.0 + line_t / 15e-6 + t0_s * 7.0))
    elif scene == 2:
        # Sudden dark scene (e.g. diving into trees) -> carrier lingers near -1.5..0 MHz!
        luma = 0.15 + 0.15 * np.sin(2.0 * math.pi * field_p)
    else:
        # Sudden bright overcast glare -> carrier spends time near +2..+3.5 MHz
        luma = 0.80 + 0.15 * np.cos(2.0 * math.pi * 2.0 * field_p)

    # Map PAL composite level -> FM frequency deviation (MHz relative to carrier fc)
    # Sync tip: -4.0 MHz (0..4.7 us), back porch: -2.0 MHz (4.7..10.5 us), active video: -2.0..+3.8 MHz
    f_dev_mhz = -2.0 + 5.8 * luma
    f_dev_mhz = np.where(line_t < 4.7e-6, -4.0, np.where(line_t < 10.5e-6, -2.0, f_dev_mhz))

    # Baseband frequency with Pluto LO offset (LO = fc + lo_offset_mhz -> carrier at -lo_offset_mhz)
    f_bb_hz = (f_dev_mhz - lo_offset_mhz).astype(np.float32) * np.float32(1e6)
    phase = np.float32(2.0 * np.pi / FS) * np.cumsum(f_bb_hz, dtype=np.float32) + np.float32(rng.uniform(0.0, 2.0 * np.pi))

    # Non-ideal VTX / RF passband amplitude ripple across FM deviation
    amp_ripple = (10.0 ** (0.5 * vtx_ripple_db * np.sin(f_dev_mhz * 0.7) / 20.0)).astype(np.float32)
    x = amp_ripple * (np.cos(phase) + 1j * np.sin(phase))
    return x.astype(np.complex64)


class FlightChannel:
    """5.8 GHz high-speed multipath + prop-blade modulation channel for 4 helmet antennas."""

    def __init__(self, k_db=8.0, speed_mps=35.0, prop_dip_db=1.5, bursts=False, seed=42):
        self.rng = np.random.default_rng(seed)
        self.k_lin = 10.0 ** (k_db / 10.0)
        self.f_doppler = speed_mps / (3e8 / 5.8e9)  # ~677 Hz at 35 m/s
        self.prop_dip_db = prop_dip_db
        self.bursts = bursts

        # 12 scattered rays (sum-of-sinusoids Jakes/Clarke model)
        # First 4 = ground bounce (common-mode across horizontal L/C/R), next 8 = lateral scatterers (decorrelated)
        n_rays = 12
        self.ray_doppler = self.f_doppler * np.cos(self.rng.uniform(0, 2 * np.pi, n_rays))
        self.ray_phase0 = self.rng.uniform(0, 2 * np.pi, n_rays)
        self.ray_amp = np.ones(n_rays) / math.sqrt(n_rays)
        # Per-antenna phase offsets for the 8 lateral rays (ground bounce rays 0..3 share phase across L/C/R)
        self.ant_phase = {}
        for ant in ("az0", "az1", "c", "el"):
            ph = np.zeros(n_rays)
            ph[4:] = self.rng.uniform(0, 2 * np.pi, n_rays - 4)
            if ant == "el":
                ph[:4] = self.rng.uniform(0, 2 * np.pi, 4)  # vertical offset decorrelates ground bounce slightly
            self.ant_phase[ant] = ph

    def complex_gain(self, t_mid_s, ant_name):
        """Instantaneous multipath + prop modulation linear voltage gain at time t_mid_s."""
        los = math.sqrt(self.k_lin / (self.k_lin + 1.0))
        scat_scale = math.sqrt(1.0 / (self.k_lin + 1.0))
        ph = 2.0 * np.pi * self.ray_doppler * t_mid_s + self.ray_phase0 + self.ant_phase[ant_name]
        scat = np.sum(self.ray_amp * np.exp(1j * ph))
        h = abs(los + scat_scale * scat)
        # Common-mode 3-blade prop modulation at ~900 Hz (18,000 RPM)
        prop_db = -0.5 * self.prop_dip_db * (1.0 - math.cos(2.0 * np.pi * 913.0 * t_mid_s))
        return h * (10.0 ** (prop_db / 20.0))

    def has_burst(self, t_mid_s):
        """Optional 0.5 ms co-channel interferer burst every 5 ms (like A8 room capture)."""
        return self.bursts and (t_mid_s % 5.0e-3) < 0.6e-3


def measure_slot_snr(x_sig, sig_gain_db, snr_ref_db, lo_offset_mhz, rng, burst_snr_db=None):
    """Add Pluto thermal noise + DC offset + 12-bit quantization, then run exact pluto_snr 512-pt FFT."""
    # Scale signal to target SNR (referenced to 9 MHz band noise power)
    # Thermal white noise has unit power per sample across 20 MHz -> density = 1/NFFT per bin.
    # For unit-amplitude FM signal across ~9 MHz (45% of 20 MHz), signal density in band is ~1/0.45 = +3.5 dB over total.
    # Calibrate so `snr_ref_db` = actual measured band SNR on boresight (sig_gain_db = 0).
    sig_amp = 10.0 ** ((snr_ref_db + sig_gain_db - 3.4) / 20.0)
    n = len(x_sig)
    noise = (rng.standard_normal(n) + 1j * rng.standard_normal(n)).astype(np.complex64) / math.sqrt(2.0)
    y = sig_amp * x_sig + noise

    if burst_snr_db is not None:
        b_amp = 10.0 ** (burst_snr_db / 20.0)
        y = y + (b_amp * (rng.standard_normal(n) + 1j * rng.standard_normal(n)) / math.sqrt(2.0)).astype(np.complex64)

    # Realistic Pluto 12-bit ADC scaling (~-35 dBFS noise floor) + ~15 LSB DC offset
    scale = 10.0 ** (-35.0 / 20.0)
    dc = (15.0 + 1j * (-11.0)) / 2048.0
    y_adc = np.clip(np.round((y * scale + dc).real * 2048.0), -2047, 2047) + \
            1j * np.clip(np.round((y * scale + dc).imag * 2048.0), -2047, 2047)
    y_adc = (y_adc / 2048.0).astype(np.complex64)

    n_frames = n // NFFT
    fr = y_adc[:n_frames * NFFT].reshape(n_frames, NFFT) * W_HANN
    psd = (np.abs(np.fft.fft(fr, axis=1)) ** 2).mean(axis=0)
    if lo_offset_mhz:
        bp = psd[MASK_OFF_BAND].mean()
        np_v = np.median(psd[MASK_OFF_NOISE])
    else:
        bp = psd[MASK_ZERO_BAND].mean()
        np_v = np.median(psd[MASK_ZERO_NOISE])
    return float(10.0 * np.log10(max(bp, 1e-15) / max(np_v, 1e-15)))


def build_cals():
    """Build noise-free calibration curves from the exact Maple 14 dBi pattern."""
    angs = np.arange(-60.0, 60.5, 1.0)  # head_app sign: + = source to the LEFT
    # Legacy 2-ant (+-20 deg): R at -20, L at +20
    g_r20 = maple_gain_db(angs + 20.0)
    g_l20 = maple_gain_db(angs - 20.0)
    cal2 = df_live.monotonic(angs, g_r20 - g_l20, "legacy_2ant")

    # 4-ant Inverted-T: R at -30, C at 0, L at +30, U at (0 az, +25 el)
    # Apply the exact same automatic sidelobe-foldback trimming as head_app.load_cal_4ant
    g_r30 = maple_gain_db(angs + 30.0)
    g_c0 = maple_gain_db(angs)
    g_l30 = maple_gain_db(angs - 30.0)
    rc, lc = g_r30 - g_c0, g_l30 - g_c0
    i0 = int(np.argmin(np.abs(angs)))
    lo = int(np.argmax(rc[:i0 + 1]))
    hi = i0 + int(np.argmax(lc[i0:]))
    angs_t, rc_t, lc_t = angs[lo:hi + 1], rc[lo:hi + 1], lc[lo:hi + 1]
    dense = np.arange(float(angs_t[0]), float(angs_t[-1]) + 1e-6, 0.5)
    cal4 = (dense, np.interp(dense, angs_t, rc_t), np.interp(dense, angs_t, lc_t))

    els = np.arange(-20.0, 45.5, 1.0)
    cal_el = df_live.monotonic(els, maple_gain_db(0.0, els - 25.0) - maple_gain_db(0.0, els), "el_4ant")
    return cal2, cal4, cal_el


def drone_angles_at(t_s, speed_mps=35.0, dist_m=500.0):
    """Flyby trajectory at 500 m, 35 m/s: x from -420 m to +420 m (24 s total), climbing 20 -> 140 m."""
    x = -420.0 + speed_mps * t_s        # +x = right -> head_app internal az (+ = left) = -atan2(x, dist)
    z = 20.0 + 5.0 * t_s                # climbs 5 m/s -> el +2.3 .. +15.6 deg
    az_deg = -math.degrees(math.atan2(x, dist_m))
    el_deg = math.degrees(math.atan2(z, math.hypot(x, dist_m)))
    return az_deg, el_deg


def run_scenario(title, snr_peak_db, k_db, speed_mps=35.0, dist_m=500.0, bursts=False, duration_s=18.0):
    cal2, cal4, cal_el = build_cals()
    ch = FlightChannel(k_db=k_db, speed_mps=speed_mps, prop_dip_db=1.5, bursts=bursts, seed=101)
    rng = np.random.default_rng(202)

    print(f"\n=== {title} ===")
    print(f"    range={dist_m:.0f} m, speed={speed_mps:.0f} m/s ({speed_mps*3.6:.0f} km/h, max {math.degrees(speed_mps/dist_m):.1f} deg/s), "
          f"peak_SNR={snr_peak_db:.0f} dB, Rician K={k_db:.0f} dB, bursts={bursts}")

    # Evaluate schemes on the exact same flyby (sample 120 evenly-spaced updates across the pass for fast exact stats)
    def eval_legacy():
        az_all, az_in = [], []
        ts_grid = np.linspace(1.0, 1.0 + duration_s, 110)
        for t in ts_grid:
            snrs = {}
            for k_i, (nm, sq) in enumerate((("az0", -20.0), ("az1", +20.0))):
                ts = float(t + k_i * 0.079)
                az_t, el_t = drone_angles_at(ts, speed_mps, dist_m)
                x = synth_pal_fm_slot(ts, int(6e-3 * FS), 0.0, rng)
                g_ant = maple_gain_db(az_t - sq, el_t)
                g_ch = 20.0 * math.log10(max(ch.complex_gain(ts, nm), 1e-4))
                b_snr = (snr_peak_db + 2.0) if ch.has_burst(ts) else None
                snrs[nm] = measure_slot_snr(x, g_ant + g_ch, snr_peak_db, 0.0, rng, b_snr)
            az_true, _ = drone_angles_at(float(t + 0.0395), speed_mps, dist_m)
            est, side = df_live.angle_from(cal2, snrs["az0"] - snrs["az1"])
            if est is None:
                est = 25.0 if side == "R" else -25.0
            err = abs(est - az_true)
            az_all.append(err)
            if abs(az_true) <= 25.0:
                az_in.append(err)
        return np.array(az_all), np.array(az_in), None

    def eval_4ant(lo_off, step_ms=2.9, reps=3):
        az_all, az_in, el_errs = [], [], []
        ema_all, ema_in = [], []
        ema_az, t_ema = None, None
        # Continuous 30 Hz stream over 6 s centered on the flyby + 60 updates across full -42..+42 deg sweep
        ts_grid = np.arange(1.0, 1.0 + duration_s, 0.15)  # 120 updates across the full 18 s flyby
        for upd_i, t_start in enumerate(ts_grid):
            want_el = (upd_i % 2 == 0)
            base_ants = ["az0", "c", "az1"] + (["el"] if want_el else [])
            batch = base_ants * reps
            vals = {nm: [] for nm in base_ants}
            for k_i, nm in enumerate(batch):
                ts = float(t_start + k_i * (step_ms * 1e-3))
                az_t, el_t = drone_angles_at(ts, speed_mps, dist_m)
                x = synth_pal_fm_slot(ts, int(1e-3 * FS), lo_off, rng)
                if nm == "az0":
                    g_ant = maple_gain_db(az_t + 30.0, el_t)
                elif nm == "az1":
                    g_ant = maple_gain_db(az_t - 30.0, el_t)
                elif nm == "c":
                    g_ant = maple_gain_db(az_t, el_t)
                else:
                    g_ant = maple_gain_db(az_t, el_t - 25.0)
                g_ch = 20.0 * math.log10(max(ch.complex_gain(ts, nm), 1e-4))
                b_snr = (snr_peak_db + 2.0) if ch.has_burst(ts) else None
                vals[nm].append(measure_slot_snr(x, g_ant + g_ch, snr_peak_db, lo_off, rng, b_snr))
            t_mid = float(t_start + 0.5 * len(batch) * step_ms * 1e-3)
            az_true, el_true = drone_angles_at(t_mid, speed_mps, dist_m)
            s_r = float(np.median(vals["az0"]))
            s_c = float(np.median(vals["c"]))
            s_l = float(np.median(vals["az1"]))
            est, side = head_app.angle_from_4ant(cal4, s_r - s_c, s_l - s_c, snr_r=s_r, snr_l=s_l, snr_c=s_c)
            if est is None:
                est = 65.0 if side == "R" else -65.0
            err = abs(est - az_true)
            az_all.append(err)
            if abs(az_true) <= 25.0:
                az_in.append(err)
            if ema_az is None:
                ema_az = est
            else:
                dt = max(1e-3, t_mid - t_ema)
                alpha = 1.0 - math.exp(-dt / 0.15)
                ema_az = ema_az + alpha * (est - ema_az)
            t_ema = t_mid
            e_err = abs(ema_az - az_true)
            ema_all.append(e_err)
            if abs(az_true) <= 25.0:
                ema_in.append(e_err)
            if want_el and abs(az_true) <= 25.0:
                s_u = float(np.median(vals["el"]))
                e_est, e_side = df_live.angle_from(cal_el, s_u - s_c)
                if e_est is None:
                    e_est = float(cal_el[0][-1] if e_side == "R" else cal_el[0][0])
                el_errs.append(abs(e_est - el_true))
        return (np.array(az_all), np.array(az_in), np.array(el_errs)), (np.array(ema_all), np.array(ema_in), np.array(el_errs))

    def fmt(label, ea, ei, ee):
        el_s = f" | el med/p90={np.median(ee):.1f}/{np.percentile(ee,90):.1f} deg" if ee is not None and len(ee) else ""
        print(f"  {label:<44} | -40..+40 med/p90={np.median(ea):4.1f}/{np.percentile(ea,90):4.1f} deg "
              f"| -25..+25 med/p90={np.median(ei):4.1f}/{np.percentile(ei,90):4.1f} deg{el_s}", flush=True)

    fmt("1. Old 3-ant USB (LO=fc, 6ms/79ms, +-20)", *eval_legacy())
    raw0, _ = eval_4ant(0.0)
    fmt("2. New 4-ant zero-IF (LO=fc, 1ms x3 med)", *raw0)
    raw4, ema4 = eval_4ant(4.0)
    fmt("3. New 4-ant Offset-LO (LO=fc+4, 1ms x3 med)", *raw4)
    fmt("4. New 4-ant Offset-LO + EMA (tau=0.15s)", *ema4)


def main():
    print("Synthetic 500 m High-Speed FPV Flyby Bearing Simulation (Stationary Helmet)")
    print("Drone flies -420..+420 m across FOV at 500 m range, 35 m/s (126 km/h), dynamic changing PAL video")
    run_scenario("Scenario A: Open field, 400 mW @ 500 m (strong LOS, K=10 dB)",
                 snr_peak_db=25.0, k_db=10.0, speed_mps=35.0, dist_m=500.0, bursts=False)
    run_scenario("Scenario B: Moderate multipath + 5 ms bursts, 100 mW @ 500 m (K=5 dB)",
                 snr_peak_db=16.0, k_db=5.0, speed_mps=35.0, dist_m=500.0, bursts=True)
    run_scenario("Scenario C: Weak / 25 mW @ 500 m or deep body shadow (K=6 dB)",
                 snr_peak_db=9.0, k_db=6.0, speed_mps=35.0, dist_m=500.0, bursts=False)


if __name__ == "__main__":
    main()
