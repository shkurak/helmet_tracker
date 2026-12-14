# Target RF Fingerprints & HackRF Replays

## 1. DJI Mavic 3 (O3 / O3+) Video Downlink

Full write-up in `docs/findings/mavic_link.md`; offline tests in `experiments/mavic_snr_2026-11-20/test_snr.py`.

- **Observed spectrum (Ukraine):** 5.8 GHz, 20 MHz wide (e.g. `5810.5–5828.5 MHz`, center ~`5819.5 MHz`, off Wi-Fi grid; also seen hopping to `5814.4`, `5779.9 MHz`; sometimes 10 MHz wide).
- **Waveform:** LTE-numerology OFDM (`15 kHz` subcarrier spacing, `N = 1333` samples @ 20 MS/s, CP ~94 samples, slot = 7 symbols / 0.5 ms), ~40% duty, rigid **10 ms frame period**. Repeating sync symbols change across epochs (fixed matched-filter templates fail).
- **Detector (`df_live.measure_cp`, `band_scan.cp` / `cp_pair`, `--cp-thr 5`):**
  - Cyclic-prefix correlation folded over the 0.5 ms slot + contrast test (plain CP ρ falsely triggers on PAL analog FPV because the 64 µs line period is near the OFDM symbol length).
  - Performance: 100% Mavic detection down to **−5 dB in-burst SNR** (`dDB` sd ~0.9 dB), 0% false trigger on analog FPV. Band power mode is useless on Mavic (~0 dB).
  - Co-channel FPV ≥ Mavic masks the Mavic (no wrong bearing).
- **Capture file (local `.cs8`, gitignored):** `captures/mavic_2026-10-13/mavic_5819M5_20Msps_20261013_134317.cs8`.
- **Bench pitfall:** External WYDZ LNA powered from a USB powerbank can auto-shutoff at low load and make signals "vanish" — check the LNA LED if ever using it.

## 2. Analog 5.8 GHz FPV Video (PAL FM)

Full write-up & calibration table in `captures/fpv_2026-11-12/README.md`.

- **Signal:** PAL FM composite video, line period 64.000 µs (sync low ~−3.7 MHz), signal energy ±4 MHz around channel center (peak ~+1 MHz), FM tails out to ±8 MHz at high SNR. Always on (continuous, unlike Wi-Fi/RC bursts).
- **Detector (`df_live.measure_band` / `band_detail`):** Power in `0.3–5 MHz` vs median noise floor at `7.5–9.5 MHz` (requires `--fs 20`). In blind `band_scan`, uses the sweep median floor instead of 7.5–9.5 MHz (removes floor-shape bias; dDB within 2 dB down to −14 dB).
- **Captures (local `.cs8`, gitignored; check with `legacy/early_rf_2026-10/capstat.py`):**
  - `captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8` (17 s clean, 5665 MHz E3, ~34 dB SNR) and `..._x3.cs8` (+9.3 dB scaled for replay).
  - Background reference: `bg_E3_off_lna40.cs8`.
  - Note: HackRF RX at 20 MS/s often stalls after 6–20 s; always verify sample count & per-second `.log` rate (~40 MB/s).
- **Replay calibration (2 m, Pluto RX1 g50, HackRF using its red-marked dual-band Wi-Fi antenna):**
  - `×3` file at `-x 47 -a 1` is **~45 dB below a 500 mW drone** (~30.5 dB below 25 mW) → equivalent to 500 mW at **~370 m** free space (SNR ~19.5 dB).
  - Simulated 500 mW distances at 2 m: **500 m** = `×3 -x 45 -a 1` (SNR ~17 dB); **1 km** = unscaled `-x 47 -a 1` (SNR ~11 dB); **~1.4 km** = `×3 -x 44 -a 0` (SNR ~8.7 dB). HackRF `-a 1` amp = +7.0 dB at 5665 MHz.
- **Video tools:** `src/fpv_video_decode.py` (offline PAL colour decoder) and `src/pluto_video_live.py` (~1.6 fps burst colour viewer on Pluto).
