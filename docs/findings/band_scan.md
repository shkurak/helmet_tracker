# 5.8 GHz band scan: find every FPV and Mavic without knowing their frequency (offline test, 20 Nov 2026)

Offline test: `experiments/mavic_snr_2026-11-20/test_scan.py` (outputs `test_scan.out`, `test_scan_limit.out`).

**Tool: `band_scan.py`.** It does the same steps, with the measures shared from `df_live.measure_band` / `measure_cp`
(head_app uses them too).
- `python3 src/band_scan.py`: sweeps until Ctrl-C and prints each source as type, MHz, channel, width, excess, peakiness,
  CP, SNR1/SNR2 and dDB. Logs go to `logs/band_scan.jsonl`.
- `--save DIR`: keeps each sweep's raw step spectra (npz), for the first bench check: with nothing transmitting, is the
  Pluto floor shape the same at every step? Watch the printed "residual excess" (it must stay under `--thr` 3 %).
- `--sim "fpv:5806:-8:+3,mav:5780:0:-2"`: no Pluto, the recordings over the HackRF floor. On 20 Nov this reproduced the
  test: three sources found and dDB within 0.2 dB. An FPV on the Mavic's shoulder (5771 next to a Mavic at 5760.5) was
  snapped to R4 5769, not B3 5771, with its dDB pulled by the Mavic. Noise only: nothing found.
- The residual after a +10 dB FPV reached 2.7 % (its FM tails), close to the 3 % threshold. Watch for false
  "FPV" next to a strong one.

## Method

1. **Sweep.** 20 Pluto captures (12 ms, 20 MS/s), centres 5648 + 16·k MHz, keeping the middle ±8 MHz of each:
   5640–5960 MHz, which covers FPV bands A/B/E/F/R and Mavic O3 (5725–5850).
2. **Floor.** For each channel and each 250 kHz offset bin, take the median over the 20 steps. The receiver's floor
   shape is the same at every step, and a source fills only 1–2 steps at any one offset. So no no-signal capture is needed.
3. **Excess.** psd / floor − 1, averaged over both channels, stitched into one spectrum, ±0.4 MHz around each
   step centre (DC) interpolated, then smoothed over 4 MHz. Threshold = 1.2 × the 99th percentile of the noise-only maximum (2.9 %).
4. **Candidates, strongest first.** For each hump: half-max centre and width, peakiness (the 1 MHz-smoothed max over
   the mean within ±5 MHz), and the CP contrast of a 12 ms dwell on it.
   - width < 3 MHz → a masking artefact, drop it;
   - width < 10 MHz and peaky > 2.5 → **FPV** (seen: width 3.8–4.5, peaky 3.3–6.4). Mask ±10 MHz (its FM tails);
   - otherwise CP > 5 → **Mavic** (width 13–19, peaky 1.1–1.4, CP 25–56). Subtract its plateau level within ±8 MHz and clamp
     ±13 MHz; a Mavic within 20 MHz of one already found is the same one (its plateau is lumpy, because each step
     sees different bursts);
   - otherwise "wide, unknown" (e.g. Wi-Fi: not tested).
5. **Centre and bearing.** Subtract the hump bias (FPV +0.75 MHz from the carrier, Mavic +0.62), snap the FPV to the
   channel table, then dwell on it. dDB: FPV from the band with the **sweep floor** as noise (this is the to-do
   "noise-floor baseline", for free); Mavic from CP.

## Results (15 random sweeps per row, each source with a random dDB within ±6; SNR as in the earlier tests)

| Scene (real HackRF floor) | Found | Type | Freq error | FPV channel | dDB error, median (max) |
|---|---|---|---|---|---|
| Noise only | 0 false | | | | |
| Mavic +5, FPV +10, FPV 0 | all, 0 false | 100 % | ≤ 1 MHz | 100 % | ≤ 0.2 dB |
| Mavic 0, FPV −8, FPV −14 | all, 0 false | 100 % | Mavic 0.25 (one 6.9), FPV ≤ 0.6 | 100 % | FPV −8: 0.3 (1.3); −14: 1.0 (4.0) |
| Mavic +5 + FPV 0 at 8–15 MHz from it, + FPV 0 | all, 0 false | 93–100 % | Mavic 3.5–4 (FPV spoils its edges) | (off-grid on purpose) | overlapping FPV 1.0 (4.1); Mavic 0.1 |
| Mavic −5, FPV −18, FPV −22 | Mavic 15/15, FPV −18 14/15, FPV −22 3/15; 1 false | 93–100 % | ≤ 0.6 | 100 % | FPV −18: 1.7 (12.5) |

- With white noise the numbers are the same or better.
- **Sweep floor vs band noise reference:** with the sweep floor, the FPV dDB error at −8 / −14 dB falls from 1.5 / 3.5 to
  0.3 / 1.0 dB on the real floor.
- **Limits:** detection to about −18 dB for FPV (about 28 dB below the 1 km / 500 mW level, ~25 km free space on paper)
  and to −5 dB in-burst for the Mavic, both in one sweep. A bearing (dDB within 2 dB) to about −14 dB for FPV.

## Not tested / caveats

- The real HackRF floor recording is the *same* at every step here. The Pluto's floor may change with LO frequency
  (gain flatness, LO leak). The median floor copes only with shape that doesn't change from step to step.
- If sources fill more than half the steps at some offset, the median floor breaks. That needs about 10+ signals.
- Wi-Fi (5745–5825, bursty OFDM, 20–80 MHz), other wideband signals, and two FPVs within 10 MHz of each other (the
  weaker is masked) aren't tested.
- **Time:** 20 steps × (iio_readdev start ≈ 0.35 s) ≈ 7–8 s per sweep today, plus 1–2 dwells per source. With a persistent
  IIO buffer it would be about 0.5 s.

## To-do

- [ ] **Pluto, nothing transmitting** (do first): `python3 src/band_scan.py --count 5 --save logs/scan_bench --label "floor, no TX"`.
  - The residual excess must stay under `--thr` (3 %) with 0 sources.
  - From the saved spectra: is the floor shape the same at every step? (Per offset bin, the spread across the 20 steps
    should be about the noise, ~2 %.) If it changes with the LO, the median floor fails and we need a stored per-step floor.
  - Note the real sweep time (expected 7–8 s with `iio_readdev`).
- [ ] **Pluto + HackRF replay**, one source at a time, then FPV and Mavic together:
  - FPV `E3_500mW_2m_clean17s.cs8` at a few channels and levels (the README table: 500 m, 1 km, ~1.4 km);
  - the Mavic recording at a few centres.
  - Check that the frequency, type and dDB match the sim. Watch for false "FPV" next to a strong one (the residual reached 2.7 % in the sim).
- [ ] Persistent IIO buffer for the sweep (about 0.5 s instead of 7–8 s), only if the sweep time is a problem in use.
