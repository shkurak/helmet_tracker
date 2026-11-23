# FPV drone captures, 2026-11-12

Analog FPV drone, VTX on **band E channel 3 = 5665 MHz**. HackRF One (fw n_250816), trimmed "4G" strip antenna,
no external LNA. All files: `hackrf_transfer -r`, centre 5665 MHz, **20 Msps**, 8-bit interleaved I/Q (`.cs8`).
`.cs8` files are git-ignored (local only, ~2.5 GB). Check any file with `python3 legacy/early_rf_2026-10/capstat.py <file>`.

| File | Scene | Gains (LNA/VGA/amp) | Usable | Level |
|---|---|---|---|---|
| bg_E3_off.cs8 | drone off, background | 24/20/off | 10.00 s clean | rms 1.8, flat floor + DC spike only |
| E3_25mW_2m.cs8 | 25 mW, 2 m | 40/20/off | 20.18 s clean (stream stopped after) | peak 16, rms 7.2, ~22 dB over band edges |
| E3_500mW_2m.cs8 | 500 mW, 2 m | 40/20/off | gap at 17–19 s, do not replay | — |
| **E3_500mW_2m_clean17s.cs8** | first 17 s of the above | 40/20/off | **17.00 s clean, use for replay** | peak 40, rms 27.7, ~34 dB over band edges |
| bg_E3_off_lna40.cs8 | drone off, background (taken after the drone captures) | 40/20/off | 7.82 s total, first 7 s clean (stream stopped) | rms 2.2, flat floor 34.9 dB + DC spike |
| E3_500mW_2m_rotA.cs8 | 500 mW, 2 m, drone rotated (angle not noted) | 40/20/off | 10.58 s clean (stream stopped after) | rms 25.5, ~1 dB below first orientation |

Notes
- Signal energy sits about −4…+4 MHz around centre, peak near +1 MHz.
- At 25 mW: amp on gave only +1 dB SNR, so captures use amp off.
- True SNR vs bg_E3_off_lna40 (floor 34.9 dB in the 2 MHz median slices): 25 mW ≈ 21 dB, 500 mW ≈ 34 dB at the peak slice.
  At 500 mW the signal still lifts the floor by 4–9 dB out to ±8 MHz (FM video sidebands); ±8–10 MHz is at the floor,
  so the 20 MHz window holds the whole signal.
- HackRF stream stalled in 4 of 6 long captures (stops or drops after 6–20 s); data before the stall is contiguous.
  Check each capture's `.log` (per-second rate must be ~40) and the sample count. Cause not investigated (cable/port/USB power saving?).

Replay (looped; HackRF TX at 5.8 GHz is only about −10…0 dBm vs 27 dBm VTX, so it behaves like a far-away drone):

    hackrf_transfer -t captures/fpv_2026-11-12/E3_500mW_2m_clean17s.cs8 -f 5665000000 -s 20000000 -x 47 -a 1 -R

Video decode (`python3 src/fpv_video_decode.py <file> --start S --fields N --out x.png`, colour by default, `--mono` for greyscale):
- **PAL**, line 64.000 µs, sync = low frequency (about −3.7 MHz). Betaflight OSD: DISARMED, 6S 22.3 V (3.70 V/cell), 0.7 A.
- decoded_500mW.png: clean picture. decoded_25mW.png: still readable, visible FM noise pattern (21 dB SNR).
- decoded_*_colour.png: PAL colour from the burst (ACC + 2-line PAL averaging). Scene is mostly grey/beige with a blue spot bottom-left;
  Colours confirmed by the user as matching the real scene (2026-11-12).

## Replay level vs the real drone (2026-11-12 evening)

Pluto (RX1 patch aimed, RX2 not aimed) fixed 2 m from one marked spot; drone and HackRF placed there in turn,
order HackRF → drone 25 mW → drone 500 mW → HackRF. `pluto_band.py`: band power 0.3–8 MHz either side of 5665 MHz
(centre left out: Pluto DC + HackRF LO leak), background subtracted, log `logs/hackrf_cal.jsonl`.
Replay file `E3_500mW_2m_clean17s_x3.cs8` (the clean 17 s ×3, peak 120/127, +9.3 dB over the unscaled file), HackRF -x 47 -a 1.

| Source | RX1 at gain 40 scale | below drone 500 mW |
|---|---|---|
| drone 500 mW | +10.7 dBFS (measured −8.1 at gain 20, +18.8 dB gain step from the 25 mW pair) | 0 |
| drone 25 mW | −4.0 dBFS | 14.7 dB |
| HackRF replay ×3 (first / repeat) | −34.7 / −34.1 dBFS | **≈45 dB** |

- Pluto linear: gain 40→30 −10.0 dB, 20→10 −10.0 dB; 30→20 −8.8 dB (gain-table step, not compression).
- VTX 25→500 mW: +14.7 dB measured (nominal 13.0).
- HackRF repeat within 0.6 dB on RX1 (RX2 moved ~5 dB: not aimed, multipath; use RX1 only).
- Free-space equivalent: replay at 2 m ≈ drone 25 mW at ~70 m ≈ drone 500 mW at ~370 m.
- HackRF antenna: a dual-band (2.4/5 GHz) Wi-Fi antenna with a red mark, gain unknown (not the trimmed strip).
  Keep exactly this antenna on the HackRF for replay, or the levels below shift by the gain difference.
- HackRF ~15 dB weaker than the paper estimate. With a proper 5 GHz antenna the likely causes are the HackRF's low
  output at 5.7 GHz, CP (drone) vs linear (HackRF) polarisation (~3 dB) and the unknown antenna gains.
  The offset is valid for this antenna pairing only.

## Simulated distance levels (500 mW drone, free space, Pluto RX1 gain 50, HackRF at the marked 2 m spot)

SNR reference: replay ×3 at -x 47 -a 1 = 19.3–19.7 dB SNR at gain 50 (background −44.4…−44.5 dBFS);
drone 500 mW is 45 dB stronger. Extra loss vs 2 m = 20·log10(d / 2 m).

| Simulated distance | Command (file, -x, -a) | Band RX1 g50 | SNR |
|---|---|---|---|
| 370 m | ×3, 47, 1 | −24.7 / −25.2 dBFS (measured) | 19.3–19.7 dB |
| 500 m | ×3, 45, 1 | ≈ −27.3 (target; -x 44 measured −28.3) | ≈ 17 dB |
| 1 km | unscaled, 47, 1 | −34.0 (measured) | ≈ 11 dB |
| ~1.4 km | ×3, 44, **0** | −35.3 (measured) | 8.7 dB, picture noisy but OK |

- HackRF amp (-a 1) = **+7.0 dB** at 5665 MHz. Forgetting `-a 1` was the cause of a "too weak" first try.
- HackRF -x steps track 1 dB/step (47 → 44 = −3.1 dB).

## Live picture on the Pluto

`python3 src/pluto_video_live.py --gain 50 --noise -44.4` — burst mode (60 ms at 20 MS/s per update, USB 2.0 can't stream
20 MS/s), ~1.6 updates/s, colour; title shows band, SNR, sync share (98 % = perfect), peak/CLIP.
Test at 370 m level: 17/19 updates clean (98 % sync), 2 noisy with 15–22 % sync and one tear. Not the file (98 % sync
everywhere) and not HackRF TX (steady 40 MB/s); suspects Wi-Fi ch 132 overlapping 5665 MHz or a Pluto buffer glitch
(first capture). Not investigated.

## SNR and dDB of the FPV link: how low (offline test, 20 Nov 2026)

`experiments/mavic_snr_2026-11-20/test_fpv.py` (output `test_fpv.out`):
- **Input:** 12 ms pieces of `E3_500mW_2m_clean17s.cs8` on two simulated channels, RX2 = RX1 − 6 dB (true dDB +6).
- **Noise:** either white, or the real HackRF floor (`bg_E3_off_lna40.cs8`).
- **SNR:** FPV power over noise in the whole 20 MHz. For scale, the replay table above puts 1 km at 500 mW at about +10 dB on this scale.

**Methods:**
- **band:** `head_app --band` (0.3–5 MHz vs median at 7.5–9.5 MHz). It suits FM video, which keeps its power within ±4 MHz.
- **band + baseline:** the in-band / reference ratio of the floor alone (no signal) divided out.
- **Line-sync fold:** lag-64 product folded over the PAL line. It finds the sync pulse, and the line period is
  1279.74 samples, about 200 ppm off 64 µs. But it's about 6 dB less sensitive than band, and it fires on the Mavic and
  on the real floor, so it's dropped.

| SNR | white: detected | white: dDB within 2 dB | real floor, raw: dDB | real floor + baseline: dDB within 2 dB |
|---|---|---|---|---|
| 0 dB | 100 % | 100 % | +4.0 (biased) | 100 % |
| −5 dB | 100 % | 100 % (sd 0.3) | +2.4 (biased) | 100 % |
| −10 dB | 100 % | 93–97 % (sd 0.8) | +1.1 | 80 % |
| −13 dB | 100 % | ~70 % | | 47 % |
| −16 dB | 100 % | 20–43 % | | 20 % |
| −20 dB | 23 % | — | | |

**On paper, free space, 500 mW:**
- **dDB:** reliable to about −10 dB, 20 dB below the 1 km level, so about 10 km.
- **Detection:** to about −16 dB, so about 20 km.
- **At 25 mW:** about 2 km for dDB and 4–5 km for detection.

**Limits:**
- **Floor shape:** the real HackRF floor's reference is 1.7 dB below its in-band floor, which pulls dDB towards 0.
- **Weaker channel:** it sets the dDB precision.
- **No discrimination:** band can't tell FPV from other wideband signals. A Mavic at +10 dB reads as FPV 83 % of the time.
- **Co-channel Mavic:** one as strong as the FPV skews the FPV's dDB, and one 10 dB stronger flips it. The `--mavic` CP detector can flag that case.

## To-do

- [ ] **Noise-floor baseline for `--band`** (do first). `band_scan.py` already does this with its sweep floor
  (docs/findings/band_scan.md); head_app `--band` still uses the 7.5–9.5 MHz reference.
  - Capture once with no signal (antennas off or band empty), per gain, and store the in-band / noise-reference ratio per channel.
  - Divide it out of every reading.
  - Without it, a non-flat floor pulls dDB towards 0: on the HackRF floor, +1.1 instead of +6 at −10 dB. The Pluto's floor shape is unknown.
- [ ] **Mean instead of median for the band noise reference** (or correct the median's bias). The median of 58
  averaged spectra is ~0.6 % low, which biases dDB by −0.4 to −1 dB at low SNR. The weaker channel suffers most.
- [ ] **Average dDB over several captures for weak signals.** The error at −10…−16 dB is statistical, so N captures
  should give about 1/√N of the spread.
