# Field test 2: 24 Oct 2026

Outdoor calibration, validation, GPS comparison and range of the 2-antenna amplitude direction finder. First field
day with the phone sweeping frequencies on its own (no laptop–phone link).

## Setup

| | |
|---|---|
| Receiver | PlutoSky R2 on the manual turntable (1° marks), gain 60 dB manual, 20 MS/s, LO = f − 0.5 MHz |
| Antennas | 2× Maple 14 dBi, ±20° squint, fixed on the stand. **Wiring since 24 Oct: A (left) → RX1, B (right) → RX2**, the standard convention, so no `--rx1-right` |
| Source | Redmi Note 10 Pro + HackRF, CW, TX VGA 47 dB + RF amp, about 5 m in front of the stand at 0° |
| Frequencies | 5730–5870 MHz in 20 MHz steps (8), 0.5 s each, set in the app ("Frequency sweep") |
| Laptop | `--phone-sweep --dwell 0.5 --tone 0.4 --ms 10` (20 for the range runs), `--gain 60` |
| Stand position | 49.339826, 28.403242; **0° points to azimuth ~286.5°** (from GPS walk 1) |
| Sign convention | positive angle = source to the right (clockwise); turning the table left puts the source at + |

## Results in short

| What | Result |
|---|---|
| Outdoor calibration | monotonic −25…+20°, ~0.9 dB/° in the middle; beyond ±25° the curve folds back |
| Validation (angles not in the calibration, ±17.5°) | **rms 0.57°, max 0.81°**; 0.32° rms after removing a 0.47° constant offset |
| Bearing vs GPS, walk 3 (≥ 25 m) | rms 5.4° (4.6° at stops), mean −3.4°; mostly the ~4° table turn plus GPS error (±5–8°) |
| Range with this source | **reliable ≤ 70 m, marginal 70–100 m, nothing beyond ~110 m** |
| SNR vs distance | follows free-space loss within 1–2 dB: every +6 dB of signal doubles the range |
| Phone sweep without Wi-Fi | works: 8/8 frequencies every 4 s once the rotation bug was fixed |

## Timeline

| Time | What |
|---|---|
| 14:05 | Signal check at 5 m: 8/8 frequencies, SNR 29–31 dB (gain 50), ΔdB −1.4 ± 0.1 |
| 14:06 | Gain check: 50 → 60 adds ~6 dB SNR, peak 144/2047 (no clipping); 70 rejected (AD9361 max ~62 dB at 5.8 GHz) |
| 14:07–14:42 | Calibration sweep, with a 20-min break 14:10–14:30 (the stand base moved in the break) |
| ~14:44 | Base fixed to the ground; 0° reads −0.7°, steady |
| 14:46–14:52 | Validation sweep |
| 14:54–15:03 | GPS walk 1: **phone lost the sweep** (rotation bug); GPS gave the 0° heading 286.5° |
| 15:08–15:14 | GPS walk 2: **lost again at 15:10:15** (rotation); only near-stand data |
| ~15:18 | App fixed (rotation no longer restarts it), verified by hand rotation |
| ~15:22 | Pluto dropped off USB and was re-plugged; **the table turned ~3–4°** |
| 15:27–15:32 | GPS walk 3: fully logged (66 updates, all 8/8 frequencies) |
| 15:45–15:48 | Source-position check (−2.8 to −4.0°, was 0 to +0.5° at 15:08); capture timing and FFT tests |
| 15:50–16:02 | Range walk at a fixed frequency, out to 158 m along 0° |

## Calibration (14:07–14:42, 5 m, gain 60)

File `cal/df_pattern_20261024_1406.json` (all points); use **`cal/df_pattern_20261024_1406_post.json`**, which has
only the points after the break.

- **Sign right for the new wiring:** source on the right → ΔdB negative (RX2 stronger), on the left → positive.
- Repeats within 0.1–0.4 dB, all 8 frequencies seen at every angle.
- **The stand base moved in the break:** after it, +5…+20° read 1–2.7 dB more negative and +40° 1 dB less negative,
  the pattern of a ~1.5° rotation (an electronics drift would shift every angle the same way). 0° drifted −1.55 →
  −1.99 → −3.13 dB over the sweep.
- Post-break curve (ΔdB): +25 −17.6, +20 −17.6, +15 −14.1, +10 −10.3, +5 −6.3, 0 −2.6, −5 +2.7, −10 +7.3,
  −15 +12.8, −20 +18.0, −25 +20.9.
- **Usable range −25…+20°.** +20° and +25° read the same, so +20° is the real right-hand limit. Beyond ±25° the curve
  folds back: +40° reads like ~+10°, and **±60° reads close to 0 dB (+0.9 / +1.8)**, i.e. like straight ahead.
- Spread between the 8 frequencies at one angle outdoors: ~2–4 dB (indoors 4–8 dB), so frequency averaging still
  matters outdoors, though less.

## Validation (14:46–14:52)

File `cal/df_pattern_20261024_1446.json`, against the post-break curve.

| True | +0 | +2.5 | +7.5 | +12.5 | +17.5 | 0 | −2.5 | −7.5 | −12.5 | −17.5 | 0 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Measured | −0.7 | +1.8 | +7.3 | +12.7 | +17.5 | −0.7 | −3.2 | −7.8 | −13.0 | −18.2 | −0.8 |
| Error | −0.71 | −0.70 | −0.20 | +0.20 | −0.01 | −0.72 | −0.66 | −0.35 | −0.50 | −0.69 | −0.81 |

- **rms 0.57°, max 0.81°**, the same as indoors (0.58°).
- 0° steady through the sweep (ΔdB −1.81 / −1.81 / −1.71): the fixed base holds.
- A constant −0.47° offset (the base was refitted after the calibration); without it rms 0.32°.
- Weakest channel ≥ 26 dB SNR at ±17.5°.

## GPS comparison

Script: `experiments/gps_compare.py` (meter log label + phone session folders + stand position + heading). GPS angle
= azimuth from the stand minus 286.5°, positive clockwise.

**Heading of 0° (walk 1, 15:00–15:02):** walked out along the stand's centre line to 77 m and back; the fixes at
45–77 m all fall within 285.7–287.4° → **0° = 286.5° ± ~2°**. Valid only until the table turned at ~15:22.

**Walk 3 (15:27–15:32),** stops at ≥ 25 m:

| Leg | GPS angle | Measured | Difference | GPS accuracy |
|---|---|---|---|---|
| Out along 0°, 31–42 m (incl. stop at 42 m) | 0 to +2° | −2.4 to −6.8° (~−5) | −3 to −8° | 3.8 m → ±5° |
| Left stop, 32 m | −21° | −16 to −17.5° | +3.5 to +5° | 3.8–9.9 m → ±7–18° |
| Right stop, 23.5 m | +23 to +25° | +8 to +12° | −11 to −16° | 9.9 m → ±24° |

- All 27 readings at ≥ 25 m: mean −3.4°, **rms 5.4°**; at stops 4.6°. GPS alone accounts for ±5–8°.
- Direction is right everywhere (left reads left, right reads right, the line reads near 0).
- The ~−5° along the line matches the table turn (source position then read −2.8…−4.0° instead of 0).
- The right stop can't be judged: GPS 9.9 m, and at +24° it was at the curve's edge (a source at +35–40° also reads
  ~+10°).
- **GPS near the stand is off by 4–5 m** (the source position at 5 m showed at 1.6 m, azimuth 12°): only points
  ≥ 30–40 m count.

## Range walk (15:50–16:02, fixed 5819.5 MHz)

`df_live` in single-frequency mode (`--ms 20`), ~4 updates/s, 3114 readings; GPS session `20261024_154955`.

| Distance | SNR measured (stronger ch.) | Free space from 35.5 dB at 5 m | "Weak" readings |
|---|---|---|---|
| 20–30 m | 24.7 dB | 21.5 dB | 0 % |
| 40–50 m | 16.8 | 16.4 | 9 % |
| 50–60 m | 15.6 | 14.7 | 12 % |
| 60–70 m | 14.8 | 13.2 | 5 % |
| 70–80 m | 13.0 | 12.0 | 22 % |
| 80–90 m | 10.5 | 10.9 | 37 % |
| 90–100 m | 9.7 | 9.9 | 59 % |
| 100–110 m | 8.3 | 9.1 | 80 % |
| 110–160 m | 4–7 (noise) | 5.7–8.3 | 84–100 % |

- **Reliable ≤ 70 m, marginal 70–100 m, nothing beyond ~110 m** with this source (phone HackRF, CW, max gain).
- SNR follows free-space loss within 1–2 dB: no extra ground or terrain loss at these heights.
- "SNR 4–7 dB" beyond 110 m is the strongest noise spike in the tone search window, not signal.
- Bearings on the line at 43–107 m: −0.6 to −4.6° against GPS +1 to +4°, i.e. the same ~−4° table offset, then
  within a couple of degrees; scatter within ~±5° up to 100 m.
- At the source position a single frequency read −4.5 to −5.5° where the sweep read −2.8°: one frequency carries ~3°
  of reflection error, which is why the sweep is used for bearings.

## Angle and distance limits (summary)

- **Angle:** reliable ±18°; unreliable from +18 to +25° and from −20 to −25°; misleading beyond ±25° (confident wrong
  angles, ±60° looks like 0°). In use: turn the table towards the source until it reads near 0°; if turning moves the
  reading the wrong way, the source is outside the ±25° window.
- **Distance (phone HackRF source):** ~70 m reliable on axis; at ±20° the weaker channel is 13–18 dB down, so less
  (~35–40 m with `--seen-snr 15`, roughly double with `--seen-snr 8`). A real Mavic transmits far more power.

## Range settings tried

| Setting | Result |
|---|---|
| `--seen-snr 8` (from 15) | ~7 dB more margin before a frequency drops out → ~2× range in sweep mode. Safe: the follow logic checks the tone in both halves of a capture |
| `--ms 20` (from 10) | retune + capture 229–239 ms, 2 tries per 0.5 s slot; steadier noise estimate, **no SNR gain** |
| `--ms 40` | 423–448 ms: too slow for a 0.5 s dwell (needs 1000 ms dwell, 8 s updates) |
| FFT 4× finer (`--nfft 16384`) | **no SNR gain**: the tone and the noise both dropped ~5 dB. The phone/HackRF tone is spread over ±10–20 kHz (−5 dB at ±2.4 kHz, −13 dB at ±20 kHz), and the current 4.9 kHz bins × 5 already catch it. Option removed |

Field command used for sweep mode:

```
python3 df_web.py --fc 5819.0 --freqs 5730:5870:20 --phone-sweep --dwell 0.5 --tone 0.4 --ms 20 --seen-snr 8 --gain 60 \
    --cal cal/df_pattern_20261024_1406_post.json
```

## Problems found

1. **Rotating the phone restarted the app** (Android rebuilds the activity): the sweep switched off and TX restarted
   from the original launch command at a fixed 5819.5 MHz. Lost GPS walks 1 and 2 on the Pluto side. **Fixed**:
   `android:configChanges` in the manifest; verified by rotating by hand (no restart, sweep kept running).
2. **The Pluto dropped off USB four times**, each time right after the phone was plugged into the laptop (same USB
   bus 3; also on the other port). Re-plugging it once turned the table by ~3–4°. Fix: a powered USB hub for the
   Pluto, or pull phone logs over Wi-Fi.
3. **The stand base moved** during a 20-min break in the calibration (~1.5° rotation). Fixed by fastening the base;
   validation then showed a steady 0°.
4. **Reinstalling the app resets its settings:** TX gain 0, RF amp off, and the HackRF USB permission must be granted
   again. The first check after the reinstall saw nothing until gain 47 + amp were set by hand.
5. **No adb over the field Wi-Fi:** the phone was not visible on network "connection" (2.4 GHz, likely client
   isolation). Logs were pulled over USB (see 2). Option: the laptop as a 2.4 GHz hotspot.
6. **Phone GPS accuracy jumps** between 3.8 m and 9.9 m (it switched to 9.9 m for half of walk 3 and the range walk),
   which at 25 m is ±24°.
7. In walk 3 the meter had no "the phone stopped sweeping" warning: with no tone on any frequency it just waited 36 s
   per update. Worth a warning.

## Data

| What | Where |
|---|---|
| Calibration (all / post-break) | `cal/df_pattern_20261024_1406.json`, `cal/df_pattern_20261024_1406_post.json` |
| Validation | `cal/df_pattern_20261024_1446.json` |
| Sweep readings | `logs/pattern_sweep.jsonl` (labels "field 2, 5 m, gain 60", "field 2, validation") |
| Meter readings | `logs/df_live.jsonl` (labels "field 2, GPS walk", "… walk 2", "… walk 3", "field 2, range walk fixed", checks) |
| Meter terminal output | `logs/df_web_gpswalk*.out`, `logs/df_web_rangewalk.out`, `logs/df_live_rangewalk.out` |
| Phone logs (tx.csv, gps.csv, acc.csv) | `experiments/field2_2026-10-24/phone/<session>/`: walk 1 `20261024_145457` + `150215`, walk 2 `150757`, walk 3 `152623`, range walk `154955` |
| GPS comparison script | `experiments/gps_compare.py` |

## Next steps

1. **GPS arc again**, now that the app keeps its sweep: 40–50 m out, stops within ±15°, 15 s each; re-take the 0°
   heading first (the table turned at 15:22), and keep the Pluto on a powered hub.
2. **Meter warning** when no frequency sees the tone for a full cycle ("is the phone sweeping?").
3. **App:** keep the TX gain, amp and sweep settings across restarts and reinstalls.
4. **Mavic test:** burst mode / a real Mavic, to measure the range against a real video link.
5. Beyond ±25°: decide whether to resolve the fold (third antenna, or turn-to-null procedure in the meter).
