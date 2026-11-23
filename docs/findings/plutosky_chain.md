# PlutoSky R2: antenna comparison and receive-chain calibration

Date: 2026-10-14, about 16:00–23:20, and 2026-10-15 09:35–12:10 (reboot test, fast sweep, parts and chain correction). Indoors, on a table, no LNA. Follows docs/findings/plutosky_bench.md.

## Summary

- **The trimmed strip antenna doesn't work at 5.8 GHz.** On RX1 it picks up no more than an open connector. On RX2, the
  Cyclops patch gives about 16 dB over an open connector, so the patch is at least about 15 dB better. This confirms the 2026-10-13 finding.
- **The Pluto's RX1 and RX2 labels are correct.** The port marked RX2 is software channels voltage2/3.
- **TX1 leaks inside the board into both RX channels, only about 45 dB below its output at 5.5–6 GHz.** With 40 dB of
  external attenuation in the calibration path, that leak was as strong as the cabled tone. **Every conducted result
  taken with the attenuators is invalid** (runs 1–6, the wide check, and the gain check). This includes the 15–21 dB "filter
  notches" and "RX2 is 7 dB weaker".
- **Measured cleanly (TX1 straight into the splitter, no attenuators), the channels match:** RX2−RX1 is −0.4 to −1.6 dB
  across 5500–6000 MHz, with the phase at 174–181°. That includes the splitter and cables. At the Mavic channel (5825) it is −0.7 dB, +177°.
- The two channels' noise floors are equal within 0.4 dB (2.4–5.8 GHz, gain 40 and 60).
- **Evening, with the HackRF as the source (section 3):** the RX2−RX1 difference splits into splitter + cables + Pluto
  inputs. **The Pluto inputs account for nearly all of it: RX2 is −1.38 dB and +168.9°, almost flat across 5500–6000 MHz.**
  The splitter outputs are equal. The two cables are the same length within ~0.5 mm, but differ by a ±0.5 dB / ±3° ripple.
  The four layouts add up to within 0.11 dB / 0.7°.
- **The HackRF leaks too.** With 2× 20 dB attenuators in front of the splitter, its own radiation was only 10–15 dB below the
  cabled tone and shifted RX2−RX1 by up to 1.4 dB / 7°. With no attenuators (level set with `--txgain`) it is negligible.
- **2026-10-15, parts and the field chains (section 3, steps 1–4 and final chains):**
  - Sweeps now take ~25 s.
  - The filters lose 3–4 dB at the Mavic frequency and the pair differs by up to 2.4 dB / 30°. They are left out for now.
  - Each limiter has its own dip near 5630 MHz and one strongly reflecting end. Screwed onto the Pluto through a
    barrel with the dot towards the cable, both read about +1.3 dB at 5820 against a bare cable. That is possible only
    because the Pluto inputs are poorly matched (|Γ| ≳ 0.5). Limiters A and B match within 0.5 dB / 4°.
  - **Chain correction for `cable → limiter → barrel → RX`, both paths: K = RX2/RX1 = −0.86 dB, +169.9° at
    5810–5830, flat within ~4° over 5500–6000, in `cal/chain_cal_20261015.json`** (~0.2 dB / 1.5°).
  - Two loose joints spoiled the first swap pair. Use the solved splitter as the acceptance test.
  - K holds across the 20 MHz signal (baseband test, ≤ 0.13 dB / 0.8°) and across RX gain 41–62 dB (≤ 0.15 dB /
    0.6°). At 40 dB and below it steps by +0.45 dB / +1.7°. Use manual gain.

## 1. Over-the-air antenna comparison (HackRF source)

Setup: HackRF with a Cyclops patch, CW (`hackrf_transfer -c 127`), TX gain 47, amp off, 1 m across the table. Pluto
gain 60, tone at LO + 1 MHz. RX1 = trimmed antenna → BPF → LIM. RX2 = patch → BPF → LIM.

- Sweeping 5650–5950 MHz, the trimmed antenna came out **4–13 dB stronger** than the patch (median −6.6 dB RX2−RX1).
  That isn't an antenna comparison: RX1 was mostly picking up signal around the antenna (see the unscrew test).
- The level drifted by up to 13 dB between runs as things moved on the table, so the setup was also unstable.

**Unscrew test** (5800 MHz, live, `logs/antenna_unscrew_20261014_*.log`):

| State | RX1 (trimmed chain) | RX2 (patch chain) |
|---|---|---|
| Both antennas on | ≈ −51 dBFS | ≈ −44 |
| Trimmed antenna removed | ≈ −46 | ≈ −43 |
| Both removed (open filter inputs) | ≈ −46 | ≈ −60 |

- The open-input pickup (through the filter, limiter, cables or board) is large, and **14 dB higher on RX1** than on RX2.
  The Pluto was not transmitting during this test, so it is pickup of the HackRF over the air.
- Unscrewing an antenna from the filter is safe: RX inputs output no power, and the only risk is static.
- To compare antennas properly: test them one after another **on the same chain** (patch, trimmed, open) and aim for a
  pickup floor well below the antenna signal.

HackRF pitfall: at 5.8 GHz `hackrf_transfer -c` sometimes streams normally but radiates nothing, even after waiting
6 s. `antenna_compare.py` waits for the tone and restarts the HackRF (up to 4 times).
Its clock is about −15.5 ppm off, so the tone shows up about −90 kHz from where it is set.

## 2. Conducted chain comparison (Pluto TX1 as source)

`chain_compare.py`: TX1 sends a DDS single-sideband tone at LO + 1 MHz, with the TX and RX LO at the same frequency.
Both RX channels are captured at once, and it logs the level, the RX2−RX1 difference and the RX2−RX1 phase.

### Invalid: with 2× 20 dB attenuators (16:47–17:54)

Wiring: `TX1 → 20 dB → 20 dB → splitter → C/D → (BPF+LIM) → RX1/RX2`.

**Leak check** (splitter input unplugged, so the tone could only arrive through the board):

| MHz | 5500 | 5600 | 5700 | 5800 | 5900 | 6000 |
|---|---|---|---|---|---|---|
| RX1, cabled minus leak, dB | −10.3 | +0.8 | +1.1 | +2.9 | +2.7 | +1.4 |
| RX2, cabled minus leak, dB | +12.7 | +6.5 | +4.0 | +2.6 | +2.1 | +6.4 |

The leak was within a few dB of the cabled tone (at 5500 RX1 got more by leak than by cable), so every result in this setup
was the two adding and cancelling: notches, slopes and wrong channel differences. Do not use these labels in
`logs/chain_compare.jsonl`: `run1…`, `run1-fine`, `run4-fine`, `run5-fine`, `run6-fine`, `wide check`, `leak check`.
They also invalidate the findings that RX2 is 7 dB weaker, that each filter+limiter loses 15–21 dB, that the splitter is
unequal by ±1–2 dB, and the gain-independence check at 5820.

Still valid from that period, because the TX was off: the **noise floors are equal**. With TX1 at −89.75 dB, TX LO 50 MHz away
and the inputs loaded through the splitter, RX2−RX1 noise was −0.4 to +0.1 dB at 2400, 5000, 5500 and 5820 MHz, gain 40 and 60.

### Valid: TX1 straight into the splitter (run7, 18:02–18:11)

Wiring: `TX1 → splitter → out1 → cable D → RX1, out2 → cable C → RX2` (no BPF/LIM). TX attenuation 30 dB, RX gain 30.

| MHz | 5500 | 5600 | 5700 | 5800 | 5825 | 5900 | 6000 |
|---|---|---|---|---|---|---|---|
| RX2−RX1, dB | −0.66 | −1.10 | −0.55 | −0.62 | −0.71 | −1.05 | −1.63 |
| Phase, deg | +175.4 | +178.0 | −178.7 | +177.3 | +176.6 | +175.1 | +174.7 |
| RX1 level, dBFS | −20.5 | −21.8 | −26.9 | −29.1 | −29.1 | −27.8 | −26.1 |

- Smooth, with no notches. SNR 50–57 dB, no clipping, repeat spread ≤ 0.01 dB / 0.1°.
- The ~180° phase means one input's polarity is inverted on the board. That's harmless: it goes into the phase calibration.
- With TX1 at −89.75 dB a residual tone is still visible, about 45 dB below the levels above. That's negligible.
- **Leak check for this wiring is not done yet.** Expect the leak about 40 dB below, since the 40 dB of attenuation is gone.

### Safety of TX1 straight to the splitter

The AD9361's maximum TX output is about +7 dBm, and the RX absolute maximum input is +2.5 dBm. The script's DDS tone is
half scale (−6 dB), and it refuses `--txatt` below 10 dB, so each RX input sees at most about −12 dBm. At the default
`--txatt 30` it is about −32 dBm. The script sets the TX level before switching the tone on and turns TX1 down
(−89.75 dB) on exit. After a reboot the DDS comes up at scale 0, so the Pluto is silent.

## 3. HackRF as the source (18:40–23:20)

Why the switch: the HackRF has no path inside the Pluto, the Pluto runs receive-only as it will in the field, and its TX
synthesizer can be powered down. The HackRF isn't locked to the Pluto's clock (tone about −90 kHz off at 5.8 GHz), so
only the RX2−RX1 phase means anything. That was already true with TX1, because the TX/RX phase resets on every retune.

`chain_compare.py --source hackrf`: HackRF CW at F (amp always off, level set with `--txgain`), Pluto LO at F − 1 MHz,
Pluto TX fully off (DDS at 0, both TX outputs at −89.75 dB, TX LO powered down). The script searches ±0.2 MHz for the tone
and restarts the HackRF until it shows. Above 4 GHz the Pluto's RX gain goes up to 62 (64 is refused).

### The HackRF's own radiation, and the attenuators again

Wiring first: `HackRF → 20 dB → 20 dB → barrel → splitter → cable A/B → RX1/RX2`. Pluto gain 50, TX gain 47.

- **Leak check** (splitter input open, no terminator, gain 62): the tone was still there, only 10.5–14.6 dB below the
  cabled level. Without a terminator this check is pessimistic: the open barrel end and the open splitter input sit
  side by side.
- **Removing one attenuator** raised the cable path by about 17 dB, while the radiation stayed the same. RX2−RX1 moved by
  +0.25 to +1.38 dB and −7.1 to +0.5°. The pickup gets in *after* the splitter (cables, connectors or Pluto). Pickup
  *before* the splitter would reach both channels equally and leave RX2−RX1 alone.
- **Removing the second attenuator** (TX gain 47 → 27, so the Pluto saw the same level at the same gain) changed RX2−RX1
  by only −0.03 to +0.20 dB and −0.6 to +0.8°. That leaves the stray signal about 55 dB down, which is negligible.
- **Same rule as for the Pluto's TX:** no attenuators in the cable path; set the level at the source. Lowering the
  HackRF's TX gain weakens the radiation too, so it doesn't change the ratio. Where the pickup enters isn't known. The
  splitter is a bare board; the cables, the Pluto and the HackRF's plastic case are also candidates. Distance from the
  HackRF helps wherever the pickup is.
- **Safety:** at 5.5–6 GHz the HackRF puts out ≤ about −10 dBm with its amp off, so each RX input gets ≤ about −15 dBm, far
  below the +2.5 dBm limit. Below 4 GHz it can reach a few dBm, so `chain_compare.py` refuses `--txgain` > 30 there.
  Other HackRF software has no such guard: put a 20 dB attenuator back before using it with the Pluto cabled, and never
  switch the amp on.
- **Invalid:** the log labels `hk M1:`, `hk1 M1:` (borderline, ~35 dB margin) and `hk leak check`. `setup test g50/g62`
  were also taken with 2 attenuators. Their gain step (50 → 62: −0.13 dB, +0.4°) still roughly holds, because the
  stray signal was the same at both gains.
- The Pluto was power-cycled between the one-attenuator and no-attenuator runs. RX2−RX1 came back within 0.2 dB / 0.8°,
  even with the attenuator change at the same time. The clean reboot test is below.

### Splitter, cables and Pluto inputs separated (swap method, valid)

Wiring: `HackRF → barrel → splitter → cable A/B → RX1/RX2`, TX gain 27, RX gain 50, 5500–6000 MHz in 10 MHz steps,
3 repeats. Each layout swaps only one end of the cables (`swap_solve.py` docstring):

| Layout | Wiring | Measures |
|---|---|---|
| M1 | out1 → A → RX1, out2 → B → RX2 | S + C + R |
| M2 | out2 → A → RX1, out1 → B → RX2 (swap at splitter) | −S + C + R |
| M3 | out1 → B → RX1, out2 → A → RX2 (swap at Pluto) | S − C + R |
| M4 | out2 → B → RX1, out1 → A → RX2 (swap at splitter) | −S − C + R |

Result (`python3 bench/swap_solve.py --m1 "hk0 M1:" --m2 "hk0 M2:" --m3 "hk0 M3:" --m4 "hk0 M4:"`, full table in
`logs/swap_solve_hk0.txt`):

| MHz | 5500 | 5600 | 5700 | 5800 | 5820 | 5900 | 6000 |
|---|---|---|---|---|---|---|---|
| Splitter out2−out1, dB / ° | +0.00 / +0.7 | −0.12 / +0.6 | −0.10 / +1.8 | +0.02 / +1.5 | +0.02 / +1.4 | +0.02 / +0.9 | −0.08 / +0.4 |
| Cable B−A, dB / ° | +0.00 / +3.5 | −0.36 / +6.8 | +0.51 / +7.3 | +0.28 / +3.5 | +0.20 / +3.2 | −0.19 / +3.3 | −0.63 / +7.5 |
| **Pluto RX2−RX1 input, dB / °** | **−1.54 / +169.8** | **−1.39 / +169.6** | **−1.41 / +168.8** | **−1.38 / +168.9** | **−1.37 / +168.8** | **−1.30 / +168.5** | **−1.34 / +167.6** |
| Check M1+M4−M2−M3, dB / ° | −0.00 / +0.1 | +0.02 / +0.6 | +0.08 / +0.1 | +0.06 / −0.0 | +0.06 / +0.0 | +0.07 / +0.1 | +0.05 / +0.1 |

- **The check closes within 0.11 dB / 0.7° everywhere,** so the three parts add up and reconnection scatter is small.
- **Splitter:** the outputs are equal within 0.17 dB and 1.8°.
- **Cables:** the same electrical length within about 0.5 mm (+3 to +9°; 1 mm is about 10° at 5.8 GHz). Their difference
  carries a ±0.5 dB / ±3° wave with a ~300 MHz period, about what reflections at the two ends of a ~35 cm cable give.
  That wave depends on what the cable is plugged into, so this figure holds for this splitter and these Pluto inputs only.
- **Pluto inputs: RX2 is −1.38 dB (−1.54 to −1.28) and +168.9° (167.6 to 169.8°), delay +11.0 ± 0.5 ps** (about 2 mm
  of extra trace). It's flat across the band and is the main correction for software. The "~177°" seen in earlier
  combined measurements was this plus the cables (+5°) and the splitter (+1°).
- Full M1 values at 5820: RX2−RX1 −1.15 dB, +173.4°.

### Reboot test (2026-10-15, 09:35–09:44, valid)

Same wiring as M4 (`out2 → B → RX1, out1 → A → RX2`), nothing touched. 9 frequencies (5500–6000 MHz), gain 50, TX
gain 27. Two sweeps, a reboot over SSH, a sweep, another reboot, a sweep (`logs/reboot_test_20261015.log`). Each sweep
retunes the Pluto at every frequency.

| Compared with the first sweep | Max change in RX2−RX1 |
|---|---|
| Second sweep, retune only | 0.02 dB, 0.1° |
| After reboot 1 | 0.03 dB, 0.1° |
| After reboot 2 | 0.05 dB, 0.2° |
| M4 from the night before (10.5 h earlier; the Pluto had freshly started before the test) | 0.04 dB, 0.3° |

- **The Pluto's RX2−RX1 survives retunes, reboots and a night, to within 0.05 dB and 0.3°.** Stored corrections work, and no
  calibration signal is needed at run time, at least at room temperature. The Pluto's sensor read 17.5–22.8 °C (not calibrated).
- The HackRF's absolute level changed by up to 3 dB between runs (it restarts at every frequency), while RX2−RX1 didn't.
  That's why only the ratio between the channels is used.
- Not covered: wide temperature swings (outdoors, sun) and different RX gains.

### Fast sweep (2026-10-15, 09:45–10:40, valid)

`chain_compare.py` used to take ~10 min for 51 points. Most of that was overhead: six 105 ms captures per point at
~1 s each over USB, and restarting `hackrf_transfer` (2–5 s). Changes:
- The HackRF is driven through libhackrf (`hackrf_cw.py`, ctypes). It keeps streaming and only retunes, which takes
  milliseconds. Amp and bias tee are forced off.
- The HackRF LO sits 250 kHz below the tone, which is streamed as a complex tone at +250 kHz. With a plain DC
  stream, the HackRF's LO leak sat on the tone frequency: for ~0.3 s after start it showed at −68 dBFS, 15 dB over
  the noise, and once passed for a weak tone (a bad first row). Now a halted stream leaves nothing in the tone window
  (tested by stopping it on purpose), so it counts as "no tone" and gets restarted.
- Captures are 3.3 ms (65 536 samples), 5 per point. The noise of the RX2/RX1 ratio is read from its scatter between
  the 8 blocks of each capture. The HackRF's phase noise is common to both channels and drops out; the "SNR" column
  mostly measures that phase noise and is no guide. If one capture is noisier than 0.02 dB / 0.2°, the point is
  taken again with 4× longer captures. If the 5 captures disagree by more than 6× that noise (floor
  0.05 dB / 0.5°), the set is retaken; if that fails twice the row is flagged `unstable` and `part_solve.py` skips it.
- The Pluto is configured once; each point only retunes the LO (and re-applies everything if it reads back wrong).
- "Source off" for the HackRF means the tone is moved 50 MHz away.

Validation on the M4 wiring (log `logs/chain_compare_speed_validation_20261015.jsonl`; the `robust V…` rows are the
final code, earlier labels are intermediate versions). Reference: last night's slow `hk0 M4:` sweep.

| Test | Time | vs slow sweep |
|---|---|---|
| Normal (txgain 27) | 25 s | max 0.03 dB / 0.3° |
| Same, descending order (settling check) | 25 s | max 0.03 dB / 0.2°; vs ascending 0.01 dB / 0.1° |
| Same, 26 ms captures | 2 min | max 0.03 dB / 0.2°; vs 3 ms 0.01 dB / 0.1° |
| Every point 14 dB down (txgain 13, like a filter skirt) | 66 s | max 0.04 dB / 0.3° |
| Every point 27 dB down (txgain 0) | 66 s | max 0.09 dB / 1.3°, mean phase +0.3…+0.45° |

At 27 dB down a steady +0.4° stays even with long captures. Most likely the HackRF's radiated pickup does not drop
with its gain setting as much as the cabled tone does, so the ~55 dB margin shrinks. A filter stopband shrinks it the
same way, which is why `part_solve.py` marks rows where a part loses more than 20 dB. The predicted 1-sigma per row
(`noise_db`, `noise_deg`) matched the observed scatter at every level. No row was flagged or retaken in the final
runs. Not tested yet: a real transient (moving a cable during a sweep) to see the retake fire.

### Part calibration, baseline (2026-10-15, 10:43–10:51)

Wiring M1: `HackRF → barrel → splitter, out1 → A → RX1, out2 → B → RX2` (the field wiring from now on). Label
`comp0 base:`, log `logs/chain_compare_comp0_base.log`. 27 s; row noise ~0.002 dB / 0.01°; no retakes or flags.
RX2−RX1 at 5820: −1.26 dB, +173.2°.

Against `hk0 M1:` (same wiring, last night, before both cables were unplugged at both ends for M2–M4 and back):
mean −0.05 dB / −1.0°, up to 0.24 dB / 2.6°, rippling with frequency like the cable B−A ripple. The sweep method is
not the cause (fast and slow sweeps agree within 0.03 dB / 0.3°), and neither is time (M4 repeated within
0.04 dB / 0.3° overnight with nothing touched). So re-mating and re-laying the cables moves the result by up to a
few tenths of a dB and a few degrees, more than the 4-layout closure (0.11 dB / 0.7°) suggested.

Re-plug and bend test right after (labels `comp0 replug1:`, `comp0 replug2:`, `comp0 bend1:`, each against the sweep
before it):

| Change | Level | Phase |
|---|---|---|
| Cable A unscrewed and screwed back at splitter out1 | mean +0.02, max 0.05 dB | mean +0.14°, max 0.4° |
| Same again | mean +0.03, max 0.06 dB | mean +0.13°, max 0.4° |
| Both cables bent into a new position, nothing unscrewed | mean +0.01, max 0.06 dB | mean −0.42°, max 0.8° (grows with frequency: a slight length change) |

Both re-plugs went the same way (+0.05 dB / +0.27° in total), which looks like the connector seating deeper with
each tightening rather than random scatter. So one change at the splitter end costs ~0.05 dB / 0.5°, and part
differences down to ~0.1 dB / 1° can be trusted if tightness stays the same and the cables are taped down.
Neither effect alone explains the 0.24 dB / 2.6° change from last night, so the Pluto end was tested next
(`comp0 plutoreplug1:`, cable A unscrewed and screwed back at RX1, against `comp0 bend1:`): level mean +0.02, max
0.05 dB; phase mean +0.68°, max 1.0°, nearly flat across the band. A Pluto-end re-plug moves the phase about twice
as much as a splitter-end one. After this re-plug the sweep was back within 1.6° of last night (mean −0.45°). So the
change from last night is several handling steps adding up (both cables re-plugged at both ends several times, and
re-laid), each worth ~0.5–1°. Consequence: the chain correction holds only while the Pluto-end connectors stay
mated. Each re-plug there can shift the phase by ~1°.

### Part calibration, step 1: filter A on the RX1 path (2026-10-15, 10:59–11:05)

Parts on hand: filters A and B (SMA male–female), limiters A and B (female–female), barrels A, B, C (male–male;
barrel D sits between the HackRF and the splitter). Wiring: `out1 ← filter A ← cable A → RX1`, RX2 path unchanged.
Label `comp1 fltA@1:`, logs `logs/chain_compare_comp1_fltA.log`, `logs/part_solve_comp1_fltA.txt` (insert against
`comp0 plutoreplug1:`).

The apparent S21 of filter A swings from −5.75 to +0.85 dB, and the group delay from 0.17 to 2.7 ns (−3.7 dB,
+156°, 0.6 ns at 5810–5830).

Position test (`comp1b fltA@RX1:`, `out1 ← cable A ← filter A → RX1`, filter screwed onto the Pluto, ~30 cm from
the splitter; `logs/part_solve_comp1b_fltA_pluto.txt`): the same shape, −5.82 to +1.24 dB, group delay 0.18–2.9 ns;
−4.25 dB, +160° at 5810–5830. So the shape is mostly filter A's own. It is not a reflection along cable A, and not
coupling between the bare filter and the bare splitter; either would have changed a lot when the filter moved away.
What does depend on the surroundings is ~0.6 dB / 5° in band (up to ~1.2 dB elsewhere).
- S21 above 0 dB (up to +1.2 dB at 5920) is possible only relative to the baseline: with a poorly matched Pluto
  input (|Γ| ~0.5 gives ~1.2 dB mismatch loss) a reactive part can match it better at some frequencies.
- Single-channel levels cannot show coupling between the paths. Between `comp1` and `comp1b`, RX1 and RX2 dropped
  together by 2–4.6 dB at 5820–5980 although RX2's path was untouched: the HackRF's output changes by several dB
  between runs over whole frequency ranges. (An earlier reading of the RX2 change in `comp1` as coupling through the
  splitter was wrong for this reason.) Only the RX2/RX1 ratio is usable.
- Filter A loses ~4 dB at the Mavic frequency (more than the ≤ 2 dB assumed in docs/hardware/plutosky_setup.md), and its phase
  turns fast in places (2.9 ns group delay is ~21° across a 20 MHz signal). The correction must be per frequency
  across the signal band, and it must come from the assembled chain; the ~0.6 dB / 5° position dependence means a
  part's number measured in one place does not carry over exactly to another.

### Part calibration, step 2: filter B in filter A's place (2026-10-15, 11:12)

Wiring: `out1 ← filter B ← cable A → RX1`, RX2 path unchanged (filter A removed from the Pluto, cable A back on RX1).
Label `comp2 fltB@1:`, 27 s, no retakes. Logs `logs/chain_compare_comp2_fltB.log`,
`logs/part_solve_comp2_fltB.txt` (insert against `comp0 plutoreplug1:`) and `logs/part_solve_comp2_fltB_vs_fltA.txt`
(`comp1 fltA@1:` as the base, which gives B − A with the rest of the chain cancelled).

|              | 5500–6000 MHz          | worst loss          | 5810–5830 MHz            |
|--------------|------------------------|---------------------|--------------------------|
| filter A     | −5.75 to +0.85 dB      | −5.75 dB at 5740    | −3.68 dB, +156°, 0.60 ns |
| filter B     | −6.62 to +1.14 dB      | −6.62 dB at 5600    | −3.12 dB, +159°, 0.61 ns |
| B − A        | −2.36 to +2.05 dB, +3.5 to +30.5° |          | **+0.56 dB, +3.6°**      |

- The two filters are not a matched pair. From 5800 MHz up they agree within 0.9 dB / 9° (B loses a little less),
  and across 5810–5830 the difference is nearly flat: +0.68 → +0.43 dB, +3.6 → +3.5°. Below 5780 they part: B's
  dip sits at 5600, A's at 5740, and the difference reaches 2.4 dB and 30° near 5600–5660. Both pass best at
  5900–5920 and lose 3–4 dB at the Mavic frequency.
- Between `comp1` and `comp2`, cable A was re-mated twice at RX1 and the filter screwed onto out1 again, so
  ~0.1 dB / 1–2° of the in-band difference may be handling. The out-of-band difference is far above that.
- For direction finding at 5819.5 MHz alone, one constant per chain would cover the filter mismatch. On another
  channel (e.g. 5740: B − A 1.7 dB / 8.6°) it would not, so the correction has to be per frequency.
- These numbers hold for this place (between the bare splitter and cable A). Elsewhere, e.g. behind an LNA in the
  field, the mismatch around each filter changes, by ~0.6 dB / 5° going by the position test in step 1.

Decision after step 2: **filters left out for now.** They cost 3–4 dB at 5819.5 MHz in front of the first amplifier
(≈ 35% less free-space range), the pair differs by up to 2.4 dB / 30°, and they would block 2.4 GHz. Revisit
when the LNA goes in (a filter right after it costs little sensitivity and protects against strong out-of-band
signals). Only parts that will be used in the field get calibrated.

### Part calibration, step 3: barrel A + limiter A on the RX1 path (2026-10-15, 11:23)

Wiring: `out1 ← barrel A ← limiter A ← cable A → RX1`, RX2 path unchanged. Label `comp3 limA@1:`, 25 s, no retakes,
row noise ≤ 0.008 dB / 0.04°. Logs `logs/chain_compare_comp3_limA.log`, `logs/part_solve_comp3_limA.txt` (insert
against `comp0 plutoreplug1:`; barrel and limiter are measured as one unit).

- Apparent S21 −0.20 dB at best (5780), **−10.2 dB at 5630** and −9.3 dB at 6000. In band 5810–5830: **−1.42 dB,
  +40°**, but steep: −0.91 → −1.97 dB and +44.8° → +35.5° across those 20 MHz (group delay 1.3 ns).
- Group delay swings from +2.2 ns at the best point to −1.4 ns at the worst. Positive delay at the peaks and negative
  delay at the dips is the signature of a standing wave between two reflections, not of a part's own loss. The
  ripple period (~300–500 MHz) fits a round trip along cable A (~30 cm), i.e. between the limiter and the Pluto input.
  A 10 dB swing needs |Γ1·Γ2| ≈ 0.5. A cheap diode limiter is a shunt capacitance of the order of 1 pF, which at 5.8 GHz
  alone gives |Γ| ≈ 0.7 and ~3 dB loss, and the Pluto input looked poorly matched in step 1 (|Γ| ~0.5), so this is
  plausible. The level here (~−35 dBm) is far below where the diodes conduct.
- Not yet proven: a position test (limiter at the Pluto end, `RX1 ← barrel A ← limiter A ← cable A ← out1`) would show
  whether the ripple follows the cable.
- Barrel check (`comp3b limA+brlC@1:`, barrel C in place of barrel A, 11:28; `logs/part_solve_comp3b_limA_brlC.txt`,
  `logs/part_solve_comp3b_brlC_vs_brlA.txt`): the same ripple, −10.04 dB at 5630, best −0.09 dB at 5780, band −1.27 dB,
  +40.8°. Barrel C − barrel A: +0.04 to +0.24 dB, 0 to +1.1° (band +0.15 dB, +0.8°), within handling. **The barrels
  are not the cause**; the ripple comes from limiter A and what it sees.
- Flip check (`comp3c limAflip+brlC@1:`, limiter A turned round, no markings on it, 11:31;
  `logs/part_solve_comp3c_limAflip.txt`, `logs/part_solve_comp3c_flip_vs_normal.txt`): flipped − before ranges from
  −1.72 to +2.72 dB and 0 to −29°. Band 5810–5830: **−2.99 dB, +27.0° flipped vs −1.27 dB, +40.8° before** (−1.72 dB,
  −13.8°). The ripple keeps its period but shifts (best point 5780 → 5760) and is shallower (worst −10.0 → −7.9 dB).
  Re-mating explains ≤ 0.2 dB / 1°. So the limiter is not symmetrical inside: transmission is the same both ways for a
  passive part, but its two ends reflect differently (diodes likely nearer one end), and that changes the standing
  wave along cable A. Its orientation must be marked and kept; at the splitter end the first orientation is 1.7 dB
  better at the Mavic frequency.
- Position test (`comp4 limA@RX1 dotPluto:`, `out1 ← cable A ← limiter A ← barrel C → RX1`, dot towards the Pluto,
  i.e. the first orientation; 11:37; `logs/chain_compare_comp4_limA_pluto_dotPluto.log`,
  `logs/part_solve_comp4_limA_pluto_dotPluto.txt`, `logs/part_solve_comp4_pluto_vs_splitter.txt`): **the same shape**,
  −8.58 dB at 6000, −8.38 dB at 5630, +0.72 dB at 5770; band −1.13 dB (−0.56 to −1.71), +31.3°, 1.0 ns. Pluto end −
  splitter end: +0.11 to +1.93 dB, −13.5 to +1.5° (band +0.14 dB, −9.5°, including one RX1 re-mate, ~1°).
  **This rules out the standing wave along cable A** proposed above: with no cable between limiter and Pluto the
  dip at 5630 is still there. The notch-and-peak shape travels with the limiter, so it is mostly the limiter's own
  response. A plausible cause: a shunt diode's package inductance (~1 nH) and capacitance (~0.7 pF) resonate near
  6 GHz and partly short the line (a shunt series-resonant notch also gives the negative group delay seen at the dip).
  How it interacts with its neighbours still matters: up to 1.9 dB / 13° for position, up to 2.7 dB / 29° for
  orientation. Only a VNA could separate the limiter's own S-parameters from the mismatches around it.
- Flip at the Pluto end (`comp4b limA@RX1 dotCable:`, dot towards cable A, barrel C left in RX1; 11:40;
  `logs/part_solve_comp4b_limA_pluto_dotCable.txt`, `logs/part_solve_comp4b_flip_vs_normal_pluto.txt`):
  −9.96 dB at 5640, **+1.54 dB at 5800**; band **+1.26 dB (+0.83 to +1.53), +51.4°**, 14.9° across the 20 MHz
  (2 ns). Versus dot towards the Pluto at the same place: +2.39 dB, +20.0° in band, up to ±2.5 dB / 31° elsewhere.

  All four limiter A layouts, apparent S21 vs cable A straight on RX1:

  | Place, orientation | 5810–5830 MHz | across the 20 MHz | dip near 5630 |
  |---|---|---|---|
  | splitter end, dot → Pluto (via cable) | −1.27 dB, +40.8° | 9.5° | −10.0 dB |
  | splitter end, dot → splitter | −2.99 dB, +27.0° | 4.5° | −7.9 dB |
  | Pluto end, dot → Pluto | −1.13 dB, +31.3° | 7.5° | −8.4 dB |
  | Pluto end, dot → cable | **+1.26 dB**, +51.4° | 14.9° | −10.0 dB |

  - The dip near 5630 and the roll-off above 5900 appear in all four: that part is the limiter's own S21.
  - With the dot towards the Pluto, position barely matters (0.14 dB / 9.5° in band). With the dot away from the
    Pluto, position changes the result by 4.25 dB / 24° in band. One reading fits all four (unproven without a VNA):
    the dot end reflects little and the plain end reflects a lot, and what matters is how the plain end's reflection
    combines with the Pluto input's. Straight on the Pluto (through a barrel) the two partly cancel near 5800; through
    30 cm of cable the phase between them turns with frequency and they add at 5820.
  - A passive part showing +1.5 dB over a plain cable means the cable-only baseline loses at least that much to
    mismatch: **the Pluto RX1 input is poorly matched at 5.8 GHz (|Γ| ≳ 0.5)**, as suspected in step 1.
  - Best layout found at 5819.5 MHz: limiter on the Pluto (through a barrel), plain end towards the Pluto, dot
    towards the cable. Its weakly reflecting dot end faces the cable, so what is at the far end (splitter here,
    antenna or LNA in the field) should matter little. The price is a steeper phase (2 ns), which per-frequency
    correction handles.

### Part calibration, step 4: limiter B (2026-10-15, 11:45)

Limiter B (also unmarked) in limiter A's place: `out1 ← cable A ← limiter B ← barrel C → RX1`, the user's temporary
mark towards the cable. Label `comp5 limB@RX1 markCable:`, 25 s, clean; `logs/chain_compare_comp5_limB_pluto_markCable.log`,
`logs/part_solve_comp5_limB_pluto_markCable.txt`.

- Band −0.91 dB (−0.35 to −1.46), +31.2°, 7.6° across the 20 MHz; dip −8.26 dB at 5630.
- **Matches limiter A with its dot towards the Pluto to within +0.00…+0.41 dB and 1.0°** over 5500–6000 (band
  +0.22 dB, −0.1°). Against A dot towards the cable it differs by up to 2.6 dB / 31°. So B's marked end behaves
  like A's plain end, and the two limiters are close to identical (B ~0.2–0.4 dB less loss). To keep one rule for
  both, B's dot goes on its other (unmarked) end.
- B flipped (`comp5b limB@RX1 markPluto:`, temporary mark towards the Pluto, unmarked end towards the cable; 11:50;
  `logs/part_solve_comp5b_limB_pluto_markPluto.txt`, `logs/part_solve_comp5b_limB_vs_limA_best.txt`): band **+1.25 dB**
  (+0.79 to +1.57), +48.1°, 14.1° across the 20 MHz; dip −9.70 dB at 5640. As predicted, it matches A with its dot
  towards the cable: **B − A −0.01 dB, −3.3° in band**, −0.05…+0.46 dB and −0.8…−4.2° over 5500–6000. Flipping B
  changed it by 2.16 dB / 16.9° in band, like A. This confirms the four-layout reading in step 3, and that both
  limiters have a weakly and a strongly reflecting end.
- Rule for both limiters: on the Pluto through a barrel, **dot towards the cable** (B's dot: the end that faced the
  cable in this run). In that orientation they match within 0.5 dB / 4° before calibration.

### Final chains and the chain correction (2026-10-15, 11:56–12:10, valid from 12:06)

`out1 ← cable A ← limiter A (dot to cable) ← barrel C → RX1`, `out2 ← cable B ← limiter B (dot to cable) ← barrel A → RX2`,
then the same with the cable ends swapped at the splitter (M2: cable A on out2, cable B on out1).

| Label | Time | At 5820: RX2/RX1 | Status |
|---|---|---|---|
| `comp6 final M1:` | 11:56 | +0.78 dB, +175.0° | loose joint somewhere, not used |
| `comp6 final M2:` | 12:01 | +10.8 dB, −173.6° | badly loose joint, not used |
| (user re-tightened every joint; splitter connectors solid) | | | |
| `comp6 final M2b retight:` | 12:06 | −0.70 dB, +167.4° | valid |
| `comp6 final M1b retight:` | 12:09 | −1.03 dB, +172.5° | valid; differs from M1 by up to 1.8 dB / 8° |

- A swap at the splitter can only change RX2/RX1 by the splitter's (out2/out1)², a few tenths of a dB. The M2 run
  was off by 10 dB and the first M1 by up to 1.8 dB, both before the re-tightening. **Check every joint before the
  final pair, and use the splitter solved from the pair as the acceptance test.**
- **Acceptance test passed for M1b + M2b:** the solved splitter is −0.24 to +0.14 dB, +0.6 to +3.1°; minus the
  2026-10-14 value that is −0.26 to +0.29 dB, −1.3 to +2.4° (rms 0.16 dB / 1.3°). (M1 + M2b failed it: up to
  0.73 dB / 3.5°.) `logs/part_solve_comp6_chain_M1b_M2b.txt`; the bad pairs in `logs/part_solve_comp6_chain_INVALID.txt`
  and `logs/part_solve_comp6_chain_M1_M2b.txt`.
- **Chain correction K = chain 2 / chain 1, from the cable ends at the splitter to the samples, at RX gain 50:
  −0.86 dB, +169.9° at 5810–5830** (−0.88 to −0.83 dB, +169.9 to +170.0°); over 5500–6000 −1.07 to −0.64 dB,
  +167.6 to +172.0°. Written to **`cal/chain_cal_20261015.json`** (per 10 MHz; divide RX2 by K, or multiply RX1 by K).
  Bare cables gave −1.17 dB, +172.0° in band (hk0 M1/M2), so the limiters shifted it by +0.31 dB, −2.1°.
- The limiters' steep phases cancel between the chains: K turns only ~4° over 500 MHz and is flat across the signal.
- Uncertainty, roughly the acceptance-test scatter: ~0.2 dB / ~1.5°. With antennas λ/2 apart, a 1.5° phase error
  moves the bearing by ~0.5° at broadside.
- Limiter B on the RX2 path, against `comp4b limA@RX1 dotCable:` (assumes limiter A went back on RX1 as before;
  `logs/part_solve_comp6_limB_on_RX2.txt`): band +1.40 dB vs +1.25 dB on the RX1 path (RX2 path − RX1 path +0.15 dB,
  +2.3°; over the sweep −0.41 to +0.91 dB, −5.5 to +2.5°). The two inputs respond to the limiter alike. (Computed
  first from the loose-joint M1, this read +1.96 dB and suggested a much worse RX2 input match; that was wrong.)
- K holds only while nothing is re-mated between the cable ends and the Pluto (each Pluto-end re-mate ~1°), at this
  RX gain and temperature. In the field the cable ends meet antennas or LNAs instead of the splitter; the limiters'
  weakly reflecting ends face the cables, which should keep that effect small, but redo the pair with the LNAs in.

### Across the signal's width: the baseband test (2026-10-15, 12:35)

Every sweep above puts the tone 1 MHz above the Pluto LO, so the two channels' analog baseband filters were only seen
at +1 MHz, while a 20 MHz wide signal fills ±10 MHz. New mode `chain_compare.py --lo`: the Pluto stays at 5819.5 MHz
(20 MS/s, RF bandwidth 20 MHz, gain 50) and the HackRF tone steps from −9 to +9 MHz (`bb1 LO5819.5 fs20 bw20`), then a
normal sweep at the same tone frequencies (`bb1 ref offset+1`), same wiring as M1b. Their ratio leaves only the baseband
part (`logs/chain_compare_bb1_lo5819.5.log`, `logs/chain_compare_bb1_ref.log`, `logs/bb1_baseband_vs_ref.txt`).

- **Baseband part of RX2/RX1: −0.02 to +0.13 dB, −0.2 to +0.8° over ±9 MHz** (rms 0.07 dB / 0.39°; within ±7 MHz
  ≤ 0.10 dB / 0.6°). The point at +1 MHz, set up identically in both sweeps, agrees to 0.01 dB / 0.0°.
- So the two channels' baseband filters match, and K from the RF sweep holds across the whole 20 MHz signal.
- Both channels lose ~6 dB at ±9 MHz with these settings (common roll-off, cancels in the ratio). If the receiving
  software uses a different sample rate or RF bandwidth, repeat this test with `--fs`/`--rfbw` set to match (~40 s).
- The normal sweep at 5820.5 (−1.02 dB, +172.7°) repeats the M1b sweep 25 minutes earlier (−1.03 dB, +172.5° at 5820).

### RX gain test (2026-10-15, 12:45–12:55)

Final chains, M1b wiring, 5500/5650/5810/5820/5830/5950 MHz. RX gain 30–62 in 1 dB steps (the Pluto allows −10…62 dB at
5.8 GHz), with the HackRF lowered by the same amount (`--txgain` 27 − (gain − 50)) so the tone stays near −27 dBFS.
Labels `gain test g<gain> tx<txgain> (...)`; `logs/gain_test_20261015*.log`, `logs/gain_test_20261015*_summary.txt`.
Change of RX2/RX1 against gain 50, in band 5810–5830 (the six frequencies agree within ~0.05 dB / 0.8°):

| RX gain | Change of K |
|---|---|
| 30–40 | **+0.45 dB, +1.7°** (a step; the same at every gain in this range) |
| 41–54 | within 0.03 dB / 0.2° |
| 55–62 | drifts to −0.15 dB, +0.5° at 62 |

- The step between 40 and 41 dB comes from the gain setting, not the level: gain 40 at txgain 27 and 37, and gain 41 at
  txgain 36 and 37, each agree within 0.02 dB / 0.1°. Most likely the gain table switches an internal stage there
  (e.g. the LNA). It is flat over 5500–5950 (+0.43…+0.49 dB, +0.9…+1.8°).
- No dependence on level: 10 dB less at gain 50 moved K ≤ 0.03 dB / 0.2°; 12 dB more at gain 62 (−14.7 dBFS) matched the
  level-matched run within 0.02 dB / 0.2°. No clipping in any run (highest −14.7 dBFS).
- The reference (gain 50, txgain 27) repeated within 0.05 dB / 0.3° at the end, ~10 minutes later.
- **For the software:** K from gain 50 serves 41–62 (the high-gain drift is within the calibration's ~0.2 dB / 1.5°);
  at 40 dB or less multiply K by +0.45 dB, +1.7°. Use manual gain for direction finding: the AGC changes the gain by
  itself, and crossing 40/41 in the middle of a capture would step the phase by 1.7°. Below 30 dB not tested.

### Limiter power test (2026-10-15, prepared)

Question: do the limiters limit, and is there sense in them? The Pluto's RX input is rated to +2.5 dBm. With the 14 dBi
patch and no LNA, only a drone almost touching the antenna gets there (a full-power +33 dBm drone gives about −1 dBm
at 1 m). With the 20 dB LNA in front, the LNA's output passes +2.5 dBm once its input reaches about −17 dBm (such a
drone within ~7 m, or a friendly 20 W jammer within ~70 m), and it can put out its saturated level (probably +10…+15
dBm at 5.8 GHz; no datasheet found). A limiter between the LNA and the Pluto helps only if what it lets through stays
below +2.5 dBm. For direction finding it also matters where it starts to bend the phase.

Wiring (the HackRF alone gives at most about −10 dBm at 5.8 GHz, too little to reach a limiter's knee, so the LNA
goes in front of the splitter; the plain path is the reference for the limiter's input level):

```
[HackRF]-(D)-[LNA]-(B)-[splitter]=out1=cable A=>[limiter A]-(C)-[20 dB]=>[RX1]
                                 =out2=cable B=>[20 dB]=>[RX2]
```

- **Safety (reviewed 2026-10-15, before the first run):** the HackRF gives at most 0 dBm at 4–6 GHz even with its
  amp (HackRF FAQ: −10…0 dBm), so without the LNA nothing can reach +2.5 dBm at a Pluto input, and an unpowered LNA
  passes even less. Only a powered LNA can, and only if an attenuator is missing: with both, an RX input stays below
  about −4 dBm even if the limiter does nothing and the LNA puts out +20 dBm. The script guards that:
  - The first step must be amp off, TX gain ≤ 25 (harmless with no attenuators at all); steps may rise by ≤ 2 dB,
    the amp counted as +14 dB; level mode only runs at 5500–6000 MHz. All checked before anything is sent.
  - Wiring check at the first step, at RX gain 50 (where the bare chains read −25 dBFS at TX gain 27), so the gain
    table plays no part: each channel within −12/+8 dB of the bare level (LNA +20, attenuators −20; a missing
    attenuator shows as +20, as +8 even with an 8 dB LNA), the two within 8 dB of each other (one missing attenuator:
    ~20 dB apart), no clipping. Too weak: the LNA is off. Any failure stops the run before the level rises.
  - The same tone at the run gain measures the gain table; what it loses against the nominal change is added to the cap.
  - After every step: a channel rising > 5 dB beyond the step (a joint or attenuator came loose) or a vanished tone
    stops the run; an estimated RX input of 0 dBm on a pessimistic scale (HackRF assumed 8 dB hotter than expected)
    or clipping ends the stepping.
  - SIGINT/SIGTERM/SIGHUP close the HackRF with its amp off. libhackrf 0.6 (2021.03.1) has no TX underrun stop, so a
    killed process could leave it sending: after any run that doesn't end with "HackRF closed, amp off", unplug the
    HackRF's USB before touching the wiring.
  - Simulated: one attenuator missing, both missing, a wrong (11.5 dB) attenuator, LNA off, an attenuator falling off
    mid-run, the tone lost mid-run, a hot LNA (Psat +30), each signal mid-run: all stopped or capped as intended. The
    worst case (both attenuators missing, an LNA of only 8 dB, the HackRF 8 dB hotter than expected) passes the
    wiring check and is stopped by the cap at about +1 dBm. What is left: that case plus the AD9361 compressing at
    gain 10 before 0 dBm, which would hide power from the cap. The physical rules below rule it out.
  - Physical rules: LNA power on only once both attenuators are on and every joint is tight; LNA off before any
    rewiring; never rewire while a script runs; take apart in the order LNA off → LNA out → attenuators last; touch
    an SMA shell before a connector (ESD). The Pluto's RX gain does not change what reaches its input; clipping
    is harmless.
- **Bench, 2026-10-15 13:50:** the first run stopped at the wiring check ("no tone at all"): both channels ~43 dB
  below the expected level, the same as this LNA's ~22 dB loss when unpowered (docs/findings/antenna_5g8.md) predicts. Live
  meter at TX gain 25, RX gain 62 (`logs/chain_compare_limpow_lna_check.log`): unpowered −56 / −58 dBFS; LNA switched
  on at 13:55:09 → −10.3 / −11.9 dBFS (bare level +4.7 / +3.1 dB, channels 1.6 dB apart: both attenuators in), then
  back to −54 / −56 at 13:55:35, ~25 s later: the powerbank cuts out at this load. The run needs steady 5 V (USB
  charger, laptop port, or a powerbank with a low-current mode). The script now also stops if a channel falls
  > 10 dB beyond a step, or the tone vanishes, naming the LNA.
- **Run 1, limiter A dot towards cable A (2026-10-15 14:01, LNA on a second powerbank, held 75 s on the live meter
  first):** `limpow A dotCable`, `logs/chain_compare_limpow_A_dotCable.log`, `logs/part_solve_limpow_A_dotCable.txt`.
  Wiring check RX1 +1.2 / RX2 −0.2 dB from the bare level; gain 50 → 10 lowered the tone by 37.5 dB (2.5 dB less than
  nominal); all 44 steps, no clipping, cap not reached; the Pluto was linear at the top (linearity check top minus
  bottom −0.01 dB / 0.0°). The HackRF's amp gives only +7.2 dB at 5820. The source chain (HackRF + LNA) was 2.2 dB
  compressed at the top, so the LNA's own saturation set the end of the range: the limiter was driven only into its knee.
  - Limiter A: flat (within ~0.2 dB, a slight 0.15 dB rise between the lowest steps and the mid range) up to 21 dB
    above the lowest steps; compression 0.2 dB at 21.1 dB, 0.5 dB at 22.3, 1 dB at 23.7; at most 1.8 dB at the top,
    where its output still rises 0.67 dB per dB. Phase 1° at 0.3 dB compression, 3° at 1 dB, 6.3° at the top.
  - Absolute (only ±5 dB: HackRF assumed −9 dBm at TX 47 with amp, A = 7.2, gain-table 2.5 dB → `--dbm0 32.3`):
    1 dB compression at about +3.7 dBm into the limiter; the highest output about +4.2 dBm, i.e. at or above the
    Pluto's +2.5 dBm and still rising. If the HackRF gives the FAQ's lowest −10 dBm, everything is 1 dB lower; if −5,
    4 dB higher.
  - Reading: this limiter only starts to bite around the Pluto's limit. Behind this LNA without a pad it would not
    keep a very strong signal under +2.5 dBm; what capped the level here was the LNA saturating. Its phase change
    stays ≤ 3° until 1 dB of compression, which only happens for signals strong enough that the bearing hardly matters.
- **Run 2, leak check (14:2x):** `limpow A leak`, cable A unscrewed at the limiter (`--open-path 1`),
  `logs/chain_compare_limpow_A_leak.log`; analysis appended to `logs/part_solve_limpow_A_dotCable.txt`. RX1 showed
  nothing at any step (SNR below 0 dB, floor −87.6 dBFS at the top), so the radiation is at least 45 dB below the
  limiter's output at the top steps: at most 0.05 dB / 0.3° on run 1's compression numbers. At the lowest steps the
  bound is only ~23 dB (run 1's own noise there), but those steps agree within 0.09 dB anyway. RX2 read +5 dB more
  than in run 1 at the first step (+1.4 dB at the top, where the LNA compresses): the open cable on out1 changes the
  split, and the chain was warmer; harmless, and it cancels in the ratio.
- **Run 3, limiter A flipped, dot towards barrel C / the Pluto:** `limpow A dotPluto`,
  `logs/chain_compare_limpow_A_dotPluto.log`, `logs/part_solve_limpow_A_dotPluto.txt` (same `--dbm0 32.3`). Clean run
  (wiring check +3.1 / +3.1 dB, Pluto linear at the top within 0.02 dB / 0.1°; the HackRF amp gave only +4.7 dB this
  time, the reference still reached −37.0 dBFS). Against run 1 at the same reference level:
  - the knee is the same: 1 dB compression at ref −38.2 dBFS (run 1: −38.6), about +4 dBm into the limiter; at most
    1.85 dB at the top, output still rising 0.67 dB per dB;
  - this way round it loses 1.33 dB more at small signal (and turns the phase 12°), so its output is ~1.1 dB lower
    everywhere (top: est. +3.1 dBm instead of +4.2): that is insertion loss, not better limiting;
  - more phase change with level: 3° at 0.5 dB compression, 10° at 1.6 dB (run 1: 3° at 1 dB, 6.3° at most).
  - So the orientation doesn't move the knee. Dot towards the cable stays the better way round (less loss, less phase).
- **Run 4, limiter B, dot towards cable A:** `limpow B dotCable`, `logs/chain_compare_limpow_B_dotCable.log`,
  `logs/part_solve_limpow_B_dotCable.txt`. Clean (wiring check +4.1 / +2.7 dB; Pluto linear at the top within
  0.04 dB / 0.1°). B matches A (same orientation) closely: small signal within 0.06 dB / 1.0°; 1 dB compression at
  ref −38.9 dBFS (A: −38.6), about +3.4 dBm in; at most 1.9 dB at the top, output still rising 0.65 dB per dB, est.
  +3.9 dBm out (A: +4.2); phase 3° at 1 dB compression, 6.6° at most (A: 3°, 6.3°).
- **Verdict of the limiter power test:** both limiters work as diode limiters and are a matched pair, but their knee
  (1 dB compression at roughly +3…+4 dBm in, ±5 dB absolute) sits at the Pluto's +2.5 dBm limit, and their output was
  still rising at the top of what the HackRF + LNA can deliver (the LNA itself was ~2.3 dB compressed there). They do
  not keep the Pluto below +2.5 dBm on their own; what they do at +10…+30 dBm (their real job) is untested. Behind
  the LNA, a fixed 10–12 dB attenuator would bound the Pluto's input by the LNA's saturated output minus the pad, for
  under 1 dB of sensitivity (the LNA gives its full ~20 dB at 5820). [Corrected by the LNA need test below: with this
  Pluto a 10 dB pad after the LNA costs ~2–2.5 dB of SNR.] If a limiter is used, its place is in front of
  the LNA, to protect the LNA, at the cost of its ~1 dB loss. For DF, the limiters' phase change stays ≤ 3° up to 1 dB
  of compression. Dot towards the cable is the better orientation (1.3 dB less loss, less phase change).
- Level mode (`--txgains`, `--amp-txgains`): one frequency, the HackRF steps 25…47 with its amp off, then 27…47 with it on
  (the overlap gives the amp's gain), Pluto gain 10. At the end the top and the strongest step ≥ 10 dB below it are
  repeated at RX gain 0: RX2/RX1 must change the same at both, otherwise the Pluto itself was compressing at the top.
- `part_solve.py level`: limiter path / reference path against the reference level, relative to the low steps: where it
  compresses by 0.2–10 dB, where the phase moves 1–10°, how much the output still rises at the top, the amp's gain,
  the HackRF + LNA's own compression. The limiter reflects what it stops, and part of that crosses the splitter into
  the reference path, so expect ~0.5 dB / a few degrees of extra wobble once it limits hard.
- Absolute scale: there is no power meter, so dBm rest on the HackRF's spec (about −9 dBm at 5.8 GHz, TX gain 47 with
  the amp). With the amp's measured gain A, the bare-chain level gives `--dbm0` ≈ 42 − A (Pluto input in dBm that
  reads 0 dBFS at RX gain 0), about ±5 dB. If the limited output comes out near +2.5 dBm, only a power meter settles it.
- Checked before the bench run against a simulated Pluto and HackRF (soft limiter, saturating LNA, gain-table
  error): the analysis recovered the model (amp gain, compression points, linearity check within 0.1 dB).
- Leak check: the same stepped run with cable A unscrewed at the limiter on purpose (`--open-path 1`; the wiring
  check then wants RX2 at the bare level and RX1 ≥ 15 dB below it). `part_solve.py level --leak` gives per step how
  far the radiation stays below the limited output and the worst error it can cause; steps where RX1 showed nothing
  are bounded by its noise.
- Run order: (1) limiter A, dot towards cable A; (2) leak check; (3) limiter A flipped; (4) limiter B in the better
  orientation; (5) afterwards restore the final chains (no LNA, no attenuators) and redo the chain pair and the
  splitter acceptance test: this rewiring voids K.

```
python3 bench/chain_compare.py --source hackrf --freqs 5820 --gain 10 --txgains 25:47:1 --amp-txgains 27:47:1 --label "limpow A dotCable"
python3 bench/chain_compare.py --source hackrf --freqs 5820 --gain 10 --txgains 25:47:1 --amp-txgains 27:47:1 --open-path 1 --label "limpow A leak"
python3 bench/part_solve.py level --run "limpow A dotCable" --path 1 --leak "limpow A leak" --dbm0 <42 - A>
```

### LNA need test (2026-10-15, 14:30–15:50, valid)

Question: is the WYDZ 20 dB LNA (10 MHz–6 GHz) in front of the Pluto worth having, and do the limiters help or hurt?

**Conclusions**

1. **At the Mavic's channel (5820) this LNA adds +4.5 dB of SNR to the current chain (cable + limiter), 1.7× the
   free-space range; +6.3 dB against a plain cable.** That is close to the ceiling for any LNA here (~+6.5 dB over a
   plain cable): the fit puts this LNA's noise figure near 1 dB, so a better or higher-gain LNA buys < ~0.5 dB at 5820.
2. **More LNA gain does not raise SNR, only lowers the Pluto gain needed.** Delivered LNA gain 13.8 → 20.1 dB moved
   SNR only 5.9 → 6.3 dB. The ceiling is set by the first stage's noise figure.
3. **Pluto RX gain: higher is always better for SNR.** Without an LNA C/N0 rises all the way to 62 (64.9 at 40 →
   74.5 at 62 dB-Hz): the Pluto's noise is added after its variable gain. With the LNA it levels off above ~50
   (78.4 at 50, 79.2 at 62), so 56 there leaves 6 dB of headroom for free. Lowering Pluto gain never improves SNR.
4. **Limiters: a narrow bump at 5800, a loss elsewhere.** On the Pluto (dot to cable) against a plain cable: +1.5 dB
   at 5800, +1.3 at 5820, but −5.1 at 5720, −3.5 at 5900, −10 at 5640 (about −1 dB averaged over DJI's 5725–5850,
   −9.5 dB at analog FPV R1 5658). Without an LNA the Pluto makes the noise, so these are SNR changes 1:1 (measured:
   +1.6 dB at 5820, −8.7 dB at 5655). Their protection is marginal (knee at the Pluto's limit, section "Limiter power
   test"). After the LNA, limiter A cost −6.5 dB of signal at 5820 (only −0.4 dB of SNR).
5. **Mismatch dominates the frequency response.** The Pluto inputs (|Γ| ≳ 0.5), the limiters' reflective end and the
   LNA's output make standing waves along the cable: the LNA's delivered gain ripples 11–24 dB over 5500–6000 with
   limiter A, 16–25 dB without. Every part between antenna and Pluto changes gain and phase per frequency: calibrate K
   per frequency with exactly the field parts, and judge parts in the band that matters (DJI 5725–5850).
6. **A 10 dB pad after the LNA (the limiter test's protection idea) would cost ~2–2.5 dB of SNR** (estimate from the
   fit, not measured), leaving ~+2.5 dB over cable + limiter. The limiter test's "< 1 dB" assumed a quieter Pluto.
7. Recommendation (decision pending with the user): no LNA for the direction-finding bring-up (simpler, no LNA
   gain/phase drift between channels, overload only within ~1 m instead of ~7 m); keep this LNA as a later range
   upgrade, without a limiter after it. Final chains: plain cables straight to RX1/RX2 recommended over the limiters
   (flatter band, better SNR on most channels, −1.3 dB at 5820). Decide before the K pair.

**Method.** `snr_test.py`: at RX gains 20–62 the noise density N0 with the HackRF closed (median over 0.5–8 MHz
either side of the LO, so Wi-Fi bursts drop out), then the HackRF tone (TX gain ≤ 10 enforced, amp never on), then
the noise again. C/N0 = tone − N0 (dB-Hz); SNR in 20 MHz = C/N0 − 73. ~12 s per run. `--compare` takes the LNA's
gain from the tone against RX2, so the HackRF's drift cancels. Tested first on a simulated Pluto (LNA noise model,
Wi-Fi bursts, LNA power dropping mid-run, HackRF left transmitting, SIGTERM/Ctrl-C).

```
[HackRF]-(D)-[splitter]=out1-(B)-[LNA]=cable A=>[lim A]-(C)=>[RX1]     variants of chain 1 below
                       =out2=cable B=>[lim B]-(A)=>[RX2]               chain 2 unchanged: the reference
```

**Results at 5820 MHz, RX gain 62** (RX2-referenced; each row its own run):

| chain 1 | label | delivered gain | noise rise | SNR vs plain cable | vs cable + limiter |
|---|---|---|---|---|---|
| plain cable A | `snr bare nolim 5820` | – | – | 0 | −1.6 dB |
| cable A + limiter A (final chain) | `snr bare`, `snr bare2 5820` | +1.7 dB | 0 | +1.6 dB | 0 |
| LNA + cable A + limiter A | `snr LNA@1`, `… repeat` | +13.8 dB | +7.9 dB | +5.9 dB | +4.3 dB |
| LNA + cable A, no limiter | `snr LNA@1 nolim` | +20.1 dB | +13.8 dB | +6.3 dB | +4.7 dB |

C/N0 against RX gain, 5820:

| RX gain | 20 | 30 | 40 | 50 | 56 | 62 |
|---|---|---|---|---|---|---|
| cable + limiter, dB-Hz | 49.9 | 61.6 | 64.9 | 67.0 | 71.0 | 74.5 |
| LNA + limiter | 62.3 | 72.0 | 74.6 | 76.3 | 78.1 | 78.8 |
| LNA, no limiter | 67.5 | 75.5 | 77.4 | 78.4 | 79.1 | 79.2 |

**At 5655** (limiter dip): plain cable 83.2 dB-Hz, LNA + limiter 83.5 (+0.3 dB: gain +12.3, noise +12.0), cable +
limiter A −9.3 dB of signal / −8.7 dB of SNR against the plain cable (`snr bare nolim 5655`, `snr LNA@1 5655`,
`snr bare2 5655`). The "+9 dB from the LNA at 5655" first seen against RX2 came from limiter B's dip in the reference
chain, not from the LNA.

**Sweeps** (5500–6000, gain 62, against the bare final chains `comp6 final M1b retight`; K is flat over 41–62):
LNA + limiter A (`lnasweep LNA@1 g62 tx5`): +11.2 dB at 5800, +21.5 at 5655, +23.5 at 6000, ~10 dB peak to peak with
a ~290 MHz period (a standing wave over ~35 cm of PTFE cable); 5810–5830 sits in the trough. LNA without limiter
(`lnasweep LNA@1 nolim g62 tx2: …`): +16.4…+24.6 dB, +18.3 at 5820 (≈ +19.5 against a plain cable, the nominal 20).
Not a high-frequency roll-off.

**Side findings**
- The HackRF's output changes ~2.7 dB (seen up to ~5 dB) from one open to the next and wanders ±1 dB while
  streaming. Raw levels across runs are useless; only ratios to RX2 in the same run count.
- Coupling: with the HackRF streaming and the LNA switched off → on → off (live meter), RX2 moved 0.17 dB, so the LNA's
  output couples into chain 2 at ≲ −34 dB (≲ 1° of phase error). A −2.4 dB step on both channels a second before
  the LNA came on was the source side.
- The LNA powered vs unpowered: 35.7 dB, i.e. ~23.7 dB loss when off (docs/findings/antenna_5g8.md: ~22). The limiter test's
  wiring check had suggested ~20 dB with the LNA in front of the splitter: consistent with the 20.1 dB found here
  without the limiter.
- Bare, RX1 and RX2 have the same noise within 0.3 dB and C/N0 within 0.7 dB. Gain 20 is noisier than 30 (gain
  table). Absolute noise figures need a power meter or a calibrated noise source; all numbers here are relative.
- Superseded during the session: "the LNA's effective gain is 12 dB" (true only with limiter A after it, at 5820);
  "any LNA adds at most ~5 dB" (a one-point model; ~+6.5 dB over a plain cable with two points); "+9 dB at 5655"
  (bad reference); "a pad after the LNA costs < 1 dB" (limiter test).
- Script and tool notes: the `snr_test.py` LNA-drop check uses only gains where both tones are ≥ 15 dB clear of the
  noise (the first `snr bare nolim 5655` run was falsely marked invalid by the weak tone at gain 20; rerun valid).
  `timeout` without `--foreground` sends SIGTERM to the whole pipeline (tee died, the "HackRF closed" line was lost;
  the HackRF was checked silent afterwards): use `timeout --foreground` for timed live meters.
- Safety held throughout: TX gain ≤ 10 with the LNA, amp never on; RX1 got about −40 dBm at most (+2.5 dBm limit).

Logs: `logs/snr_test.jsonl` (labels above), `logs/snr_test_*.log`, `logs/snr_compare_{LNA1,LNA1_nolim,bare_nolim,
5655_LNA_vs_cable}.txt`, `logs/chain_compare_lna_toggle.log`, `logs/chain_compare_lnasweep_LNA1{,_nolim}.log`,
`logs/part_solve_lnasweep_{LNA1,LNA1_nolim,limA_after_LNA}.txt`; limiter vs plain cable across the band:
`logs/part_solve_comp4b_limA_pluto_dotCable.txt`.

```
python3 bench/snr_test.py --label "snr bare"                     # ~12 s; --freq, --txgain 0-10, --gains
python3 bench/snr_test.py --label "snr LNA@1"
python3 bench/snr_test.py --compare "snr bare" "snr LNA@1" --path 1
python3 bench/chain_compare.py --source hackrf --txgain 5 --gain 62 --freqs 5500:6000:10 --label "lnasweep ..."
python3 bench/part_solve.py insert --base "comp6 final M1b retight" --with "lnasweep ..." --path 1
```

### Over-the-air: new Wi-Fi antenna vs trimmed strip (2026-10-16, 16:22)

HackRF (TX gain 45, amp off) → 5.8 GHz patch aimed across the table at the Pluto. RX1 = new Wi-Fi antenna, RX2 = old
trimmed strip, both straight on the Pluto ports, no cables/limiters. Pluto gain 50. `chain_compare.py --source hackrf`,
label `OTA ant1: ...`, `logs/chain_compare_ota_ant1.log`. Tone SNR 15–35 dB, falling with frequency.

| Band (power average) | RX1 new | RX2 trimmed | RX2−RX1 raw | minus ports (RX2 input −1.38 dB) |
|---|---|---|---|---|
| 5500–6000 | −40.5 dBFS | −45.9 | −5.5 dB | ≈ −4.1 dB |
| 5725–5875 | −45.3 | −48.5 | −3.2 | ≈ −1.8 |
| 5800–5840 | −50.8 | −53.6 | −2.9 | ≈ −1.5 |

- Per frequency RX2−RX1 swings −11.5…+3.6 dB (table multipath; antennas a few cm apart): read band averages only.
- Not yet an antenna gain: on 2026-10-14 the trimmed strip read no more than an open connector (pickup through the
  board). A difference this small means either the new antenna is also close to the pickup floor, or the floor is lower
  without filters/limiters. Next: unscrew test (each port open in turn), then swap the antennas between ports.

Unscrew test (16:35, label `OTA ant2: ...`, `logs/chain_compare_ota_ant2_rx2open.log`): trimmed strip removed, RX2
open, nothing else touched. RX1 moved by itself between the runs (5725–5875: −45.3 → −50.7 dBFS; 5800–5840: −50.8 → −48.7;
HackRF level per open plus the changed surroundings), so compare RX2−RX1, not RX2 alone. 5970/5980 had no tone, dropped.

| Band | RX2−RX1, trimmed on | RX2−RX1, RX2 open | Trimmed strip over open port |
|---|---|---|---|
| 5500–6000 | −5.5 dB | −8.8 | +3.3 dB |
| 5725–5875 | −3.2 | −7.0 | +3.8 |
| 5800–5840 | −2.9 | −8.8 | +5.9 |

- The trimmed strip is only 3–6 dB above an open port: confirms 2026-10-14, it barely works at 5.8 GHz.
- The open RX2 port reads only ~7–9 dB below the new Wi-Fi antenna on RX1. Either the open SMA jack itself acts as a
  stub antenna, or the signal gets in through the board. The difference matters for direction finding (a pickup 7 dB
  down would ruin the phase); a 50 Ω load on RX2 tells them apart.

Repeat of the unscrew test (16:50, label `OTA ant3: ...`, `logs/chain_compare_ota_ant3_rx2open_repeat.log`), same
wiring, RX2 still open. 5930–5990 had no tone (HackRF retunes failed), dropped from all three runs for the averages.

| Band | trimmed on (ant1) | open, run 1 (ant2) | open, run 2 (ant3) |
|---|---|---|---|
| 5500–5920 | −5.5 dB | −8.8 | −15.7 |
| 5725–5875 | −3.2 | −7.0 | −14.3 |
| 5800–5840 | −2.9 | −8.8 | −12.1 |

(RX2−RX1, power averages.) **Correction:** the runs were not identical. Between ant2 and ant3 the user turned the new
Wi-Fi antenna on RX1 by 90° about its own axis. RX2 (open, untouched) serves as the reference, because the HackRF level
changes each time it opens: RX1 relative to RX2 rose +7.3 dB at 5725–5875, +3.3 at 5800–5840, +6.9 over 5500–5920,
and the per-frequency pattern changed. So the new antenna is not round about its axis (a flat element inside, or its
coupling to the board/table), and the rotation, not poor repeatability, explains the 7 dB. Repeatability itself is still unmeasured.
- In the orientation used for ant1/ant2 the new antenna was ~2 dB above the trimmed strip (port-corrected) and 7–9 dB
  above an open port; the trimmed strip was +3.8 dB above an open port (5725–5875).
- In the rotated orientation the new antenna is ~14 dB above an open port (5725–5875), ~12 at 5800–5840.

Trimmed strip back on RX2, new antenna still rotated, two sweeps back to back (17:05, labels `OTA ant4-1/ant4-2`,
`logs/chain_compare_ota_ant4_{1,2}.log`). 5930–6000 dropped (no tone in some run).

| Band | ant3: open RX2 | ant4-1 | ant4-2 |
|---|---|---|---|
| 5725–5875 RX1 / RX2 / RX2−RX1 | −44.7 / −59.0 / −14.3 | −52.2 / −49.8 / +2.4 | −52.6 / −50.1 / +2.5 |
| 5800–5840 | −45.1 / −57.2 / −12.1 | −53.7 / −53.0 / +0.7 | −53.9 / −53.6 / +0.2 |
| 5500–5920 | −40.6 / −56.4 / −15.7 | −48.8 / −43.5 / +5.3 | −49.4 / −44.4 / +5.0 |

- Repeatability, nothing touched: band averages within 0.5 dB (absolute, across a HackRF reopen too), RX2−RX1 per
  frequency median −0.2 dB, 80 % within −1.0…+0.7, max 1.9 dB. One sweep is good enough when nothing moves.
- **Mutual coupling:** screwing the trimmed strip onto RX2 dropped the untouched new antenna on RX1 by ~7.5 dB
  (5725–5875). The antennas are a few cm apart, so each one changes the other's pattern. RX2−RX1 is therefore not
  an antenna comparison here, and the ratio method above (trimmed "+3.8 dB over an open port") is **wrong**: it
  assumed RX1 is unaffected by RX2's antenna.
- Absolute RX2 levels instead (valid only if the HackRF level stays put, which ant4-1/4-2 support): trimmed vs open is
  +9.2 dB (ant1 vs ant2) and +9.0 dB (ant4 vs ant3) at 5725–5875 — two independent pairs agree. The trimmed strip does
  receive at 5.8 GHz, ~9 dB above an open port.
- Best antenna-vs-antenna estimate (absolute, 5725–5875, RX2 +1.38 dB port correction): new antenna alone in the rotated
  position −44.7 dBFS vs trimmed strip −48.5…−50.1 + 1.4 → the new antenna ~2.5–4 dB better, but each was measured with
  the other antenna or an open port as neighbour, on different ports. Clean method: one antenna at a time on RX1, RX2
  open, the same marked orientation, A-B-A.

## 4. Rules for calibration

- **No external attenuators in the cable path, whatever the source.** With the Pluto's TX1 that is because of the board leak
  (~45 dB). With the HackRF it is because of its own radiation. Set the level at the source: `--txatt` for TX1,
  `--txgain` for the HackRF. docs/hardware/plutosky_setup.md section 2 (TX1 → 40 dB) is wrong for this board.
- **Check for stray signal on every new wiring.** For the HackRF, the quickest test needs no terminator: change only the
  cable-path level (remove a part with loss, lower `--txgain` to compensate) and confirm that RX2−RX1 stays put.
- **Prefer the HackRF as the source** for measuring parts and chains. Keep TX1 for quick channel checks with no lossy
  parts in the path.
- Make swaps at the splitter rather than at the Pluto where possible: handling the Pluto's ports sometimes reboots or
  disconnects it. The scripts reapply settings.
- Calibrate at the RX gain you'll use, or apply the gain test: K holds within 0.15 dB / 0.6° over 41–62 dB, and steps by
  +0.45 dB / +1.7° at 40 dB and below. Use manual gain.
- Per-part numbers are for choosing and checking parts. Take the correction the software applies from each assembled
  chain, end to end (splitter on the two antenna connectors), and redo it after any change. Antennas, their mounting and
  their coupling can only be calibrated over the air.

## Next

1. ~~Clean reboot test~~ done: repeatable within 0.05 dB / 0.3°. ~~RX gain~~ done: flat over 41–62 dB, a +0.45 dB / +1.7°
   step at ≤ 40 dB. Still to test: temperature (e.g. outdoors, or warm the Pluto), and gains below 30 dB if needed.
2. Filters, limiters, adapters: M1 wiring (out1 → A → RX1, out2 → B → RX2, also the field wiring), parts between
   the splitter outputs and the cables in field order: `out -ad- BPF -ad- LIM =cable=> RX`. Change one thing per
   sweep: add a part on one path (`part_solve.py insert`: its loss, phase, group delay), or swap two parts of one
   type between the paths (`part_solve.py swap`: their difference, everything else cancelled). End with the
   finished chains swapped at the splitter outputs: that pair of sweeps is the chain correction. Mark every part.
   Done: filter A (step 1, with a position test) and filter B in the same place (step 2): B − A +0.56 dB / +3.6°
   in band, up to 2.4 dB / 30° below 5780. Filters then left out for now. Step 3: barrel A + limiter A at out1,
   −1.4 dB in band but a 10 dB standing-wave ripple across the band; barrel C gives the same, so not the barrel;
   flipping the limiter changes it by up to 2.7 dB / 29°; at the Pluto end the shape stays (−1.13 dB in band), so
   it is the limiter's own response, not the cable. Best: on the Pluto, dot towards the cable, +1.26 dB in band.
   Limiter B matches A within 0.5 dB / 4° when oriented alike; best way round confirmed for both (+1.25 dB in
   band). Final chains built (A on RX1, B on RX2) and swapped at the splitter: **K −0.86 dB, +169.9° in band,
   `cal/chain_cal_20261015.json`** (after re-tightening two loose joints; acceptance test rms 0.16 dB / 1.3°).
   `part_solve.py chain` checked against swap_solve on hk0 M1/M2 within 0.01 dB / 0.1°.
3. Shielding for the field system: in the 2026-10-14 unscrew test the RX1 chain picked up the HackRF at −46 dBFS with no
   antenna at all, about as much as the patch antenna delivered on RX2 (−44). Box bare boards (copper-clad or tinplate,
   seams < 5 mm, bonded to every SMA body, lid ≥ 5–10 mm above the traces, black conductive foam inside against
   cavity resonance) and use a metal case for the Pluto.
4. Antennas one after another on the same chain (patch, trimmed, open input), later with the LNA in front.
5. ~~Limiter power test~~ done (section 3): the limiters' knee is at the Pluto's limit; a pad after the LNA is the
   real protection. Restore the final chains and redo K (the rewiring voided it).
6. ~~LNA need test~~ done (section 3): +4.5 dB of SNR at 5820 over the current chain (+6.3 over a plain cable), near
   the ceiling for any LNA; limiters are a narrow +1.3 dB bump at 5820 and a loss across most of the band. Decide:
   LNA (recommended: not yet) and limiters (recommended: out), then redo K with exactly those parts.

## Tools

```
python3 bench/chain_compare.py --source hackrf --txgain 27 --gain 50 --freqs 5500:6000:10 --label "..."   # 25-65 s
python3 bench/chain_compare.py --source hackrf --txgain 27 --gain 50 --live --freqs 5820                          # live
python3 bench/chain_compare.py --source hackrf --txgain 27 --gain 50 --lo 5819.5 --offsets=-9:9:1 --label "..."     # baseband, ~20 s
python3 bench/swap_solve.py --m1 "hk0 M1:" --m2 "hk0 M2:" --m3 "hk0 M3:" --m4 "hk0 M4:"   # splitter / cable / input split
python3 bench/part_solve.py insert --base "<label>" --with "<label>" --path 1   # one part's loss / phase / group delay
python3 bench/part_solve.py swap --a "<label>" --b "<label>"                    # difference of two parts swapped between paths
python3 bench/part_solve.py chain --a "<label>" --b "<label>" --out cal/x.json  # chain 2 / chain 1, splitter cancelled, to JSON
python3 bench/chain_compare.py --source hackrf --freqs 5820 --gain 10 --txgains 25:47:1 --amp-txgains 27:47:1 --label "..."  # level steps, ~1 min
python3 bench/part_solve.py level --run "<label>" --path 1 [--leak "<label>"] [--dbm0 X]   # limiter compression / phase against input
python3 bench/snr_test.py --label "..."; python3 bench/snr_test.py --compare "<without>" "<with>" --path 1   # SNR vs RX gain, ~12 s
python3 bench/chain_compare.py --gain 30 --txatt 30 --freqs 5500:6000:5 --reps 2 --label "..."   # Pluto TX1 source, ~40 s
python3 bench/antenna_compare.py --freqs 5650:5950:25 --label "..."    # HackRF CW over the air (Pluto gain 60, TX 47)
python3 bench/antenna_compare.py --live --freqs 5800                   # live RX1/RX2 while moving antennas
```

Logs: `logs/chain_compare.jsonl` (valid: `run7-fine`, `hk0 M1:`…`hk0 M4:`, `reboot test A1…C`, `comp0`…`comp5b`,
`comp6 final M1b/M2b retight`; see the invalid labels above), `logs/chain_compare_comp*.log`, `logs/part_solve_comp*.txt`,
`cal/chain_cal_20261015.json` (the chain correction), per-run text in
`logs/chain_compare_hk*.log`, `logs/swap_solve_hk0.txt`, `logs/reboot_test_20261015.log`, `logs/antenna_compare.jsonl`,
`logs/antenna_compare_firstsweep_unreliable.jsonl` (sweeps before the HackRF restart fix), `logs/antenna_unscrew_20261014_*.log`.
