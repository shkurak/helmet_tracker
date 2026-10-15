# PlutoSky R2: antenna comparison and receive-chain calibration

Date: 2026-10-14, about 16:00–23:20, and 2026-10-15 morning (reboot test). Indoors, on a table, no LNA. Follows PLUTOSKY_BENCH_FINDINGS.md.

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

Result (`python3 swap_solve.py --m1 "hk0 M1:" --m2 "hk0 M2:" --m3 "hk0 M3:" --m4 "hk0 M4:"`, full table in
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

## 4. Rules for calibration

- **No external attenuators in the cable path, whatever the source.** With the Pluto's TX1 that is because of the board leak
  (~45 dB). With the HackRF it is because of its own radiation. Set the level at the source: `--txatt` for TX1,
  `--txgain` for the HackRF. PLUTOSKY_SETUP.md section 2 (TX1 → 40 dB) is wrong for this board.
- **Check for stray signal on every new wiring.** For the HackRF, the quickest test needs no terminator: change only the
  cable-path level (remove a part with loss, lower `--txgain` to compensate) and confirm that RX2−RX1 stays put.
- **Prefer the HackRF as the source** for measuring parts and chains. Keep TX1 for quick channel checks with no lossy
  parts in the path.
- Make swaps at the splitter rather than at the Pluto where possible: handling the Pluto's ports sometimes reboots or
  disconnects it. The scripts reapply settings.
- Calibrate at the RX gain you'll use (50 → 62 shifted RX2−RX1 by −0.13 dB, +0.4°).
- Per-part numbers are for choosing and checking parts. Take the correction the software applies from each assembled
  chain, end to end (splitter on the two antenna connectors), and redo it after any change. Antennas, their mounting and
  their coupling can only be calibrated over the air.

## Next

1. ~~Clean reboot test~~ done: repeatable within 0.05 dB / 0.3°. Still to test: temperature (e.g. outdoors, or warm the Pluto) and RX gain.
2. Filters and limiters: keep the M1 wiring, add BPF+LIM behind each cable as in the real chains, sweep; then swap the
   two BPF+LIM pairs between the paths. Half the change is the pair difference. If the old "notches" (all taken with
   attenuators) show up again, split BPF from LIM.
3. Shielding for the field system: in the 2026-10-14 unscrew test the RX1 chain picked up the HackRF at −46 dBFS with no
   antenna at all, about as much as the patch antenna delivered on RX2 (−44). Box bare boards (copper-clad or tinplate,
   seams < 5 mm, bonded to every SMA body, lid ≥ 5–10 mm above the traces, black conductive foam inside against
   cavity resonance) and use a metal case for the Pluto.
4. Antennas one after another on the same chain (patch, trimmed, open input), later with the LNA in front.

## Tools

```
python3 chain_compare.py --source hackrf --txgain 27 --gain 50 --freqs 5500:6000:10 --reps 3 --label "..."  # ~8 min
python3 chain_compare.py --source hackrf --txgain 27 --gain 50 --live --freqs 5820                          # live
python3 swap_solve.py --m1 "hk0 M1:" --m2 "hk0 M2:" --m3 "hk0 M3:" --m4 "hk0 M4:"   # splitter / cable / input split
python3 chain_compare.py --gain 30 --txatt 30 --freqs 5500:6000:5 --reps 2 --label "..."   # Pluto TX1 source, ~9 min
python3 antenna_compare.py --freqs 5650:5950:25 --label "..."    # HackRF CW over the air (Pluto gain 60, TX 47)
python3 antenna_compare.py --live --freqs 5800                   # live RX1/RX2 while moving antennas
```

Logs: `logs/chain_compare.jsonl` (valid: `run7-fine`, `hk0 M1:`…`hk0 M4:`, `reboot test A1…C`; see the invalid labels above), per-run text in
`logs/chain_compare_hk*.log`, `logs/swap_solve_hk0.txt`, `logs/reboot_test_20261015.log`, `logs/antenna_compare.jsonl`,
`logs/antenna_compare_firstsweep_unreliable.jsonl` (sweeps before the HackRF restart fix), `logs/antenna_unscrew_20261014_*.log`.
