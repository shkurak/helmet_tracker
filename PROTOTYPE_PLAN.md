# Bearing prototype plan

Written 17 October 2026. The hardware is on hand: PlutoSky R2 (two coherent receivers), two Cyclops 5.8 GHz patches,
cables A/B, and the HackRF with the dual-band antenna as a stand-in for the drone. What is left is a mount, the bearing
software and one outdoor calibration. Simplest working system first: no LNA, limiters or filters (decided 15 October
after the link budget), amplitude comparison only.

## Goal

Two squinted patches on a turnable mount, plain cables straight to the Pluto, the HackRF source 10–50 m away; a live
program shows left/right and the angle. Done when:

- within ±30° of boresight the angle is right to about ±5° outdoors;
- the side (left/right) is right out to ±90°;
- at least 5 updates per second;
- the angle does not move when the source power changes ±10 dB or the source antenna is turned about its axis.

## Conventions

- Seen from behind the mount: **RX1 = left patch, RX2 = right patch**. Angle positive = source to the right.
- ΔdB = P1 − P2 (both measured on the same samples, noise subtracted). Source on the left → ΔdB > 0.

## Steps

### 1. Mount

- Plywood or cardboard plate, patches turned ±30° outward (shallow ∧ seen from above), both polarised vertically,
  orientation marked on each patch.
- Cable A → RX1, cable B → RX2. The Pluto rides on the plate, behind the patches.
- Angle marks or a protractor on the base for 5°/10° steps; a tripod if available.

### 2. Board pickup check (10 min)

On 16 October an open RX2 port read only 7–9 dB below a real antenna (section 3 of PLUTOSKY_CHAIN_FINDINGS.md). A
coherent leak 20 dB down biases ΔdB by up to ±0.9 dB (~2°), 25 dB down by ±0.5 dB.

- Source on, mount as in use. Run `df_live.py` with the patches, then with a 20 dB attenuator as a load on each port.
- Pass: the loaded reading is ≥ 25 dB below the patch reading on both channels. Only a failure calls for shielding.

### 3. Bearing program `df_live.py`

Captures both channels gap-free (same samples), measures P1, P2 over the signal only (burst-gated for the Mavic-like
signal, a narrow FFT window for a test tone), subtracts each channel's noise, prints ΔdB, the angle from the
calibration curve, a left/right bar, SNR, and the phase/coherence (logged, not used yet). Logs to `logs/df_live.jsonl`.

Fixed manual gain on both channels (K was flat over 41–62 dB; 56 by default).

Test signals: first a HackRF tone (`hackrf_cw.py`), then the Mavic replay
`recordings/mavic_5819M5_20Msps_20261013_134317.cs8` at 5819.5 MHz.

### 4. Calibration curve, outdoors

Indoor table runs swing −11…+4 dB per frequency (multipath), so this needs open ground.

- Source 10–20 m away at the mount's height, line of sight; turn the source antenna for the strongest signal and mark it.
- Turn the mount −90…+90° (10° steps, 5° within ±30°), finish with 0° again to check repeatability.
- `pattern_sweep.py --fc 5819.0 --tone 0.35 --search 0.2 --gain 60 --label "field 1, 10 m"`: type the angle (source
  seen from the mount, + = right, so turning the mount LEFT gives +), it takes 10 readings (~5 s), prints the median
  ΔdB, spread and SNRs, and rewrites `cal/df_pattern_<time>.json` after every step (r = redo, u = undo, q = finish with
  the table, the usable stretch and the slope). Then `df_live.py ... --cal cal/df_pattern_<time>.json`.

Paper estimate: ~55° patches squinted ±30° give a slope near boresight of about 48·s·θ/θ3² ≈ 0.5 dB/°, so 1 dB of noise
≈ 2°. Try a 20° or 40° squint only if the curve comes out flat or non-monotonic.

The conducted chain correction K is not needed: the outdoor curve includes the patches, cables and ports, and the
board's own part repeats within 0.05 dB over reboots. K matters again only for phase.

### 5. Validation

- Angles not used for the curve (±15°, ±25°): error against the goal.
- HackRF TX gain ±10 dB: the angle must stay put.
- Source antenna turned about its axis: the angle must stay put (both patches share the polarisation).
- Other distances (5, 20, 50 m) and another site: does the same curve hold? Multipath is the biggest risk.
- Mavic replay instead of the tone: same result.
- Each session starts with a one-point check at 0°: re-mating a connector shifts things by up to ~0.5 dB.

## Later, not in this prototype

Phase refinement (65 mm spacing is phase-ambiguous, so near boresight only), elevation/tilt, drone vs controller
separation (10 ms frame), LNA/limiters if range falls short, goggles, IMU and the video cue.

## Results

**17 Oct, first look with the mount built** (patches on RX1/RX2, mount still, indoors, room Wi-Fi as the source).
Sweep of 5 GHz channels 36–177, 105 ms per channel, gain 56:
- Wi-Fi only on 36–56 (5180–5280 MHz); 5300–5885 MHz is quiet. Ch40 (5200) is strong: bursts 35 dB over the floor
  on both channels, 0.6 % clipping at gain 56.
- Burst envelopes RX1 vs RX2 correlate 0.94–0.99 on the active channels: both patches see the same packets.
- Noise floors equal within 0.2–0.5 dB (−41.3…−41.6 vs −41.5…−42.0 dBFS per 10 µs bin).
- `df_live.py --fc 5200 --gain 46`, 10 updates: SNR 27–39 dB on both, ΔdB +0.3…+1.1 (spread ±0.4 dB), phase
  −130…−160°, coherence 0.69–0.96. The meter works on real bursty traffic.
- 5.2 GHz is outside the patches' band (5700–5950), so these levels say nothing about the 5.8 GHz pattern. Turning tests
  at 5.8 need the HackRF source.
- The Pluto dropped off USB during the first sweep (no enumeration at all, back after the user reconnected it): the
  USB cable on the mount needs strain relief.

**17 Oct 11:10, source strength at 3 m, indoors** (phone app CW 5819.5 MHz, TX gain 47, amp on; HackRF with the
dual-band antenna 3 m in front of the mount at 0°; `df_live.py --fc 5819.0 --tone 0.35 --search 0.2 --gain 60`, 10 updates):
- Tone found at +405 kHz, i.e. 5819.405 MHz (HackRF clock about −16 ppm; −26 ppm earlier today, so it drifts).
- Signal −33.6…−37.1 dBFS (RX1), −35.8…−40.9 (RX2), far from clipping. Noise −66.2…−67.2 dBFS in the 5 tone bins,
  the receiver's own floor (no-source run at gain 56: −68.8, +4 dB gain → −64.8 expected).
- SNR 29.6–32.6 dB (RX1), 26.3–30.9 (RX2). Coherence 1.00.
- Paper scaling to the field: 10 m ≈ 20 dB, 5 m ≈ 27 dB at 0°. Within ±30° the weaker patch is a few dB down, so
  ΔdB noise stays ≲ 0.2 dB at 10 m; beyond ±60° it gets near 0–5 dB, enough for the side, not for an angle. No change
  needed for the field; a longer FFT (+6…+12 dB) is the cheap reserve.
- ΔdB swung +0.3…+7.3 dB within 5 s with the mount and source still: indoor multipath (people moving?). RX2 varied
  more (5 dB) than RX1 (3.5 dB). The field run's 0°-start vs 0°-end repeat will show whether this was the room.
