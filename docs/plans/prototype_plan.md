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

On 16 October an open RX2 port read only 7–9 dB below a real antenna (section 3 of docs/findings/plutosky_chain.md). A
coherent leak 20 dB down biases ΔdB by up to ±0.9 dB (~2°), 25 dB down by ±0.5 dB.

- Source on, mount as in use. Run `df_live.py` with the patches, then with a 20 dB attenuator as a load on each port.
- Pass: the loaded reading is ≥ 25 dB below the patch reading on both channels. Only a failure calls for shielding.

### 3. Bearing program `df_live.py`

Captures both channels gap-free (same samples), measures P1, P2 over the signal only (burst-gated for the Mavic-like
signal, a narrow FFT window for a test tone), subtracts each channel's noise, prints ΔdB, the angle from the
calibration curve, a left/right bar, SNR, and the phase/coherence (logged, not used yet). Logs to `logs/df_live.jsonl`.

Fixed manual gain on both channels (K was flat over 41–62 dB; 56 by default).

Test signals: first a HackRF tone (`hackrf_cw.py`), then the Mavic replay
`captures/mavic_2026-10-13/mavic_5819M5_20Msps_20261013_134317.cs8` at 5819.5 MHz.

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

**Indoor calibration with time gating (only if indoor calibration will be needed often).** Reflections can be cut out
in the time domain only with enough bandwidth: an extra path is separable beyond about c / bandwidth. The phone
HackRF (≤ 10 MHz) separates ~30 m, the laptop HackRF (20 MHz) ~15 m, the Pluto TX with a 56 MHz chirp ~5.4 m, while
the indoor reflections are 4–6 m (23 Oct: back wall 4.1 m, side ~5–6 m). So: stepped frequency (5650–5900 or wider,
e.g. 5200–5900 → ~0.4 m) **with a phase reference**, because each retune gives the HackRF and Pluto a new random
phase and the current sweep only has power.
- HackRF → splitter: one branch to the source antenna, the other by a long cable to Pluto RX2 (reference). One
  antenna at a time on RX1. RX1/RX2 per frequency = that antenna's complex response, the random phase cancelled.
- Inverse FFT → keep the direct-path peak (time gate) → that antenna's clean pattern; repeat for the other antenna,
  compute the bearing curve from the two patterns and check it with one outdoor sweep.
- Costs: a long reference cable to the turning table (its bending is the same at every angle, fine with slack), a
  splitter, shielding against the HackRF's own radiation into the cable path (seen 14 Oct), two sweeps per angle and
  new analysis code: a few evenings.
- Field use of the same idea: the Mavic's own 20 MHz signal can reject reflections ≳ 15 m of extra path (buildings,
  vehicles) by taking the earliest arrival.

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

**17 Oct 12:38, field 1, source 10 m, mount aimed at it by eye (0°)** (`df_live.py --fc 5819.0 --tone 0.35 --search 0.2 --gain 60`):
- SNR 20–25 dB, as the paper estimate said (~20).
- The source tone hops between +405 and +347 kHz (both channels together, so it is the transmitter: ~10 ppm steps,
  maybe a HackRF restart on phone power). The ±200 kHz search covers both; no other signal within −600…+1000 kHz.
- User next to the mount: ΔdB +3…−15 dB within 5 s, RX1 fading to 8–12 dB SNR. User 2 m behind, still (20 readings):
  the first ~6 s still jumped (−1.6…−11.8, settling), then 11 readings steady at −5.7…−9.6 dB (median ≈ −7), phase
  +45…+61°. So the operator's body near the mount was the main disturbance; the residual ±1 dB wobble is not noise
  (that is ~0.1 dB at this SNR) but the surroundings (wind, grass?).
- At "0° by eye" RX2 (right) is ~7 dB stronger (≈ 8.5 dB at the antennas after the −1.38 dB RX2 port correction):
  either the aim is ~15° off (paper slope 0.5 dB/°) or the patches differ. The curve absorbs a fixed offset.

**17 Oct 12:46–12:55, field 1 sweep, 10 m** (`pattern_sweep.py ... --n 20`, `cal/df_pattern_20261017_1243.json`,
raw `logs/pattern_sweep.jsonl`). Order and medians (ΔdB, P1/P2 dBFS):

| time | angle | ΔdB | IQR | P1 | P2 |
|---|---|---|---|---|---|
| 12:46 | 0 (×4) | −4.4 | −6.2…−3.3 | −46.3 | −41.5 |
| 12:47 | +10 (×2) | −2.6 | −4.6…+1.1 | −48.5 | −46.7 |
| 12:49 | +20 (×2) | +8.5 | +8.0…+9.1 | −38.7 | −47.0 |
| 12:50 | +30 (×2) | +1.4 | −0.1…+2.3 | −43.0 | −44.4 |
| 12:50 | +40 | +6.5 | +5.2…+8.2 | −41.7 | −48.4 |
| 12:51 | +90 | +1.7 | 0.0…+2.0 | −43.5 | −45.0 |
| 12:51 | 0 | −12.3 | −14.5…−10.6 | −55.5 | −42.4 |
| 12:52 | −10 (×2) | −4.7 | −5.5…−3.8 | −45.7 | −40.7 |
| 12:52 | −20 (typed +20 by mistake) | −2.1 | −3.0…−1.8 | −43.5 | −41.0 |
| 12:53 | −20 (×2) | −4.4 | −5.7…−3.2 | −43.4 | −39.5 |
| 12:53 | −30 | −3.7 | −4.7…−3.5 | −47.1 | −43.3 |
| 12:53 | −40 | −7.7 | −8.7…−6.2 | −51.5 | −43.8 |
| 12:54 | −90 | +2.4 | +1.8…+2.7 | −44.4 | −46.7 |
| 12:54 | −180 | −9.0 | −11.1…−7.8 | −56.8 | −47.4 |

- Correction (user): the 12:52 "+20" was really −20 (fixed in the curve file and the log, `angle_typed` kept). It now
  agrees with the other −20 points (−3.1, −5.1), so +20 has no conflict any more. The user's angles are mount
  turns (left = negative), the opposite of the convention; with that, the trend's sign is right (RX1 = left patch
  stronger when the source is on the left). The curve file and the log are now flipped to the source convention
  (`angle_typed` keeps the typed value; the 12:52 point sits at +20). The table above still shows typed angles.
  Since RX1 is stronger with the source on the left, the cables were not swapped before the sweep.
- **Not usable as a calibration.** 0° repeats disagree by ~9 dB (−3.4…−12.3). The trend
  from −40 to +40 is weak (~+0.18 dB/°), has the opposite sign to the convention (+ angle should make RX2 stronger),
  and ±90° both read ≈ +2 dB, where one patch should dominate strongly.
- **The patches show almost no pattern.** P2 stays within −39.5…−48.4 dBFS at every angle, including facing away
  (−180°: −47.4 vs −41.5 at 0°, only 6 dB front-to-back; P1 ~10 dB). A patch working through its main beam should
  give ≳ 15 dB front-to-back and a much weaker far patch at ±90°. So most of the received power does not come
  through the main beams: crossed polarisation (direct path suppressed, reflections dominate), direct pickup by the
  board or cables (the pickup check, step 2, was never done), or a strongly reflecting site.

**17 Oct 13:03, polarisation test** (mount at 0°, user 2 m behind, source antenna turned 90° about the line to the
mount; 10 readings): P1 −42.1 dBFS (−43.6…−41.6), P2 −41.9 (−42.3…−39.8), SNR 24.5 / 25.0, ΔdB −0.3 (−3.8…+0.4;
the first 7 within ±0.8, then a drift to −3.8 in the last 2 s), phase +91…+110°. Against the sweep's first 0° run
(P1 −46.3, P2 −41.5): P2 unchanged, P1 +4 dB. No ≥ 10 dB jump, so crossed polarisation is not the main cause.
The reading was steadier than any 0° run of the sweep.

**17 Oct 13:14, 0° again** (source antenna still turned 90°; SDR++ closed and, per the user, not open during the
sweep; the Pluto had rebooted after the sweep, the log shows no reboot during it; gain verified afterwards: manual 60
on both channels; 20 readings): P1 −38.6 dBFS (−40.3…−36.7), P2 −42.0 (−47.9…−39.4), ΔdB median +3.3, std 2.2 dB
(common level std 1.3, P1/P2 correlation +0.26). 16 readings within +0.5…+4.8; at 13:14:39–40 RX2 alone dipped
6–8 dB (ΔdB +7.4, +10.7) while the phase moved from about −10° to −100°. An amplitude dip on one channel plus a phase
jump is a reflected path changing at that patch. Against 13:03 (same setup): ΔdB −0.3 → +3.3, phase +100° → about −10°.
The reboot test (2026-10-15) rules out the Pluto (repeats within 0.05 dB / 0.3°), so the propagation itself drifts.

**17 Oct 13:17, rough live calibration** (no attenuator on site, so the pickup check is still open). Straight line
through the sweep for |angle| ≤ 40°: ΔdB = −0.165·angle − 2.17, residual rms 4.1 dB ≈ 25° (`cal/df_fit_20261017.json`).
The side is right in 9 of 10 points at |angle| ≥ 20°. `df_live.py --avg N` (new) takes the angle from the median ΔdB
of the last N good updates. Live at 0° with that file (avg 5, 12 updates): steady −27…−39°, because the zero
had moved (ΔdB +2.4…+4.6 now vs −2.2 in the fit; −0.3 at 13:03, +3.3 at 13:14). Re-zeroed with the 13:17 median,
slope kept: `cal/df_fit_20261017_rezero.json`. Expect ±20–30° until the offset stops drifting.

**17 Oct, user's field conclusions.** The live script with the rough curve did not work well. In SDR++ the signal
stayed visible with the patches turned away from the source. Likely causes, per the user:
- a car parked ~20 m behind the mount, close to where the calibration was taken (a strong reflector; fits the
  6–10 dB front-to-back and the one-channel fades);
- **one patch was broken: its ground (connector shell/shield) had come loose** — such a patch is a different, poor
  antenna, which alone can explain the missing directivity and the asymmetry;
- the HackRF source was unstable, probably from the phone's USB power.

Next session: measure each patch's radiation pattern first, then derive the bearing curve from the two patterns and
the squint, and only then sweep the assembled mount as a check.

**22 Oct, source stability on cable (phone-powered HackRF).** Phone (adb over Wi-Fi) → HackRF CW 5819.4 MHz → splitter
→ plain cables → 20 dB pad at each Pluto input → RX1/RX2; `df_live.py --fc 5819.0 --tone 0.35 --search 0.2 --gain 50`,
labels `cable pad20 phone cw g* amp *` in `logs/df_live.jsonl`.
- Level (amp on, Pluto gain 50, with pads): app gain 20 → −39.9 dBFS, 30 → −31.0, 40 → −21.9, 47 → −15.6 (slight
  compression at the top). Without pads gain 20 read −19.8, so the field setting (47 + amp) would clip at gain 50:
  use pads for cable tests. SNR ~37–42 dB; the noise floor rises with HackRF gain (its own broadband noise).
- 27 min at the field setting (47 + amp), 2 900 updates, no dropouts, no lost tone. Source level (P1+P2)/2:
  −15.2…−17.5 dBFS; ~1 dB fall in the first 3 min, slow sag to minute 15, 0.5–0.8 dB recovery. Within 1 min the
  5–95 % spread is 0.36 dB (median), within 10 min 1.0 dB (worst 1.8). ~2 % of updates dip 0.5–1.5 dB for a moment.
- ΔdB = P1 − P2 holds 0.690 ± 0.003 dB (phase 162.7 ± 0.03°) while the source drifts: source wobble cancels in the
  ratio. The phone-powered HackRF is good enough for ΔdB calibration and for the reference-antenna pattern method;
  absolute single-channel readings drift ~1–2 dB over a sweep.
- Tone: 385.7–400.4 kHz (adjacent 4.9 kHz bins, ±1 ppm) while streaming; it jumped ~49 kHz (8 ppm) between HackRF
  restarts (341.8 → 390.6 kHz). Keep `--search 0.2`.
- **Pluto warm-up:** after a fresh boot ΔdB crept 0.81 → 1.05 dB for 8 min, then at 15:05:28 stepped back to 0.69 in one
  update (P1 −0.4 dB, P2 and phase unchanged) and stayed. RX1-side, not the source. ~0.35 dB ≈ 2° of bearing:
  let the Pluto run ≥ 10 min after boot before calibrating (to confirm on a second boot).
  **Second boot (15:30–15:47, label `... boot2 warmup`): not reproduced.** ΔdB 0.615–0.619 from 30 s after boot for
  16 min, phase 162.28–162.31°; source level flat within ~0.2 dB (HackRF already warm). Settled ΔdB differs per boot
  (0.69 vs 0.62). `logs/pluto_health_boot2.csv` (every 3 s, from uptime 177 s: time, uptime, AD9361 temp m°C, XADC temp
  raw (°C = (raw − 2219)·0.123), vccint/vccaux/vccpint/vccoddr raw, RSSI RX1/RX2, gains, regs 0x170–0x178):
  AD9361 35.1 → 37.7 °C, Zynq 52–54 °C, RSSI and gains constant; quad-tracking regs 0x170–0x173 dither by 1 LSB all the
  time with no effect on ΔdB, 0x174–0x178 never changed. Boot 1's creep began when the HackRF went to gain 47, together
  with the HackRF's own warm-up; the cause is still open (it was a pure RX1 gain change, phase unchanged).
  Neither boot was cold (boot 1 came ~1 min after a USB drop, boot 2 ~6 min after a 30-min run).
  HackRF gain staircase with the Pluto warm (15:5x, labels `... stair3 ...`, 55 updates each): gain 20/30/40/47/20 →
  ΔdB 0.632/0.629/0.624/0.626/0.628 (each within ±0.03), phase 162.3–162.5°; level linear (−41.0/−31.7/−22.4/−16.4).
  ΔdB does not depend on the source level; boot 1's 0.79 at gain 47 was the start of the creep, not a level effect.
  Cold start: see the next item.
- **Cold-start test (17:14–17:39, 22 Oct): creep reproduced, caused by the AD9361 quadrature tracking.** Pluto off
  ~30 min, booted at AD9361 21.9 °C; logger + df_live started 20 s after boot, HackRF g47+amp at 17:14:23
  (label `... cold`, 2600 updates, `logs/pluto_health_cold.csv`, 437 samples). ΔdB per minute:
  0.62 at start → **falls to 0.36** (17:15–17:18) → steps back to 0.620 at 17:18:03 → flat 0.625 → **rises to 0.77**
  (17:21–17:25) → steps back to 0.631 at 17:25:03 → flat, 0.632 → 0.641 over the last 14 min (5–95 % ±0.003).
  Phase: unchanged in the first excursion, −1.5° (162.4 → 160.9) in the second.
  The registers explain it exactly: in excursion 1, **0x172/0x173** ramp (0x173 0x11 → 0x57, 0x172 0xC2 → 0x98)
  while 0x170/0x171 stay; in excursion 2, **0x170/0x171** ramp (0x171 0x05 → 0x29, 0x170 0xD5 → wraps → 0x1D) while
  0x172/0x173 stay. Each pair snaps back to its starting value in the same 3-s sample as the ΔdB step. Outside the
  excursions they dither by 1 LSB. 0x174–0x178, RSSI, gains, rails: no change at the steps. Temperature is not the
  trigger: AD9361 22 → 35 °C, Zynq 38 → 52 °C, rising smoothly through and after the excursions (steps at 24.6 and
  28.9 °C). So the quad-tracking loop (enabled, calib_mode auto) walks away on the CW tone while the chip heats, then
  something resets it; after ~11 min it stayed put. Boot 1's RX1-only creep and step fit the same picture; warm
  boot 2 had none. Least-squares fit of ΔdB (±3 updates around each 3-s health sample) on the four registers:
  **ΔdB ≈ 0.630 + 0.0036·Δ(0x171) − 0.0042·Δ(0x173)** (LSB from the settled 0x05 / 0x11; phase regs 0x170/0x172
  ≤ 0.0003 dB/LSB), residual 0.005 dB rms vs 0.074 dB raw. So the gain-correction registers explain the whole creep,
  and the signs agree with the datasheet map: 0x170/0x171 = RX1 phase/gain, 0x172/0x173 = RX2 phase/gain. The
  hardware itself didn't change (ΔdB returns when the registers do): the tracking's walk is spurious.
  Size: up to 0.27 dB ≈ 1.6° of bearing, only in the first ~11 min after a cold boot. Settled ΔdB this boot 0.63–0.64
  (boot 1 0.69, boot 2 0.62). The −1.8 dB update at 17:14:24 is the HackRF starting (no signal), not the Pluto.
  Options, simplest first: (a) let the Pluto run ≥ 12 min with the tone on before calibrating; (b) freeze the
  tracking after warm-up (`in_voltage_quadrature_tracking_en` = 0) and check ΔdB stays flat on a cold boot;
  (c) log 0x171/0x173 with every reading and correct ΔdB by the fit above, or reject readings while they ramp. Untested: whether (b) holds over a
  field session; whether the Mavic's wideband signal makes the tracking behave differently; Pluto gains ≠ 50.
  Unattended repeat: `bench/cold_cycle.sh <name> [qtrack 1|0]` (no unplugging: the laptop can't cut USB power without root,
  so it sleeps the AD9361 via ENSM until it stops cooling, reboots the Pluto and runs the same test; the Zynq stays on).
  The AD9361 temp sensor freezes in ENSM sleep; 2 s in alert reads it (36.8 → 30.7 °C after 2 min asleep).
  Caveat: the Zynq stays at ~53 °C (XADC) with the AD9361 asleep, so the board stays hot (the case feels ≥ 50 °C);
  this only cools the AD9361's own heat, not a real cold start. AD9361 °C readings are uncalibrated (no per-device
  offset in the driver): use them as relative only. Its 21.9 °C at the 17:14 boot, after 30 min unplugged, is the only
  absolute check (≈ room temperature).
- **`sleepcold1` (18:08–18:33, hot board: Zynq 51–56 °C, AD9361 asleep 10 min, then reboot, tracking on,
  HackRF started 5 s after the Pluto was up): walk reproduced, same order as the unplugged cold boot.** RX2 first
  (0x173 0x17 → 0x5B, ΔdB 0.62 → 0.33) snapped back at 44 s uptime; then RX1 (0x171 0x06 → 0x58, ΔdB 0.63 → 0.96)
  snapped back at 18:13 (5 min after boot); then flat 0.625–0.632 for 20 min, regs ±1 LSB. The fit from the cold run
  predicts ΔdB within 0.02–0.03 dB (slightly low at large Δ: the gain coefficient is closer to 0.004 dB/LSB).
  So **a cold board is not needed: it happens after a reboot.** The AD9361 sensor read 29.8 °C in sleep (alert reads)
  and 36.0 °C 9 s after the reboot: those mode-switch reads are not trustworthy.
  Hypothesis: the walk starts when the tone appears after the tracking has settled on no signal. Boots 1, cold and
  sleepcold1 all had the HackRF started after the Pluto; warm boot 2 (no walk) probably had it already on. Test: reboot
  with the tone on.
- **`toneon` (18:38, reboot with the HackRF tone already on, logs/df_live_toneon.out, logs/pluto_health_toneon.csv):
  no walk.** ΔdB 0.62–0.63, phase 162.7–162.9°, regs 0x170–0x173 fixed (0xD5 0x06 0xC1 0x10) from 13 s to 4.5 min
  uptime (earlier walks started within seconds and RX2 snapped back at 44 s). The tone was lost at 18:42:3x (SNR
  41 → −6, HackRF/phone side), so the run is 4.5 min, not a full 12. Hypothesis confirmed: the walk is triggered by
  the tone appearing after the tracking settled on no signal (HackRF start), not by a cold Pluto.
  Size: ≤ 0.35 dB ΔdB, ≈ 0.5° of bearing at ~0.6 dB/° — small next to field-1 multipath (±9 dB). Not chased further;
  rule for calibration: Pluto and source both on ≥ 5 min (or ignore the first 5 min after the tone starts) before
  taking ΔdB. Untested: whether real Mavic bursts appearing trigger the same walk (only matters below ~1°).
- The Pluto dropped off USB twice (not even enumerated) on one laptop port, within ~1 min of capturing; on another
  port it ran 30 min without a drop. Suspect that port (power).

**23 Oct, Maple A-B-A at home** (indoors, phone HackRF CW g47+amp, each Maple alone on RX1 via the same cable, same
spot and orientation, RX2 open, Pluto gain 50, labels `home ABA: ...` in logs/df_live.jsonl, 40 updates each):
A −19.53 dBFS (SNR 38), B −21.58, A again −19.50 → **B is 2.05 dB below A**, A repeats within 0.03 dB. Noise floor
(HackRF broadband) drops 2.3 dB with B too, so B really receives less here. Open RX2 sits ~40 dB below A (pickup low).
One spot, one frequency, indoors: could be the unit, its RP-SMA adapter, or a fade. A constant offset is harmless for
DF (the curve absorbs it); a loose joint is not.
Wiggle test (`home ABA: B wiggle`): B untouched −19.8 for 22 s, then the user wiggled it → step to −21.3 (noise +1.5 dB)
and ±0.3 while wiggling; left alone afterwards (`B after wiggle still`) −19.87 ±0.06. So **A and B agree within ~0.4 dB:
pass**; the 2 dB was B's placement. Indoors a small change in pointing/position moves the level 1.5–2 dB.
Polarisation (`home pol: B rotated 90`): B turned 90° about its axis −44.73 dBFS vs −19.87 → **−24.9 dB cross-pol**;
the original orientation matches the HackRF antenna. Noise floor fell 8.5 dB too (it is mostly HackRF broadband
noise through the antenna). Mount both Maples in the original orientation, marked; keep the source antenna as it was.
**23 Oct 19:50, Maples on the stand, indoors** (manual turntable, ±20° squint, Pluto on the table, gain 50). Cabling
was B (right) → RX1, A (left) → RX2, i.e. opposite to the convention. ΔdB (= P1 − P2 as wired): 0° +2.27, source +30°
(table 30° left) +18.4, source −30° −21.7 (weak channel jumpy, −45…−59 dBFS). Sign consistent with the swapped cabling;
~0.67 dB/° over ±30° (paper 0.6). Swap the cables to RX1 = left before any sweep.


**23 Oct 20:32, first frequency-averaged sweep, indoors** (`pattern_sweep.py --freqs 5730:5870:20 --tone 0.4 --ms 10
--gain 50 --n 2`, cal/df_pattern_20261023_2032.json; setup slightly changed after the Pluto dropped off USB; B → RX1).
~7 s per angle; passes within an angle agree to ≤ 0.12 dB. ΔdB: 0° −2.21 / −1.10 / −1.46 (repeat spread 1.1 dB ≈ 1° of
table setting at this slope), +10 +9.0, +20 +16.3, +30 +16.0, +40 +12.3, −10 −13.1, −20 −23.9, −30 −17.3, −40 −10.8.
Monotonic only ±20°; slope ~1.1 dB/° near 0 (paper 0.6), sides asymmetric (+18 vs −22 dB from 0 at ±20°). ΔdB range
over the 8 freqs 4–8 dB per angle (one null at −20°: −43.6), so single-frequency indoor readings would be off by
several dB. Beyond ±20° ΔdB folds back: the weak antenna stops falling (weak channel stays ~25 dB SNR, likely the
indoor reflection floor). Not yet known whether the curve is the antennas or the room.

**23 Oct, dense sweep at 0° for the delay profile** (`--freqs 5650:5900:5`, 51 freqs, label `dense 0deg multipath`,
analysis experiments/delay_profile.py: power ripple per channel → extra path lengths, resolution ~1.2 m). Power ripple
7.8 / 5.3 dB p-p (RX1/RX2), freq-averaged ΔdB −0.7. Dominant reflection **~4.1 m extra path, −19 dB in both channels
= the wall 2 m behind the HackRF** (user confirmed). Weaker at ~6 m (−23/−26) and ~8.5 m (RX2 −29). The back wall's
image source sits on the same bearing as the source, so it mainly modulates the level and should cancel in ΔdB; the
RX2/RX1 ratio's strongest components are at ~5–6 m (−15…−17 dB): the reflections that move ΔdB are probably others
(side). Not yet tested which reflection makes the ±30–40° fold.

**23 Oct, reflection checks at 0° in other setups** (dense 5650–5900/5, experiments/delay_profile.py). The "wall" 2 m
behind the HackRF was the entrance door (cannot stay open). Door ajar (`dense 0deg door ajar`): ΔdB range over freqs
5.9 → 3.6 dB, channel-differing part −15 → −20 dB. Setup 3 (stand + Pluto moved, `dense 0deg setup 3`): worse, RX2
null −55 dBFS at 5750 (28 dB deep) and −39.5 at 5830, ΔdB −3.7…+22.8 over freqs, reflection ~3.5 m extra from the
right (ratio −9 dB); freq-averaged ΔdB still sane (−1.67): nulls carry no power. Setup 4 (stand moved again,
`dense 0deg setup 4`): no nulls (min 4.4 / 2.4 dB under median), ripple 7.9 / 5.1 dB, ΔdB range 6.6 dB, ratio worst
−14 dB at ~5.2 m, ΔdB +0.27 — about as good as setup 1.

**23 Oct 21:15, sweep 2 in setup 4** (cal/df_pattern_20261023_2115.json, freq-averaged 8 × 5730–5870, B → RX1).
0° −0.84 / −0.51 / −0.08 / −0.17 (0.76 dB spread, creeping up over ~15 min). Monotonic −20…+25°: −20 −17.95,
−15 −15.55, −10 −10.91, −5 −5.72, 0 −0.40, +5 +4.48, +10 +9.36, +15 +13.37, +20 +16.19, +25 +18.34; then folds back
(+30 +16.7, +40 +9.5, +50 +4.8; −25 −16.1, −30 −13.8, −40 −10.1, −50 −3.4). Linear over ±15° at **~1.0 dB/°**.
Against sweep 1 (other spot, 0° offset removed): ±10° and +20° within 1.3 dB, −20° 4.8 dB off (sweep 1's −20 had a
deep null) → the centre is the antennas, the edges carry room. The fold sits at ±20–25° in both rooms with the weak
channel only ~13–18 dB down → most likely the Maples' pattern floor at ~45° off boresight, not the room; expect it
outdoors too. Beyond ~±25° ΔdB is ambiguous (+40 ≈ +10); only the side is known.

**23 Oct 21:31, validation sweep 3 in setup 4** (cal/df_pattern_20261023_2131.json, angles ±2.5/7.5/12.5/17.5 not
in the calibration; experiments/validate_amp_phase.py against sweep 2). Amplitude (freq-averaged) errors −1.6…+1.0°,
**rms 0.58° within ±15°**; phase curve (sweep 2, ±15°, −6.0° phase per degree) rms 0.66°, no answer at +17.5. Single
frequency against the averaged curves: amp 2.3°, phase 2.4° rms. Errors of both share sign (+0.3…+1.0 on most
points; 0° now reads +0.3°) → mostly table setting (1° marks) and the 0° creep, i.e. at the reference's limit. Phase
gives no gain indoors; kept logged, not used.

**24 Oct, cables swapped at the Pluto** (antennas untouched on the stand): now **A (left) → RX1, B (right) → RX2**,
the standard convention; `--rx1-right` is no longer needed. Curves recorded before this (2032/2115/2131) are B → RX1.
Mirrored curve cal/df_pattern_20261023_2115_mirrored.json: ΔdB = −old + offset, where offset (twice the Pluto
channel offset) is unknown until a freq-averaged 0° reading after the swap (provisional 0).

**24 Oct, phone sweep without adb (for the field).** The app's "Frequency sweep" (or `--es sweep 5730:5870:20 --ei
dwell 500`) steps the CW through the list on its own clock; `df_live.py` / `pattern_sweep.py --phone-sweep --dwell 0.5`
follow it: tune the Pluto, capture until a capture holds the tone in both halves. Bench (setup changed, ~3 m): Pluto
parked at one frequency saw the tone 40 dB for 0.5 s every 4.0 s and nothing in the other 7 slots (no aliasing of the
20 MHz neighbours); follow mode 8/8 frequencies every pass, 4 s per update, ΔdB −2.32 ± 0.06; adb-driven mode right
after −2.15 ± 0.04 (0.17 dB ≈ 0.2°, within the tone-onset drift after the app restart). Pluto capture ~120 ms, so
the dwell can go down to ~0.3 s if updates need to be faster.

## Next session (decided 17–19 Oct, after field 1)

**Antennas.** The Cyclops pair is retired (one had a loose ground). Bought: 2× Maple Wireless 14 dBi (40° H / 38° V,
linear, 4.7–5.9 GHz, RP-SMA with an SMA adapter, 68×60×25 mm). With a 40° beam the squint becomes about **±20°**
(paper slope ~0.6 dB/°, usable range ~±25–30°); the measured patterns decide. The Maple 17 dBi (16°/38°, 136×68 mm)
was rejected: aperture limit ~16.4 dBi, a 2–4 element row with sidelobes only ~13 dB down at ±25–35°, and ±10–15° of
coverage.

**What a patch should show.** Small FPV patches: 10–15 dB front-to-back (larger ground plate: 15–25). Pass ≥ 10 dB;
< 8 dB means a fault (connector/ground) or a reflector in front. "Still visible in SDR++ from behind" is normal —
judge in dB. A two-patch pair cannot tell front from back.

**Optional ground-plate extension.** Copper-clad board ~120×120 mm (≥ 26 mm beyond the patch on every side), flat
against the patch ground and bonded to the connector body — not spaced (a gap forms a resonant cavity). Expect
front-to-back up to ≳ 20 dB, front only +0.5–1 dB, and it hides the Pluto/cables behind it. Measure bare first, then
with the plate. Watch the two plates shadowing each other at the squint.

**Pattern method (reference antenna).** Patch A on RX2, fixed, aimed at the source, as the power reference; patch B on
RX1 on the turntable, its face on the rotation axis. RX1 − RX2 = B's pattern, source power drift cancels.
`pattern_sweep.py` records it as is: 10° steps −180…+170, then 0° again; then swap the roles. Then a script to plot
both patterns (main beam, sidelobes, front-to-back) and predict the bearing curve for a squint of ±20/30/40°, to be
checked with one sweep of the assembled mount.

**Before leaving.**
1. New antennas at home: each alone on RX1, same place and orientation, A-B-A; they should agree within ~1 dB.
2. Source power: on cable the phone-powered HackRF was fine (22 Oct, Results: no dropouts in 27 min, ΔdB flat to
   0.003 dB, level drift ~1–2 dB). A power-bank run (powered OTG Y-cable) is optional, only to see whether it also
   removes the ~1 dB drift. The 405 ↔ 347 kHz hop is a HackRF restart effect.
3. Pack both 20 dB attenuators; the pickup check comes first in the field.
4. Site: car and buildings ≥ 50 m away and not on the measuring line; nobody within a few metres (30 m once the
   turntable runs by itself). 5 m source distance is enough for these patches and gives ~6 dB more SNR than 10 m.

**Angle convention.** The user naturally types mount turns (left = negative), the opposite of the software's source
angle. With the turntable the angle comes from the sensor, so fix the convention once in `turntable.py`.

**Open questions from field 1.** Which patch had the loose ground, and since when (decides which data to drop)?
What was the interference seen in SDR++ (frequency, width, bursty?) — it did not reach the tone bins (coherence 0.99–1.00).

**24 Oct field 2 (5 m, gain 60, phone sweep).** Calibration cal/df_pattern_20261024_1406.json; stand base moved in a
20-min break (pre-break 0…+40 points off by 1–2.7 dB) → cal/df_pattern_20261024_1406_post.json (14:30–14:42 points
only), monotonic −25…+20°, ~0.9 dB/°. Base fixed, then validation (cal/df_pattern_20261024_1446.json, ±2.5/7.5/12.5/17.5):
rms 0.57°, max 0.81°, 0° stable (−1.81/−1.81/−1.71 dB); 0.47° mean offset (base refit), rms 0.32° without it. GPS walk
1 along 0°: stand 0° = azimuth ~286.5° (fixes 45–77 m out, 285.7–287.4°; table 49.339826, 28.403242). Both GPS walks
lost on the Pluto side: rotating the phone rebuilt the activity → sweep off, TX restarted at fixed 5819.5. Fixed with
android:configChanges (rotation test on the phone: no restart). GPS near the stand is off by 4–5 m: only far points count.
Phone logs in experiments/field2_2026-10-24/phone/.

**24 Oct 15:50–16:02, range walk, fixed frequency** (phone CW 5819.5 g47+amp, Pluto gain 60, `--ms 20`, Maples, label
"field 2, range walk fixed", GPS experiments/field2_2026-10-24/phone/20261024_154955). Out along 0° to 158 m and back.
SNR follows free space from 35.5 dB at 5 m within ~1–2 dB (24.7 at 20–30 m, 16.8 at 40–50, 13.0 at 70–80, 9.7 at
90–100). "Weak" (weaker channel < 6 dB): ≤ 12 % up to 70 m, 22–59 % at 70–100 m, ≥ 80 % beyond 100 m; > 110 m nothing
(SNR 4–7 = noise-peak bias of the tone search). → with this source: reliable ≤ 70 m, marginal 70–100 m; every +6 dB
doubles it. Readings on the line at 43–107 m: median −0.6…−4.6° vs GPS +1…+4° → ~−4° offset, same as the source-position
check after the 15:22 Pluto bump (table turned ~3–4°). `--nfft` 4× finer gave no SNR gain: the phone/HackRF tone is
spread over ±10–20 kHz (option removed). 40 ms captures take 0.44 s, too slow for 0.5 s dwell; 20 ms = 0.23 s fits.
Pluto dropped off USB every time the phone was plugged into the laptop (bus 3, both ports).

## Next: coverage beyond ±25° (decided 31 Oct)

Two paths in parallel, choice later from field results: **A** switched Maple panels 40° apart (5 panels ≈ 165°,
RX1 via SP3T, RX2 via SPDT) and **B** motor-turned stand, scan then track (existing pair + turntable parts). Level +
phase of the current pair alone can't cover 180° (checked on the 24 Oct calibration). Details: `docs/plans/coverage_180.md`.
