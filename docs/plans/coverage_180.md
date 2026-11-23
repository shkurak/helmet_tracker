# Wider bearing coverage: 180° and beyond

Written 31 October 2026, after field test 2 (`docs/field_tests/2026-10-24_field2.md`). Two paths are developed in parallel; the
choice between them comes later, from field results.

## Starting point

- One pair of Maple 14 dBi panels (beam ~40° H), squint ±20°, Pluto RX1 = A (left), RX2 = B (right).
- Clean reading only between −25° and +20° (~0.9 dB/° in the middle); rms 0.57° in validation.
- Beyond ±25° the curve folds back: +40° reads like ~+10°, and **±60° reads close to 0 dB, like straight ahead**.
- Range with the phone + HackRF: reliable ≤ 70 m. The Mavic is likely 20–28 dB stronger (estimate, not measured).

Why not just squint wider: the middle gap opens up and the slope drops; one pair can't cover much more than its
beam width.

**Checked on paper: can level + phase from the current pair cover more?** The Pluto logs the RX1−RX2 phase (repeats
to 1–2° at the same angle). Matching (ΔdB, phase) against the 24 Oct calibration, scored with 1 dB = 10° of phase,
still leaves angles that look alike: 0° vs +70° (2.3), +15° vs +30° (1.5), +40° vs +90° (1.8), while repeat noise at
one angle is up to 1.3. Not usable for 180°. Usable as a **fold warning** ("outside the zone, turn"), see shared work.

## Path A — switched panels, 40° apart

Electronic, no moving parts, coverage at once.

- Panels at −80, −40, 0, +40, +80° → four pairs centred −60, −20, +20, +60 → ~−82…+82° (~165°). 9 panels ≈ 360°.
- Wiring: **RX1 → 3-way switch → {−80, 0, +80}**, **RX2 → 2-way switch → {−40, +40}**. Every neighbouring pair is
  one panel on each RX, so both levels are still measured at the same moment, as now.
- Reading: the strongest panel picks the pair; that pair's own calibration curve gives the angle.
- Time: switch through all pairs within each 0.5 s frequency step (captures are 10–20 ms) → still ~4 s per update.
- Cost: 3 more Maple panels, a 5.8 GHz SP3T and SPDT (or 2× SP4T for later growth), control from the Pluto's spare
  GPO pins or the ESP32. Switch loss ~1–2 dB.
- Expected: same 0.6° accuracy and the same range in every pair's zone, minus the switch loss.

Steps:
1. Paper: switch part (5.8 GHz loss, isolation ≥ 30 dB, switching time, control voltage), how to drive it.
2. Bench: one switch on the existing pair: measure loss and isolation, check the curve is unchanged.
3. Third panel (pairs −40/0 and 0/+40) → ~85°, the switching code in `df_live.py` / `pattern_sweep.py`.
4. Full 5 panels, a calibration per pair (the turntable from path B makes this unattended), field validation.

## Path B — motor-turned stand, scan then track

Uses the existing pair and the turntable parts (NEMA17 ordered; TMC2209, MT6701, ESP32 per `docs/hardware/turntable_parts.md`).

- Search: turn in ~40° steps through ±180° (9 positions), take the reading and the total power (P1+P2) at each.
  The true direction is where total power is highest **and** ΔdB is in the clean zone; this resolves the fold.
- Track: turn toward the side the meter reports until the target is within ±20°, then read the angle from the curve
  and add the plate angle from the MT6701.
- Coverage 360°, accuracy 0.6° plus the plate-angle error, full 14 dBi gain in every direction.
- Cost: slow to find the target, ~10–40 s per scan with the phone sweep (4 s per reading); faster on the Mavic's
  continuous signal at one frequency. A fast-moving target can be lost between scans.

Steps:
1. Finish the turntable parts order, mechanics, ESP32 firmware (step/angle over USB serial or Wi-Fi on 2.4 GHz).
2. `pattern_sweep.py --turntable`: unattended calibration sweeps (useful for path A too).
3. Scan-and-track mode in the meter (`df_live.py` / `df_web.py`), plate angle + curve angle shown together.
4. Field: compare against GPS like walk 3, also with the target moving.

## Shared work (helps both)

- Fold warning from the phase: flag readings whose phase doesn't match the calibration at the amplitude angle.
- Calibration over ±90° in 5° steps to see the fold in detail.
- A test against the real Mavic, to settle the range budget (decides how much loss either path can afford).

## How to decide later

Compare in the field on the same course: time to first bearing, update rate, accuracy vs GPS, range at the edge of
the coverage, behaviour with a moving target, setup effort and cost.
