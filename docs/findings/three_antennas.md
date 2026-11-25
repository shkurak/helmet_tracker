# Three antennas on RX1 through two RF switches (from 25 November 2026)

RX2 has been dead since 22 Nov (−23 dB, damage inside the Pluto), so all antennas share RX1 through HMC849A SPDT
switches:

- **Switch 1:** CTRL on Pi GPIO17 (pin 11), RFC to Pluto RX1. One port goes to the elevation antenna (mounted 20° up),
  the other to switch 2's RFC.
- **Switch 2:** CTRL on Pi GPIO24 (pin 18). Its ports carry the azimuth pair.
- **Both switches:** VCC from the Pi's 3V3, EN to GND.

It is not known which CTRL level of each switch selects which port: the board labels were swapped on 22 Nov.

**Tool:** `bench/switch_states.py` (on the Pi as `~/mavic_finder/switch_states.py`) sets the four combinations
s1 s2 = 00, 01, 10, 11 and measures the tone on RX1 at each. At the switch-1 level that selects the elevation antenna,
switch 2 makes no difference, so that pair reads the same antenna.

## 1. Signal check, 25 Nov 14:35

**Setup:** helmet on the bench. HackRF tone at 5820 MHz (tx gain 45, amp off) from the laptop; distance not noted.
Pluto at fc 5819.5, gain 56. Pi at 10.225.187.159 (`helmet.local`), on the same network as the laptop.

**Log:** `logs/switch_states_20261125_*.jsonl` on the Pi, label "25 Nov first check, 3 antennas".

| s1 s2 | level (dBFS, median of 5) | SNR (dB) |
|---|---|---|
| 00 | −43.8 | 25.2 |
| 01 | −44.4 | 24.5 |
| 10 | −46.4 | 22.6 |
| 11 | −44.3 | 24.5 |

- **All four combinations have a signal, 22–27 dB SNR.** This alone does not prove the antennas work: on 22 Nov the
  switch board picked up 10–20 dB SNR with no antennas on. The unscrew test is next.
- **s1 = 0 pair:** 00 − 01 = +0.3…+1.4 dB in every round (median +0.5). That looks like the same antenna, so
  **s1 = 0 is probably the elevation antenna** (`--el-ctrl 0`).
  - The difference keeps the same sign every round. A small leak from the switch-2 path through switch 1's isolation
    could explain it.
- **s1 = 1 pair:** 10 − 11 ran from −5.7 to +3.6 dB (median −2.1), so those are two different antennas: the
  azimuth pair.
- **Levels moved 2–7 dB from round to round** (e.g. 11: −42.0 → −49.5). Probably something moving near the
  antennas; not checked.

## 2. Unscrew test: elevation antenna off, 25 Nov 14:42

Same setup; the HackRF is **1 m** from the helmet (the user's figure; it applies to run 1 as well). Label
"elevation antenna unscrewed, 1 m".

| s1 s2 | level (dBFS) | SNR (dB) | change from run 1 |
|---|---|---|---|
| 00 | −63.1 | 6.2 | **−19.3** |
| 01 | −62.9 | 6.4 | **−18.5** |
| 10 | −50.3 | 18.8 | −3.9 |
| 11 | −45.1 | 23.8 | −0.8 |

- **Switch 1 = 0 is the elevation antenna (confirmed): `--el-ctrl 0`.** Both of its combinations dropped about
  19 dB, while switch 1 = 1 (the azimuth pair) stayed within 4 dB.
- **Leak on the elevation path, with its antenna off: about 6 dB SNR, 19 dB below the antenna.** This passes the
  ≥ 15 dB rule; on 22 Nov the gap was 10–18 dB.
- **The azimuth pair differs by 10 − 11 = −5.3 dB.** Readings were steady this time (spread ≤ 1.1 dB), so the 2–7 dB
  drift in run 1 was probably handling.
- Combination 10 also dropped 3.9 dB. Possibly the helmet moved during the unscrewing, or the elevation antenna had
  been changing the pattern of its neighbour. Not checked.

## 3. On the calibration table, upside down, 25 Nov ~16:10

The helmet sits **upside down** on the table (helmet IMU roll ≈ 181°). The HackRF is straight ahead at table pan 0,
**1 m** away, tone 5820 MHz, tx gain 45, amp off (laptop). Pluto fc 5819.5, gain 56. Table tilt servo t −3
(platform about −11°), pan 0. Label "25 Nov table, upside down, pan 0, 1 m", 3 rounds.

| s1 s2 | level (dBFS) | SNR (dB) |
|---|---|---|
| 00 | −50.2 | 18.7 |
| 01 | −50.8 | 18.2 |
| 10 | −42.1 | 26.7 |
| 11 | −39.4 | 28.9 |

- Every antenna well above noise. s1 = 0 pair agrees (+0.43 dB), s1 = 1 pair differs (−2.6 dB), as before.
- The elevation antenna reads ~9 dB below the pair here: upside down it points 20° below the helmet's forward.

**Upside down = mirrored.** On the table the helmet's left is the world's right, and its "up" is world down. The cal
gets `--upside-down` (new in head_app, 25 Nov): the grid file records `upside_down: true`; `grid_row` then takes the
source angle as pan − src_az instead of src_az − pan; `load_curves` keys each row by −tilt (table nose up = the
source appears above the helmet's forward); the elevation curve takes pitch − source elevation instead of
source elevation − pitch. Raw points stay as measured.

**Cal run:** `head_app.py cal --no-imu --switch-rx1 17 --switch-az 24 --el-ctrl 0 --fc 5819.5 --tone 0.5 --gain 56
--tilt-lo -15 --tilt-hi 15 --tilt-step 5 --src-dist 1 --upside-down --c3-host 10.225.187.128 --osd ""`, output in
`logs/cal_20261125_3ant.out` on the Pi. With --no-imu the tilt rows are servo commands t = 0.85 × row; with the
helmet on, platform ≈ −3.1 + 1.44 t (today's IMU test), so rows −15…+15 are platform ≈ −21.5…+15.3°, row 0 ≈ −3°.

**Run 1 stopped at 16:05, 71 of 427 points** ("no C3 state for 2.7 s"). The table's C3 **rebooted**: its frames froze
at uptime 945 s at 16:04:58, and at 16:06:37 it reported 98 s of uptime (boot ≈ 16:04:59). After the reboot the servos
were off and the platform dropped to its lower stop (pitch −24). Cause not proven; most likely a supply dip, since the
tilt servo was holding the helmet at the bottom stop while the pan moved (one unexplained C3 drop on 24 Nov too).
- The tilt rows went much lower than planned: row −15 (t −12.8) read −26.5°, row −10 (t −8.5) −24° (planned −21.5 and
  −15.3). Coming up from below, the linkage play (~7–9° under the helmet) keeps the platform near the bottom stop.
- No grid was saved (the cal only writes files at the end); the 71 points are in `logs/head_cal_20261125_1602.jsonl`
  on the Pi.

**Run 2, 16:1x:** rows −5…+15 (5 rows × 61 pans = 305 points, ~15 min), same options otherwise; output
`logs/cal_20261125_3ant_run2.out` on the Pi. Before it: with the servos off after the reboot the platform had sagged
to −38°. Tilt ramped up gently (t −20 → 0, 1° per 0.15 s): t 0 read −7.4° from below (−3.1° from above earlier: play).

### Run 2 result (16:10–16:23, 305/305 points, no C3 reboot)

Files: `cal/head_grid_20261125_1623.json` (upside_down true), `cal/head_curve_20261125_1623.json` (row 0),
`cal/head_el_20261125_1623.json`; logs `logs/cal_20261125_3ant_run2.out`, `logs/head_cal_20261125_1610.jsonl`.
IMU shake per point 0.002–0.004° yaw. Peak SNR 30–32 dB.

Azimuth pair per row (angle = source from boresight, mirrored for upside down; dDB = az0 − az1, 3-point smoothed):

| row | table pitch | source vs helmet front | monotonic | dDB at −10 / 0 / +10 | dDB = 0 at |
|---|---|---|---|---|---|
| −5 | −13.6 | 14° below | −26…+14 | +11.5 / −1.9 / −9.6 | −1.9° |
| 0 | −10.1 | 10° below | −14…+14 | +10.9 / −2.1 / −14.8 | −2.5° |
| +5 | −4.2 | 4° below | −20…+14 | +6.8 / −2.1 / −13.6 | −2.7° |
| +10 | +3.1 | 3° above | −22…0 | +0.5 / −2.9 / −7.3 | −8.8° |
| +15 | +8.9 | 9° above | −22…+18 | +2.0 / −2.1 / −7.9 | −6.7° |

- Source at or below the helmet front: steep, clean curve, ~1.2 dB/°, zero 2–3° off boresight.
- Source above the front (rows +10, +15): the negative side goes flat (dDB +0.5…+2 at −10) and the zero moves to
  −7…−9°. Not known whether that is the antennas or the table/bench (the antennas are under the upside-down helmet,
  near the table; whiteboard nearby; source only 1 m away).
- **The saved curve is row 0 = source 10° below the front**, because cal picks rows by servo command. With the
  helmet's weight and the play, row 0 is −10° and level is between rows +5 and +10. `load_curves` also keys rows by
  command. To fix: key the rows by the measured table pitch (not done yet).

Elevation (dEl = elevation antenna − pair mean, within ±10° of the source): source −14° → −9.9 dB, −10 → −6.5,
−4 → −6.6, +3 → −1.1, +9 → +1.9. dEl rises as the source goes up the helmet, as it should for an antenna tilted 20°
up, so the upside-down flip has the right sign for elevation. Monotonic only −4…+9°.

Not checked yet: the left/right sign of the azimuth flip (needs the helmet upright, source to one side, fixed mode).

### Rows keyed by measured pitch (25 Nov, 16:29)

head_app change: `row_keys()` keys each cal row by the **median measured table pitch** of the row (grids written from
now on carry `row_by: "pitch"` and `row_keys`; older grids keep the command keys, checked: identical curves for the
15–22 Nov grids). Upside down the key is 2·src_elev − pitch. `save_cal` takes the **usable** row (monotonic over
at least −10…+10) whose key is nearest the source elevation. New `cal --regrid GRID` rebuilds the curve files from a
saved grid without hardware.

Today's grid rebuilt: `cal/head_{grid,curve,el}_20261125_1629.json` (also on the Pi; the 1623 files stay).
- Row keys (command → boresight): −5 → +13.6, 0 → +10.1, +5 → +4.2, +10 → −3.1, +15 → −8.9.
- Saved curve: **row +5 (boresight +4.2°, source 4° below the front)**, monotonic −20…+14°, dDB −20.1…+14.0. Row +10
  (−3.1°) is nearer level but covers only −22…0, so it is skipped.
- `load_curves` gives keys −9, +4, +10, +14; fixed mode at `--fix-tilt 0` uses +4.
- Elevation curve unchanged (it already used the measured pitch).

## 4. Tracking test on the table, 25 Nov 16:34

The user carried the HackRF (tone 5820, tx 45, ~1 m) around the table; `bench/table_track.py` turned the table to
face it. Curve: grid `cal/head_grid_20261125_1629.json`, row 0 (pitch −10.1; table at −7.9…−8.0), table frame
(x = pan − src_az, not mirrored: the helmet sat upside down as in the cal). Per update: az0, az1, el captures, then
`g` to pan − step_gain × offset; ±3° dead band; beyond the curve a 20° step towards the edge's side.
Logs `logs/table_track_20261125.out`, `logs/table_track_20261125_163456.jsonl` (also on the Pi).

- **First try, full steps: oscillated ±6°** (pan 0 → −5.2 → +1.0 → −5.8 → …). Near boresight dDB changed ~10 dB per
  5° (~2 dB/°) against ~1.2 dB/° in the cal row, so each step overshot. `--step-gain 0.5` (move half the estimate):
  settled in 2 steps.
- **Run (431 s, 412 updates, 56 moves, 1 weak):** followed the HackRF left to pan −80.6 (t 42–107 s, ~1.2°/s), then
  right to +14.3 (t 118–160 s, ~2°/s), then held there while it stood still. User: "it worked".
- **Hold, t 160–410 s:** 264 updates, 1 move. Source estimate +15.06° mean, **sd 0.71°** (11.5…16.9).
- Updates every 0.94 s (1.7 s with a move). Moves 3.6° median, 10° max (half of the 20° beyond-curve step).
- Elevation during the hold: dEl −5.1 at table pitch −7.7.
- Ground truth of the HackRF positions was not measured, so this shows tracking and steadiness, not absolute accuracy.

## 5. Worn helmet: left / right checked, 25 Nov 17:36

The helmet could not stand upright on the table (centre of mass too high), so the user wore it and turned their
head with the HackRF (tone 5820) in front. Fixed mode with the upside-down cal mirrored (`--fix-tilt 0` → row +5,
key +4.2), `--fast-cap --brg-avg 3`, started from the web page (`head_web.py`, "Fixed: left/right").
Log `logs/head_fixed_20261125_1736.jsonl` (104 s, 261 updates, 0.40 s each, no WEAK).

- **User: "left was left and right was right."** The mirror (`--upside-down` grid → worn helmet) has the right sign.
- Steady plateaus while the head was held: 25 RIGHT or more (dDB +16), 25 LEFT or more (dDB −20), 9 RIGHT
  (+6), AHEAD (dDB ≈ −2). The extremes reach the cal's dDB range (−20…+14), so no stale samples from the other
  antenna dilute the fast captures.
- Elevation not usable yet: el_deg jumps between −4 and +9 (both ends of its curve).
- User: still slow (~5 s before fast capture and the 3-reading median; still slow after). Budget then: ~0.5 s
  from a head turn to the next printed reading, +0.4 s median of 3, +0–1 s page poll.

## 6. Fast and unsmoothed, worn, 25 Nov 20:05: the left side folds back

Pi dropped off Wi-Fi ~17:42 (cause unknown, the journal was volatile; persistent now via
`/etc/systemd/journald.conf.d/90-persistent.conf`). Back at 20:02. Page now runs `--fast-cap --brg-avg 1 --el-every 2`:
0.40 s with the elevation antenna, 0.27 s without, 0.33 s mean. Log `logs/head_fixed_20261125_2005.jsonl`
(86 s, 257 updates, no WEAK). User: "worked good and fast", but a source more than ~10° left sometimes showed RIGHT.

Not only the room: the cal row itself (row +5, helmet frame, + = left) folds back on the left. az0 (the antenna
that is stronger for a source on the right) has a deep null at +14° (SNR 27 → 5) and recovers beyond (18–25):

| source left | dDB (cal) | read as |
|---|---|---|
| +10 | −13.6 | 10 LEFT |
| +14 | −20.1 | 14 LEFT or more |
| +22 | −7.7 | ~7 LEFT |
| +34…+38 | −2 | AHEAD |
| +56…+60 | +9…+15 | RIGHT |

The right side does not fold: −10…−45° all read dDB +11…+14 (right side, saturated). The elevation antenna level
does not separate the two (21.6 at both +8 and +26). In the worn log LEFT never passed ~+10 (one +25 spike), RIGHT
reached the edge often. Open: check the null worn (slow turn, watch az0), and what blocks az0 ~14° left of the front.
