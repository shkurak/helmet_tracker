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
up, so the upside-down flip has the right sign for elevation. Monotonic only −4…+9°. (26 Nov, section 7: with the
FPV the elevation antenna is flat over this range; this slope was partly tone reflection notches.)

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

## 7. FPV calibration on the table, upside down, 26 Nov 08:35–09:55

The source is the A8 analog FPV on 5725 MHz, straight ahead, distance not measured. The helmet sits upside down on
the table, as on 25 Nov. Measurement: band SNR (`--band`, 0.3–5 MHz over 7.5–9.5 MHz), 12 ms captures as the scan
takes them, `--no-imu`.

### Setting up "center"

| Setting | Tilt pulse | Table IMU | Helmet IMU (pitch / roll) |
|---|---|---|---|
| Table level | 1775 µs | −0.1° | +3.7° / 179.5° |
| Helmet level | 1770 µs, approached from below | −1.3° | +0.06° / 179.3° |
| **Center**: 5° nose-up, aimed at the A8 | 1797 µs | +4.0…+4.1° | +5.3° / 179.2° |

- The helmet reads ~1.4° more nose-up than the table at every step.
- The same pulse drifts 2–3° over minutes (1775 µs: −0.1° → +2.5°).
- The tilt has play: 1810 → 1797 µs in 2 µs steps did not move the platform.
- The cal source elevation is the table pitch at center: `--src-dist 1 --src-dh 0.0717` = 4.1°. "Source vs helmet
  front" below = table pitch − 4.1.

### Gain, at center, before the cal (8 captures each)

| Gain | Band SNR az0 / az1 / el | Highest peak (1.00 = clips) | dDB spread |
|---|---|---|---|
| 56 | 29 / 30 / 32 | **1.00** | ±4.3 |
| 46 | 25 / 25 / 30 | **0.97** (az0) | ±3.1 |
| 42 | 23.5 / 22.3 / 28.6 | 0.09 | ±0.29 |
| **40** (used) | 21.7 / 20.6 / 26.7 | 0.07 | ±0.22 |
| 36 | 18 / 17 / 23 | 0.12 | ±0.49 |

- The A8 itself does not clip even at 56: at 40–42 the peak tracks the gain (0.07 → 0.09, i.e. ~0.45 at 56).
- The 0.97–1.00 peaks at 46/56 came from **intermittent bursts** (another transmitter, not identified): at the time,
  10 dB less gain cut the peak 20 dB.
- The same bursts are the likely reason the running scan's auto gain **hunts 46 ↔ 36 every sweep** in this room.
  It still listed the A8 every sweep. Not fixed.

### Runs

Command (on the Pi, `helmet-scan` stopped; `/tmp/cal_fpv_run*.sh`):

```
python3 -u src/head_app.py cal --no-imu --switch-rx1 17 --switch-az 24 --el-ctrl 0 --uri usb:1.2.5 --band --fc 5725 \
    --fs 20 --ms 12 --gain 40 --tilt-lo 0 --tilt-hi 25 --tilt-step 5 --pan-span 60 --pan-step 2 \
    --src-az 0 --src-dist 1 --src-dh 0.0717 --upside-down --c3-host 10.225.187.128 --osd ""
```

- **Run 1, 08:55–09:01:** stopped at point 175 of 366, during row +10 at pan +44: "no C3 state for 2.2 s".
  - The table C3 was off the network: no ping, no hello. The user replugged it.
  - Nothing was saved; the points are in `logs/head_cal_20261126_0855.jsonl` and `logs/cal_20261126_fpv.out`.
- **After the replug:** the table link ran at 6 frames/s (842 lost in 8 s), and the Pi was at −71 dBm.
  - The phone hotspot carries both links. With the phone moved next to the table: 100 frames/s, none lost, Pi −56 dBm.
- **Run 2, 09:12–09:21:** rows +10…+25, 244 points, 523 s, yaw shake 0.005–0.009°.
  - Logs: `logs/head_cal_20261126_0912.jsonl`, `logs/cal_20261126_fpv2.out`.
  - Row +10 repeats run 1 within ~1.5 dB (e.g. dDB +9.0 at pan −28 vs +7.6 at −30).

**Files:**

- **`cal/head_{grid,curve,el}_20261126_0920.json`:** run 2 only. These are on the Pi, and the scan service uses
  them (it loads the newest).
- **`cal/head_{grid,curve,el}_20261126_0921.json`:** **laptop only**. Run 1 rows 0, +5 and run 2 rows +10…+25, 366
  points, rebuilt with `cal --regrid`.
  - The grid header says `tone 0.25`, the default left over in the options. It was a band cal, gain 40, 12 ms.
  - **Copying them to the Pi switches the scan to them** (newest wins).

### Azimuth (merged grid, angle = source from boresight, + = left)

| Row | Table pitch | Source vs helmet front | Monotonic | dDB at −10 / 0 / +10 | dDB = 0 at | Peak SNR |
|---|---|---|---|---|---|---|
| 0 | −9.4 | 13.5° below | −34…+20 | +4.0 / +1.0 / −8.1 | +1.1° | 23.0 |
| +5 | −1.3 | 5.4° below | −32…+20 | +3.3 / +1.2 / −4.5 | +3.0° | 23.0 |
| +10 | +9.8 | 5.7° above | −22…+22 | +7.3 / +2.4 / −3.2 | +4.0° | 22.0 |
| +15 | +21.4 | 17.3° above | −6…+12 | +10.0 / +4.7 / +1.3 | none | 19.6 |
| +20 | +28.4 | 24.3° above | −8…+12 | +10.2 / +3.8 / −0.7 | +6.4° | 18.2 |
| +25 | +34.8 | 30.7° above | −4…+10 | +8.0 / +6.7 / −4.7 | +4.4° | 15.9 |

- **Usable rows:** source from 13.5° below to 5.7° above the front. A source more than ~12° toward the helmet top
  has no usable curve (as on 25 Nov above +3°).
- **Curve files:**
  - The Pi's 0920 curve is row +10: monotonic −22…+22, dDB −8.1…+12.4.
  - The merged 0921 curve is row +5: −32…+20.
  - Both are wider than the 25 Nov tone curve (−20…+14).
- **The slope is about half the tone cal's:**
  - 0.4–0.6 dB/° over ±10°, against 1.0–1.3 dB/° on 25 Nov.
  - At gain 40 the dDB spread is ±0.22 dB, so the noise is still under 1°.
- **Both sides still fold back past the monotonic range** (row 0):
  - **Left:** az0 has a null at +20 (az0 1 dB, dDB −19). Beyond it dDB returns to −5 at +34 and −2.7 at +40, so it
    reads "a little left".
  - **Right:** −30 +13.5, −40 +6.4, −50 −8.0, so a source 50° right reads left.
  - The 25 Nov null was at +14; today it is at ~+20.

### Elevation: the beam measured at pan 0

**The cal's elevation rows** (median within ±10° pan, `head_el`):

| Source vs helmet front | −13.4 | −5.4 | +5.8 | +17.4 | +24.4 | +30.8 |
|---|---|---|---|---|---|---|
| dEl | +6.5 | +6.8 | +5.7 | +10.6 | +10.4 | +15.3 |

- Flat up to +6°. The Pi's 0920 el file has only +6…+31 (monotonic +6…+17), so **the lock always shows `U`**.
- The el antenna read 23–26 dB in every row. The user checked it: screwed on.

**Pan-0 profile:**

| Source vs helmet front | az0 | az1 | el | dEl | Table pulse | Source of the reading |
|---|---|---|---|---|---|---|
| −32.3 | 7.4 | 10.4 | **9.7** | +0.8 | 1637 µs (platform fell to −28) | `logs/el_sweep_20261126_0936.jsonl` |
| −24.4 | 11.8 | 13.3 | **17.9** | +5.4 | 1660 µs | `_0939` |
| −24.5 | 11.4 | 13.5 | **17.2** | +4.9 | 1680 µs (did not lift) | `_0942` |
| −14.7 | 17.9 | 17.5 | **23.9** | +6.2 | 1734 µs | repeat at 09:32, printed only |
| −5.0 | 19.4 | 18.5 | **26.2** | +7.2 | 1781 µs | repeat |
| +5.2 | 20.5 | 19.1 | **25.5** | +5.7 | 1828 µs | repeat |
| +17.2 | 15.2 | 11.3 | **24.3** | +11.0 | 1876 µs | repeat |
| +23.9 | 15.8 | 12.6 | **24.9** | +10.6 | 1923 µs | repeat |
| +30.8 | 6.8 | −0.6 | **23.4** | +20.3 | 1970 µs | repeat |
| +47.2 | 3.4 | 6.3 | **16.4** | +11.5 | servo limp, platform on its top stop (+51.3) | `_0949` |

- The el_sweep logs are on the Pi and the laptop.
- The 09:32 repeat (6 readings per point, el sd 0.11–0.23 dB) matches the cal rows within 0.5 dB.
- **The el antenna beam:**
  - Peak 26.2 at 5° below.
  - −3 dB from about −16° to +31°: 47° wide, centred ~+8°, flat-topped. The user's antenna spec is ~40° vertical.
  - It is mounted 20° toward the helmet top.
- **The az pair mean** peaks at 19.8 at +5 and is −3 dB from about −17° to +10°.
- **dEl comes from the offset between the two beams:**
  - It rises ~19 dB from −32° to +31°.
  - It is **flat from −15° to +5°** (5.7…7.2), and it falls again above +31° (+11.5 at +47).
  - The cal could not see the lower half: its lowest row was 13.5° below.
- **dEl holds only near the bearing:**
  - In the grid rows it stays within ~2 dB of its pan-0 value out to about ±20° of pan.
  - At ±40…50° it drops to −10…+6 in every row.
  - Next to the az0 null it jumps: row 0 at +20 reads +10, the "17° above" value.
- **What this means for the scan's `D` / `-` / `U` (not implemented):**
  - dEl < 5 dB: the source is more than ~24° below.
  - 5–8.5 dB: about −24° to +11°.
  - \> 8.5 dB: more than ~11° above.
  - Trust it only with the bearing within ~±20° (e.g. only when the lock is near `ON`).
- **The 25 Nov tone cal's elevation slope was partly an artefact:**
  - On 25 Nov, rows −4…+9 read −9.9 → +1.9 dB.
  - The 5820 MHz tone has deep reflection notches in a room: in that cal's lowest row, pan 0 read 10 dB while ±10°
    read 17–21.
  - The 20 MHz FPV averages them out.

### The table at the tilt ends, helmet upside down

- **Bottom:**
  - Down to 1657 µs the platform followed (about −19…−20°). Below that, the helmet's weight takes it past balance
    onto the bottom stop (−28°; −37° limp later).
  - From there the servo cannot lift it: no movement up to 2097 µs. At 1660 → 1740 it rose only 0.5°.
- **Top:**
  - At +51…+58 on the stop, coming down from 2080 µs the platform did not move until ~1900 (morning: 1900 = +32°).
  - Climbing from −37 it did not move until ~1950.
  - The user's verdict: it is hard for the servo at the ends. Each time it moved again with the user's hand.
- **Reliable range:** about 1690–1970 µs = platform −13…+35, i.e. the source 17° below to 31° above the helmet
  front. Use the helmet IMU, not the pulse, to set an angle.
- **After the user refitted the linkage (~09:40):** level = **1791 µs** from below (table +0.3°, helmet IMU +1.0°,
  roll 178.9°), against 1770–1775 µs before.
