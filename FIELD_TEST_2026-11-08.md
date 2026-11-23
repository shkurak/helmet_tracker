# Field test 3: 8 Nov 2026 — helmet head: self-calibration, search and lock

## Goal (user, 8 Nov)

1. **Automatic calibration.** The HackRF is placed at a known direction and distance from the base. The head calibrates
   itself: it steps through pan (yaw) and tilt (pitch) angles and measures, at each one, the pattern of each antenna
   (power over noise on RX1 and on RX2) and their relative pattern (dDB = P1 − P2).
2. **Search mode.** After calibration the head turns ±180° looking for the source. The OLED shows that it is searching.
3. **Lock.** Once it finds the source it locks onto it: the head keeps pointing at the source whatever the helmet
   does, and the OLED shows the **bearing to the source relative to the helmet** (= pan angle + residual angle from
   dDB). If the source is lost, back to search.

## How it would work

One program on the Pi, `head_app.py`, owns the Pluto, the C3 UART and the OLED (the existing pieces: `df_live` capture
and power measurement, `pi_state` frame reader, luma.oled).

**Calibrate.** The user puts the HackRF on the head's 0° at a known distance and height, centres the head on it by eye,
`z`. The app steps a grid, e.g. pan −60…+60° every 2°, tilt −10…+50° every 10° (≈ 430 points, ~0.3 s each ≈ 2–3 min),
and saves P1, P2, dDB per (pan, tilt) to `cal/head_<time>.json`. From that: the dDB → angle curve at the source's
elevation, its monotonic range, and the SNR threshold for "source seen".

**Search.** At each of 2–3 tilt levels, pan sweeps −180…+180 at ~30°/s while measuring; keep the pan angle of
the strongest reading; when the SNR passes the threshold, go there and switch to lock.

**Lock.** Heading hold (`h 2`) keeps the platform pointing in a fixed direction between DF updates (gyro, 200 Hz). At
each DF update (~4/s) the Pi converts dDB to an angle error and shifts the hold's heading target by it. Needs a new C3
command (e.g. `H <deg>`: move the heading target by deg) — today the target can only be reset to the current yaw.
Bearing on the OLED = pan angle (step count) + residual angle. Lost: SNR below threshold for ~2 s → search.

## Before any of this

- **Pan motor not moving on the power banks** (H2, 8 Nov): step pulses counted to +180° but yaw did not react. Check the
  12 V from the PD trigger to the TMC2209; re-zero after.
- `h 0` before `h 2`, so the gyro offset is measured again (drift was 0.1°/s with an old offset).
- UART overruns: ~1 lost frame per 16 s while df_live runs. Fine for now.

## Decided (user, 13:10)

- **Field today, reduced:** leave ~14:30 with whatever works by then; the outdoor calibration sweep first, then search
  and lock if ready.
- **Source:** HackRF on one CW frequency (phone app, fixed), ~4 DF updates/s on the Pi.
- **Calibration grid:** pan −60…+60° every 2°, tilt −10…+50° every 10°.
- **Search covers tilt too, but coarse:** the panels have a ~40° vertical beam, so 2–3 tilt levels cover the range
  (e.g. 0°, +25°, +50°), one ±180° pan pass at each.
- Firmware: `H <deg>` added (shift the held heading in `h 2`), flashed by OTA.

## To-do (from the field)

- [ ] **Calibration moves are too sharp: the antennas shake while being measured** (user, field, 8 Nov). Each 2° step
  runs at the default a 1000 °/s², v 180, then waits only 0.15 s (`--cal-settle`) before capturing. Fix: softer
  moves during calibration (e.g. `a 200`, `v 30`, set by head_app before the grid and restored after) and a longer
  settle (~0.4 s), or check the gyro rate in the state frame and capture only once the platform is still.

- [ ] **Locked on the wrong direction (−150°) once** while walking at ~10 dB SNR with `--thr 12`: back lobe or a
  reflection passed the threshold. Fix: in search, take the strongest direction of the whole pass (not the first one
  over the threshold), or reject a find much weaker than the best seen.
- [ ] **Swing past ±180° (wrap): works towards +180, not towards −180** (indoor, 8 Nov evening). The swing needs the
  DF angle > 20° past the limit (`--wrap-margin`), but past ~±20° the curve flattens (reflections; monotonic only to
  ±28°), so at −180 the angle stuck at 10–19° and it never swung. Fix: swing when the pan has sat at the limit ~1 s
  with the source still further out, whatever the angle. Arrow direction still not confirmed by the user.
- [ ] **Search takes the strongest single channel**, ~30° off the source (each panel is squinted), so lock needs 2
  updates to centre. Use the cal curve at the moment of detection to land in one.
- [ ] **Page and app don't start at boot.** A systemd unit for `head_web.py` (needs the user's OK: it was blocked as
  persistence). After every Pi reboot in the field the page had to be started over ssh.
- [x] **Copy the rest of the field logs from the Pi** (the Pi went offline before they were all copied): `logs/head_run_*`
  from 14:06–16:20 and `logs/head_cal_*`.
- [ ] **IMU contact is intermittent** (field): after the antennas hit the board the BMI160 answers on 0x69 (SAO not
  grounded) and drops to all-zero readings minutes after a reboot. Resolder VCC/GND/SAO; until then `--no-imu`.
- [ ] **IMU wire fault at the −180° pan end** (bench, 8 Nov evening). The IMU drops out (chip resets, reads zeros, C3
  says `IMU lost`) when the pan starts moving fast at or just after −180°, where the cables are wound tightest: 3 times
  tonight (twice in the indoor run, once in a 180°/s sweep). A slow sweep to ±180° and the +180° end never lost it.
  One of the 4 IMU wires (likely VCC/GND) loses contact when the bundle is pulled. User: change the cable, or redesign
  the head (see the cable to-do below). Until then expect drop-outs near −180°.
- [ ] **Firmware: retry the IMU while the pan moves too.** `imuRetry()` waits for the pan to be still (init blocks
  ~0.2 s), so during the fast sweeps the IMU stayed lost for 8 s although it was fine again; it came back only when the
  pan stopped. Make the init non-blocking, or allow the retry in hold 0 when no move is running at speed.
  **Done (home, 8 Nov):** SAO was never wired (floating, so the address changed with the knock and drifted at run
  time). Soldered to GND: answers on 0x68 after a C3 power cycle, |a| 1.002 g.
- [x] **Firmware: find the IMU again when it stops answering.** The C3 picks 0x68/0x69 only at boot, and `i`/`I` retry
  only if the first init failed; a lost IMU stays lost (chip id 0xFF) and tilt hold drives the servo to its end stop.
  Re-run `imuInit()` after a few failed reads, and drop the hold while the IMU is missing.
  **Done (home, 8 Nov, flashed by OTA):** a reading counts only if the bus answers and gravity is 0.5–1.6 g; after
  0.2 s of bad readings the hold drops (`IMU lost: hold N -> 0`, servo and pan stay), and `imuInit()` is retried once a
  second while the pan is still (`IMU back at 0x68`; hold stays off until `h`). Tested by pulling the IMU's VCC under
  `h 1` at +10°: lost in < 0.2 s with the servo unmoved, back 1 s after reconnecting.
- [ ] **head_app: follow the C3's IMU flag** (state frame bit 3). Today it doesn't notice the C3 dropping the hold:
  after an IMU loss it keeps sending `H` to a hold that is off (bearing still right, but no gyro hold). On loss: show
  "IMU LOST" in the yellow strip and carry on as `--no-imu` (tilt by `t`, pan by `j`); when the flag is back: send
  `h` again and return to `H`. Also log pitch and the IMU flag in the run logs (the board hit could only be inferred).
  **Written, not tested (8 Nov evening):** logging done and used (C3 text lines, `hold`/`imu`/`age` on every record).
  In lock: `turn()` uses `j` when the C3 isn't in hold 2; `h 2` re-sent when the IMU flag is back (≤ every 2 s, logged
  `rehold`); "NO IMU" in the yellow strip. Test later: lock, pull the IMU's VCC ~5 s, reconnect.

- [ ] **One power bank instead of two** (user, home, 8 Nov): two banks (12 V PD for the motor, 5 V for the Pi) are a
  pain to carry and charge. Find a way to run everything from one.
- [ ] **Pan stepper too weak:** the platform is easy to push by hand and then skips steps; the pan angle is wrong after.
  The stepper was inherited from the turntable (picked for an 80–170 rpm spinning-antenna test), never chosen for the
  helmet. Candidate found (user, 8 Nov): **Feetech FT6335M**, positional 0–360° servo (holds the angle), 35 kg·cm,
  4.8–8.4 V, 0.18 A idle / 4 A stall, PWM. Would also fix the absolute pan, drop the TMC2209 + 12 V and ~200 g. Needs
  its own 5–6 V buck (not the Pi's rail), a bearing under the platform, a safe first pulse at power-on. Bench-test one
  first (speed, current, accuracy/backlash, ends of range, heading hold through it). Other motor types still to compare.
- [ ] **No way to know the absolute pan / maximum turn:** add something that tells where the platform really is (end
  stop / home sensor / encoder), so a skipped step or a power cycle doesn't lose the zero and the turn limit holds.
- [ ] **Too many cables turning with the platform:** 2 USB to the Pluto, 4 wires to the IMU, 3 to the servo; they wind
  up and pull as the head pans. Now a real fault: the IMU wire drops out at the −180° end (above).
- [ ] **Pi and C3 restarted together once** (home, 8 Nov ~21:55, nothing touched as far as known): they share power;
  a loose connector or a bank dip. Watch for it.
- [ ] **Pluto not found on USB after a power restart** (twice on 8 Nov evening): the Pi logs `device descriptor
  read/64, error -71` and "attempt power cycle" for minutes and never recovers; re-plugging the Pluto's data USB fixes
  it. In the field this means a dead DF after any power blip. Check the OTG adapter / cable, the Pluto's own power,
  and whether a USB reset from the Pi brings it back without hands. **Not** unbind/bind of `dwc_otg`
  (3f980000.usb): tried, the bind crashed the kernel (oops) and USB stayed dead until a restart. A full restart of
  everything brought the Pluto back; re-plugging alone on the running Pi did not (the port had given up).
- [ ] **Elevation finding by tilt** (user, 15 Nov). Today only the bearing is measured: the two panels compare left vs
  right, and `tilt_scan` only picks the strongest of `--search-tilts` (0 / +20) to keep the SNR up, so elevation is
  known to ~20° and is shown nowhere. Idea: step the tilt finely (or dither it ±5–10° around the current level) during
  lock, fit the SNR peak and report it as elevation in the log, OLED and OSD (crosshair row). Expect ±5–10° at best
  (beam ~40° tall); the bearing pauses while it scans. Better later: a vertically squinted panel compared like the
  bearing pair (needs a third RX channel or switching).

## Field procedure

**Easiest: the control page** `http://helmet.local:8080` (or the Pi's IP, port 8080) from the laptop or the phone:
Driver off → centre by hand → Driver on + zero; Calibrate (distance, height); Search (threshold, "no IMU" box);
STOP. `head_web.py` runs `head_app.py` / `c3.py` as children (one at a time) and shows their output. It must run **on
the Pi**; start it after each Pi boot: `ssh … ivan@helmet.local 'cd ~/mavic_finder && nohup python3 -u head_web.py >
logs/head_web.out 2>&1 &'`.

Or by hand, on the Pi (`cd ~/mavic_finder`), source = HackRF CW **5800.25 MHz**, pointed at the head.

1. Power up (PD trigger into the bank first). Laptop and Pi on the hotspot; `ssh … ivan@helmet.local`.
2. Pan zero = base forward: `python3 c3.py e0`, turn the platform to the base's front by hand, `python3 c3.py e1 z`.
3. Source straight ahead of the base at a measured distance (10–20 m), note its height relative to the head.
4. Calibrate (~3 min, don't touch the head):
   `python3 head_app.py cal --src-dist <m> --src-dh <m>` → prints the curve file name, its monotonic range and peak SNR.
5. Search + lock: `python3 head_app.py run --cal cal/head_curve_<time>.json --thr <peak SNR − 15, at least 12>`.
   Turn the base slowly, then faster; walk the source around the head; switch the source off for > 2 s (→ search).
6. Copy back the logs: `logs/head_*.jsonl`, `cal/head_*.json`.

## Results

**Indoors, 13:30, HackRF 4 m ahead (dry run before the field).** Calibration tilt 0, pan ±40° every 4°: peak SNR
37 dB, dDB crosses 0 near pan +4°, ~1.3 dB/° in the middle; clean from source angle −16° to +32°, reflections on the
other side. Search (`--thr 30`, indoors the reflections are above 12 dB everywhere) found it on the first pass at
pan +43° (smeared by the 30°/s sweep); lock pulled the head onto it in 2 updates (±0.7°). Turning the base by hand
±70°: the head stayed on the source (error mostly < 3°, 5.6° at the fastest), bearing followed the base turn, no
loss of lock. `head_app.py` + firmware `H` command flashed by OTA.

**Field, 15:30–16:25, open ground, HackRF 10 m ahead, 1.5 m above the head, phone hotspot.**

| What | Result |
|---|---|
| Start-up | Pi joined the hotspot by itself; laptop and phone reached it; control page used for everything |
| Calibration (7 tilts × 61 pans, 291 s) | Peak SNR 22 dB (37 at 4 m indoors). At tilt +10 (nearest the 8.5° elevation): **dDB = 0.07 at pan 0**, monotonic from source angle −30° to +24°, **0.6 dB/°** near the centre (0.9 on 24 Oct). Vertical beam: within 3 dB from −10° to +20° |
| Search | Found the source on the first ±180° pass at 30°/s, at the strongest single channel (~+30°); lock centred it in 2 updates |
| Lock, base turned by hand (IMU heading hold + DF, 258 s) | **\|err\| median 0.3°, 90 % < 3.0°**, SNR ~20 dB; bearing followed the base over −180…+173°; at the +180° pan limit it stopped following (→ wrap added) |
| Lock while walking, no IMU (136 s) | \|err\| median 1.3°, 90 % < 6.1°, SNR median 13 dB; source lost once when the HackRF stopped / body blocked it, found again |
| Lock while walking + tilt scan, no IMU (81 s) | \|err\| median 0.6°, 90 % < 1.5° at only **8 dB** SNR; tilt scan 0° vs +20° within ~1 dB (source near the horizon) |

What went wrong and what was changed on the spot (all in `head_app.py` / `head_web.py`):

- **Threshold:** the page kept the threshold from the indoor calibration (22 dB) → every lock dropped as "weak". The
  box now refills when a new calibration appears; lock keeps the source down to `thr − 6` dB (`--hyst`).
- **Arrows pointed the wrong way:** + pan turns the head left seen from behind. The OLED now shows −(C3 bearing):
  **+ and the right arrows = source to the right of the base** (`SHOW_SIGN`; logs keep the C3 sign). Not re-checked.
- **Tilt sign:** the C3's tilt + looks **down**; the +50° search level put the antennas onto the electronics board.
  head_app now uses + = up (`TILT_SIGN`) and never tilts more than 20° down (`TILT_DOWN`). The servo-angle command `t`
  has the opposite sign to the hold target `T`, and the linkage turns the platform ~1.7× the servo
  (`SERVO_PER_PLATFORM` 0.6).
- **IMU failed after the knock** (address 0x68 → 0x69, then all-zero readings): tilt hold drove the servo to its end
  stop and heading hold would run away. Added `--no-imu` (page checkbox): tilt by servo angle, pan corrected by the DF
  only (`j`), no `h` commands. Walking tests above ran this way.
- **Search tilts** reduced to 0° and +20° up (user); **tilt scan** in lock picks the stronger of the two, again when
  the SNR drops 4 dB (at most every 10 s).
- **Wrap past ±180°:** when the source is > 20° past the limit, swing a full turn the other way and lock again (not
  tested).
- **Pushing the platform by hand skipped ~9° of steps** (no encoder); re-zeroed while locked on the source.
- **Pi reboots** (power) kill the page; restarted over ssh each time.

Files: `cal/head_{grid,curve}_20261108_1541.json` (field), `_1330` (indoors); `logs/head_run_20261108_{1545,1612,1622}.jsonl`.


## At home, evening 8 Nov: log analysis and bench checks

**Error is lag, not noise.** With the source still relative to the base, the DF angle jitters only 0.4–0.9° (8–20
dB SNR). The error grows with how fast the source moves across the head (median |err|):

| Source rate across the head | IMU hold, base turned (1545) | No IMU, walking (1612) |
|---|---|---|
| < 2 °/s | 0.3° | 0.5° |
| 5–10 °/s | 1.6° | 3.4° |
| 10–20 °/s | 1.7° | 5.9° |
| > 20 °/s | 3.5° | 10.9° |

err / rate ≈ 0.3–0.6 s, about one DF update. The IMU heading hold makes following a turning base ~3× better.

**Lock loop time (Pi, timed):** 420 ms = Pluto read of 240 000 samples at 20 MS/s (1.9 MB, 180 ms) + tone FFTs
(136 ms) + OLED drawing (106 ms). The OLED now draws in its own thread: **303 ms**. 20 MS/s stays (aim is the Mavic's
20 MHz signal, not the CW). 303 ms is enough for now: the IMU hold covers head turns, and a Mavic close enough to cross
fast is seen by eye.

**Tilt sign: the field flip was wrong.** Bench, IMU fixed: `T +20` tilts the antennas **up** (user), `t +10` → pitch
+12 (same sign), platform ≈ 1.1–1.2× the servo. The field calibration grid agrees (strongest row T ≈ +7 for a source
8.5° up). head_app: `TILT_SIGN` back to +1, `SERVO_PER_PLATFORM` 0.85. With −1, every IMU-mode tilt went the wrong way
(the "+20" search level looked 20° down) and the "20° down" limit capped up instead. T stepped +30/+40/+50/−10/−20 at
pan 0: held within 0.4°, nothing touches (electronics box moved).

**Why the antennas hit the board (15:53 run):** search at tilt +50 (= `T +50`, up), starting at pan −170. The user saw
them driven fully **down** to the end stop. Not a sign bug (the flip came later): the IMU (floating SAO) stopped giving
a real pitch and the tilt hold chased a false one to the servo's end. Calibration 12 min earlier still reached +50 up
correctly. Fix: SAO soldered; firmware should drop the hold when the IMU is lost (to-do above).

**Grid, field (1541):** vertical beam within 3 dB over about −12…+25°; panels squinted, peaks at about −24° / +16°;
dDB zero at the centre for tilts −10…+20, drifting to +9…+12° at +30…+50 (the curve is only valid near the right
tilt); 0.56 dB/° near the centre.

**IMU pitch vs the platform:** at IMU pitch +9.9° (servo +6.3°) a phone level on the platform read +7°: the IMU reads
~3° high there, partly linkage play (`t 0` gave pitch +1.3° going up, +3.2° coming back). No correction: calibration
and lock use the same IMU pitch, so a constant offset cancels; it matters only if the OLED ever shows true elevation.
Check at T −20 / 0 / +20 with the level if it does.

Files: all field runs and cals now copied from the Pi (`logs/head_{run,cal}_20261108_*`, `cal/head_*_20261108_*`).

## Indoor check of the evening fixes (8 Nov, 21:40–22:05, HackRF CW 4 m away, 22° right, a bit higher)

**Calibration** (pan ±40° every 4°, tilt −10…+20°). First run zeroed without centring on the source (my mistake): all
tilt rows put dDB = 0 at pan −21.5° — the HackRF's real direction (user confirmed). Re-run with `--src-az -21.5`
(`cal/head_curve_20261108_2142.json`): dDB +0.2 at the centre, monotonic −28…+28°, ~0.8 dB/°, peak SNR 37.7 dB.
**Tilt sign confirmed:** strongest row +10° (38.4 dB), +20° 37.4, 0° 36.4, −10° 30.6, as expected for a source a bit
above the head with + = up.

**Search and lock** (`--thr 30` for the room): found on the first pass, tilt scan picked +20, locked at bearing −23.5°
(err ±0.1°). Lock held while the base was turned.

**Freeze explained.** Run 1 (`head_run_20261108_2143`): after the second swing the pan sat at −147.6° for ~12 s with
10–20° of DF error. head_app then dropped the C3's text replies, so the cause was invisible. head_app now logs every C3
text line (`mode: "c3"`) and adds `hold`, `imu` and the state-frame `age` to every record. Run 2
(`head_run_20261108_2150`) showed it: `IMU lost: hold 2 -> 0` at pan −179°, then every correction answered with
`H: h 2 first`; the IMU was back 1 s later but head_app never re-sent `h 2`. A later `h 1` measured pitch 180.0 (chip
reading zeros) and lost it again. Firmware safety worked (no dive, recovery by itself); head_app has to follow the IMU
flag (to-do).

**IMU wire fault located to the −180° end:** slow sweep 0 → −180 → 0 → +180 → 0 at 20°/s with tilt hold: no loss.
Three fast sweeps at 180°/s: lost 0.2 s after leaving −180° on the second one, stayed lost while the pan kept moving
(retry only when still), back at once when it stopped (0x68, 1.005 g). See the to-dos.

**Swing past ±180°:** run 1 swung both ways (−180 → +157, +180 → −155); run 2 swung twice towards +180 (→ −159, → −147,
relocked in ~3 s), but not towards −180 (angle stuck below the 20° margin, then weak → search). See the to-do.
