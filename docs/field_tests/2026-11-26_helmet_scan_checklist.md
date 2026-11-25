# Helmet scan field test, 26 Nov 2026: checklist

Code aacda8e, started by the boot service (`helmet-scan`). Calibration `cal/head_curve_20261125_1629.json` +
`cal/head_el_20261125_1629.json`. Goals, in order: **bearing**, **elevation**, **is the delay OK**, **maximum range**,
**search and lock with several drones**.

Change one thing at a time, and write down the phone time of every change and every result.

## What the helmet shows

| OSD | Meaning |
|---|---|
| `SCAN 5:18` | first sweep running (18 steps, 5640–5928 MHz, ~17 s per sweep) |
| `NONE  SCAN 5:18` | a sweep found nothing lockable |
| `2:3 F 5806 24 ?.` | source 2 of 3, **F** = FPV / **M** = Mavic, MHz, strength in dB above the floor, `?` = missed by the last sweep (the next miss removes it), `.` `:` = sweep ticking |
| `LOCK F 5725` | lock started (B2) |
| `<<    -12      U` | lock: arrows = turn that way; number = degrees, **+ = right**; last character = elevation |
| `ON +0     -` | facing it (within 1°) |
| `WEAK F 5725` | locked source too weak (FPV band SNR < 6 dB, Mavic CP contrast < 5) |
| `NOTHING TO LOCK` / `ONLY 1` / `NO PLUTO` | B2 with an empty list (locks when a sweep finds one) / B1 with one source / Pluto gone |

- **Buttons:** B1 (SF) = next source; in lock it moves to the next one and locks it. B2 (SE) down = lock, up = search.
- **Bearing range:** the curve covers −14° (left) to +20° (right). Beyond that the number sticks at ±25 = "more,
  keep turning". At most 3 arrows: `<` 1–7°, `<<` 7–15°, `<<<` past 15°.
- **Elevation:** `U` = the drone is more than 5° above where the helmet points, `-` = level with it. **`D` cannot
  appear** with this calibration (it covers only −4…+9°). A drone below you also shows `-`.
- **Timing:**

  | What | Rate | Shown value |
  |---|---|---|
  | Bearing | every 0.27 s | median of the last 3 (`--brg-avg 3`) |
  | Elevation | every 1.3 s | median of the last 3 (`--el-avg 3`), ~3–4 s to settle |
  | New source | appears after the sweep that finds it | |
  | Lost source | leaves after 2 missed sweeps (~35 s) | |
  | Button in search | can wait up to ~6 s while a sweep checks what it found | |
- **Auto gain:** 56 dB, then 10 dB down when a signal gets near clipping and back up when it weakens. It is not on
  the OSD; the laptop journal prints `gain 56 -> 46 dB`.

## Bring

- [ ] Helmet (Pi, Pluto, switches, 3 antennas, flight controller/OSD) and **its battery** (+ spare)
- [ ] Goggles, radio (the buttons), A8 FPV drone + batteries; friend's drone; Mavic + controller
- [ ] Phone with the hotspot (the Pi knows only the `hotspot` network), laptop (ssh, logs)
- [ ] Distance: phone map / landmarks (the DJI app shows the Mavic's distance), paper + pen
- [ ] A spotter next to the wearer (goggles on = no direct view)

**Friend's drone:** it is on E8 5945, outside the scan (stop 5928). For test 5, either it moves to a channel inside
(F8 5880, R8 5917; not near A8 5725), or `--scan-stop 5960` goes in `helmet_scan.args` (2 more steps, ~2 s more
per sweep).

## Before leaving (home)

- [ ] **Battery run:** helmet on the field battery 20–30 min with the A8 on. **Never tested off the charger**, and the
  Pluto dropped off USB on a weak supply before. Afterwards: `journalctl -u helmet-scan -b | grep -c "^sweep"` keeps
  growing, no `NO PLUTO`, `vcgencmd get_throttled` = `0x0`.
- [ ] Note the battery runtime: it sets how many tests fit.
- [ ] Charge everything.

## On site: start (5 min)

- [ ] Phone hotspot on, laptop joined. ssh:
  `ssh -i ~/.ssh/id_ed25519_personal -o IdentitiesOnly=yes -o HostKeyAlias=helmet.local ivan@<Pi>`.
  Tonight the Pi was at 10.225.187.159; `helmet.local` does not resolve on the hotspot, so if that fails take the
  address from the phone's hotspot client list.
- [ ] Power the helmet and **leave it still on the ground** until the first sweep (~50 s, OSD `SCAN 1:18` ticking):
  the IMU calibrates its gyro then (it needs 2 s without movement; journal `IMU running`, or `gyro cal ...` retries
  every 10 s). Without it the scan works, only the IMU part of the log is missing.
- [ ] Watch on the laptop: `journalctl -u helmet-scan -f -o cat | grep -E "^sweep|^gain|LOCK|SEARCH|IMU"`
- [ ] **Time:** with mobile data the Pi syncs its clock. Check `date` on the Pi against the phone and write down the
  difference.
- [ ] **Baseline, all drones off:** 2 sweeps → `NONE`. Anything listed is local; write down its MHz and strength.

## Test 1: bearing

Setup: A8 on the ground or hovering ~20 m away at head height, open field, wearer standing still.

- [ ] Search shows `F 5725`; B2 down → `LOCK F 5725`.
- [ ] Facing the drone: `ON` or one arrow, number within ±3.
- [ ] Turn the body (not just the head) in 10° steps, using ground marks or the phone compass. Hold each step ~3 s.
  The log has the IMU heading with every capture, so the turn angles are measured too; the table is the backup.
  Go to 40° right, back,
  then 40° left. At each step write down the number and the arrows. When you turn right the drone is on your left,
  so expect left arrows (`<`) and a negative number.
- [ ] **Key question:** in the room, a source 20–30° to the LEFT read "slightly left", "ahead" or even "right". Does
  that happen outdoors? If the left side reads right here, the room was to blame.

| Turned | Drone is on the | Number | Arrows | Right way? |
|---|---|---|---|---|
| 0 | ahead | | | |
| 10 R | left | | | |
| 20 R | left | | | |
| 30 R | left | | | |
| 40 R | left | | | |
| 10 L | right | | | |
| 20 L | right | | | |
| 30 L | right | | | |
| 40 L | right | | | |

Pass: the arrows always point to the drone out to ±40°, and it reads `ON` within ±3° when you face it.

## Test 2: elevation

- [ ] Drone hovering ~20–30 m away at head height, head level → expect `-`.
- [ ] Drone climbs to ~30° up (e.g. 20 m away, 12 m high), head level → `U` within ~4 s.
- [ ] Tilt the head up slowly until `-` shows: you are looking at it. Does that match where it is?
- [ ] Drone almost overhead: write down what the bearing and elevation do.

Pass: `U` whenever it is clearly above, `-` when level. In the room it read mostly `U`; this tells whether the room
was the problem. The raw readings are logged either way.

## Test 3: delay (is it OK?)

- [ ] Locked, drone hovering 20 m ahead: turn quickly 30° and stop. Count the time until the arrows point back to it
  and the number settles. Turn back and count the time until `ON`.
- [ ] Pilot flies across in front at 20–30 m, steady speed, left to right and back. Keep `ON` by turning: does it
  keep up?
- [ ] Repeat both with `--brg-avg 1` (no smoothing) and `--brg-avg 5`, and elevation with `--el-avg 1`. Expected:
  bearing ~0.3 s (1), ~0.5 s (3), ~0.8 s (5); elevation ~1.3 s (1), ~3 s (3).
- [ ] Write down which feels best (the logs keep every raw reading, so other values can be compared afterwards).

**Changing an option** (from the laptop on the hotspot). The restart takes ~20 s and the list starts empty:

```
ssh -i ~/.ssh/id_ed25519_personal -o IdentitiesOnly=yes -o HostKeyAlias=helmet.local ivan@<Pi> \
  'echo "--brg-avg 1 --el-avg 1" > ~/mavic_finder/helmet_scan.args && sudo systemctl restart helmet-scan'
```

Back to the defaults: `rm ~/mavic_finder/helmet_scan.args` and restart. The file holds all extra options on one line,
e.g. `--brg-avg 1 --scan-stop 5960`.

## Test 4: maximum range

Paper estimate for the A8 (25 mW, free space, ~8 dB receiver noise figure with the switches, ~0 dBi helmet antenna,
6 dB lock threshold): **roughly 0.5 km line of sight**, very rough. The body, the ground and trees cut it. The Mavic
is probably farther (more power, CP detection works below the noise); not measured yet.

- [ ] The wearer stays put, facing along the flight line. The pilot flies straight away at 20–30 m height and stops at
  each distance below.
- [ ] At each stop, in search: is it listed, and its strength number. Then lock it: is it `WEAK`? `ON` when facing it?
  Turn 20° away and back: do the arrows point the right way?
- [ ] Fly back the same way.
- [ ] Again with the Mavic. It can change frequency: if it goes `WEAK`, B2 up then down after the next sweep.
- [ ] **Close pass (auto gain):** drone at 2–3 m, safely, never over people. The lock should hold with no `WEAK`
  and a sane bearing. The journal should show `gain 56 -> 46` or lower, then back up as it leaves.

| Distance | Listed? | Strength | Lock WEAK? | ON facing it? | Arrows right when turned? |
|---|---|---|---|---|---|
| 50 m | | | | | |
| 100 m | | | | | |
| 200 m | | | | | |
| 300 m | | | | | |
| 500 m | | | | | |
| max: | | | | | |

Note three ranges separately: still listed in search, lock holds, bearing still right.

## Test 5: search and lock with several drones

Drones: A8 5725, friend's (inside the scan, see "Bring"), Mavic. Spread them out, e.g. A8 ahead, friend 90° right,
Mavic left, 20–50 m.

- [ ] Within 2 sweeps (~35 s) all three are listed, in frequency order. Write down the list. Any extra entries
  (two Mavics after a hop, a false FPV)?
- [ ] B1 steps through all of them and wraps around.
- [ ] Lock each one in turn (B1 while locked jumps to the next): the bearing points to **that** drone, not the others.
- [ ] Two FPVs on neighbouring channels (e.g. 5725 and 5745): listed separately? Does locking one ignore the other?
- [ ] Turn one drone off: `?` after one sweep, gone after two. Turn it on: back after one sweep.

## If something goes wrong

- **OSD blank or stuck on `START`:** the flight controller/OSD has no power, or the service is not running (`systemctl
  status helmet-scan`).
- **Buttons do nothing:** is the radio on and bound? In search a press can wait ~6 s.
- **`NO PLUTO`:** the Pluto is off USB (power). Replug or power-cycle; the service restarts itself every 5 s.
- **Anything else:** `journalctl -u helmet-scan -n 50 --no-pager`, then `sudo systemctl restart helmet-scan`.

## After

- [ ] Copy the logs before changing anything on the Pi:
  `scp -i ~/.ssh/id_ed25519_personal -o IdentitiesOnly=yes -o HostKeyAlias=helmet.local "ivan@<Pi>:mavic_finder/logs/head_scan_20261126_*" logs/`
  (one file per service start; if the Pi clock was wrong the names have an old date: `ls -t ~/mavic_finder/logs | head`).
  Also the journal: `journalctl -u helmet-scan --since today > helmet_scan_journal.txt`.
- [ ] Photograph the paper tables. Write down the best `--brg-avg` / `--el-avg`, the three ranges, and which tests
  failed.
