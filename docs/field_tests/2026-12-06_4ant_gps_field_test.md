# Field Test Plan & Pre-Test TODO — 4-Antenna Inverted-T + Betaflight Blackbox GPS (6 Dec 2026)

First live outdoor test of the **4-antenna Inverted-T (`L/C/R` at `±30°`, `U` at `+25°`) + foil-wrapped HMC7992 SP4T + PlutoSky R2 `pluto_snr` (`26.2 Hz` Offset-LO, `~2.3 s` blind scan) + 200 Hz BMI160 `WorldTracker`**, ground-truthed against **Betaflight Blackbox GPS** on the FPV drone.

---

## Part 1: Pre-Test TODO List (Tonight, At Home)

### A. Mechanical Assembly & Wiring
- [ ] **Print & assemble `helmet_t_mount`** (`mount/stl/helmet_t_base.stl` + `mount/stl/helmet_t_u_tower.stl`), verify base clears helmet plate and 37 mm rearward reach clears Pluto tray.
- [ ] **Mount the 4 Maple 14 dBi patches** (`R` = −30° right, `C` = 0° ahead, `L` = +30° left, `U` = +25° up above `C`).
- [x] **Mount foil-wrapped HMC7992 SP4T box** and route the 4 antenna coaxes (verified 6 Dec on calibration table, **`--sp4t-map U,R,L,C`**):
  - `RF1` → **`U`** (top +25° elevation patch)
  - `RF2` → **`R`** (right patch when worn)
  - `RF3` → **`L`** (left patch when worn)
  - `RF4` → **`C`** (center 0° patch)
  - `RFC` → PlutoSky R2 **`RX1`** *(RX2 is dead)*
- [x] **Check Pi Zero 2 W wiring** (see [current_helmet.md](../hardware/current_helmet.md), updated for HMC7992):
  - HMC7992 `VDD` → Pi `3V3` (pin 1), `GND` → Pi `GND`
  - HMC7992 `A` → Pi **`GPIO17` (pin 11)**
  - HMC7992 `B` → Pi **`GPIO27` (pin 13)** *(changed from GPIO24)*
  - BMI160 I2C `SDA/SCL` → Pi pins 3/5 (`0x68`, verified **`--imu-mount +x-y-z`** upright on table)
  - **No OSD tomorrow:** live bearing, elevation, 4-antenna bars, and `B1`/`B2` touch buttons run on the phone/laptop web HUD (`--panel web:8080` → `http://helmet.local:8080` at home or `http://<PI_IP>:8080` on hotspot).
  - PlutoSky R2 powered externally via `DEBUG` USB-C / `JP5` pin 1 (≤ 5.5 V, **never** from Pi OTG).

### B. Software & Pi Boot Config
- [x] **Write `~/mavic_finder/helmet_scan.args` on the Pi** (one line):
  ```text
  --panel web:8080 --pluto-snr 192.168.2.1:5800 --lock-ms 1 --switch-sp4t 17 27 --sp4t-map U,R,L,C --imu-mount +x-y-z --cal cal/head_curve_4ant_model_20261205.json --el-cal cal/head_el_4ant_model_20261205.json --el-every 1
  ```
  *(Overrides `--panel /dev/serial0` with the built-in mobile web HUD on `:8080`, uses the symmetric 4-ant model calibration files + fixed AutoGain hysteresis + 4-ant `U−C` elevation on every 26 Hz update.)*
- [ ] **Verify Pi boot service on the field battery (5–10 min run at home):**
  ```bash
  ssh helmet 'sudo systemctl restart helmet-scan'
  ssh helmet 'journalctl -u helmet-scan -f -o cat'
  ssh helmet 'vcgencmd get_throttled'   # expect 0x0
  ```
  - Confirm in journal: `pluto_snr` deployed/started on `192.168.2.1`, `IMU running`, `sweep` completes in `~2.3–4 s`, zero `NO PLUTO` or USB brownouts.
- [ ] **4-port sanity & sign check at home (2 min, HackRF tone or drone VTX on 25 mW across the room):**
  - Lock onto the test source (`B2`) and verify on OSD + row 2 (`LL    RR`):
    - Facing source → `ON +0 -` (or within a few degrees)
    - Turn helmet **right** (source now on left) → `<` arrows, **negative** degrees, `L > R`
    - Turn helmet **left** (source now on right) → `>` arrows, **positive** degrees, `R > L`
    - Tilt helmet **nose down** (source now above) → elevation rises toward **`U`**
    - Turn **180° away** → OSD switches to **`SIDE`** (never false-locks `ON +0` backwards!)
- [ ] **Verify OSD buttons:** `B1` (`SF`) steps through list, `B2` (`SE`) toggles lock/search cleanly.

### C. Drone & Betaflight Blackbox Prep
- [ ] **Check Betaflight Blackbox GPS logging:**
  - Confirm Blackbox device (SD card / flash) has enough free space for ~15–20 min of flight (erase old logs if on onboard flash!).
  - Confirm Blackbox rate is reasonable (e.g. `1/4` or `1/8`, 500 Hz–1 kHz — plenty for GPS + attitude without filling flash).
  - Confirm GPS is enabled in Ports/Configuration and **logs `GPS_coord[0]`, `GPS_coord[1]`, `GPS_altitude`** (do a quick outdoor/window check or verify a recent `.bbl` in Betaflight Blackbox Explorer).
- [ ] **Check VTX channel:** Pick a channel inside the blind scan band (`5640–5925 MHz`, e.g. `A8 5725` or `E3 5665` or `R4 5769` — avoid `E8 5945` and avoid exact `5760`/`5920` Pluto XO spur freqs). Note VTX frequency & power (`25 mW` / `200 mW` / `500 mW`).
- [ ] **Charge everything:** Helmet battery (+ spare), FPV drone lipos, goggles, radio, phone (hotspot + GPS), laptop.

### D. Pack List
- [ ] Assembled 4-antenna helmet + battery (+ spare)
- [ ] FPV drone (with GPS + Blackbox) + batteries + props/tools
- [ ] Analog FPV goggles (DVR SD card inside if you want to record the live OSD!) + radio (`SF`/`SE` switches)
- [ ] Phone (hotspot `connection` + mobile data ON for Pi NTP time sync + GPS app to record helmet spot lat/lon)
- [ ] Laptop (to monitor `journalctl`, verify NTP time, and pull logs on site)
- [ ] Spotter (wearing goggles = no direct view)

---

## Part 2: On-Site Setup & Time/North Calibration (5 min — Do This First!)

1. **Phone hotspot ON (mobile data ON)**, laptop joined. Find Pi IP (usually `10.225.187.159`):
   ```bash
   ssh -o HostName=<PI_IP> helmet 'date -u; timedatectl status | grep -E "synchronized|UTC"'
   ```
   - **Must see `System clock synchronized: yes`** so Pi JSONL `t` (Unix UTC ms) matches Betaflight GPS UTC! Write down `date -u` vs phone clock just in case.
2. **Record fixed Helmet Position:**
   - Pick one open spot (away from cars/metal fences/trees). Mark your feet so you stand at the same spot for the structured legs.
   - Save **Helmet GPS lat, lon** on your phone (average ~10 s) and note eye/antenna height (e.g. `1.7 m`).
3. **Boot helmet still on the ground (~40–50 s):**
   - Leave helmet completely motionless during boot so BMI160 completes gyro calibration (`IMU running` in `journalctl`) and first blind sweep runs (`SCAN 1:18`).
   - Confirm baseline with drone VTX OFF: 2 sweeps → `NONE` (note any local RF sources).
4. **Wait for Drone GPS 3D Fix (≥ 8 sats) BEFORE arming:**
   - Betaflight writes `Log start datetime` (UTC) into the `.bbl` header only when GPS has a 3D lock at arming time!
5. **Ground Calibration & Sync Mark (30 s — critical for `< 1°` heading & `< 50 ms` time sync):**
   - Place the drone on the ground **20–50 m away** in the open, VTX ON.
   - Lock the helmet onto the drone (`B2` down → `LOCK F <MHz>`).
   - **Arm the drone (props spinning idle or low throttle, stay on ground for 10 s):**
     - Gives exact **ground GPS altitude (`alt_0`)** and **exact home coordinates** in Blackbox.
     - While the drone sits on the ground for those 10 s, **aim the helmet straight at the drone and hold still for 5 s** → ties BMI160 `heading = 0°` to True North to `< 1°`!
   - **Optional `< 20 ms` sync mark:** If VTX pit-mode or power switch is mapped on your radio, toggle it **OFF/low for 3 s → back ON** once while armed and locked. (Creates an unmistakable step in both Blackbox `rcCommand` and Pi `snr`.)

---

## Part 3: Structured Field Flight Plan (~10–15 min total)

Keep the helmet locked (`B2` down) continuously throughout each flight battery. Start a quick DVR recording on the goggles if available!

### Leg 1 — Outdoor 360° Antenna Pattern & Sidelobe Rejection (~2 min)
- **Drone:** Hover steadily at **30–50 m distance**, **~5–10 m AGL** (level with or slightly above helmet).
- **Wearer:** Stand at the marked spot. Hold helmet level (`pitch ≈ 0°`) and turn your body smoothly:
  1. Face drone (`0°`) — hold 3 s (`ON +0 -`).
  2. Turn slowly right in ~15° pauses to **`+90°`**, then continue to **`+180°` (facing completely away)** — hold 5 s (**verify OSD shows `SIDE`, never false-locks `ON +0`!**).
  3. Continue full 360° back to `0°`, then turn slowly left **`0° → −90° → 0°`**.
- **What this gives us:** True outdoor 360° measured `(R, L, C, U)` curves (free of room multipath/whiteboard null!) to replace the model calibration file, plus proof of `SIDE` rear-hemisphere rejection.

### Leg 2 — Pure Elevation Sweep (`U − C` & Overhead `UP`, ~2 min)
- **Drone:** Hover at **40–60 m horizontal distance**, then climb smoothly from **5 m AGL up to ~60–80 m AGL** (`~5° → +55°` elevation), pause 3 s every ~15 m, then descend back down.
- **Wearer:** Face the drone and keep helmet **level (`pitch ≈ 0°`)** — do *not* tilt your head up during this leg!
- **What this gives us:** Exact outdoor `U − C` vs true GPS elevation angle (`0°..+55°`), checking `- → U` cue transition and overhead `UP` banner.
- *(Bonus 30 s check: with drone hovering at ~30° elevation, tilt your head up to look at it and confirm `WorldTracker` + `U − C` moves `U → -` cleanly.)*

### Leg 3 — Dynamic Cross-FOV Flybys & Active Head Tracking (~3–4 min)
- **Drone:** Fly smooth horizontal passes across the front FOV at **150–300 m** (fast cruise, 15–30 m/s) at ~30–50 m AGL, plus one **far leg (~400–500 m)** to test weak-SNR lock & Offset-LO jitter.
- **Wearer:** Actively turn your head to track the drone using **only the goggles OSD** (keep crosshair centered on `ON +0`).
- **What this gives us:** Real closed-loop tracking accuracy (`26 Hz` + 200 Hz BMI160 `WorldTracker`) vs Betaflight GPS ground truth.

### Leg 4 — Close Pass & AutoGain Stress Test (~1 min)
- **Drone:** Fly in from **~150 m → ~20–25 m** right past the helmet and back out to **~150 m**.
- **Check:** Confirm in journal/log that `AutoGain` steps smoothly down (`56 → 46 → 36 dB`) and back up with **zero oscillation/hunting** and continuous lock.

### Leg 5 — Blind Scan & Re-Acquisition Check (~1 min)
- Flip `B2` UP (search) while the drone is hovering at ~100–200 m → confirm blind sweep finds it in **`~2.5–4 s`** (`F <MHz>`), flip `B2` DOWN → confirm immediate lock acquisition (`< 0.2 s`).
- *(Optional: if a second drone or Mavic is on site, test `B1` switching between sources!)*

---

## OSD Quick Reference (4-Antenna Build)

| OSD Display | Meaning |
|---|---|
| `SCAN 5:18` | Blind 5.8 GHz sweep running (`~2.3–4 s`) |
| `1:2 F 5725 22 .` | Search list: source 1 of 2, `F`=FPV / `M`=Mavic, MHz, dB over floor |
| `<< -12 U` | Locked: turn **left** 12°, drone is **above** (`U` > +5°, `-` level, `D` < −5°) |
| `ON +0 -` | Locked & centered within ~1°, level |
| `+18 >> D` | Locked: turn **right** 18°, drone is **below** |
| `SIDE F 5725` | Drone is in a sidelobe or **behind you** — keep turning to sweep into front FOV |
| `UP   F 5725` | Drone is **high overhead** (`+35..+55°+` el) |
| `WEAK F 5725` | Signal below lock floor (`< 3 dB` FPV / `< 5` CP Mavic) |
| Row 2: `24    24` | Balanced `L` (left) and `R` (right) antenna levels (equal = ahead) |

---

## Part 4: Post-Flight Data Pull & Analysis

Right after landing (before powering off or back at home):
1. **Pull Pi logs to laptop:**
   ```bash
   scp -o HostName=<PI_IP> helmet:mavic_finder/logs/head_scan_*.jsonl logs/
   ssh -o HostName=<PI_IP> helmet 'journalctl -u helmet-scan -b > /tmp/field_journal.txt'
   scp -o HostName=<PI_IP> helmet:/tmp/field_journal.txt logs/field_journal_20261206.txt
   ```
2. **Pull Betaflight Blackbox `.bbl` / `.bfl` files** from the drone (and export to CSV via `blackbox_decode` or Betaflight Blackbox Explorer) into `logs/field_2026-12-06/`.
3. **Save metadata note** (`logs/field_2026-12-06/notes.txt`): helmet lat/lon/alt, VTX channel & power, approximate flight times of Legs 1–5, and any anomalies noticed in the goggles.
4. **Offline analysis (after flight):** Time-align `.bbl` GPS + baro altitude to `head_scan_*.jsonl` `t`, solve True-North heading offset from the 5 s ground aim, compute true vs estimated `(az, el)` error across all 5 legs, and fit the first **true outdoor 4-antenna calibration curves** (`cal/head_curve_*.json`, `cal/head_el_*.json`)!
