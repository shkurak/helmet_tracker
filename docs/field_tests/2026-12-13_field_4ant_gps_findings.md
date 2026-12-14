# Field Test Findings — 12–13 Dec 2026 (4-Antenna SP4T Helmet + 7-Inch FPV Drone)

## 1. Test Setup & Hardware State
- **Helmet / Pi:** Raspberry Pi Zero 2 W + PlutoSky R2 (`pluto_snr` on `192.168.2.1:5800`), 4-antenna Inverted-T on HMC7992 SP4T (`--switch-sp4t 17 27 --sp4t-map U,R,L,C --imu-mount +x-y-z --lock-ms 1 --el-every 1`).
  - Physical state confirmed by operator: `U` patch pitched `+25°` up, helmet horizontal on ground, `U` coax unchanged since 6 Dec test, `--sp4t-map U,R,L,C` from calibration table.
  - Curves used: `cal/head_curve_4ant_model_20261205.json` + `cal/head_el_4ant_model_20261205.json` (switched to temporary `cal/head_el_4ant_field_20261213.json` with `−9.0 dB` offset at `15:36` on 13 Dec).
  - **Wet hardware note (13 Dec evening):** Drone landed in snow — Pi/Pluto offline until dried.
- **7-inch test drone:** SpeedyBee F405 V3 (`Betaflight 4.3.2`), 6S, u-blox GPS on UART3, VTX on R1 (`5658 MHz`), RadioMaster Pocket (`EdgeTX 2.10.0`, `"FPV DRONE"` = `model01.yml`).
- **Saved raw logs:** `logs/field_2026-12-13/` (12 `.BFL` files `LOG00032`–`LOG00043`, all `head_scan_20261213_*.jsonl` Pi logs, and 26 EdgeTX `.csv` logs in `logs/field_2026-12-13/radio_logs/`).

---

## 2. 7-Inch Drone Blackbox, Telemetry & Radio Changes (13 Dec)

### What Worked
- **EdgeTX CRSF SD Logs (RadioMaster Pocket `model01.yml`):** Configured 5 Hz (`0.2 s`) SD logging on Arm (`!SB0`) with all 25 CRSF sensors (`GPS`, `GSpd`, `Hdg`, `Alt`, `Sats`, `Ptch`, `Roll`, `Yaw`, `FM`, `RxBt`, `Curr`, `RQly`, etc.), LOS battery telemetry screen (`TELE`), and 6S battery voice/haptic alerts (`L2 < 21.6 V` → `lowbat.wav` + `RxBt`; `L3 < 20.4 V` → `landin.wav` + haptic).
  - **Result:** Recorded **100% of every flight** cleanly at 5 Hz (`150542.csv` 820 rows, `151938.csv` 826 rows, `154240.csv` 161 rows, `160405.csv` 399 rows, `160633.csv` 1,330 rows).
  - Radio RTC offset vs GPS UTC (calibrated against `LOG00032.BFL`, `0.35 m` match): `t_radio_local − t_utc_local = −13.80 s`.
- **Betaflight channel mapping saved (`SPEEDYBEEF405V3`):**
  - `CH5` (`AUX1`, `SB`): `ARM` (`1700–2100`)
  - `CH6` (`AUX2`, `SA`): `BEEPER` (`1700–2100`)
  - `CH7` (`AUX3`, `SD`): `OSD DISABLE SW` (`900–1700`) → OSD OFF by default, ON when pressed (`+100`)
  - `CH8` (`AUX4`, `SC`): `ACRO` (UP) / `HORIZON` (MID `1300–1700`) / `ANGLE` (DOWN `1700–2100`)

### What Still Failed on Drone SD Card
- Onboard Blackbox SD card (`SPEEDYBEEF405V3` shared SPI2 with MAX7456) **still aborted mid-flight** even with `OSD DISABLE SW` active (because `feature OSD` remains enabled and the generic `0x9f` card has ~100 ms write stalls):
  - `12 Dec`: `LOG00029.BFL` stopped at `7.6 s`, `LOG00031.BFL` stopped at `17.4 s` (unclosed 2 MB files).
  - `13 Dec`: `LOG00032.BFL` stopped at `7.8 s`, `LOG00034.BFL` corrupted at byte `4,589` (`0.0 s`), `LOG00035.BFL` stopped at `3.6 s`, `LOG00043.BFL` stopped at `58.8 s` (293 GPS frames).
- **GPS-less arming verified:** `0` sats never-fixed → `0` `G` frames; `0` sats lost-fix → `1` stale `G` frame; `≥ 4` sats (even without Home fix `H=0`, e.g. `LOG00028`) → continuous 5 Hz `G` frames; `Field G/H` headers are always written when `feature GPS` is on.

---

## 3. GPS Spoofing Observed (12 Dec)
- **Active synthetic spoofer recorded on 12 Dec** in drone `LOG00007`–`LOG00026.BFL` and live mid-flight in Pi `head_scan_20261212_1610_2.jsonl` starting at `16:12:59` (58 s after clean local fix):
  - Fake future date `2028-03-10T04:...Z` (with backwards clock jump `04:39 → 04:01`).
  - Coordinates spoofed to **Amazonas, Brazil** (`−1.2703°, −63.9286°`, alt `32,907 m`) and **Lima, Peru** (`−12.045°, −77.056°`, alt `966–981 m`), moving in a synthetic **56.0 m/s (~202 km/h) clockwise circle** (`~3.1°/s`) with `14–32` locked satellites while stationary on the ground.
- **No spoofing observed on 13 Dec** (`LOG00032`–`LOG00043` and all 13 Dec Pocket `.csv` logs stayed at real local coordinates `49.161–49.162° N, 28.591–28.592° E`).

---

## 4. Helmet Azimuth & Elevation Findings (12–13 Dec)

### Key Observations
1. **13 Dec Flight 3 (`154240.csv` vs `1541.jsonl`, `43 m`, `0 m` AGL, `286` frames):**
   - **Azimuth:** clean — `MAE = 4.28°`, `p90 = 7.88°`, bias `−0.72°` (`H0 ≈ 343°`).
   - **Elevation:** `d_el = −7.37 dB` (`C = 36.1`, `U = 27.0`). With `1205 (0 dB)` curve: `el = −4.7°` (`MAE = 6.2°`); with `1213 (−9 dB)` curve: `el = +16.7°` (`+16.3°` over-correction).
2. **13 Dec `LOG00033.BFL` vs `1510.jsonl` (`10.4 m`, `0°` level boresight, `angle = +0.5°`):**
   - `C = 38.2 dB`, `L = 31.9 dB`, `R = 31.2 dB`, `res_db = 1.1 dB`, `U = 24.4 dB` → **`d_el = −13.8 dB`**.
3. **13 Dec Flight 2 (`151938.csv` vs `1510.jsonl`, `15–198 m`, `0–56 m` AGL, `1,082` locked frames):**
   - Drone flew 360° around the stationary helmet; **54% (584/1,082)** of `LOCKED` frames were back/side false locks outside ±45° front sector.
   - Front-sector (`n = 498`, fitted `H0 = 200°`): Azimuth `MAE = 20.8°` (`p90 = 56.6°`); Elevation `MAE = 18.1°` (`1205`), `19.5°` (`1206`), `19.8°` (`1213`).
   - **Critical anomaly — inverted `d_el` slope with true elevation in Flight 2:**
     - `0–10°`: `d_el = +1.34 dB`
     - `10–15°`: `d_el = +1.87 dB`
     - `15–20°`: `d_el = −0.54 dB`
     - `20–30°`: `d_el = −7.19 dB`
     - `30–45°`: `d_el = −8.80 dB`
     - `45–70°`: `d_el = −10.10 dB`
4. **12 Dec Pi logs (`1605.jsonl` & `1610_2.jsonl`):**
   - Pi BMI160 IMU was absent (`has_imu = 0`) during both `5658 MHz` flights, appearing only later on `5865`/`5905 MHz`.
   - `5865` and `5905 MHz` locks were `99–100%` rejected as `SIDE` (`L > R > C`, `res_db ≈ 6.3 dB`, flat local leakage).

### Resolved Investigation (24-Permutation Audit — `docs/findings/sp4t_mapping_analysis_2026-12-13.md`)
- **`--sp4t-map U,R,L,C` is 100% correct and unchanged** across 6 Dec, 12 Dec, and 13 Dec (`#1` of all 24 permutations; `git diff` confirms zero code/order changes in `head_app.py` / `pluto_snr`).
- **Root cause of the apparent inverted slope & `54%` back false locks in Flight 2:** the offline Pi Zero 2 W (no battery RTC) was **`−40.3 s` behind GPS UTC** (`t_pi − t_csv_raw = −26.5 s`, not `+13.8 s`), independently confirmed by 4 observables (power-vs-distance `r = +0.894`, azimuth `r = +0.885`, and VTX battery unplug `17.5 s` after landing).
- **Properly time-aligned Flight 2 (`dt = −26.5 s`, stationary helmet `H0 = 256.0° TN`):**
  - **Azimuth (`|az| ≤ 45°`, `n = 721`):** `shown` WT MAE = **`5.32°`** (`med 3.31°`, `bias +1.12°`), **`0.0%` back false locks**.
  - **Elevation (`d_el = U − C`):** strictly monotonic positive (`+0.495 dB/°`, `r = +0.790`: `0–3°: −7.60 dB`, `6–10°: −2.88 dB`, `15–20°: +0.76 dB`, `20–25°: +3.58 dB`, `25–30°: +5.66 dB`, `45–70°: +10.06 dB`), matching `head_el_4ant_model_20261205.json` within `0.06–1.25 dB` above `15°` (**`8.01°` MAE** at `|az| ≤ 25°`).
  - The `−13.8 dB` dip in `LOG00033` (`10.4 m`, `0°` level) was **2-ray ground-bounce interference** between `U` (`+8.5 cm` higher) and `C` with the helmet sitting directly on the ground (`h ≈ 0.25 m`).
- **Permanent clock-alignment fix implemented in `src/head_app.py` (13 Dec):** logs `mode: "clock"` (`online`, `ntp_synced`, `utc`, `mono`) at startup and on live state change, and polls `MSP_RTC` (cmd `247`) from the FC to attach `fc_utc` and `pi_minus_gps_s` to every `gps` snapshot (deploy once Pi dries).
- **Recommended Pi config once dry:** keep `--sp4t-map U,R,L,C`, use `--cal cal/head_curve_4ant_field_20261206.json --el-cal cal/head_el_4ant_model_20261205.json`, and retire temporary `cal/head_el_4ant_field_20261213.json`.
