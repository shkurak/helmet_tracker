# Field Test 4 — 4-Antenna Inverted-T + Betaflight Blackbox GPS (6 Dec 2026)

First live outdoor GPS-grounded field test of the **4-antenna Inverted-T (`L/C/R` at `±30°`, `U` at `+25°`) + foil-wrapped HMC7992 SP4T + PlutoSky R2 `pluto_snr` (`20.8 Hz` Offset-LO `+4 MHz`) + Pi Zero 2 W + 200 Hz BMI160 IMU + Mobile Web HUD (`src/scan_web.py`)**, evaluated against Betaflight Blackbox GPS on an analog FPV quadcopter (`BALUMBA`, `SPEEDYBEEF405V3`, Betaflight `2025.12.5`, Raceband R1 `5658.0 MHz`).

---

## 1. Chronological Log of What Happened Today

### A. Morning Bench Bring-Up & Upright Calibration Table Verification (`12:37–13:20 EET`)
- **Physical wiring:** 4 Maple patches mounted on the upright Inverted-T helmet on the ESP32-C3 turning table (`192.168.0.107`), connected to the foil-wrapped HMC7992 SP4T (`A = GPIO17`, `B = GPIO27`) as:
  - `RF1 = U`, `RF2 = R`, `RF3 = L`, `RF4 = C` → **`--sp4t-map U,R,L,C`**.
  - Updated Pi `mavic_finder/helmet_scan.args` from `R,U,C,L` to `U,R,L,C`.
- **4-port switching & boresight check (`5802.0 MHz` HackRF CW, `txgain=35`, `amp=0`, `bias_tee=0`, Pluto `gain=60`, 5 rounds):**
  - *(Note: an initial diagnostic script passed string `'0'` instead of int `0` to `RfSwitch.set()`, keeping both GPIOs high; production `head_app.py` already uses ints. Once fixed, switching was rock-solid at `std 0.05–0.15 dB`.)*
  - Boresight levels: **`C (RF4) = +17.8 dB`**, `U (RF1) = +11.2 dB` (`−6.5 dB`), `R (RF2) = +11.1 dB` (`−6.7 dB`), `L (RF3) = +9.8 dB` (`−7.8 dB`), `R − L = +1.1 dB`.
- **Live `helmet-scan.service` + Web HUD verification (HackRF replay of `E3_500mW_2m_clean17s_x3.cs8` at `5665 MHz`):**
  - Blind sweep found `FPV 5665.0 MHz (E3)` (`band_snr = 8.6 dB`); Web HUD locked cleanly (`+4.0 MHz` Offset-LO, `res_db = 0.24 dB`, `age_s = 0.02 s`).
- **Quick upright pan/tilt verification sweep (`pan = 0°..+80°`, `tilt = 0° / +8.5° / +17°`):**
  - Confirmed all 4 antenna peak directions and HUD signs upright (`L` peak at `pan ≈ 0°` → `−35.7° <`, `C` peak at `pan ≈ +25°` → `0°`, `R` peak at `pan ≈ +60°` → `+34.4° >`; `U − C` dropped `−13.5 dB` from `+1.35 dB` nose-down to `−12.18 dB` nose-up).
  - **BMI160 mount fix:** Tilting table nose-up `+20.4°` (`−3.9° → +16.5°`) moved raw chip `accel` from `(+0.040, +0.015, −0.979) g` to `(+0.394, +0.042, −0.898) g`, proving the board is mounted chip-side down with `+X` forward → **`--imu-mount +x-y-z`** (`pitch +2.3° → +23.7°`, `roll ≈ −1°`, replacing old `-y+x+z` which was 90° off). Updated Pi `helmet_scan.args` and confirmed zero `--upside-down` leftovers in `scan` mode.

### B. Pre-Flight Blackbox SD Card Check (`13:32–13:42 EET`)
- Checked `/media/ivan/BLACKBOX/LOGS/` (`LOG00001..00007.BFL`): all 7 were brief indoor bench clicks (`1–16 s`) with `Log start datetime: 0000-01-01T00:00:00+00:00` and `0` GPS frames because `gps_rescue_allow_arming_without_fix = 1` allowed arming before a GPS fix. Confirmed GPS (`Field G`/`H`), `baroAlt`, and `imuQuaternion` were already enabled for outdoor flight.

### C. Field Setup & Outdoor Pre-Flight Table Sweep (`15:14–15:57 EET`)
- **Field network (phone hotspot `connection`):** Pi at `10.190.71.159:8080` (NTP UTC synced within `<1 s`), ESP32-C3 turning table at `10.190.71.128` (`90 Hz`).
- **Site geometry (verified from GPS + RF):**
  - Helmet / Pi on turning table: `49.063716° N, 28.438378° E`, aimed SE along straight road toward `49.062141° N, 28.440290° E` (**`141.49° TN`**; joint 4-antenna RF fit gave **`142.20° TN`**, within `0.71°` and `±10 m` of the map pin).
  - Drone takeoff (`GPS_home`): `49.064013° N, 28.437924° E` (Pack 1) / `49.063988° N, 28.437958° E` (Pack 2) — **`43–47 m` directly behind** the helmet on the road (`315° TN`).
- **Drone VTX:** Switched to Raceband **R1 (`5658.0 MHz`)**; Pi detected it immediately (`band_snr = 28.9–32.5 dB`) and locked cleanly.
- **Outdoor table sweep (drone at `25 mW`, 3–4 m ahead, car moved clear):**
  - *Lesson learned:* First attempt stalled the C3 tilt servo trying to lift from its unpowered `−38.9°` bottom stop and browned out the C3 (Pi stayed up uninterrupted with `throttled=0x0`).
  - After hand-leveling the table (`pitch = −2.5°`), the outdoor sweep (`pan = −10°..+60°`, `tilt = 0° / +8° / +15°`) confirmed all 4 antennas strong (`+35–36 dB` peak SNR, real `C` patch null at `+40°`, `18+ dB` elevation dynamic range), BMI160 heading tracked a `70°` pan turn within **`0.1°`**, and pitch tracked `+18.3°` to **`0.0°`**.

### D. Pack 1 Flight (`~15:59–16:05 EET`) & In-Field Upgrades (`16:15–16:51 EET`)
- **Pack 1 recorded:**
  - Pi (`logs/field_2026-12-06/head_scan_20261206_1541_2.jsonl`, `15.9 MB`, `throttled=0x0`): captured the full ~6-minute flight out to ~900 m (`+20..+36 dB` SNR even at weakest point, `AutoGain [26, 36, 46, 56]`, `25.6 Hz` burst / `20.8 Hz` loop).
  - Blackbox (`logs/field_2026-12-06/LOG00019.BFL`): `4 MiB` pre-allocated file with **`615.5 KB`** (`18.54 s`, `98.13%` clean, `140` G-frames, `28–29` sats, `133.9 m` from Pi, `25 mW` verified) before STM32F405 SPI microSD write stall (`0xFF` padding, no `End of log`). Post-BFL Pi log showed a `+19.12 dB` step across all 4 antennas at `t = 26.6 s` (`25 mW → ~2.5 W`).
- **In-field Betaflight reconfiguration (`/dev/ttyACM0`):**
  - Changed `blackbox_sample_rate = 1/4 → 1/8` (`400 Hz`), `blackbox_disable_gyrounfilt = ON`, `blackbox_disable_rpm = ON`, and `debug_mode = VTX_TRAMP` (detected IRC Tramp on `UART1`, AUX2/CH6 switching VTX power levels 2/3/4).
- **In-field Pi upgrade (`--lock-mhz 5658`):**
  - Added `--lock-mhz` startup auto-lock to `src/head_app.py` (25/25 `test_head_app.py` OK), deployed to Pi `10.190.71.159`, added `--lock-mhz 5658` to Pi `helmet_scan.args`, and verified clean unattended auto-lock after swapping Pi + Pluto to a new battery (`throttled=0x0`, `b2=1`, `F 5658.0 MHz`).

### E. Pack 2 Flight (`16:54–17:04 EET`)
- **Pi (`logs/field_2026-12-06/head_scan_20261206_1645.jsonl`, `8.56 MB`, `throttled=0x0`):** Recorded the **entire 9.5-minute flight (`14:54:15 → 15:03:45 UTC`, ~`11,800` frames at `20.8 Hz`, zero drops)**, including two long outbound runs and close passes.
- **Blackbox (`logs/field_2026-12-06/LOG00020.BFL`):** Recorded **8× longer** than Pack 1 — **`2,339 KB` (`57.1%` of `4 MiB`), `147.4 s` (`2:27`), `99.83%` clean, `1,447` GPS frames (`17–24` sats), max range `1,081.1 m` (`1.08 km`), max true GPS altitude `56.6 m`** — before hitting another SPI microSD stall at `2:27` (meaning the `500 mW / 1 W / 2.5 W` switches after `2:27` occurred after BFL stopped).

---

## 2. Key Technical Findings

### 2.1 Barometer Drift Catch (`LOG00020.BFL`)
- `baroAlt` (`baro_hardware = 0`) drifted steadily upward to **`+49.9 m`** above true altitude (`104.5 m` vs `56.2 m` at `t = 120 s`).
- Integrating GPS Doppler vertical velocity `∫(−GPS_velned[2]) dt` matched `GPS_altitude` (`galt_m`) to **`0.63 m` RMS** across the entire `147 s` flight. All ground-truth elevation and grazing-angle analyses use `galt_m`.

### 2.2 AD9363 Gain Calibration & 2-Ray Road Ground-Bounce Proof
- **Empirical AD9363 SNR gain steps (`52` in-flight transitions + bench `56→62 dB`):**
  - `26 → 36 dB`: **`+8.06 dB`** (`n=4`)
  - `36 → 46 dB`: **`+4.36 dB`** (`n=18`; cumulative `36→56 = +8.62 dB`)
  - `46 → 56 dB`: **`+4.26 dB`** (`n=30`)
  - `56 → 62 dB` (bench on this PlutoSky R2, `logs/snr_test.jsonl`): **`+3.57 dB`** `C/N0` at `5655 MHz` (bare NF `~10.9 → ~7.3 dB`).
- **2-ray road reflection proof:** `DEBUG_VTX_TRAMP` stayed constant `(4, 118, 1157, 19)` from `t = 20.6 s` to `147.4 s`, and outbound vs inbound airframe shadowing was negligible (`+0.06 dB` on `C`). The `±6 dB` swings in `SNR@100m` (`43.8 dB` constructive lobe at `el = 0.6–1.9°` vs `36.2 dB` trough at `2.1–4.1°`) were definitively proved to be specular 2-ray reflections off the road: upper antenna `U` (`+8.5 cm` above `C`) hit its `−10 dB` null **`0.59 s` before `C`** outbound (`el = 2.13°` vs `2.42°`, `12.7 dB` `d_el` swing) and **`0.34 s` before `C`** inbound (`el = 2.32°` vs `2.60°`, `17.9 dB` `d_el` swing), matching `h_C / (h_C + 0.085)` for helmet height **`h_C ≈ 0.63–0.70 m`** above the road (`λ = 5.30 cm`).

### 2.3 `2.5 W` Range & Link Budget (`5658 MHz` R1)
- At **`1,081 m`** inside the 2-ray trough (`gain = 56`), received SNR was still **`+12.81 dB` raw** (`+14.11 dB` boresight-corrected) — **`+6.8 dB` above the `6 dB` sweep threshold**.
- Free-fit path-loss exponent across `51–1,081 m` (`n = 2,621`): `n = 2.165` (boresight-corrected) / `2.250` (raw max). Friis `n = 2.0` median `SNR@100m` (`gain = 56`): **`39.17 dB`** boresight-corrected (`37.27 dB` raw max; `36.17 dB` trough; `43.83 dB` constructive lobe; Pack 1 verified `25 mW` = `18.56 dB`, matching `+20 dB → 38.56 dB`).
- **Extrapolated `2.5 W` ranges (`6 dB` sweep & lock / `3 dB` lock hold):**
  - **Empirical nominal (`39.17 dB@100m`):** `gain=56`: **`4.56 / 6.43 km`** → `gain=62` (`+2.0 dB` cons.): **`5.73 / 8.10 km`** → `gain=62` (`+3.57 dB` bench): **`6.87 / 9.71 km`**.
  - **Empirical raw detector (`37.27 dB@100m`):** `gain=56`: **`3.66 / 5.17 km`** → `gain=62` (`+3.57 dB`): **`5.52 / 7.80 km`**.
  - **2-ray trough worst case (`36.17 dB@100m`):** `gain=56`: **`3.22 / 4.56 km`** → `gain=62` (`+3.57 dB`): **`4.86 / 6.87 km`**.
  - **Scale to other powers (nominal `g=62`, `+3.57 dB`):** `1 W`: `4.35 / 6.14 km`; `500 mW`: `3.07 / 4.34 km`; `25 mW`: `0.69 / 0.97 km`.
  - **Gap vs ideal Friis (`48.65 dB@100m`):** A consistent **`~9.5–10.1 dB`** implementation margin appears identically at `25 mW` (Pack 1) and Pack 2 (band-edge R1 TX power rolloff + off-resonance patch/SP4T/coax loss + airframe/polarization margin).

### 2.4 Real vs Simulation Patterns & New Outdoor Calibration Curves
- Nested decomposition (`M0 → M4`, `3.35 dB → 0.88 dB` joint weighted RMSE on `d_rc, d_lc`) identified the exact three real-world departures from the synthetic `5820 MHz` `MaplePatch2D` model:
  1. **Intrinsic Maple `−az` shallow shoulder (`−25°..−5°`):** Real `d_lc` stays around `−6.2 dB` instead of the canonical `−15.5 dB` deep null (`~10 dB` gap, independently confirmed in Nov 26 `cal/head_grid_20261126_0921.json`), which caused **`85–89%` false `SIDE` drops** on the right side of boresight!
  2. **Wider `+az` main lobe at `5658 MHz` (`bw_pos = 0.858`):** Pushed `R`'s null ~4° wider (`~49°` vs `45°`), causing `19.7%` false `SIDE` in `[+15°, +25°)`.
  3. **Per-port `C` deficit (`L − C = +2.08 dB`, `U − C = +3.48 dB`, `R − C = +0.10 dB`):** Directly produced the **`+9.4..+10.0°` live elevation bias** (`bw_el = 1.0`, `tilt_u = 25°` matched theory once `+3.48 dB` was included).
- **Validated outdoor calibration files created:**
  - `cal/head_curve_4ant_field_20261206.json` (`load_cal_4ant`: `−54°..+47°`, `df_live.load_cal`: `−24°..+22°`)
  - `cal/head_el_4ant_field_20261206.json` (`−20°..+45°`, strictly monotonic, min slope `+0.06 dB/°`, `"el_ref": "c"`)
- **Offline `head_app.py` replay (parity verified `0.038°` mean diff over `2,180` live frames), `dist > 25 m`, `|az| ≤ 45°`:**
  - **Pack 1 (`n = 142`):** Lock **`7.0% → 100.0%`**, false `SIDE` **`89.4% → 0.0%`**, WT Az MAE **`4.68° → 2.31°`** (`p90 3.98°`), WT El MAE **`10.11° → 2.57°`** (`n=10`).
  - **Pack 2 (`n = 2,714`):** Lock **`78.9% → 96.9%`**, false `SIDE` **`16.3% → 0.1%`**, WT Az MAE **`2.51° → 2.14°`** (`med 1.48°`, `p90 4.47°`, `r = 0.967`; matched both-locked: `2.22° → 1.88°`), WT El MAE **`9.53° → 3.63°`** (`med 2.14°`, `p90 8.26°`, bias `+9.42° → +1.34°`).
  - **Pack 2 long-range `600–1,081 m` (`n = 1,304`):** Lock **`87.0% → 94.3%`**, false `SIDE` **`8.8% → 0.2%`**, WT Az MAE **`3.40° → 2.09°`** (`p90 4.84°`), WT El MAE **`11.53° → 4.92°`** (`med 2.69°`).
  - **Rear rejection (`|az| ≥ 100°`):** `98.3%` (Pack 1, `3/179`) / `96.3%` (Pack 2, `5/134`).

### 2.5 Latency & Angular-Rate Tracking Speed
- **Loop timing:** `cap_s = 39.1 ms` (12 caps = 4 ants × 3 reps), loop period `48.0 ms` (`20.8 Hz`), `8.9 ms` Python/OSD overhead.
- **RF-to-OSD latency budget:** Head turns **`~0 ms`** (200 Hz BMI160 feedforward), Raw RF **`28.5 ms`**, `med3` **`76.5 ms`** (`+50 ms` measured differential xcorr), `WorldTracker` Az **`154.5 ms`** (`+125.6 ms` measured steady-ramp lag on `+8.28 °/s` sweep vs `126.0 ms` theoretical `τ − dt/2`), `WorldTracker` El **`354.5 ms`** (`+270–280 ms` xcorr).
- **Dynamic speed:** Zero degradation up to **`15 °/s`** (`5–15 °/s` bin: `97.5%` lock, **`1.46°` WT MAE**, `r = 0.996`; elevation at `8.55 °/s`: `2.47°` WT MAE). Above `15 °/s` (`>20 °/s` close pass), loss of lock is from exiting the `±45°` main lobe, not DSP latency.

---

## 3. Saved Data, Scripts & Visual Artifacts

- **Field logs:** `logs/field_2026-12-06/` (`LOG00019.BFL`, `LOG00020.BFL`, `head_scan_20261206_1541_2.jsonl`, `head_scan_20261206_1645.jsonl`)
- **Outdoor calibration curves:** `cal/head_curve_4ant_field_20261206.json`, `cal/head_el_4ant_field_20261206.json`
- **Analysis & replay pipeline:** `experiments/field_2026-12-06/`
  - `aligned_flights.json`, `analysis_results.json`, `replayed_new_cal.json`
  - `analyze_field_20261206.py`, `make_plots.py`, `build_fpv_replay.py`
  - `figs/fig1_flight_map_and_timeline.png` .. `figs/fig5_tracking_dynamics_and_lag.png` (200 DPI)
  - `fpv_replay.html` (standalone interactive First-Person View goggles replay comparing TRUE GPS+alt vs Live Model & Outdoor Cal)
  - `report_draft.md` (full engineering report)

---

## 4. Prioritized Next Actions

1. **P0 — Deploy outdoor calibration + `--gain 62` to Pi:** Copy `cal/head_curve_4ant_field_20261206.json` & `cal/head_el_4ant_field_20261206.json` to Pi, update `helmet_scan.args` to `--gain 62` (free `+3.57 dB` / `1.5×` range), and remove temporary `--lock-mhz 5658` when returning to blind scan.
2. **P1 — Bench port-swap on HMC7992 `C` (`RF4`):** Swap `C ↔ L` / `C ↔ U` (`bench/switch_states.py`) to check whether the `2.1–3.5 dB` `C` deficit is a coax/switch insertion loss or antenna unit spread.
3. **P1 — Tighten `band_scan.is_cw_spur()`:** Reject the 3 Pluto 40 MHz XO harmonics (`5760`, `5866.75`, `5920 MHz`, `203–579%` excess) pre-dwell to cut blind sweep time from `~3.9 s` back to `~2.3 s`.
4. **P2 — Log `snr_el`/`d_el` on `SIDE` frames & debounce `overhead` (`UP`):** Record already-captured `U` readings on `SIDE` frames (`0 ms` cost) and add a 2-frame debounce on `overhead` to suppress transient 2-ray `C`-null `UP` blips (`1.9%` overall, `3.8%` at `600–1,081 m`).
5. **P2 — Full-flight GPS Blackbox profile (for future field tests):** Set `blackbox_sample_rate = 1/16` + disable `pids/setpoint/motors/gyro/acc` (keeps full `10 Hz` GPS + `VTX_TRAMP` at ~10× lower SD bandwidth) or enable EdgeTX radio SD telemetry logs so SPI microSD stalls never truncate long flights.
6. **P3 — Mid-band (`5800–5860 MHz`) pattern check:** Verify whether the `5658 MHz` (R1) outdoor curve holds across mid/high 5.8 GHz or merits a 2-band curve split.
