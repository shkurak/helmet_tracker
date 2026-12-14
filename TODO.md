# TODO

Active priorities as of 13 Dec 2026. See [AGENTS.md](AGENTS.md) for system context and safety rules.

## Findings & Follow-ups from 12–13 Dec 2026 Field Tests

Full 12–13 Dec field summary: `docs/field_tests/2026-12-13_field_4ant_gps_findings.md`; raw logs: `logs/field_2026-12-13/` (BFL + Pi JSONL + EdgeTX radio CSVs).

- [x] **EdgeTX CRSF 5 Hz SD Logs + LOS battery screen + 6S voice alerts on RadioMaster Pocket** (`model01.yml`, 13 Dec): verified 100% complete flight recording across all 5 flights (`150542`–`160633.csv`).
- [x] **Betaflight CH7 (`OSD DISABLE SW`) + CH8 (`ACRO`/`HORIZON`/`ANGLE`)** saved on `SPEEDYBEEF405V3` (13 Dec).
- [x] **Pi clock / NTP / `MSP_RTC` offset logging in `src/head_app.py`** (13 Dec, `27/27` unit tests pass): emits `mode: "clock"` (`online`, `ntp_synced`, `utc`, `mono`) at startup & on state change, plus `fc_utc` / `pi_minus_gps_s` from FC `MSP_RTC` (cmd `247`) so offline Pi clock offsets are recorded automatically.
- [ ] **P0 — Deploy updated `src/head_app.py` + curves to Pi once dry (`docs/findings/sp4t_mapping_analysis_2026-12-13.md`):**
  - *Resolved (24-permutation audit across 6 Dec + 12 Dec + 13 Dec):* **`--sp4t-map U,R,L,C` ranks #1 overall** and is 100% correct. The earlier "inverted slope / 54% back-lobe" artifact in 13 Dec Flight 2 was a **−40.3 s Pi clock offset** (offline Pi Zero 2 W has no RTC). Properly aligned (`dt = −26.5 s`), 13 Dec Flight 2 has **`5.32°` Az WT MAE (`0.0%` back false locks)** and a strictly monotonic positive elevation slope (**`+0.495 dB/°`, `r = +0.790`**), matching `head_el_4ant_model_20261205.json` within `0.06–1.25 dB` above `15°` (the `−13.8 dB` dip in `LOG00033` was 2-ray ground-bounce on the ground).
  - **Action when Pi dries:** `bench/deploy_pi.sh --restart src/head_app.py`, set `helmet_scan.args` to `--cal cal/head_curve_4ant_field_20261206.json --el-cal cal/head_el_4ant_model_20261205.json` (keeping `--sp4t-map U,R,L,C`), and remove temporary `cal/head_el_4ant_field_20261213.json`.
- [ ] **P0 — Fix 7-inch drone (`SPEEDYBEEF405V3`) mid-flight Blackbox/GPS logging stops:**
  - `12 Dec`: `LOG00029.BFL` (7.6 s) and `LOG00031.BFL` (17.4 s) aborted mid-flight; `13 Dec`: still aborted even with `OSD DISABLE SW` (`LOG00032` @ 7.8 s, `LOG00034` corrupted at byte 4,589, `LOG00035` @ 3.6 s, `LOG00043` @ 58.8 s). Swap generic `0x9f` SD card for genuine SanDisk/Samsung Class 10/A1 (or wire `blackbox_device = SERIAL` logger); EdgeTX 5 Hz `.csv` backup is already working.
  - *13 Dec 2026 bench check (`5800.5 MHz` HackRF CW `txgain=47`, Pluto `gain=56 dB`, `1.5 m`):* **`U` RF path & SP4T port `RF1` (`GPIO17=0, GPIO27=0`) confirmed working.**
    - Level: `R +11.4`, `L +6.4`, `C +2.6`, `U -3.7 dB` (`U - C = -6.3 dB`).
    - `U` disconnected: only `U` dropped into the `-10.5 dB` noise floor (`-3.7 → -8.5 dB`, `SNR 6.7 → 1.9 dB`; `R/L/C` within `±0.7 dB`).
    - `U` aimed straight at HackRF: `U +3.1 dB` (`SNR 13.4 dB`) became strongest (`R +1.0`, `L +0.6`, `C -3.4 dB`; `U - C = +6.49 dB`, `+12.8 dB` elevation swing, `U - mean(R,L) = +2.31 dB`).
    - Optional follow-up: swap `U ↔ C` coax only if outdoor ceiling still lags `R/L/C` after switching to the measured `20261206` curves.
- [ ] **P1 — Pi BMI160 IMU dropout + FC `MSP_ATTITUDE` fallback (`src/head_app.py`):**
  - BMI160 was absent (`has_imu = 0`) during both `5658 MHz` flights (`1605` S0 and `1610_2` S0), only appearing later on `5865`/`5905`.
  - *13 Dec 2026 bench check:* **BMI160 working cleanly on Pi** (`i2cdetect -y 1` → `0x68`, chip `0xD1`, `|a| = 0.997 g`, `pitch +5.1°`, `roll +0.4°` on `--mount=+x-y-z`, gyro cal `offset +0.03 -1.05 +0.03 deg/s`, `noise 0.09 deg/s`, `200.0 Hz` FIFO with `0` overflows / `0` errors; `helmet-scan` boots with `IMU running`).
  - Remaining: add drone FC `MSP_ATTITUDE` (cmd `108`, `fc_roll`/`fc_pitch`/`fc_yaw` — already polled on `/dev/serial0`) as a fallback IMU when BMI160 is absent (poll cmd `108` at 20–50 Hz independently of GPS, unwrap `fc_yaw`, align sign/mount offset).
- [ ] **P1 — Investigate local `L > R > C` leakage on `5865` / `5905` / `5658 MHz`:**
  - `5865` and `5905 MHz` sessions were 99–100% rejected as `SIDE` (`res_db ≈ 6.3 dB`, flat `L > R > C`), and `1605` S0 (`5658 MHz`) stuck on a flat `L ≈ 9.5 dB` signal after `t = 48 s` when the drone went overhead. Check for local VRX/LO or nearby source leakage on the left side.
- [ ] **P2 — GPS spoofing awareness / sanity check in log analysis:**
  - Active Lima, Peru spoofer (`2028-03-10`, 56.0 m/s circle, 966–981 m alt, 14–32 sats; plus Amazonas 32.9 km) recorded in `LOG00007`–`LOG00026` and mid-flight in Pi `1610_2.jsonl` starting at `16:12:59`. Flag spoofed segments (date/speed/baro-vs-GPS-alt mismatch) in post-flight replay scripts.

## Immediate Next Actions (After 6 Dec 2026 4-Ant Field Test)

Full results & replay: `docs/field_tests/2026-12-06_field4_4ant_gps_results.md`, `experiments/field_2026-12-06/` (`figs/`, `fpv_replay.html`, `report_draft.md`).
Drone Blackbox root cause & bench tests: `docs/findings/betaflight_blackbox_f405v3.md`.

- [ ] **P0 — Fix drone GPS / Blackbox logging before next field test (`docs/findings/betaflight_blackbox_f405v3.md`):**
  - *Already applied on `BALUMBA` (`SPEEDYBEEF405V3`, 7 Dec):* light `1/16` (`~3.55 KB/s`) profile with `pids/setpoint/motors/gyro/acc/rssi/servos` disabled (keeps 10 Hz u-blox M10 GPS + 200 Hz `baroAlt`, `imuQuaternion`, `VTX_TRAMP` debug, `rcCommand`, `vbat`/`amperage`), `blackbox_mode = NORMAL`, `feature OSD` ON (`OSD: MAX7456` + `SD-CARD: Ready` verified).
  - [ ] **Enable EdgeTX CRSF SD Logs on radio (mandatory zero-hardware backup):** trigger on Arm switch (`0.1–0.2 s` interval), bump **ELRS Telemetry Ratio to `1:8` or `1:16`** (so GPS/baro updates at ~2–5 Hz instead of ~0.5–1 Hz), verify Baro `Alt`, `GPS`, attitude, and VTX-power AUX channel are recorded, and sync radio RTC before flight.
  - [ ] **Inspect & clean bench test logs on drone SD card (`LOG00021`–`LOG00024.BFL`):** check `LOG00023.BFL` (269 s OSD-off run) for 0 sector drops and check crash timestamps of `LOG00021`/`LOG00024` (OSD-on runs), then delete them so card is clean.
  - [ ] **Swap generic `0x9f` (`'00000`) SD card for a genuine SanDisk/Samsung 8–32 GB Class 10/A1 SDHC card:** format FAT32 (`32 KB` clusters, 4 MiB aligned), verify low 512 B `O_SYNC` p99 latency on PC (current card spiked to `94–104 ms` on 4.1% of sectors), and let FC sit ~10 s after boot on LiPo to generate `FREESPAC.E`.
  - [ ] **Bench-verify 5-min armed logging (`blackbox_mode = NORMAL`, `feature OSD` ON, props OFF)** on the new SD card and confirm valid `End of log` + 0 sector drops.
  - [ ] **Update BFL / telemetry analysis parsers:** guard optional `motor[0]` in `experiments/field_2026-12-06/analyze_field_20261206.py` (line 232 assumes `blackbox_disable_motors = OFF`), and add an EdgeTX `.csv` telemetry fallback loader.
  - [ ] **Permanent onboard fix (if armed OSD+SD bench test still stalls even on a brand-name card):** wire a `blackbox_device = SERIAL` (`115200` baud) external logger (OpenLager ~3 g or ESP32-C3 + microSD) on a free UART (`UART3` if unused; `UART4` is built-in Bluetooth) to bypass F405 V3’s shared SPI2 bus completely — or swap FC to SpeedyBee F405 V4 / onboard 16 MB SPI flash.
- [ ] **P0 — Deploy outdoor calibration curves + `--gain 62` to Pi:**
  - Copy `cal/head_curve_4ant_field_20261206.json` and `cal/head_el_4ant_field_20261206.json` to Pi, switch `helmet_scan.args` to them (cuts false `SIDE` `16.3% → 0.1%`, el MAE `9.53° → 3.63°`), bump `--gain 56 → 62` (`+3.57 dB` / `1.5×` range to `~5.7–6.9 km` @ `2.5 W`), and drop temporary `--lock-mhz 5658` when returning to blind scan.
- [ ] **P1 — 1-min bench port-swap on HMC7992 port `C` (`RF4`):** Swap `C ↔ L` and `C ↔ U` (`bench/switch_states.py`) to separate a possible `2–3 dB` coax/switch insertion loss on `C` from Maple patch unit spread.
- [ ] **P1 — Tighten `band_scan.is_cw_spur()`:** Reject Pluto's 3 internal 40 MHz XO harmonics (`5760`, `5866.75`, `5920 MHz`, `203–579%` excess) pre-dwell to bring blind sweep time from `~3.9 s` back down to `~2.3 s`.
- [ ] **P1 — Direct cabled drone VTX → PlutoSky R2 `RX1` recording (real signal + out-of-band noise/spurs):**
  - Connect the drone VTX to Pluto `RX1` **through inline 50 Ω RF attenuators** (e.g., `40–60 dB` rated for the VTX power — keep VTX locked at `25 mW` / `+14 dBm`, avoid bumping AUX to `2.5 W`, check DC-blocking, and start Pluto at low manual gain; AD9363 absolute max input is `+2.5 dBm` and `RX2` is already dead).
  - Capture raw IQ of the real VTX signal on-channel and record its noise floor, sidebands, and spurious emissions across other frequencies (adjacent channels + full 5.8 GHz band).
- [ ] **P2 — Telemetry & 2-ray `UP` guard in `src/head_app.py`:** Log already-captured `snr_el`/`d_el` on `SIDE` frames (`0 ms` cost), and add a 2-frame debounce on `overhead` (`UP`) to eliminate transient 2-ray `C`-null blips (`1.9%` overall, `3.8%` at `600–1,081 m`).
- [ ] **P2 — Unit tests for `src/scan_web.py` (`WebPanel`) & `--lock-mhz`** + mid-band (`5800–5860 MHz`) outdoor/bench check to see if one curve covers the full 5.8 GHz band.
- [ ] **P3 — Clean commit when ready:** Stage and commit verified Dec 5–7 changes (`src/head_app.py`, `src/scan_web.py`, `src/helmet_scan.sh`, `bench/deploy_pi.sh`, `cal/head_*_4ant_*.json`, `docs/field_tests/2026-12-06_*.md`, `docs/findings/betaflight_blackbox_f405v3.md`, `TODO.md`, `.agents/memory/`); keep `mount/` committed separately first.

## Completed on 5–6 Dec 2026

- [x] **4-Antenna Inverted-T + HMC7992 SP4T + `pluto_snr` live GPS field test (`docs/field_tests/2026-12-06_field4_4ant_gps_results.md`):** Verified upright on table (`--sp4t-map U,R,L,C`, `--imu-mount +x-y-z`, `20.8 Hz` Offset-LO `+4 MHz`), flew Pack 1 (`6 min` Pi / `18.5 s` BFL `25 mW`) & Pack 2 (`9.5 min` Pi / `147.4 s` BFL out to `1.08 km`, `56.6 m` true alt, `+12.8 dB` SNR remaining at `1,081 m`, `throttled=0x0`), built mobile Web HUD (`src/scan_web.py`) + `--lock-mhz` startup auto-lock, fitted outdoor 4-ant curves (`2.14°` az / `3.63°` el WT MAE, `96.9–100%` front lock), and generated 5 plots + interactive FPV goggles replay (`experiments/field_2026-12-06/fpv_replay.html`).

## High Priority (Earlier Field Bugs & Backlog)

- [ ] **Triage & commit Nov 26–27 uncommitted work** (when requested):
  - `src/head_app.py`, `src/df_live.py`, `src/band_scan.py`: OSD row 2 (`MSPv2 0x3007` L/R levels), `--lock-snr 3`, `--lock-ms 6` open-buffer FPV lock reads.
  - `docs/findings/three_antennas.md` (§7 FPV cal & el beam — also tone down the overstated *"20 MHz FPV averages them out"* line), `docs/plans/pluto_side_snr.md`, `docs/HMC7992.pdf`, `experiments/fade_2026-11-27/`, and Nov 26 `cal/` + `logs/`.
  - Note: `cal/head_*_20261126_0921.json` (merged 6-row FPV grid) is laptop-only; copy to Pi if desired.

- [ ] **Fix scan AGC hunting bug** (found 26 Nov field):
  - At close range, `AutoGain` oscillates `56 ↔ 46 dB` every pair (`peak ~0.54` at 56, `0.07 < 0.1` at 46), which causes every elevation capture to be discarded (gain mismatch).
  - Current field workaround on the Pi (`helmet_scan.args`): `--no-agc --gain 50 --el-cal cal/head_el_worn_model_20261126.json`.
  - Fix: widen hysteresis (`RAISE_BELOW` vs `DROP_AT` / require N consecutive quiet updates before stepping gain back up) and verify in `--sim` + bench.

- [ ] **Elevation upgrade: 4-antenna symmetric up/down pair (SP4T switch)** (decided 30 Nov):
  - Current single elevation antenna (+20° up, 47° vertical beam) vs azimuth pair mean is flat over −15…+5° (`docs/findings/three_antennas.md` §7), so azimuth is accurate while elevation only cleanly separates level vs > +11° up.
  - Recommended switch: **HMC7992 SP4T** (`docs/HMC7992.pdf`, 1.0 dB typ IL at 5.8 GHz, 0.32 µs settle, no all-off state).
  - **5 Dec 2026:** Multimeter check **PASSED** (all 5 inline DC-blocking caps on `RFC` + `RF1–RF4` confirmed populated; safe for 0 Ω DC-grounded patches). Two-layer foil-wrapped `hmc7992_box` is **printed and assembled**.
  - Next bench check: measure per-port insertion loss & port-off isolation (`bench/switch_states.py`, target **≥ 20–25 dB** unscrew drop per port) and verify Pi GPIO `A`/`B` truth table before calibrating.
  - 4-antenna Inverted-T mount (`mount/helmet_t_mount.scad`, STLs ready) + `Antennas`/`SwitchedRx` SP4T support implemented; next: helmet fit check, print, assemble, and calibrate.

- [ ] **FPV lock dDB jitter (PAL 50 Hz picture modulation)** (27 Nov offline finding, `experiments/fade_2026-11-27/README.md`):
  - Same-antenna FPV level moves ~1 dB within 3–6 ms (common to both antennas), so sequential L/R reads cannot beat picture jitter—even a few ms apart.
  - Next cheap check (zero hardware): compare `--lock-ms 20` (one PAL field) vs `--lock-ms 6` with the helmet still.
  - Real fix: interleave antennas (~0.25–0.5 ms slots) inside a single capture buffer (note: HMC7992 has no all-off EN state for a gap marker, so slot framing needs another strategy or short-guard synchronization).
  - *Parked:* Pluto-side C SNR daemon (`docs/plans/pluto_side_snr.md`) — its "sequential reads a few ms apart" premise does not cancel the picture modulation; revisit only if update rate itself becomes the bottleneck.

## Hardware & Bench Follow-ups

- [ ] **Azimuth left fold-back / `az0` null** (~14–20° left in room cals): verify outdoors vs room reflections and check whether anything on the helmet shadows `az0`.
- [ ] **Recalibrate away from the metal whiteboard / outdoors (~10 m)** once antenna/switch hardware settles.
- [ ] **Update fixed-helmet wiring diagram** (`docs/hardware/wiring/helmet_fixed_wiring.py`): add the RF switch(es) and update the OSD wiring, remove the dropped OLED.
- [ ] **Pi IMU drift checks:** 5 min still + walking return-to-mark (`python3 src/imu_pi.py --log logs/imu_drift_*.jsonl --secs 300`).
- [ ] **Calibration table tilt linkage:** check horn screw / rod-end play (180–300 µs deadband seen 26 Nov after linkage slip).

## Software Quality & Refactoring

- [ ] **Add offline `pytest` suite (`tests/`):** cover sign conventions, `df_live` band/CP/angle math, `band_scan` detection + `steady()`, `head_app` `--regrid` / `--upside-down` / `AutoGain`, `imu_pi.parse_mount()`, and `c3.check_frame()`.
- [ ] **Modularize `src/head_app.py`** (currently 2,052 lines) once offline tests are in place: split display/MSP (`Oled`/`Osd`/`Panel`), RF switching (`Antennas`/`SwitchedRx`/`LockPluto`/`AutoGain`), calibration, and active `scan`/`fixed` vs legacy motorized `run` mode.
- [ ] **Minor remaining checks:** `--fast-cap` freshness on a real RF switch flip (helmet turned 30°); `--mavic` CP maths on RX1 only with `--fast-cap`; `band_scan.py` open-buffer sweep (~16 s → ~3–4 s).

## Completed Recently (Nov 23–26)

- [x] **Repo reorganization** (23 Nov) + **Pi `~/mavic_finder` mirrored to repo layout** (25 Nov).
- [x] **3 antennas on 2× HMC849A switches (RX1)** wired, leak-checked (`--el-ctrl 0` confirmed, 19 dB drop), calibrated upside down on table (`--upside-down`, measured-pitch row keys, `--regrid`), and worn left/right verified (25 Nov).
- [x] **Fast open-buffer libiio capture (`--fast-cap`, `--lock-ms 6`)**: fixed mode 0.95 → 0.40 s/update; scan FPV lock 0.275 → 0.079 s/read (~0.20 s per L/R).
- [x] **MSP OSD + CRSF radio buttons** (`CH10` B1, `CH5` B2 via `MSP_RC`) + **systemd boot service** (`helmet-scan.service`) + `helmet_scan.args` + non-overwriting logs (25–26 Nov).
- [x] **Blind 5.8 GHz scan** with switches, 5925 MHz upper bound, `steady()` burst rejection, lock elevation, and Pi BMI160 IMU logging (`--mount=-y+x+z`) (25–26 Nov).
