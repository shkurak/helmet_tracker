# AGENTS.md

Concise technical reference for AI coding agents working in `mavic_finder`. Read this first before exploring `docs/` or editing `src/`.

## 1. Project Overview & Current System (as of 30 Nov 2026)

Goal: **GPS-independent 5.8 GHz drone bearing & elevation cue** overlaid on analog FPV goggles (analog FPV video + DJI Mavic 3 O3), telling the wearer which way to turn their head toward the drone.

The project evolved through several prototypes; **do not confuse historical motorized-head or Wi-Fi Yagi docs with the current build**:

- **Active Helmet (production, fixed antennas — no motors, no C3, no OLED):**
  - **Compute:** Raspberry Pi Zero 2 W (Pi OS Lite Trixie arm64), repo mirrored at `~/mavic_finder`.
  - **SDR:** PlutoSky R2 (AD9363, Zynq 7020) over USB OTG data (`usb:...` via `iio_info -s`, powered externally on DEBUG USB-C / JP5). **RX2 is hardware-dead (−23 dB since 22 Nov 2026)**; all antennas share **RX1**.
  - **RF front end (3 antennas, 2 cascaded HMC849A SPDT switches):**
    - `SW1` (`CTRL` = BCM `GPIO17`, pin 11; `RFC` → Pluto `RX1`): `CTRL 0` (`--el-ctrl 0`) = elevation antenna (+20° up), `CTRL 1` = feeds `SW2` `RFC`.
    - `SW2` (`CTRL` = BCM `GPIO24`, pin 18): `CTRL 0` = `az0` (right antenna when worn), `CTRL 1` = `az1` (left antenna when worn).
    - Both switches: `VCC` = Pi 3V3, `EN` = GND.
    - *Planned next upgrade (30 Nov):* 4-antenna symmetric elevation pair via an **HMC7992 SP4T** switch (`docs/HMC7992.pdf`).
  - **OSD & Radio Buttons:** OSD on Pi `/dev/serial0` (115200, MSP). Crosshair + text row 1 + row 2 (`MSPv2 0x3007`); radio buttons polled via `MSP_RC` (105): `B1` = `CH10` (`SF`, next source), `B2` = `CH5` (`SE`, latching lock/search).
  - **Helmet IMU:** BMI160 on Pi I2C bus 1 (`0x68`), mount orientation `--mount=-y+x+z`, logged during scan lock (`src/imu_pi.py`).
  - **Boot service:** `src/helmet-scan.service` → `src/helmet_scan.sh` → `src/head_app.py scan` (reads optional untracked `helmet_scan.args` for field overrides).
- **Calibration Table (bench only):**
  - Repurposed 2-axis servo head (`FT6335M` pan + `DS3218MG` tilt + BMI160) driven by an **ESP32-C3** running `firmware/pan_jog/pan_jog.ino` over **Wi-Fi UDP** (`src/c3.py`).
  - The helmet is calibrated **upside down** on the table (`head_app.py cal --upside-down --no-imu ...`).
- **Phone TX Generator (bench/field test source):**
  - `android/` Java app (`mavicfinder.hackrftx`) driving a HackRF over USB OTG for CW/burst/sweep test signals + GPS/accel logging.

## 2. Repository Map

| Path | Status | Purpose |
|---|---|---|
| `src/head_app.py` | **Active (main)** | All-in-one Pi app: `scan` (production), `cal` (table calibration + `--regrid`), `fixed`, and legacy `run` (motorized head). |
| `src/band_scan.py` | **Active** | 5.8 GHz blind band sweep + FPV/Mavic classifier + `steady()` burst rejection + `--sim` offline simulator. |
| `src/df_live.py` | **Active** | Pluto capture (`iio_readdev` + `FastCapture` libiio buffer), wideband/tone/band/CP measurements, monotonic curve fitting & lookup. |
| `src/imu_pi.py` | **Active** | Pi I2C BMI160 200 Hz FIFO driver (relative heading, pitch, roll). |
| `src/c3.py` | **Active** | ESP32-C3 table controller client (Wi-Fi UDP default; legacy SPI). |
| `src/helmet_scan.sh`, `src/helmet-scan.service` | **Active** | Helmet Pi systemd boot launcher. |
| `src/head_web.py` | **Active (bench)** | Local HTTP control UI on Pi `:8080`. |
| `src/df_web.py`, `src/df_web.html`, `src/pattern_sweep.py`, `src/pluto_band.py`, `src/fpv_video_decode.py`, `src/pluto_video_live.py` | **Support tools** | Standalone DF meter/web UI, manual sweep, band power meter, PAL video decoder/viewer. |
| `bench/` | **Active (bench)** | Hardware verification, calibration, and Pi deploy tools: `deploy_pi.sh`, `switch_states.py`, `table_track.py`, `imu_vs_table.py`, `chain_compare.py`, `hackrf_cw.py`, `part_solve.py`, `snr_test.py`, `swap_solve.py`. |
| `tests/` | **Active (tests)** | Offline stdlib `unittest` suite (also `pytest`-compatible): sign conventions, MSP/OSD, calibration geometry, RF switch routing, `AutoGain`, `df_live` DSP, `band_scan`/`steady()`, `imu_pi`, `c3`, `head_web`. |
| `firmware/pan_jog/` | **Active (table)** | ESP32-C3 calibration table firmware (Wi-Fi UDP + OTA + bench `tools/`). |
| `android/` | **Active (test TX)** | Android Java HackRF TX + session logger app (`mavicfinder.hackrftx`). |
| `mount/` | **Git submodule** | OpenSCAD models & STLs (separate git repo; see Section 5). |
| `cal/` | **Data** | Saved calibration grids (`head_grid_*.json`), azimuth curves (`head_curve_*.json`), elevation curves (`head_el_*.json`). |
| `docs/hardware/current_helmet.md` | **Current spec** | Authoritative wiring, pinout, and Pi setup for the active helmet. |
| `docs/hardware/helmet_wiring.md` | **Historical** | Chronological bring-up log (old motorized head, SPI/UART, early fixed helmet). |
| `docs/findings/`, `docs/field_tests/`, `docs/plans/` | **Research & logs** | Dated measurements (`three_antennas.md`, `band_scan.md`, `2026-11-26_helmet_scan_checklist.md`, `pluto_side_snr.md`, etc.). |
| `experiments/` | **Offline analysis** | One-off research scripts & datasets (e.g. `fade_2026-11-27/` PAL picture jitter, `mavic_snr_2026-11-20/`, early Wi-Fi meter). |
| `captures/` | **Data (mostly ignored)** | Raw IQ captures (`*.cs8`, `raw_*.npz` gitignored) and analysis READMEs. |
| `logs/` | **Data** | JSONL/text session logs (many tracked; avoid grepping blindly across `logs/`). |
| `legacy/` | **Archived** | Superseded Oct HackRF/Wi-Fi scripts and Nov motorized-head scripts. Do not build new features on these. |
| `reference/` | **Ignored** | Local third-party downloads/schematics/STLs (only `reference/README.md` is tracked). |

## 3. Canonical Sign & Coordinate Conventions

Sign flips have caused multiple past bugs. Verify every change against this table:

| Quantity | Convention | Where enforced |
|---|---|---|
| `head_app` internal bearing / `angle` / `pan` | **`+` = left** (matches C3 pan sign) | `src/head_app.py` (`SHOW_SIGN = -1`, `angle()`, `grid_row()`) |
| **OLED / OSD display** (`Osd.lock`, `Oled.lock`) | **`+` and `>` = source to the right** (turn right); **`-` and `<` = left** | `src/head_app.py` (`brg = SHOW_SIGN * brg`) |
| **Worn helmet azimuth antennas** (`--switch-rx1 17 --switch-az 24 --el-ctrl 0`) | `az0` (`SW2=0`) = **right** antenna, `az1` (`SW2=1`) = **left** antenna; `dDB = az0 - az1` | `src/head_app.py` (`Antennas`, `SwitchedRx`, `measure_ants`, `scan_lock`) |
| **OSD row 2 (`LL    RR`)** | Left antenna (`az1`) first, right antenna (`az0`) second; balanced by curve `dDB(0°)` so equal = ahead | `src/head_app.py` (`scan_lock`) |
| **Elevation (`d_el` / `head_el_*.json`)** | `d_el = level(el) - mean(az0, az1)` (dB); `angle_deg` **`+` = source above helmet front**; OSD `U` (> +5°), `-` (−5..+5°), `D` (< −5°) | `src/head_app.py` (`save_el_cal`, `measure_ants`, `scan_lock`) |
| **Upside-down table cal (`--upside-down`)** | Raw points saved unflipped; `grid_row` uses `pan - src_az`, `row_keys` uses `2*elev - pitch`, `save_el_cal` negates `elev - pitch` | `src/head_app.py` (`grid_row`, `row_keys`, `save_el_cal`) |
| **Pi BMI160 IMU (`src/imu_pi.py`, `--mount=-y+x+z`)** | `heading` **`+` = turning right** (CW from above, **opposite** to C3 yaw); `pitch` **`+` = nose up**; `roll` **`+` = right side down** (≈ ±180° upside down) | `src/imu_pi.py` |
| **C3 calibration table (`firmware/pan_jog`)** | `pan` / `yaw` **`+` = left** (`PAN_SIGN = -1`); `tilt` / `pitch` **`+` = platform nose up** | `firmware/pan_jog/pan_jog.ino` |
| **Standalone 2-ch `src/df_live.py`** (pre-RX2-fault) | `RX1` = left, `RX2` = right; `dDB = P1 - P2` (> 0 = source left); cal `angle_deg` `+` = right | `src/df_live.py` |

## 4. Hardware & Bench Safety Rules

1. **DC-grounded patch antennas:** The 5.8 GHz patches measure 0 Ω center-to-shell. **Never** enable HackRF antenna-port power or a bias-tee on their coax, and verify DC-blocking capacitors on any new RF switch board (e.g. HMC7992 eval clones).
2. **Calibration table tilt safety (helmet upside down):**
   - **Never send a hardcoded first tilt pulse** (e.g. `p 2080`). Always read the live IMU pitch first and derive/ramp from the current position.
   - **Do not command below ~1660 µs** with the helmet upside down (past balance, the helmet drops onto the bottom stop and the servo cannot lift it back).
3. **Pluto power & USB:** Never power the PlutoSky R2 through the Pi's OTG port (causes USB brownout `error -71` and wedges Pi USB until reboot; never unbind `dwc_otg`). Power Pluto via DEBUG USB-C or JP5 pin 1 (≤ 5.5 V).
4. **Exclusivity on the Pi:** `helmet-scan.service` holds the Pluto USB device, GPIOs 17/24, and `/dev/serial0`. Always run `sudo systemctl stop helmet-scan` before manual `head_app.py`, `switch_states.py`, `band_scan.py`, or `head_web.py` runs.
5. **Pluto open libiio buffer (`FastCapture` / `LockPluto`):** `iio_attr` and `iio_readdev` fail while a libiio buffer is open—close the buffer first or use `FastCapture.set_attr()`.
6. **OSD (`/dev/serial0`):** RAM-only MSP updates—**never** send `EEPROM_WRITE`/save. On the Pi, `/dev/ttyACM0` is the **Pluto console**, not the OSD.
7. **Always verify RF pickup/leaks** (unscrew one antenna at a time with `bench/switch_states.py`, expect ≥ 15 dB drop) before trusting a new RF switch or wiring change.

## 5. Engineering, Git & CAD Conventions

- **Simplest working system first:** Add hardware/complexity only when measured evidence proves a problem exists. Always do a quick **paper estimate / link budget** before proposing bench rewiring.
- **One physical change per bench step:** Drive bench sessions one wiring/config change at a time, report the numbers + interpretation, and update the relevant `docs/findings/*.md` file. State plainly if an earlier claim turns out wrong.
- **Git commits:**
  - **Commit only when the user asks** (never auto-commit). Stage only your intended paths (`git commit -- <paths>`).
  - Never commit secrets (`firmware/pan_jog/wifi_secrets.h`), large raw captures (`*.cs8`, `*.iq`, `captures/**/raw_*.npz`), or `.bak*` files.
  - Keep names project-scoped (`mavicfinder.*`); never pull personal/work names or domains from global git config into code, docs, or commits.
- **`mount/` submodule (3D parts):**
  - `mount/` is a separate git repository. Commit inside `mount/` first (verify `mount/` local git `user.name`/`user.email` first), then bump the submodule pointer in the parent repo separately.
  - **Fasteners:** Use only **M3×8, M3×12, M3×20** (except M8 tilt axles) unless physically impossible. From 30 Nov 2026: **DIN 912 hex socket heads** with flush **counterbores** (~6.5 mm × 3.2 mm + 3.4 mm clearance), **no countersinks** (remember socket length is measured *under* the head—recheck tap depths).
  - **Printing:** User prints with supports on a Bambu Lab A1—design for compact function first, do not add cones/extra depth solely to avoid supports.
  - **OpenSCAD:** Use `openscad-nightly` (Manifold backend, ~100× faster than system OpenSCAD) for exports and clearance checks.

## 6. Offline Verification, Pi Deploy & Build Commands

Run all commands from the repository root (`mavic_finder/`):

```bash
# Offline unit tests (no Pluto or Pi needed; stdlib unittest, ~1 s)
python3 -m unittest discover -s tests -v

# Offline scan/lock simulation (no Pluto or Pi needed; keys: 1 = B1 next, 2 = B2 lock/search)
python3 src/head_app.py scan --cal cal/head_curve_20261126_0921.json \
    --panel keys --switch-rx1 17 --switch-az 24 --el-ctrl 0 \
    --sim "fpv:5806:5:+3,mav:5780:0:-2"

# Offline band scan simulator
python3 src/band_scan.py --sim "fpv:5806:-8:+3,mav:5780:0:-2"

# Offline curve rebuild from a saved calibration grid
python3 src/head_app.py cal --regrid cal/head_grid_20261126_0921.json

# Deploy updated files to the Pi with py_compile + md5sum verification (use --host <pi-ip> on hotspot, --restart to bounce service)
bench/deploy_pi.sh
bench/deploy_pi.sh --host <pi-ip> --restart src/head_app.py src/df_live.py

# Field option overrides on the Pi (read by src/helmet_scan.sh, untracked)
ssh helmet 'echo "--no-agc --gain 50" > mavic_finder/helmet_scan.args && sudo systemctl restart helmet-scan'

# ESP32-C3 calibration table firmware (needs firmware/pan_jog/wifi_secrets.h)
arduino-cli compile --upload -p /dev/ttyACM0 \
    --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc,PartitionScheme=no_fs firmware/pan_jog

# Android HackRF TX app (offline Gradle build)
cd android && ./gradlew assembleDebug --offline
```

## 7. Project Memory & Key Active Docs

- **Shared agent memory (current technical notes by subsystem):** `.agents/memory/INDEX.md`
- **Local machine & personal notes (gitignored, if present):** `.agents/local.md` (SSH aliases, Wi-Fi/hotspot IPs, local tool paths, sourcing, workspace/account boundaries)
- Current hardware & pinout: `docs/hardware/current_helmet.md`
- Active open work & known bugs: `TODO.md`
- 3-antenna switch bring-up, upside-down cal & elevation beam: `docs/findings/three_antennas.md`
- Blind band scan algorithm & burst rejection: `docs/findings/band_scan.md`, `captures/false_fpv_2026-11-25/README.md`
- Field test procedure & OSD legend: `docs/field_tests/2026-11-26_helmet_scan_checklist.md`
- FPV lock dDB jitter (PAL picture modulation): `experiments/fade_2026-11-27/README.md`
- Pluto-side SNR proposal (parked unless needed): `docs/plans/pluto_side_snr.md`
