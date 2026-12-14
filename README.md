# GPS-Independent Drone Bearing Indicator (`mavic_finder`)

Passive 5.8 GHz direction-finding system worn on a helmet to help an FPV pilot keep directional antennas pointed toward a drone **without GPS or drone telemetry**. It detects **5.8 GHz analog FPV video** and **DJI Mavic 3 (O3)** downlinks, computes azimuth (and coarse elevation) by amplitude comparison across squinted directional patch antennas, and overlays a live turn cue and crosshair onto analog FPV goggles via an OSD (MSP).

> Working with an AI coding agent? See [AGENTS.md](AGENTS.md) for current architecture, sign conventions, safety rules, and offline test commands.

## Current Hardware Architecture (Fixed Helmet)

The prototype moved from an early 2.4 GHz HackRF Wi-Fi test and a motorized pan-tilt head to a **fixed 3-antenna helmet** (no motors on the helmet; the 2-axis servo rig is now a wireless bench calibration table):

- **Helmet unit:**
  - **Raspberry Pi Zero 2 W** running `src/head_app.py scan` at boot (`src/helmet-scan.service`).
  - **PlutoSky R2 (AD9363)** SDR over USB OTG data (external 5 V power on DEBUG USB-C / JP5). All antennas share **RX1** (RX2 was damaged on 22 Nov 2026).
  - **3× 5.8 GHz squinted patch antennas** switched into RX1 via **2 cascaded HMC849A SPDT RF switches** (`GPIO17` selects elevation antenna vs azimuth switch; `GPIO24` selects right `az0` vs left `az1`). *(Next upgrade under evaluation: 4-antenna symmetric elevation pair via an HMC7992 SP4T switch.)*
  - **OSD** on `/dev/serial0` (MSP, 115200 baud) injecting the bearing arrows, angle, elevation letter, L/R levels, and crosshair into the goggle video, and forwarding two radio switches (`CH10` = next source, `CH5` = lock/search) via `MSP_RC`.
  - **BMI160 IMU** on Pi I2C (`0x68`, mount `-y+x+z`) logging helmet heading, pitch, and roll during lock.
- **Calibration table (bench):** ESP32-C3 (`firmware/pan_jog/`) + FT6335M pan servo + DS3218MG tilt servo + BMI160 over Wi-Fi UDP (`src/c3.py`). The helmet is calibrated upside down on the table (`--upside-down`).
- **Test TX source:** Custom Android app (`android/`, `mavicfinder.hackrftx`) driving a HackRF over USB OTG for CW, burst, and swept-frequency field/bench tests, plus laptop `hackrf_transfer` replays.

See [docs/hardware/current_helmet.md](docs/hardware/current_helmet.md) for wiring, pinouts, and Pi configuration.

## Repository Layout

| Path | Purpose |
|---|---|
| `src/` | Active helmet & Pluto software: `head_app.py` (`scan`/`cal`/`fixed`/`run`), `band_scan.py`, `df_live.py`, `imu_pi.py`, `c3.py`, `head_web.py`, `helmet_scan.sh`, `helmet-scan.service`, plus video/band helpers. |
| `bench/` | Hardware bench tests, solvers, and Pi deploy: `deploy_pi.sh`, `switch_states.py`, `table_track.py`, `imu_vs_table.py`, `chain_compare.py`, `hackrf_cw.py`, `part_solve.py`, `snr_test.py`, `swap_solve.py`. |
| `tests/` | Offline unit tests (`python3 -m unittest discover -s tests -v`) covering DSP, sign conventions, OSD/MSP, calibration grids, RF switch routing, IMU, and C3 framing. |
| `firmware/` | ESP32-C3 firmware (`firmware/pan_jog/`) for the calibration table + serial/Wi-Fi bench tools. |
| `android/` | Android HackRF TX generator & GPS/IMU session logger (`mavicfinder.hackrftx`). |
| `mount/` | Git submodule with OpenSCAD models and exported STLs for the helmet mounts, switch enclosure, and calibration table. |
| `cal/` | Calibration grids (`head_grid_*.json`), azimuth curves (`head_curve_*.json`), and elevation curves (`head_el_*.json`). |
| `docs/` | Hardware specs (`hardware/`), dated bench/RF findings (`findings/`), field test reports & checklists (`field_tests/`), plans (`plans/`), and prior art ([docs/research.md](docs/research.md)). |
| `experiments/` | Offline DSP analyses (e.g. `fade_2026-11-27/`, `mavic_snr_2026-11-20/`, and the initial 2.4 GHz Wi-Fi meter `wifi_bearing_meter.py`). |
| `captures/` | Raw IQ captures (`*.cs8` and large `raw_*.npz` gitignored) and capture notes. |
| `logs/` | Recorded bench, calibration, and field JSONL logs. |
| `legacy/` | Superseded early HackRF/Wi-Fi scripts (`early_rf_2026-10/`) and motorized-helmet helpers (`motor_helmet_2026-11/`). |

## Quick Start

### Dependencies

- **Laptop (offline analysis & simulation):** `python3 -m pip install -r requirements.txt` (core: `numpy`; optional: `matplotlib`, `scipy`, `Pillow`).
- **Helmet Pi:** `sudo apt install python3-numpy python3-libiio python3-gpiod python3-smbus2 python3-serial libiio-utils` (see [requirements.txt](requirements.txt) and [docs/hardware/current_helmet.md](docs/hardware/current_helmet.md)).

### Offline Tests & Simulation (No Hardware Required)

Run the offline unit test suite (`unittest`, no extra test dependencies required):

```bash
python3 -m unittest discover -s tests -v
```

Test the full search/lock UI and band classifier on a laptop using keyboard stand-ins (`1` = next source, `2` = toggle lock/search):

```bash
python3 src/head_app.py scan \
    --cal cal/head_curve_20261126_0921.json \
    --panel keys --switch-rx1 17 --switch-az 24 --el-ctrl 0 \
    --sim "fpv:5806:5:+3,mav:5780:0:-2"
```

Run the standalone simulated band sweep or rebuild calibration curves from a saved grid:

```bash
python3 src/band_scan.py --sim "fpv:5806:-8:+3,mav:5780:0:-2"
python3 src/head_app.py cal --regrid cal/head_grid_20261126_0921.json
```

### Helmet Pi Service

On the Pi (`~/mavic_finder` mirrors the repo layout):

```bash
sudo cp src/helmet-scan.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now helmet-scan

# Watch live status
journalctl -u helmet-scan -f

# Stop before running manual bench/calibration commands
sudo systemctl stop helmet-scan
```

Extra CLI overrides (e.g. `--no-agc --gain 50` or `--brg-avg 1`) can be placed on one line in `helmet_scan.args` (gitignored) at the repo root on the Pi, then `sudo systemctl restart helmet-scan`.

### Bench Calibration & Checks

- **Verify all 4 RF switch states & antenna isolation:** `python3 bench/switch_states.py --tone 0.5`
- **Table calibration (helmet upside down, FPV band):** see [docs/findings/three_antennas.md](docs/findings/three_antennas.md)
- **Web control UI on Pi (`:8080`):** `python3 src/head_web.py`

## Key Documentation

| Document | Topic |
|---|---|
| [AGENTS.md](AGENTS.md) | Concise architecture, sign conventions, hardware safety rules, and commands |
| [TODO.md](TODO.md) | Active bugs, upcoming hardware/DSP work, and recent milestones |
| [docs/hardware/current_helmet.md](docs/hardware/current_helmet.md) | Active fixed-helmet wiring, pinouts, RF switches, MSP OSD, and Pi setup |
| [docs/findings/three_antennas.md](docs/findings/three_antennas.md) | 3-antenna switched RX1 bring-up, upside-down calibration, azimuth nulls, and elevation beam |
| [docs/findings/band_scan.md](docs/findings/band_scan.md) | 5.8 GHz blind band scan algorithm, detection limits, and FPV vs Mavic classification |
| [captures/false_fpv_2026-11-25/README.md](captures/false_fpv_2026-11-25/README.md) | Burst-rejection (`steady()`) fix for false FPV detections near a Mavic |
| [docs/field_tests/2026-11-26_helmet_scan_checklist.md](docs/field_tests/2026-11-26_helmet_scan_checklist.md) | Field test plan, OSD legend, and range/delay/multi-drone checks |
| [experiments/fade_2026-11-27/README.md](experiments/fade_2026-11-27/README.md) | Root cause of FPV lock dDB jitter (PAL 50 Hz picture modulation) and interleaved-capture analysis |
| [docs/plans/pluto_side_snr.md](docs/plans/pluto_side_snr.md) | On-Pluto C SNR computation design (parked unless faster update rate is needed) |
| [docs/research.md](docs/research.md) | Initial prior-art survey, off-the-shelf comparisons, and architectural trade-offs |
| [docs/hardware/helmet_wiring.md](docs/hardware/helmet_wiring.md) | Historical bring-up log (motorized pan-tilt head, UART/SPI migration, early fixed helmet) |

*Historical note:* The very first 2.4 GHz HackRF + Yagi Wi-Fi AP proof-of-concept lives in [experiments/wifi_bearing_meter.py](experiments/wifi_bearing_meter.py) and [experiments/rf_capture_2026-10-09/REPORT.md](experiments/rf_capture_2026-10-09/REPORT.md), and the October HackRF/Wi-Fi survey scripts are archived in `legacy/early_rf_2026-10/`.
