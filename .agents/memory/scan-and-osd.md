# Helmet Scan Mode, OSD, Pi IMU & Boot Service

## Blind 5.8 GHz Scan & Lock (`src/head_app.py scan`, `src/band_scan.py`)

- **Sweep:** 18 steps (`5640–5928 MHz`, default `--scan-stop 5925` to exclude a friend's E8 5945 VTX; override with `--scan-stop 5960` if needed), 16 MHz step, 12 ms captures @ 20 MS/s, ~16–18 s per sweep with `iio_readdev`.
- **Floor & classifier (`docs/findings/band_scan.md`):**
  - Per-bin median across sweep steps builds the floor automatically (no blank capture needed).
  - Candidates above 3% smoothed excess: width < 10 MHz & peaky > 2.5 → **FPV** (snapped to channel table, then burst-checked); otherwise CP contrast > 5 → **Mavic**; else ignored (`wide`).
  - **Burst rejection (`band_scan.steady()`, `STEADY = 0.75`):** FPV dwell split into twelve 1 ms blocks; ≥ 9/12 must sit within 3 dB of capture SNR, else rejected as `"burst"` (eliminated false FPV entries near a Mavic; `captures/false_fpv_2026-11-25/README.md`).
  - Offline detection limits: FPV to −18 dB (dDB within 2 dB to −14 dB), Mavic to −5 dB in-burst.
- **Lock loop (`scan_lock()`):**
  - Cycles one antenna per capture (`az0`, `az1` × `--el-every`, then `el`); each azimuth capture pairs with the other antenna's latest capture (same gain only).
  - **FPV fast lock (`--lock-ms 6`, uncommitted 26 Nov):** opens a persistent RX1-only libiio buffer (`LockPluto`) for 6 ms captures at lock start and closes it on returning to search (`iio_attr`/`iio_readdev` fail while open). Live field rate: ~0.079 s/read, L & R each ~0.195 s, el ~0.39 s, OSD row 2 ~10 Hz. First 0.5 ms blocks after switching verified fresh within 0.1–0.2 dB.
  - **Lock weak threshold (`--lock-snr 3`, uncommitted 26 Nov):** Search lists FPV from `--thr - --hyst` (6 dB), lock holds down to 3 dB.
  - **Known open issue:** A Mavic that hops > 10 MHz (`TOL`) between sweeps can briefly appear twice in the list; unlocking (`B2` out) drops weak entries cleanly.

## Active Bug: Scan Auto-Gain (`AutoGain`) Hunting (26 Nov Field)

- `AutoGain` drops 10 dB when any capture peak ≥ 0.50 FS (`DROP_AT`) and raises 10 dB (up to `--gain`) when all peaks < 0.10 FS (`RAISE_BELOW`).
- **Bug:** At close range, `AutoGain` oscillates `56 ↔ 46 dB` every antenna pair (peak ~0.54 at 56, 0.07 at 46), causing every elevation capture to be discarded due to gain mismatch.
- **Current field workaround (`helmet_scan.args` on Pi):** `--no-agc --gain 50 --el-cal cal/head_el_worn_model_20261126.json`.

## OSD & Radio Buttons (`src/head_app.py`: `Osd`, `Panel`)

- **Interface (since 25 Nov):** Generic MSP OSD module with CRSF RX on Pi `/dev/serial0` (115200 baud). Replaces the earlier OSD setup and planned C3 button box.
- **Protocol:** RAM-only MSP (never send `EEPROM_WRITE`). Text row 1 = OSD name element (`cmd 11`, ≤ 16 chars uppercase), crosshair (`cmd 85`, idx 2), row 2 = `MSPv2 0x3007` (`Osd.set_row2`, `LL    RR` calibrated antenna levels, 12 Hz text rate `TEXT_S = 0.083`).
- **Buttons (`MSP_RC` cmd 105 polled every 20 ms):**
  - `B1` = `CH10` (`AUX6`, radio `SF`, momentary): rising edge > 1700 µs (release < 1300 µs for 100 ms) → next source.
  - `B2` = `CH5` (`AUX1`, radio `SE`, latching): high = lock, low = search.
- **Search OSD line (16 chars):** `2:3 F 5806 24 ?.` (`?` = missed last sweep, next miss drops it silently; `.` / `:` = sweep tick; no direction arrow during search).
- **Lock OSD:** Bearing (`+` / `>` = turn right), crosshair column + row (`±EL_ROWS` for `U`/`D` in scan mode), last char `U` (> +5°), `-` (−5…+5°), `D` (< −5°), row 2 `LL    RR`.
- **Gotcha:** `/dev/ttyACM0` on the Pi is the **Pluto console**, not the OSD.

## Helmet IMU on Pi (`src/imu_pi.py`)

- BMI160 on I2C bus 1 (`0x68`; `CS` → 3V3, `SAO` → GND soldered; OLED `0x3C` removed 25 Nov).
- **Mount:** `--mount=-y+x+z` (pass with `=` for argparse). Heading `+` = turning right (CW from above, opposite to C3 yaw), pitch `+` = nose up, roll `+` = right side down (≈ ±180° upside down).
- 200 Hz headerless FIFO drained every 20 ms in a background thread; `dt` uses measured FIFO rate (~197.4 Hz). Verified 1:1 against table IMU over 55° tilt and ±90° pan (0 overflows, 0 errors).
- In `head_app scan --imu`: gyro calibration retries every 10 s without blocking scan (leave helmet still ~2 s after power-on); every lock capture logs `{heading, turn, rate, pitch, roll, ok}` plus full 12-block + 32-bin spectrum detail (~580 B/record).

## Pi Layout & Boot Service

- Since 25 Nov, Pi `~/mavic_finder` mirrors the repo layout (`src/`, `bench/`, `cal/`, `logs/`, `captures/`). Old flat files + Pi-only `OSD_CONTROL.md` archived in `~/mavic_finder/old_flat_20261125/`.
- **Systemd service:** `src/helmet-scan.service` → `src/helmet_scan.sh` (waits for Pluto `usb:...`, selects newest `cal/head_curve_<date>_<time>.json` + matching `head_el_...`, appends one-line overrides from untracked `helmet_scan.args`, restarts every 5 s). First sweep starts ~48 s after boot; `head_app` logger uses `_2`/`_3` suffixes so offline clock repeats never overwrite logs.
- **Always stop before manual runs:** `sudo systemctl stop helmet-scan`.
- **Shell gotcha:** Never run `pkill -f` / `pgrep -f` with an unanchored pattern inside `ssh` (matches the ssh shell itself); anchor with `^python3`.
