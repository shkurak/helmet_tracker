# Drone Blackbox Logging Truncation Findings — SpeedyBee F405 V3 (6–7 Dec 2026)

Root-cause investigation, SD card write-latency benchmarks, and controlled bench isolation tests explaining why Betaflight Blackbox stopped recording mid-flight during the 6 Dec 2026 field test (`LOG00019.BFL` at `18.5 s`, `LOG00020.BFL` at `147.4 s`) while the helmet Raspberry Pi recorded all 9.5 minutes with zero drops.

---

## 1. Hardware & Configuration Inspected

- **Drone / FC:** `BALUMBA`, `SPBE SPEEDYBEEF405V3`, `Betaflight 2025.12.5 (7348054f2) STM32F405`
- **Loops & Sensors:** BMI270 @ 3.2 kHz (`pid_process_denom = 1`), DPS310 baro, u-blox M10 GPS on `UART6` (`57600`, `gps_provider = UBLOX`, `gps_auto_config = ON`), CRSF/ELRS RX on `UART2` (`feature TELEMETRY` ON), VTX Tramp on `UART1` (`debug_mode = VTX_TRAMP`), MSP/Bluetooth on `UART3`/`UART4`, ESC telemetry on `UART5`.
- **Shared SPI2 Bus (key hardware constraint):**
  - `sdcard_spi_bus = 2` (`SDCARD_CS = A15`)
  - `max7456_spi_bus = 2` (`OSD_CS = B12`, `OSD: MAX7456 (30 x 16)`, `vcd_video_system = PAL`)
  - Active DMA: `DMA1 Stream 3: SPI_SDI 2`, `DMA1 Stream 4: SPI_SDO 2`.
- **MicroSD Card:** `Manufacturer 0x9f, 30434304 kB, 08/2025, v0.0, '00000'` (unbranded 32 GB OEM SDHC card), FAT32, `32 KB` clusters, 4 MiB-aligned (`start = 8192` sectors), `25.0 GiB` free, pre-allocated `4.0 GiB` `FREESPAC.E`.

---

## 2. Forensic Analysis of Field Logs (`LOG00019.BFL` & `LOG00020.BFL`)

Both `.BFL` files were left at exactly `4,194,304` bytes (`4 MiB` pre-allocated chunk from `FREESPAC.E`) with trailing `0xFF` and no `End of log` marker because Betaflight halted logging mid-flight.

| Flight | File | Blackbox Rate & Fields | Sustained Rate | Halted At | Sector Drops Before Halt | Gap Range | `vbat` at Halt |
|---|---|---|---|---|---|---|---|
| Pack 1 | `logs/field_2026-12-06/LOG00019.BFL` | `1/4` (800 Hz), 53 fields | `33.2 KB/s` | **18.54 s** (`630,272 B` = 1,231 sectors) | **22** (~1 every 0.8 s) | `12.8–258.5 ms` | `20.5 V` (OK) |
| Pack 2 | `logs/field_2026-12-06/LOG00020.BFL` | `1/8` (400 Hz), 46 fields (`gyrounfilt`, `rpm` off) | `15.9 KB/s` | **147.40 s** (`2,395,136 B` = 4,678 sectors) | **15** (~1 every 10 s, starting `t = 27.0 s`) | `16.6–189.6 ms` | `20.3 V` (OK) |

**Key forensic observations:**
1. **Every single corruption occurred on a 512-byte sector boundary** (`off % 512` between `1` and `45` on all 37 drops across both flights), proving whole 512-byte sectors were dropped when Betaflight’s small RAM cache overflowed during multi-tens-to-hundreds-of-ms SD write stalls.
2. **Not vibration or voltage sag:** Pack 1 already suffered two sector drops (`32.5 ms` at `t = 2.00 s`, `12.8 ms` at `t = 3.17 s`) **while sitting motionless on the ground** before takeoff (`t = 4.19 s`), and `vbat` was > 20 V at both cutoffs.
3. **True 10 Hz GPS confirmed:** In `LOG00020.BFL` (`t = 10..140 s`), all `1,282` GPS `G` frames (`100.0%`, `1,281 / 1,281` consecutive pairs) contained fresh u-blox M10 coordinates + 3D `GPS_velned`, with median `Δt = 99.5 ms` (`p10 = 87 ms`, `p90 = 123 ms`), at a cost of only **`0.19 KB/s`** (independent of `blackbox_sample_rate`).
   - Across `0.1 s` GPS steps, even a `2g` turn has `≤ 2.5 cm` linear midpoint sag and `< 5 mm` cubic Hermite error using `GPS_velned` — raw `gyro` and `acc` are **not** needed to interpolate position between GPS fixes.

---

## 3. Measured Blackbox Byte Budget (`LOG00020.BFL`)

Compressed per-group byte costs measured directly from the clean first 24 s of `LOG00020.BFL`:

| Field group | B/frame | at `1/8` (400 Hz) | at `1/16` (200 Hz) | Kept in light profile? |
|---|---:|---:|---:|---|
| `pids` (11) | 9.16 | 3.58 KB/s | 1.79 KB/s | No |
| `debug[0..7]` (`VTX_TRAMP`) | 8.13 | 3.18 KB/s | **1.59 KB/s** | Yes *(largest remaining item)* |
| `accSmooth` (3) | 5.20 | 2.03 KB/s | 1.02 KB/s | No |
| `motors` (4) | 4.18 | 1.63 KB/s | 0.82 KB/s | No |
| `imuQuaternion` (3) | 3.34 | 1.30 KB/s | **0.65 KB/s** | **Yes** |
| `gyroADC` (3) | 3.00 | 1.17 KB/s | 0.59 KB/s | No |
| `core` (`loop+time+hdr`) | 2.70 | 1.05 KB/s | **0.53 KB/s** | Always on |
| `rcCommand` (4) | 1.51 | 0.59 KB/s | **0.29 KB/s** | **Yes** |
| `setpoint` (4) | 1.50 | 0.59 KB/s | 0.29 KB/s | No |
| `vbat + amperage` (2) | 1.03 | 0.40 KB/s | **0.20 KB/s** | **Yes** |
| `baroAlt` (1) | 0.53 | 0.21 KB/s | **0.10 KB/s** | **Yes** |
| `rssi` (1) | 0.53 | 0.21 KB/s | 0.10 KB/s | No |
| **GPS `G` frames (10 Hz)** | *20.2 B/fix* | **0.19 KB/s** | **0.19 KB/s** | **Yes** |

- **Light profile total (`1/16`, no gyro/acc/pids/setpoint/motors/rssi/servos):** **`3.55 KB/s`** (~4.5× lighter than Pack 2, ~9.3× lighter than Pack 1; **~2.1 MB** per 10-minute flight, fitting in one 4 MiB block).
- **Ultra-light (if also disabling `debug` and tracking VTX power via EdgeTX AUX channel + `amperage`):** **`1.96 KB/s`** (~1.2 MB per 10 min).

---

## 4. SD Card Synchronous Write-Latency Benchmark (PC USB Reader)

Non-destructive `O_SYNC` sequential write tests on `/media/ivan/BLACKBOX` (temp file deleted afterward):

| Write Size (`O_SYNC`) | Throughput | Median | p95 | p99 | Max | Stalls > 50 ms | Stalls > 100 ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| **Apacer (`0x9f`) — 512 B sync** *(single sector / `CMD24`)* | **81.8 KB/s** | 2.06 ms | 4.36 ms | **93.65 ms** | **104.04 ms** | **21 / 512 (4.1%)** | **2** |
| **Apacer (`0x9f`) — 4 KB sync** | 1,183.9 KB/s | 2.76 ms | 5.64 ms | 7.97 ms | 9.27 ms | **0 / 1024** | **0** |
| **Apacer (`0x9f`) — 32 KB sync** *(1 cluster)* | 4,416.3 KB/s | 6.20 ms | 10.64 ms | 11.43 ms | 12.70 ms | **0 / 256** | **0** |
| **Goodram (`0x27`, `'SD32G'`) — 512 B sync** *(8 Dec)* | **169.6 KB/s** | 2.44 ms | 5.22 ms | **7.59 ms** | **23.31 ms** | **0 / 512 (0.0%)** | **0** |
| **Goodram (`0x27`, `'SD32G'`) — 4 KB sync** *(8 Dec)* | 513.9 KB/s | 6.85 ms | 15.14 ms | 20.82 ms | 33.41 ms | **0 / 1024** | **0** |
| **Goodram (`0x27`, `'SD32G'`) — 32 KB sync** *(8 Dec)* | 2,744.2 KB/s | 7.81 ms | 19.14 ms | 21.24 ms | 27.07 ms | **0 / 256** | **0** |

**Interpretation:**
- **Do NOT change the filesystem:** Betaflight `afatfs` only supports FAT16/FAT32, and both cards are optimal (`FAT32`, `4 MiB` partition alignment `start = 8192`, clean `4 GiB` `FREESPAC.E`).
- The Apacer (`0x9f`) card handles 4 KB+ writes effortlessly (`max 12.7 ms`, ideal for goggles DVR), **but** stalls **~95–104 ms on ~4% of 512-byte single-sector commits** due to internal NAND page read-modify-write.
- The Goodram (`0x27`, Phison) card had **12× lower 512 B p99 (`7.59 ms`) and `0` stalls > 50 ms** even while 99.8% full, making it a decisive test of whether eliminating SD 512 B stalls alone can fix Betaflight's SPI2 conflict.

---

## 5. Controlled Bench Isolation Tests (SpeedyBee F405 V3, 6S LiPo `22.5–25.0 V`, Props OFF)

Testing with `blackbox_mode = ALWAYS` on the bench reproduced the exact `FATAL` lockup and isolated the root cause cleanly:

| Bench Test | SD Card | Analog OSD (`MAX7456` on SPI2) | Blackbox Config | SPI2 DMA Config | Result (`MSP_SDCARD_SUMMARY` / `sd_info`) |
|---|---|---|---|---|---|
| **Test 1** *(7 Dec)* | Apacer (`0x9f`) | **ON** (`MAX7456 30×16`) | `1/16` light (~3.5 KB/s), `ALWAYS` | `dma SPI_SDO 2 0` (default) | Opened 4 MiB log → **`state=FATAL` in < 15 s** |
| **Test 2** *(7 Dec)* | Apacer (`0x9f`) | **ON** (`MAX7456 30×16`) | `1/16` light (~3.5 KB/s), `ALWAYS` | `dma SPI_TX 2 NONE` | **`state=FATAL` in < 25 s** *(Note: `dma show` confirmed Betaflight `sdcard_spi` still grabs `DMA1 Stream 3/4` internally!)* |
| **Test 3** *(7 Dec)* | Apacer (`0x9f`) | **OFF** (`feature -OSD`) | `1/16` light (~3.5 KB/s), `ALWAYS` | default (`SPI2 DMA` active) | **Survived 269 s (4.5 min) cleanly — `state=READY`, `lastErr=0`, `CPU=40%`, `0` late GYRO/PID cycles** |
| **Test 4** *(8 Dec)* | **Goodram (`0x27`)** | **ON** + **`25.0 Hz` MSP crosshair (`cmd 85`) + craft (`cmd 11`) + pilot (`0x3007`) stress** | `1/16` light (~3.5 KB/s), `ALWAYS` | default (`SPI2 DMA` active) | Survived `~176 s` idle OSD + **`102.1 s` of 25 Hz OSD stress (`2,553` updates, `0` MSP errors)** = **`278 s` (`4.6 min`) total** → **still hit `state=FATAL`** (`CPU` spiked to `56%`, goggles flashed `CPU OVERLOAD`; `SYSTEM` task `max=2,341 us` / `18,454` late, `OSD` `255` late) |

**Confirmed root cause (Betaflight Issue `#12583`):**
- Lowering Blackbox rate (`1/16` + disabling gyro/acc/pids/motors) **and** switching to a 12× lower-latency Phison `0x27` SDHC card (`0` stalls > 50 ms) extended survival ~18× (`< 15 s → 4.6 min`), **but STILL hit `state=FATAL` under active 25 Hz OSD updates**.
- With `MAX7456` silenced (`feature -OSD`), even the slow `0x9f` card logged 4.5 minutes cleanly with `0` errors.
- **Conclusion:** On SpeedyBee F405 V3 running Betaflight with analog OSD ON, no SD card or rate reduction 100% eliminates SPI2 collisions on 6–10 min flights. A permanent onboard fix requires either **offloading Blackbox off SPI2** (`blackbox_device = SERIAL` on free `UART3`, e.g. ESP32-C3 internal flash or OpenLager) or **swapping the FC** to a non-shared SPI design (SpeedyBee F405 V4 / 16 MB+ onboard flash).
- **Separate CPU headroom finding (8 Dec):** With `pid_process_denom = 1` (`3.2 kHz` PID on STM32F405), idle CPU is already `41%` (`38.3%` in GYRO+FILTER+PID), so SD SPI2 stalls trigger `CPU OVERLOAD` warnings in the goggles (`max_cpu = 56%` at 2 s polling). Setting `pid_process_denom = 2` (`1.6 kHz` PID) drops idle CPU to `~25%`.

**Operational bench gotchas observed:**
- **USB-only power:** After inserting the SD card, USB-only power reported `SD-CARD: Startup failed`; booting on 6S LiPo initialized `FS: Ready` reliably.
- **`osd_displayport_device = NONE` side effect:** Setting this automatically clears `feature OSD` in Betaflight; restoring `osd_displayport_device = AUTO` does **not** re-enable it — you must explicitly run `feature OSD` and verify `OSD: MAX7456 (30 x 16)` in `status`.

---

## 6. Current Saved FC State (Updated 8 Dec 2026)

The drone (`BALUMBA`) was left flight-ready with `OSD: MAX7456 (30 x 16)`, `SD-CARD: FS: Ready` (Goodram `0x27`), `DSHOT300` + `dshot_bidir = ON`, and `CPU: 24%` (`cycle_us = 624`, `1.6 kHz` PID) confirmed:

```text
feature OSD
set pid_process_denom = 2
set blackbox_sample_rate = 1/16
set blackbox_mode = NORMAL
set blackbox_disable_pids = ON
set blackbox_disable_setpoint = ON
set blackbox_disable_motors = ON
set blackbox_disable_gyro = ON
set blackbox_disable_gyrounfilt = ON
set blackbox_disable_acc = ON
set blackbox_disable_rpm = ON
set blackbox_disable_rssi = ON
set blackbox_disable_servos = ON
set max7456_clock = NOMINAL
set osd_displayport_device = AUTO
dma SPI_TX 2 0
```

---

## 7. Action Plan Before Next Field Test

1. **Zero-hardware redundancy (must-do before flying):**
   - Enable **EdgeTX CRSF SD Logs** on the radio (arm-switch triggered, `0.1–0.2 s` interval) and bump **ELRS Telemetry Ratio to `1:8` or `1:16`** (default `1:64`/`1:128` throttles GPS to ~0.5–1 Hz). FC already has `feature TELEMETRY` ON with `lat_long`, `altitude` (baro `Alt`), `ground_speed`, `heading`, `pitch`, `roll` enabled — and EdgeTX logs all RC channels including the VTX-power AUX switch (`vtx 0..2`). Sync the radio RTC before flight.
2. **SD card cleanup & upgrade:**
   - Pull/inspect bench logs `LOG00021.BFL`–`LOG00024.BFL` (verify `LOG00023.BFL` had 0 sector drops during its 269 s OSD-off run and check crash timestamps of `LOG00021`/`LOG00024`), then delete them from the card.
   - Replace the generic `0x9f` (`'00000`) card with a genuine **SanDisk / Samsung 8–32 GB Class 10 / A1 SDHC** card (formatted FAT32, 32 KB clusters, full overwrite, let FC sit 10 s after boot to generate `FREESPAC.E`) and verify lower 512 B sync p99 latency on PC before flying.
3. **Confirm armed logging stability with OSD ON:**
   - Do a 5-minute props-off armed test on the bench (or short hover test) with `blackbox_mode = NORMAL` + `feature OSD` ON + the new SD card to verify post-boot `1/16` logging survives with 0 sector drops.
4. **Update offline BFL parser for disabled motors:**
   - Make `motor[0]` optional in `experiments/field_2026-12-06/analyze_field_20261206.py` (line 232 `i_names.index("motor[0]")` assumes `blackbox_disable_motors = OFF`) and add a parser for EdgeTX `.csv` telemetry logs as fallback ground truth.
5. **Permanent onboard fix (if armed OSD+SD test still stalls even on a brand-name card):**
   - Add an external **Serial Blackbox logger (`blackbox_device = SERIAL`, `115200` baud)** on a free UART (`UART3` if unused; `UART4` is built-in Bluetooth) — e.g. **OpenLager (~3 g)** or a tiny **ESP32-C3 + microSD** — completely bypassing SPI2 while keeping full 10 Hz Blackbox + MAX7456 analog OSD; **or** migrate the quad to an FC without shared OSD/SD SPI (e.g. **SpeedyBee F405 V4** or an FC with 16 MB onboard SPI flash).
