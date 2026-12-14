# Wireless ESP32-C3 Calibration Table

Since 18 Nov 2026 the helmet has fixed antennas (no motors) and the former 2-axis motorized head (`firmware/pan_jog/pan_jog.ino`) serves exclusively as the **bench calibration table**.

## Link, Firmware & OTA

- **Transport (`src/c3.py`):** Wi-Fi UDP (default since 18 Nov; legacy SPI still in code): command/state port **4210**, 1 Hz hello broadcast on **4211**, 100 Hz binary state frames (2 frames/packet, CRC-16/XMODEM), numbered commands resent until acked. Once a client IP is known, pass `--c3-host <ip>` if hello broadcasts are missed.
- **OTA updates:** Wi-Fi stays on continuously (tries home Wi-Fi, then hotspot; credentials in gitignored `firmware/pan_jog/wifi_secrets.h`). Send `U` to disable motors and print IP, then flash anytime via `espota.py -i <ip-or-helmet-c3.local> -a <OTA_PASS> -f build/pan_jog.ino.bin`. (`espota.py` may end with `Unexpected response '688'` even though the flash succeeded; C3 reboots ~10–20 s later, rollback auto-confirms after 10 s.)
- **Cable flash:** `arduino-cli compile --upload -p /dev/ttyACM0 --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc,PartitionScheme=no_fs firmware/pan_jog` (always keep `PartitionScheme=no_fs` for the 2×2 MB OTA slots).
- **Network reliability:** Table C3 dropped off Wi-Fi/rebooted 3 times across 24–26 Nov (once likely supply dip on bottom stop, once weak hotspot RSSI −71 dBm → keep phone hotspot next to the table for 100 fps / 0 lost).

## Servos, IMU & Calibration Motion

- **Hardware:** `GPIO0` = DS3218MG tilt servo (200 Hz PWM), `GPIO1` = FT6335M pan servo (50 Hz PWM, 0–360° positional over 500–2500 µs, `PAN_SIGN = -1`, `1500 µs = pan 0`), `GPIO8/9` = BMI160 I2C (`0x68`). Servos powered from dedicated 5–6 V XL4015 buck + ≥ 1000 µF bulk cap + common GND.
- **Table IMU axes (updated 21 Nov):** Pitch = `−atan2(ay, az) − 0.9`, pitch rate = `−gyro X` (platform tilted around Y-Z axis).
- **Pan settle & speed:** 2° pan step overshoots ~60% and rings at 7–10 Hz for ~0.8 s. `head_app cal` defaults to step-and-wait (`--sweep-speed 0 --still 0.01 --lead 0.5`), gating on yaw RMS only (C3 pitch has complementary-filter creep after pan jolts), achieving 0.002–0.009° yaw shake (~1.8 s/point).
- **Always use `--no-imu` for helmet table calibration:** The C3's tilt stabiliser was tuned empty and oscillates under the helmet's weight. Note `e1` snaps the pan servo immediately to pan 0 at full speed.

## Upside-Down Helmet Tilt Map & Safety Rules (26 Nov)

- **Helmet sits upside down** on the table (`roll ≈ ±179°`, `helmet IMU pitch ≈ table pitch + 1.4°`).
- **Load & linkage play:** Under helmet load, platform moves ~1.5–2.2° per servo degree (vs 1.04 empty) and has significant linkage play/deadband (2–5° normally; 180–300 µs slip observed 26 Nov — check horn screw / rod ends).
- **Measured level (after 26 Nov ~09:40 linkage refit, approaching from below):** `p 1791 µs` → table `+0.3°`, helmet IMU `+1.0°` (pre-refit level was `1770–1775 µs`, 5° nose-up `1797 µs`). Because play shifts the pulse-to-angle map by 2–3°+, always verify angles with the live helmet IMU (`imu_pi.Bmi160().raw()` works read-only even while `helmet-scan` runs).
- **Reliable upside-down range:** **`~1690–1970 µs`** (platform −13…+35°, source 17° below to 31° above helmet front). Firmware limits `1330–2275 µs` are much wider than safe helmet limits.
- **SAFETY RULES:**
  1. **Never send a hardcoded first tilt pulse** (e.g. `p 2080` jumped from −6° to +49° near hands on 26 Nov). Always read live IMU pitch first and interpolate/ramp gently from the current position.
  2. **Never command below ~1660 µs with the helmet upside down:** past balance the helmet drops onto the bottom stop (−28…−37°) and the servo cannot lift it back; abort and set limp (`p 0`) if pitch moves < 1° over 80 µs.
