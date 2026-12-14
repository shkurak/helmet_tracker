# Android HackRF TX App (`android/`)

Java-only Android app (`mavicfinder.hackrftx`, no Kotlin/NDK) driving a HackRF One over USB OTG as a portable CW / burst / frequency-sweep test beacon + field GPS/accelerometer logger.

## Build & Setup

- **Toolchain:** AGP 8.13.2, Gradle 8.14.5, JDK 21. Build offline: `cd android && ./gradlew assembleDebug --offline`.
- **Naming rule:** Package/app ID is strictly `mavicfinder.hackrftx` (project-scoped only).
- **USB / Throughput limits:**
  - HackRF USB ID `1d50:6089`, 500 mA OTG accepted, firmware `n_250816`.
  - Phone USB bulk ceiling is ~28.5 MB/s (~14 MS/s), so 20 MS/s fails; **CW uses 2 MS/s** (4 MB/s steady, zero drops) and **burst mode uses 10 MS/s / 9 MHz** (20 MB/s).
  - Stop/start crash fix already in `HackRF.java`: cancelled `UsbRequest`s must be reaped via `requestWait()` before closing.
  - Note: Burst mode transmits cleanly (10/40/10 ms spacing verified by matched filter) but is ~25 dB too weak in power spectral density compared to CW at 5.8 GHz.

## Modes, Intents & Field Logging

Control over `adb` (used by `src/df_live.py --freqs` and `src/pattern_sweep.py`):

```bash
# Start CW / bursts / stop
adb shell am start -n mavicfinder.hackrftx/.MainActivity --es tx cw --ei gain 47 --ez amp true
adb shell am start -n mavicfinder.hackrftx/.MainActivity --es tx stop

# In-place retune (no stream restart, ~0.1-0.2 s)
adb shell am start -n mavicfinder.hackrftx/.MainActivity --es freq 5819.5

# Standalone frequency sweep (no adb needed in field; pair with df_live --phone-sweep --dwell)
adb shell am start -n mavicfinder.hackrftx/.MainActivity --es sweep 5750:5870:40 --ei dwell 500
adb shell am start -n mavicfinder.hackrftx/.MainActivity --es sweep off

# Session logging toggle (writes tx.csv, gps.csv, acc.csv on common Unix ms clock)
adb shell am start -n mavicfinder.hackrftx/.MainActivity --es log start
```

- **Log path on phone:** `/sdcard/Android/data/mavicfinder.hackrftx/files/logs/<timestamp>/` (analyzed by `experiments/gps_compare.py`).
- **Rotation fix:** `android:configChanges` is set in `AndroidManifest.xml` so rotating the phone no longer restarts the activity or kills an active sweep/log.
- **RF notes:** Keep Pluto LO offset from HackRF CW center (Pluto DC leak ~18 dB); HackRF clock sits ~−16…−26 ppm and shifts ~8 ppm across restarts (`df_live --search 0.2` tracks it).
- **MIUI / Android restrictions:** `pm grant`, `cmd wifi connect-network`, `settings put system user_rotation`, and remote taps are blocked by MIUI — user grants runtime permissions / taps on screen directly. Plugging the phone into the same laptop USB bus as the Pluto can drop the Pluto off USB (use a powered hub).
