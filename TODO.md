# TODO

## On the Raspberry Pi (needs Pi + Pluto + HackRF tone)

- [x] **Fast capture** (written 23 Nov, tested and in use 25 Nov). `sudo apt install python3-libiio` (0.26) on the Pi.
  Pi Zero 2 W, 12 ms at 20 MS/s: iio_readdev 160-180 ms per capture; open buffer 66 + 22 ms (4 channels),
  34 + 16 ms RX1 only (USB-bound, ~28 MB/s); tone maths 131 ms for both channels, ~65 for RX1 only. Freshness by a
  20 dB gain step: kbufs 1 = first refill already new (43 ms), kbufs 2 = first one stale. Now: `--fast-cap`,
  `--kbufs 1` default, kbufs - 1 thrown away, RX1 only with `--switch-rx1`, tone maths RX1 only.
  Fixed mode, 3 antennas, helmet still: **0.40 s per update instead of 0.95**, same readings (bearing -6.5 vs -6.0,
  dDB +3.4 vs +2.8, sd 0.9 both). The web page's "Fixed: left/right" uses it.
  - [ ] Still to check: a real switch flip (not a gain step) with a clear level difference, e.g. helmet turned 30 deg.
  - [ ] `--mavic` with `--fast-cap` (CP maths on RX1 twice now, could be halved too).
- [ ] Recalibrate the switch curve away from the metal whiteboard, or outdoors (~10 m).
- [ ] **3 antennas, 2 switches** (written 25 Nov, mock-tested only). Wiring: switch 1 CTRL GPIO17 (pin 11), RFC → RX1,
  one port = elevation antenna (20° up), the other → switch 2 RFC; switch 2 CTRL GPIO24 (pin 18), its ports = the
  azimuth pair (az0 = CTRL 0, az1 = CTRL 1). Both switches VCC from Pi 3V3, EN to GND.
  1. Copy `head_app.py` and `bench/switch_states.py` to the Pi (keep the 22 Nov `.bak` files).
  2. Signal on every antenna (bench, HackRF tone 5820 ~3 m, Pi on the charger): `bench/switch_states.py --tone 0.5`.
     All 4 combinations well above noise (22 Nov: ~31 dB SNR at 3 m). Then `--loop`, unscrew one antenna at a time:
     its combinations must drop ≥ 15 dB (22 Nov: the board alone picked up 10-20 dB).
  3. Switch positions on the stand (helmet on the table, source straight ahead, away from the whiteboard): at table
     pan −30 / 0 / +30, run switch_states. The switch-1 level whose pair agrees at every pan = elevation antenna →
     `--el-ctrl`; the other pair: which is az0/az1 = left/right from the pan sign. Tilt ±10 as a check: the
     elevation antenna gains against the pair when the source appears higher.
  4. Table cal: `head_app.py cal --no-imu --switch-rx1 17 --switch-az 24 --el-ctrl N --tone 0.5 --tilt-lo -15
     --tilt-hi 15 --tilt-step 5` → azimuth curve (dDB = az0 − az1) + `cal/head_el_<time>.json` (dEl vs source
     elevation, per tilt row from the IMU pitch). Each point now takes 3 captures (~1 s with iio_readdev).
  5. `fixed ... --el-cal cal/head_el_<time>.json`: bearing + elevation (OLED `E+12`, OSD L/M/H).
