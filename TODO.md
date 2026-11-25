# TODO

## On the Raspberry Pi (needs Pi + Pluto + HackRF tone)

- [ ] **Fast capture test** (written 23 Nov, not run). Switch update is 0.67 s now, of which 2 x 12 ms is samples.
  1. Bindings: `python3 -c "import iio; print(iio.version)"`; if missing `sudo apt install python3-libiio`
     (libiio 0.2x API; v1.0 bindings differ and `df_live.FastCapture` would need porting).
  2. Copy `experiments/fast_cap_test.py`, `df_live.py`, `head_app.py` to the Pi (keep the 22 Nov `.bak` files).
  3. HackRF tone on (`tone.py 45 600`, 5820 MHz), Pluto at fc 5819.5, then `python3 fast_cap_test.py 2` and `... 1`:
     - ms per capture: iio_readdev vs open buffer (expect ~0.2 s vs ~12-15 ms) and with the tone maths.
     - freshness: after each CTRL flip, how many refills still show the old antenna's level. Must be <= kbufs
       (that many are thrown away in `FastCapture.read`); if more, raise the drop count.
  4. Bench check: `head_app.py fixed --cal cal/head_curve_20261122_1424_switch.json --switch-rx1 17 --fc 5819.5
     --tone 0.5 --gain 56 --fast-cap` (and `--mavic` with the drone). Compare update time and angles with the
     22 Nov bench log (`logs/head_fixed_20261122_1411.jsonl`, 0.67 s/update).
  5. If the maths (measure_cp on the Pi Zero) is now the slow part, time it separately before changing anything.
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
