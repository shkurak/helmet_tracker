# Pan-tilt head: open items

Last updated 2026-11-01 (parts ordered). The model is `pan_tilt_v3.scad` (committed 4f1a650); see `README.md` for how it works.

## Plan (as of 1 Nov)

1. **While the parcels travel (expected ~3–5 Nov):**
   - Buy the local items below.
   - Optionally order the foot print now (it depends only on the motor).
   - Prepare the Pi's microSD card: Raspberry Pi OS Lite 64-bit, SSH and Wi-Fi set in the imager, I2C on.
2. **Pi arrives:** boot it headless over Wi-Fi. Pluto on the OTG port, check `iio_info`. Run `df_live.py` and measure
   updates/s at `--ms 52` and `--ms 12`.
3. **IMU + OLED arrive:** wire both to the Pi's I2C (4 wires, shared bus). OLED shows the bearing line; read the BMI160.
4. **Servo arrives:** measure it (table below), update `pan_tilt_v3.scad`, re-run the clearance sweep, export, and send all
   STLs to the print service.
   - Before the servo: a pan-only head with the `level_table` instead of the yoke and platform (README, "Without
     the servo"). Print it with the foot, the Pluto holder and the antenna parts; it depends only on the motor
     (measure `shaft_l` and `boss_h` first).
5. **Prints arrive:** assemble (README), bench checks (below), then tracking on the table: servo + stepper from the DF.

## Ordered (1 Nov)

| Part | Seller | Price | Status |
|---|---|---|---|
| Servo DS3218MG 180° | [Robostore, Prom](https://prom.ua/ua/p2522076225-servoprivid-ds3218mg-180.html) | 650 ₴ | ordered |
| IMU GY-BMI160 (Bosch 6-axis) | [Naletay, Prom](https://prom.ua/ua/p2577281887-modul-giroskop-akselerometr.html) | 84 ₴ | ordered |
| OLED 0.96" 128×64 SSD1306, I2C | [Naletay, Prom](https://prom.ua/ua/p1651544100-oled-lcd-zhk.html) (same parcel) | 135 ₴ | ordered |
| Raspberry Pi Zero 2 W | [MiniBoard](https://miniboard.com.ua/mini-komp-yuteri/954-606-raspberry-pi-zero-2-w.html) | 2 495 ₴ | ordered |

On arrival, check:
- the servo comes with a round 25T aluminium horn;
- the Pi has the pin header soldered (otherwise solder one);
- the OLED is the 4-pin I2C version.

Why the BMI160 and not the BNO085 (decided 1 Nov): the magnetometer of a 9-axis board is useless next to the stepper magnet, and on the
table no IMU is needed at all (bearing = pan steps + DF angle). Upgrade to the BNO085
([Naletay](https://naletay.com.ua/ua/p2813648283-modul-bno085-vysokotochnyj.html), 1 254 ₴) only if the helmet tests show a need.

## Still to buy (local shops)

- [ ] 2 × M8×25 bolts + 2 × M8 nuts.
- [ ] M3 screws and nuts (list in README).
- [ ] 4 × 4 mm countersunk wood screws.
- [ ] 470–1000 µF / ≥10 V capacitor for the servo's 5 V, plus the TMC2209 VM capacitor already planned.
- [ ] microSD 16–32 GB A1.
- [ ] micro-USB OTG adapter (micro-USB male to USB-A female) for the Pluto cable.
- [ ] Female-female jumper wires.
- [ ] Small heatsink for the Zero 2 W.
- [ ] 5 V ≥2.5 A micro-USB supply, or use the power bank.
- [ ] 2 × SMA right-angle adapters, 1 × right-angle USB cable for the Pluto.
- [x] 2 × 608-2RS bearings (already have).

## To measure (then update the variables in `pan_tilt_v3.scad`)

| Variable | What | Assumed now |
|---|---|---|
| `shaft_l` | motor shaft length above the face | 24 mm |
| `boss_h` | height of the round boss on the motor face | 2 mm |
| `srv_top_to_flange` | servo case top (spline end) to the underside of the ears | 14 mm |
| `srv_ear_pitch`, `srv_ear_gap` | servo ear hole spacing, along and across | 49.5 × 10 mm |
| `srv_top_to_horn` | servo case top to the outer face of the fitted horn | 6 mm |
| `horn_t` | horn thickness | 3 mm |
| `crank_r` | radius of the horn hole the pushrod will use | 20 mm |
| `srv_l`, `srv_w`, `srv_h`, `srv_shaft_from_end` | servo case size and spline position | 40.5 × 20.5 × 40.5, 10 mm |
| `ant_d_mid` (`antenna_mount.scad`) | panel depth 5 mm in from the top and bottom edges, in the middle of the width: the pocket walls assume a pyramid from 13 at the edges to 15 at the centre | 13.3 mm |
| — | panel and Pluto weights (balance, servo load) | unknown |
| — | M8 bolt head and nut size, if not 13 mm | 13 mm |

## To print

- [ ] **Foot:** can be printed now; it depends only on the motor.
- [ ] **Everything else:** after the servo measurements are in the model.
  - Parts: yoke, platform, pushrod, pluto_holder, washer × 4, antenna_half × 2, one `antenna_adapter_NN`
    (start with ±20, the bench squint), antenna_cap × 2.
- [ ] **Antenna fit test (sent to print 2 Nov, files in `v3_stl/printed/`):** one `antenna_half` + one `antenna_cap` (~25 g). Check the panel fits
  the pocket (the back pyramid), the cap clamps it with no play, and the SMA + right-angle adapter clear the frame.
  - Material and settings: PETG, 0.2 mm layers, 4 walls, 25–30 % infill.

## To design

- [x] **Antenna mount** (`antenna_mount.scad`, 1 Nov): base per squint (±10, ±15, ±20) + cap clamping each panel top
  and bottom. Clearance checked on the head at −10…+60°.
- [ ] Pluto fixing and SMA cable routing (right-angle adapters at the panels), BMI160 place, room for 4 panels later.
- [ ] Case for the ESP32-C3, TMC2209 and capacitors.
- [ ] Cable management across the pan axis (pan range limit vs cable twist).
- [ ] Helmet interface (after table tests).

## To check after assembly

- [ ] Shaft fit in the D-bore (drill 5 mm if tight).
- [ ] The 608 bearings press into the seats snugly; ream them if tight.
- [ ] The platform swings freely after the M8 bolts are tightened.
- [ ] The pushrod pivots swing freely, with no play.
- [ ] Panels have no play after the cap screws are tightened (else a strip of thin foam tape in the pocket).
- [ ] Servo centre = +25° tilt; check the range −10…+60° and no binding.
- [ ] Servo current peaks don't reset the ESP32 (separate 5 V port or capacitor).

## Firmware / tests

- [ ] Servo PWM from the ESP32-C3 (3.3 V signal, check the DS3218 accepts it).
- [ ] BMI160 read-out (I2C) on the platform, plus a Mahony/Madgwick filter for tilt and turn rate.
- [ ] Serial protocol for pan + tilt; calibration sweep; fast "catch" pan when the drone leaves the sector.

## Later stage: DF on a relay drone (bench version first)

The idea: the bearing is overlaid on the analog FPV video of a relay drone, and its operator yaws the drone toward the Mavic. There's no GPS, so only the relative bearing is used. Bench version now, drone later:

- [x] Parts for the bench version ordered (Pi Zero 2 W, OLED, BMI160); see "Ordered" above.
- [ ] Raspberry Pi runs the DF instead of the PC: Pluto on USB, the same `df_live.py` processing.
  - Paper estimate for a Pi Zero 2 W: the current 52 ms capture is ~8 MB per update, about 1 update/s.
  - A 12 ms capture (one Mavic 10 ms frame) is ~2 MB, about 4–5 updates/s.
  - Measure this on the bench.
- [ ] The OLED (128×64, I2C, `luma.oled`) on the Pi stands in for the drone video. Show only what an analog OSD could
  show: a few lines of text, an arrow, the angle and the level. The same text line later goes to ArduPilot.
- [ ] With the drone: the Pi sends the text to ArduPilot over UART (MAVLink STATUSTEXT), and the flight controller's OSD
  draws it in the message panel.
- [ ] Radio plan of the drone: no 5.8 GHz transmitters on board (the Mavic is at 5819.5 MHz). Its own video and control
  go on other bands, such as 1.2–1.3 GHz or 3.3 GHz.
- [ ] Power: 5 V 3 A BEC for the Pi and the Pluto.
- [ ] Fixed mount for the Pluto and the two panels on the frame (no pan-tilt).
