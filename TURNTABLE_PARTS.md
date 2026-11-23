# Turntable parts list

For automatic pattern sweeps (and later a rotating-antenna test), written 19 October 2026. Design: NEMA17 stepper
turns a plate on a turntable bearing; an MT6701 magnetic sensor on the axis reads the real plate angle; an ESP32-C5
drives the TMC2209 and reports the angle to the laptop. Everything that turns (patches, Pluto) rides on the plate;
only USB and power go down. Turn within ±180°, no slip ring.

Speeds: precise sweeps need almost nothing; a continuous slow sweep runs at ~2°/s; a rotating-antenna test with the
Mavic's 10 ms frames and a 40° beam needs 500–1000°/s (80–170 rpm), which the NEMA17 manages and a hobby servo doesn't.

## Status

| Part | Choice | Status | Notes |
|---|---|---|---|
| Stepper | NEMA17 17HS4401, 0.42 N·m, 1.7 A, 4-pin connector | **on hand, works** (Beegreen, 506 ₴) | |
| Driver | TMC2209 StepStick (v2.0) | **on hand, works** (31 Oct) | runs **1/32** with MS1/MS2 at GND (not 1/8); 100 µF+ across 12 V still missing; never unplug the motor while powered |
| Angle sensor | MT6701 module, 14 bit, I2C/SSI | to find | listings often say "(AS5600)": check the chip on the photo |
| Magnet | diametrically magnetised disc, ~6×2.5 mm | to find | only if the MT6701 module comes without one; axial magnets don't work |
| Controller | ESP32-C5 board with an external antenna connector (U.FL/IPEX) | **ESP32-C3 on hand, used for now** | user's choice (Wi-Fi 6, antenna connector). The C5 is dual-band: keep its Wi-Fi on **2.4 GHz** in the field, 5 GHz would sit next to the 5.8 GHz patches |
| Bearing | turntable ("lazy susan") bearing, 120–150 mm | to find | carries the load; the motor only turns the plate |
| Power | 12 V: power bank + 12 V USB-PD trigger cable, or a 12 V 2 A supply | to find | |
| Belt (optional) | GT2 closed belt + 20T/40T or 20T/80T pulleys | optional | only if the direct-driven plate holds badly against wind |
| Plate, horn/coupler | plywood or 3D print, 5 mm shaft coupler | to make | |

Goal for the rest: one seller, since delivery is at least 100 ₴ per parcel.

## Prices found so far (19 Oct, check stock before ordering)

- TMC2209: 3dparts.com.ua (Two Trees v2.0) 240 ₴ in stock; Screwmaker (MKS v2.0) 255 ₴ in stock; 3dtrade (BTT) from
  226 ₴. A LERDGE TMC2209 at 300 ₴ shows "beegreen" as the seller on Prom.ua (unconfirmed); Beegreen would combine
  with the motor parcel.
- MT6701 module: MegaShara / IT Electronics on Prom.ua 132.90 ₴ in stock; Radio Construct on Rozetka 159 ₴.
- AS5600 module (fallback, 12 bit): 1wire.com.ua, Bigl ~112 ₴.
- AS5048A: module only at DARSTAR (1 350 ₴, from Poland); elsewhere the bare chip — rejected.
- ESP32-C5: not searched in Ukraine yet (Waveshare ESP32-C5-Zero exists; check for an IPEX version).

## One-seller search (19 Oct)

No Ukrainian shop found with everything. Beegreen has none of TMC2209 / MT6701 / ESP32-C5. arduino.ua has no
magnetic angle sensor. No Prom.ua seller with an MT6701 also sells an ESP32-C5.

**IT Electronics** (Poltava, Prom.ua, itelectronics.biz; 91% of 7 400 reviews, 14-day returns) covers most of it, in stock:

| Part | Listing | Price |
|---|---|---|
| Driver | TMC2209 stepper driver module for 3D printer (p2588847342; generic, 2 reviews, 2.5★) | 163.48 ₴ |
| Angle sensor | MT6701QT I2C module (p2238376599) or MT6701-I2C (p2357828080, 132.90 ₴); no description, magnet not mentioned: ask in the chat | 135.08 ₴ |
| 12 V | 12 V Type-C PD voltage trigger (p2466016334) | 57.33 ₴ |
| ESP32 with IPEX (if not the C5) | ESP32-WROOM-32U DevKit 38pin CH9102X (p2848944999), 2.4 GHz only | 304.57 ₴ |
| IPEX antenna | Antenna with 2.4G WiFi IPEX SMA cable (p1926343443) | 64.58 ₴ |

No ESP32-C5, no diametric magnet, no GT2 and no large bearing there.

ESP32-C5 with an external antenna connector, found:
- arduino.ua: Waveshare ESP32-C5-Zero (prod8628): IPEX-1 + ceramic antenna with switch chip, **389 ₴, "expected"**
  (not in stock; "Notify" button). Same shop: 2.4 GHz IPEX1 antenna (prod6231), GT2 belts and 20T 5 mm pulleys,
  WITRN 12 V PD cable, TMC2208 UART (would do: StallGuard not needed with the MT6701).
- arduino.ua: WeAct ESP32-C5-A 599 ₴ in stock, but it is a WROOM-1 module (PCB antenna, no connector): rejected.
- Prom.ua: Seeed XIAO ESP32-C5 (kabelok 895 ₴, under order); LILYGO T-Dongle-C5 (FluxFly 1150 ₴, few pins);
  ESP32-C5-DevKitC-1 (LUXOR.uno 1850 ₴; RCS Components Kyiv 973 ₴ + VAT, 21–31 days), PCB antenna unless "-1U".

Re-checked 20 Oct for an ESP32-C5 **with a connector, in stock now**: none in Ukraine. In stock but no connector:
LILYGO T-Dongle-C5 (ceramic antenna), ESP32-C5-DevKitC-1 at LUXOR.uno (PCB antenna), WeAct C5-A at arduino.ua.
RCS Components (Kyiv): DevKitC-1, Olimex C5 boards, bare WROOM-1U-N8R8 modules, all 21–31 days or none.
Fastest with a connector: **XIAO ESP32-C5 at platka (Prom.ua p3140309526), 915 ₴, ships from 27.10** (U.FL, FPC
antenna included, 8 MB flash / 8 MB PSRAM per reviews); arduino.ua C5-Zero 389 ₴ when it arrives.
AliExpress (20 Oct, sale prices in UAH from the search page; item pages need a browser to see store/variants):
- **Seeed XIAO ESP32-C5** item 1005011942553708, ~471 ₴, 234 sold, 5★ — first choice (U.FL only, FPC antenna,
  8 MB flash + 8 MB PSRAM, native USB). Other XIAO C5 listings 417–675 ₴.
- Waveshare ESP32-C5-Zero item 1005012282164485, ~378 ₴, 57 sold (IPEX + ceramic, switch; 4 MB, no PSRAM).
- ESP32-C5-DevKitC-1U N8R8 item 1005010573292352, ~1044 ₴, 44 sold (official layout, large, pricey).
Don't run its Wi-Fi with nothing on the U.FL (5 GHz without a load can damage the PA).

Bearing: 150×150 mm swivel plate for TV / furniture ("swivel turntable mechanism 150x150"), 230–400 ₴ on Prom.ua
(FurniBaza 232.65, ArkaPlast 299), also in hardware stores: buy locally, no parcel.

Order decided 19 Oct (ESP32 postponed): IT Electronics, one parcel: TMC2209 (p2588847342) + **MT6701QT** (p2238376599:
QFN board with SSI/ABZ pads, photo shows a magnet beside it; the 132.90 ₴ MT6701-I2C is the SOP-8 MT6701CT with only
I2C/analog and no magnet in the photo) + 12 V PD trigger (p2466016334) ≈ 356 ₴ + delivery. Cross-checked by the sellers
found for several parts on Prom.ua: only IT Electronics and ZNAKOMO had driver + sensor + PD trigger, ZNAKOMO dearer
(TMC2209 750 ₴). Bearing: local hardware store. GT2: none at IT Electronics; if needed later, Ardi (TMC2209 147 ₴,
GT2 44 ₴) or arduino.ua.

Magnet: none found as "diametric" in Ukraine; Prom AS5600 kits "with magnet" exist (Printek, out of stock).
Ring magnets (arduino.ua D6-d2-H2) are usually axially magnetised: don't work.

## Bench, 31 October: first spin

Motor 17HS4401 + generic TMC2209 + ESP32-C3, sketch `firmware/turntable_spin_test/` (one turn each way).

- Coils found with a meter (~1.5–2 Ω per pair); coil polarity only sets the direction, the pairing must be right.
- Wiring: EN GPIO4 (LOW = on), STEP GPIO5, DIR GPIO6, VDD 3V3, common GND, MS1/MS2 to GND, PDN/UART open.
  C3 pins to avoid: GPIO2/8/9 (boot), 18/19 (USB), 11–17 (flash); GPIO3/7/10 free for the MT6701.
- **Microstepping:** MS1/MS2 measure 0 V, yet 1600 steps turned 90°: this board runs 1/32. **6400 steps = 360°**,
  checked by eye, exactly one turn each way (0.056° per step).
- **12 V PD trigger:** doesn't start when already wired to the driver. Plug the trigger into the power bank first, then
  connect its wires to VM/GND. Off: unplug 12 V first, then USB.
- Vref set ~0.6 V to start (~0.4 A by I ≈ 0.71 × Vref). No capacitor on VM yet: short runs, no load until it's fitted
  (47–470 µF, ≥ 25 V; buying in ~2 days).
- Flashing from this PC: `~/.local/bin/arduino-cli` 1.5.1, core esp32:esp32 3.3.12,
  `arduino-cli compile/upload -p /dev/ttyACM0 --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc firmware/turntable_spin_test`.
  The board came with a demo printing `ready to test...`.

Angle without the MT6701: step counting gives the angle relative to power-up. No absolute zero (set by hand with `Z`
or a switch), missed steps go unnoticed (check by returning to the 0° mark after a sweep), microstep error ~0.1–0.3°
under load, coupler slip invisible. Enough for calibration sweeps and path B scans to start; the MT6701 adds absolute
angle, missed-step detection and the real plate angle.

Next: mount design and 3D printing (motor, plate, antenna pair, Pluto on the plate); then the serial-command firmware
(`G`, `S`, `Z`, later `A`) with acceleration; the capacitor before any load.

## Software to write once the parts are here

- ESP32-C5 firmware: serial (and later 2.4 GHz Wi-Fi) commands, e.g. `G <deg>` go to, `A` read the MT6701 angle,
  `Z` set zero, `S <deg/s>` speed limit; replies with the read-back angle. Speed/acceleration limited to ~20–30°/s.
- `turntable.py`: go to an angle, wait until the read-back angle is within 0.2° and steady ~1 s; one angle convention.
- `pattern_sweep.py --turntable`: angle list, start delay (walk away), forward and backward pass (drift shows as
  their difference), N repeats, logs the read-back angle with every reading. Later a continuous sweep: ~2°/s with
  captures tagged by the read-back angle (52 ms capture = 0.1° smear); compare with step-and-stop before trusting it.
- 0° = centre of the measured main beam (midpoint of the −3 dB points), not a sighting by eye (±2–3° in field 1).

## Rotating-antenna test (later)

- 500–1000°/s for one reading per 5–10° with 10 ms Mavic frames and a 40° beam; bearing update = turns per second.
- Timing: at 1000°/s a 1 ms error between capture and angle = 1°. Laptop USB jitters by ms: spin both ways and
  average, or calibrate the lag against a known source.
- Fixed omni on RX2 as a power reference, so the rotating patch on RX1 is normalised by the source's own fluctuations.
- Continuous spinning needs a slip ring for USB/power (RF through one is unrealistic); first try ±180° scanning.
  Balance the plate. A gimbal BLDC + FOC (SimpleFOC supports the MT6701) is the smooth option if the stepper is rough.
