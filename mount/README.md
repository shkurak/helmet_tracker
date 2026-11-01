# Pan-tilt head v3 (table version)

`pan_tilt_v3.scad` is the source. `v3_stl/` holds the exported parts, already turned to their print orientation.
`assembly_v3.png` shows the head at +25° tilt. Earlier designs are kept for reference (`pan_tilt_v2.scad` with
`v2_stl/` and the v2 notes below, `pan_tilt_v1.scad`).

## How it works

- **Pan:** the 17HS4401 stands shaft-up in the foot, and its own bearings carry the whole head.
  - **Foot:** a flat plate screwed to the table, with a 12 mm collar around the motor's bottom cap. The square stops
    the motor turning, and a notch leaves room for the connector.
  - **Corner screws:** two M3 screws at opposite corners run along the diagonal, just above the step where the bottom
    cap (diagonal 53.5) meets the middle section (diagonal 50.5). Each one is tightened against the middle section's
    corner, so the cap's step catches on it if the motor is pulled up.
- **Yoke** (green): a bar clamped on the motor's D-shaft by a D-shaped bore and an M3 set screw on the flat.
  - Two arms rise from it, each holding a fixed M8 axle bolt.
  - The servo hangs under the +X end of the bar, beside the motor, with the spline pointing outwards.
- **Platform** (yellow): flat on top across its full width. Its two side lugs hang down outside the yoke arms and
  carry the 608 bearings.
  - The tilt axis is 16 mm under the platform top.
  - The crank for the pushrod is part of the right lug.
- **Tilt drive:** a parallelogram — servo horn → pushrod → crank, with the horn and crank holes at the same radius.
  - Tilt = servo angle, 1:1.
  - Centred at +25°, so the horn and crank stay within ±35° of horizontal.
  - The servo only turns the platform; it carries none of its weight.

### Tilt axle (each side)

From the outside in:

| | Part | Size | Fixed to |
|---|---|---|---|
| 1 | M8×25 bolt head | | yoke |
| 2 | printed washer | 12 OD × 8.4 ID × 1.5 | yoke |
| 3 | 608 bearing, pressed into the lug's seat from outside | 7 wide | inner race → yoke; outer race → platform |
| 4 | spacer boss on the arm's outer face (part of the yoke) | 11 OD × 3.5 | yoke |
| 5 | yoke arm | 9 thick | yoke |
| 6 | M8 nut, in a hex pocket on the arm's inner face | | yoke |

- **Clamping:** tightening the bolt clamps the bearing's **inner race** between the washer and the spacer boss.
  - The bolt, washer and inner race become part of the yoke and never turn.
  - The platform turns with the outer race.
  - The washer is only 12 mm wide, so it touches the inner race but not the seal or the outer race. A bolt head
    (13 mm) would rub them.
- **Lip and slot:** a 3 mm lip on the inner side of each seat holds the outer race.
  - The two lips face each other, so the platform can't slide sideways.
  - Each lip has a 12 mm slot running up from the bottom of the lug to the axle. That lets the spacer boss pass when
    the platform is lowered onto the arms. Without the slot the platform could not be fitted.
  - The lip still holds the outer race all round except the bottom 60°.
- **Gaps:** 0.5 mm between each lug and its arm, so they never rub.

### Pushrod pivots

- **Horn end:**
  - An M3×12 button-head screw goes through the horn from the servo side. The button head fits the 3 mm gap
    between the horn and the case.
  - The pushrod goes onto the screw, then an M3 nyloc nut.
  - Tighten the nyloc only until the rod has no play but still swings freely.
- **Crank end:**
  - An M3×12 goes through the pushrod and screws into the crank's 2.8 mm hole.
  - Turn it in until it touches, back it off ¼ turn, and lock the thread in the crank with a drop of CA glue, so the
    rod stays free.
  - There is no room for a nut on the inner side: the arm is 0.5 mm away.

## Size

| | v2 | v3 |
|---|---|---|
| tilt axis | 92 mm | 74 mm |
| platform top | 97 mm | 90 mm |
| panel tops when level | ~160 mm | ~153 mm |
| platform width | 166 mm | 156 mm |
| total width (bolt head to bolt head) | ~205 mm | ~170 mm |

- **Axis height:** an axis at 72 mm lets the platform's rear edge touch the yoke bar at +60°.
- **Clearance checked:** the tilt range is −10…+60°, checked at −10, 0, 10, 25, 40, 50, 55 and 60° tilt, at pan 0,
  22.5, 45 and 67.5°. All clear, including:
  - the motor body;
  - the foot;
  - the bolt heads and washers;
  - the pushrod.

| Part | Size (mm) | Solid volume | Qty |
|---|---|---|---|
| foot | 104 × 104 × 20.5 | 20 cm³ | 1 |
| yoke | 142 × 65 × 64 | 57 cm³ | 1 |
| platform (with lugs and crank) | 156 × 134 × 32 | 111 cm³ | 1 |
| panel_holder | 150 × 52 × 45 | 26 cm³ | 1 |
| pluto_holder | 85 × 69 × 24 | 26 cm³ | 1 |
| pushrod | 47 × 9 × 4 | 1.5 cm³ | 1 |
| washer | 12 × 12 × 1.5 | 0.1 cm³ | 2 (print 4, they are tiny) |

**Estimated weight:** printed parts ~180 g in PETG.

## Check against the real parts before printing

| Variable | What | Assumed | Needed for |
|---|---|---|---|
| `shaft_l` | motor shaft length above the face | 24 | yoke hub |
| `boss_h` | height of the round boss on the motor face | 2 | yoke height |
| `srv_top_to_flange`, `srv_ear_pitch`, `srv_ear_gap` | servo case top to the underside of the ears; ear hole spacing | 14; 49.5 × 10 | yoke |
| `srv_top_to_horn` | servo case top to the outer face of the horn | 6 | everything on the +X side |
| `crank_r` | radius of the horn hole used for the pushrod (the crank has holes at 15, 17.5, 20, 22.5 and 25) | 20 | pushrod |
| `panel_w`, `panel_h` | panel orientation | 68 wide × 60 tall | panel holder |

Already set from your measurements:
- the motor: 42.35 square, 40.4 tall, bottom cap 9.5 tall with corner step (diagonals 53.5 / 50.5), connector 17 mm;
- the shaft: 5 mm, flat at 4.5.

**Print order:** the foot depends only on the motor, so it can be printed now. The rest needs the servo in hand.

## Print

- **Material and settings:** PETG, 0.2 mm layers, 4 walls, 25–30 % infill.
- **Supports:** none needed in the exported orientations. The platform prints upside down.
- **Horizontal holes:** the bearing seats and M8 holes are horizontal in print, so their tops may sag a little. Ream
  or sand them until the bearing presses in snugly.
- **Shaft bore:** the D-bore is vertical and usually prints slightly small. Open it with a 5 mm drill if the shaft
  won't go in.

## Parts to buy

- **Bearings:** 2 × 608-2RS.
- **Axles:** 2 × M8×25 bolts with 2 × M8 nuts.
- **Motor to foot:**
  - 2 × M3×16 with 2 nuts (corner clamp screws);
  - 4 × 4 mm countersunk wood screws (foot to table).
- **Yoke:** 1 × M3×8 with a nut (hub set screw); 4 × M3×12 with nuts (servo ears).
- **Pushrod:** 1 × M3×12 button head + 1 × M3 nyloc nut (horn); 1 × M3×12 (crank).
- **Platform:** ~8 × M3×8 countersunk screws (holders to platform; they thread into the 2.8 mm grid holes).
- **Other:** 2 right-angle SMA adapters, a right-angle USB cable, double-sided foam tape.

## Assembly

1. **Motor:** set it into the foot with the connector in the notch. Drop an M3 nut into each corner post from the top.
   Then turn the M3×16s in from outside until they touch the motor's corner, just above the cap step. Screw the foot
   to the table.
2. **Servo:** fit it into the bracket under the yoke bar, with the spline pointing outwards and the ears on the
   bracket's outer face (4 × M3×12 + nuts).
3. **Yoke:** put the M3 nut into the hub's slot from the top, push the yoke onto the shaft, and tighten the set screw
   onto the flat.
4. **Axle nuts:** put an M8 nut into the hex pocket on the inner face of each arm. A dab of glue or tape keeps it from
   falling out.
5. **Platform:** lower it over the arms. The lugs go outside the arms, and the spacer bosses slide up the slots in the
   lips.
6. **Bearings:** press a 608 into each lug from the outside until it sits on the lip. The arm behind the lug takes
   the push.
7. **Bolts:** put a printed washer on each M8×25, push it through the bearing and arm, and screw it into the nut.
   Tighten firmly: the inner race is clamped, and the platform should swing freely.
8. **Linkage:** set the servo to the middle of its range and hold the platform at +25° (crank pointing straight
   forward). Fit the horn pointing forward, then the pushrod between the horn and crank holes at the same radius
   (`crank_r`), as described under "Pushrod pivots".
9. **Payload:** screw the holders onto the grid. Tape the panels to the back walls and slide the Pluto into its rails.

## Not in v3 yet

- **antenna mount (next):** everything on the platform. The current panel and Pluto holders are first sketches;
  design them properly (panel fixing, squint, cable routing to the Pluto, room for 4 panels later);
- case for the ESP32-C3, TMC2209 and capacitor;
- mount for the IMU (BMI160) (it can use the platform grid);
- the helmet interface.

---

# v2 notes (previous design)

`pan_tilt_v2.scad` is the source. `v2_stl/` holds the exported parts, already turned to their print orientation.
`assembly_v2.png` shows the head at +25° tilt. `pan_tilt_v1.scad` is the earlier design, kept for reference: there the
cradle hung directly on the servo shaft.

- **Pan:** the 17HS4401 hangs shaft-up in the foot; the yoke clamps its D-shaft.
- **Tilt:** the flat platform turns on two 608 bearings in the yoke arms, with M8 bolts as axles. The DS3218MG hangs
  under the yoke bar beside the foot and drives the platform through a **parallelogram**: lever on the right axle
  bolt, pushrod, servo horn.
  - The lever and the horn hole are at the same radius, so tilt = servo angle, 1:1.
  - The servo only turns the platform; it carries none of its weight.
- **Platform:** flat, with an M3 hole grid at 15 mm. The antennas and the Pluto sit in holders screwed to it, so a
  different squint or more panels later means a new holder, not a new platform.
  - **Panel holder:** one part holding both panels at ±20°, so the angle between them can't shift.
  - **Pluto holder:** two rails with lips; the Pluto slides in from the side.

**Tilt range:** −10…+60°, clearance checked in OpenSCAD every few degrees (−10, 10, 25, 35, 60) at pan angles 0–67.5°.
The servo is centred at +25°, so the cranks stay within ±35° of horizontal, far from the parallelogram's dead points.

**Height:**
- tilt axis 92 mm above the table;
- platform top 97 mm;
- top of the panels ~160 mm when level.

An axis lower than ~90 mm lets the platform's rear edge hit the yoke bar at +60°.

| Part | Size (mm) | Solid volume |
|---|---|---|
| foot | 88 × 88 × 47 | 39 cm³ |
| yoke | 180 × 65 × 84 | 79 cm³ |
| platform | 166 × 134 × 22 | 108 cm³ |
| panel_holder | 150 × 52 × 45 | 26 cm³ |
| pluto_holder | 85 × 69 × 24 | 25 cm³ |
| lever | 22 × 43 × 5.5 | 3 cm³ |
| pushrod | 62 × 9 × 4 | 2 cm³ |

**Estimated weight:** printed parts ~215 g in PETG at 25–30 % infill; the whole head is ~1 kg. Every part fits a
220 mm bed.

## Check against the real parts before printing

Each value is a variable at the top of the `.scad` file:

| Variable | What to measure | Needed for |
|---|---|---|
| `shaft_l` | motor shaft length above the face (24 mm assumed) | yoke |
| `srv_top_to_flange`, `srv_ear_pitch`, `srv_ear_gap` | servo case top to the underside of the ears; ear hole spacing (14, 49.5 × 10 mm assumed) | yoke |
| `srv_top_to_horn` | servo case top to the outer face of the horn (6 mm assumed) | yoke, pushrod position |
| `crank_r` | radius of the horn hole used for the pushrod (20 mm assumed). The lever has holes at 15, 17.5, 20, 22.5 and 25 mm, so use the one matching the horn. | pushrod length |
| `panel_w`, `panel_h` | panel orientation: 68 wide × 60 tall assumed; swap for the other polarisation | panel holder |

The foot depends only on the motor and can be printed now. The rest needs the servo in hand.

## Print

- **Material:** PETG.
- **Settings:** 0.2 mm layers, 4 walls, 25–30 % infill.
- **Supports:** none needed in the exported orientations. The foot and the platform print upside down.

## Other parts to buy

- 2 × 608-2RS bearings
- M8 axle bolts, each with a nut:
  - M8×30 (right, with the lever)
  - M8×25 (left)
- M3 screws:
  - 4 × M3×8 (motor to foot)
  - 4 × M3×12 with nuts (servo ears)
  - 1 × M3×8 with nut (hub set screw)
  - 2 × M3×10 (pushrod pins)
  - ~8 × M3×8 countersunk (holders to platform). They thread straight into the platform's 2.8 mm grid holes, so no
    nuts hang under the platform.
- 2 right-angle SMA adapters, a right-angle USB cable, double-sided foam tape

## Assembly

1. Motor into the foot from below, then four M3×8 through the deck.
2. 608s into both arms from the outside. Servo into the bracket from the inside, ears screwed on.
3. Yoke onto the shaft, with the set screw on the D-flat. Push the M3 nut into the slot from the top first.
4. Platform between the arms. Then fit both M8 bolts:
   - **Left:** the bolt goes from outside through the bearing into the lug, with the nut in the lug's pocket.
   - **Right:** the same, but the bolt goes through the lever first, with its head in the lever's hex pocket.
     Tighten it hard: the clamp and the hex together carry the servo's torque.
5. Set the servo to the middle of its range (+25° tilt), fit the horn pointing forward, and hold the platform at +25°.
   Then fit the pushrod between the lever hole and the horn hole.
6. Holders onto the grid. Panels taped to the back walls; the Pluto slid into its rails.

## Not in v2 yet

- case for the ESP32-C3, TMC2209 and capacitor;
- mount for the BNO085 (it can use the platform grid);
- the helmet interface.
