# Pan-tilt head v3 (table version)

`pan_tilt_v3.scad` is the source. `v3_stl/` holds the exported parts, already turned to their print orientation.
`assembly_v3.png` shows the head at +25° tilt; `assembly_v3_noservo.png` shows the version without the servo (level table). Earlier designs are kept for reference (`pan_tilt_v2.scad` with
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

### Antenna mount (`antenna_mount.scad`)

A separate file, so a different squint or another antenna means a new mount, not a new head. `pan_tilt_v3.scad` uses
it for the assembly view (`squint` there picks which one is shown).

- **Base halves:** one part, `antenna_half`, printed twice: the same half serves the right and the left panel and
  every squint. Its 4 countersunk holes are symmetric (two in the pocket floor under the panel, two behind the
  frame), and M3×6s fix it to the adapter.
- **Adapter:** `antenna_adapter_10`, `_15` or `_20`, one per squint (each panel's boresight 10, 15 or 20° from
  forward). It sets the angle.
  - A 4 mm lattice: a ring of 7 mm bars through each half's 4 holes (tapped 2.8 mm), spokes out to the platform grid
    holes under the half, and a bar joining the two halves, with the squint engraved on it.
  - Countersunk M3×8s into the platform grid, 5–7 per side; 3 per side are enough. Their heads are flush, under
    the halves, so the adapter goes on first.
  - The halves stand on the bars, 4 mm higher than without the adapter.
  - The halves are 1 mm apart at their closest point; the panels' front edges are ~12 (±10°) to ~24 mm (±20°) apart.
- **Test print first:** one half and one cap (~25 cm³, ~25 g) show whether the panel fits and the clamp holds,
  before the rest is printed. The adapter isn't needed for that test.
- **Pocket (bottom):** each panel stands in a pocket 8 mm deep with 0.2 mm play all round. It is 13.4 mm front to
  back at the panel's edges, and the back wall follows the pyramid of the panel's back (15 mm at the centre).
- **Walls:** 1.6 mm (4 lines of 0.4) on the pocket and the cap. The front ones cover the outer 8 mm of the face, top
  and bottom. Thin plastic over the edge of the face barely affects 5.8 GHz (the radome is plastic too), both panels
  get the same, and the DF is recalibrated after mounting anyway.
- **Frame behind each panel:**
  - two 7 × 7 posts behind the panel's side edges (they carry the M3 thread for the cap), with a 4 × 4 bar joining
    their tops;
  - two 4 × 4 diagonal struts from each post's foot up to the bar, ending 12 mm either side of the centre line, so
    the middle of the back stays free for the SMA and a right-angle adapter;
  - a V from the middle of each post down to the back wall under the SMA (it meets ~11 mm up, the SMA is at ~37);
  - a 2.4 mm gusset behind each post (15 mm back, 35 mm up) against bending fore and aft.
- **Plate:** 2.4 mm (it lies on the platform), under the pocket, the frame and the gussets.
- **Printing edges:** the vertical corners are rounded (1.5 mm, 1 mm on the frame members) with filleted inner
  corners; horizontal edges stay square (rounding them looked bad and doesn't help the printer). Every face that lies
  on the bed has a 0.5 mm 45° chamfer (against elephant's foot), and the pocket openings and hole mouths have 0.5 mm
  chamfers that guide the panel and the screws in. The pocket's inner corners stay sharp so the panel seats fully.
- **Printed version:** `v3_stl/printed/` holds the half and cap sent for the fit test on 2 Nov, from before the
  edge rounding; the files in `v3_stl/` are the current model.
- **Cap tabs:** the cap (2.4 mm top) is cut away between its two screw tabs, behind the panel.
- **Cap (top):** the same pocket upside down, over the panel's top edge, with two tabs over the posts. The post tops
  are 2 mm under the panel's top, so the screws pull the cap down onto the panel and clamp it between cap and pocket:
  it can't slide, tip forward or back, or turn. The same cap fits every squint.
- **Gap between the panels:** the two caps are 1 mm apart at their inner back corners, so the faces' inner edges are
  ~12 (±10°) to ~19 mm (±20°) apart at the front. That doesn't matter for amplitude comparison.
- **Panel size (measured 1 Nov):** 60 wide × 68 tall, 13 deep at the edges, 15 at the back's centre, SMA ~10 mm
  beyond that. The mount stands them 68 tall, the same way they were used on the bench.

## Size

| | v2 | v3 |
|---|---|---|
| tilt axis | 92 mm | 74 mm |
| platform top | 97 mm | 90 mm |
| panel tops when level | ~160 mm | ~168 mm (cap tops) |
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
| antenna_half | 64 × 39 × 68 | 20 cm³ | 2 |
| antenna_adapter_10 / _15 / _20 | 131 × 39…51 × 4 | 9…11 cm³ | 1 (the squint you want) |
| antenna_cap | 64 × 24 × 10 | 4.7 cm³ | 2 |
| pluto_holder | 85 × 69 × 24 | 26 cm³ | 1 |
| pushrod | 47 × 9 × 4 | 1.5 cm³ | 1 |
| washer | 12 × 12 × 1.5 | 0.1 cm³ | 2 (print 4, they are tiny) |
| level_table (only for the version without the servo) | 140 × 134 × 25 | 66 cm³ | 1 |

**Estimated weight:** printed parts ~200 g in PETG (with 2 antenna halves, an adapter and 2 caps).

## Check against the real parts before printing

| Variable | What | Assumed | Needed for |
|---|---|---|---|
| `shaft_l` | motor shaft length above the face | 24 | yoke hub |
| `boss_h` | height of the round boss on the motor face | 2 | yoke height |
| `srv_top_to_flange`, `srv_ear_pitch`, `srv_ear_gap` | servo case top to the underside of the ears; ear hole spacing | 14; 49.5 × 10 | yoke |
| `srv_top_to_horn` | servo case top to the outer face of the horn | 6 | everything on the +X side |
| `crank_r` | radius of the horn hole used for the pushrod (the crank has holes at 15, 17.5, 20, 22.5 and 25) | 20 | pushrod |
| `ant_d_mid` | panel depth at the back's centre; the pockets follow a pyramid from 13 at the edges to this | 15 | antenna mount |

Already set from your measurements:
- the motor: 42.35 square, 40.4 tall, bottom cap 9.5 tall with corner step (diagonals 53.5 / 50.5), connector 17 mm;
- the shaft: 5 mm, flat at 4.5.

**Print order:** the foot depends only on the motor, so it can be printed now. The rest needs the servo in hand.

## Print

- **Material and settings:** PETG, 0.2 mm layers, 4 walls, 25–30 % infill.
- **Supports:** none needed in the exported orientations. The platform prints upside down.
- **Rounded edges:** edges that stand vertical on the bed are rounded on all parts (platform corners 3 mm, foot collar
  and yoke bar 2 mm, bracket and widened bar 1.5 mm, Pluto holder and clamp posts 1 mm, connector notch 0.8 mm). The
  collar's inner corners get 1.5 mm fillets; the motor's cut corners clear them by ~3 mm. Horizontal edges stay square.
  Functional cuts stay sharp: the D-bore, the nut pockets and slots, and the servo cutout.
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
- **Platform:** ~14 × M3×8 countersunk screws (antenna adapter and Pluto holder to platform; they thread into the 2.8 mm
  grid holes). The adapter has 5–7 holes per side; 3 per side are enough.
- **Antenna halves:** 8 × M3×6 countersunk (halves to adapter).
- **Antenna caps:** 4 × M3×12 (cap screw, into the 2.8 mm holes in the posts).
- **Other:** 2 right-angle SMA adapters, a right-angle USB cable, thin foam tape (only if a panel has play).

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
9. **Payload:** screw the antenna adapter and the Pluto holder onto the grid, then the two halves onto the adapter
   (M3×6). Stand each panel in its pocket, face outwards, put a cap on, and tighten its two M3×12s until the panel is held. Slide the Pluto into its rails.

### Without the servo (level table)

A pan-only head for use before the servo arrives. It shares only the foot, the motor, the Pluto holder and the
antenna mount with the full head; the yoke, platform, bearings, M8 bolts and pushrod aren't needed.

- **Level table (`level_table`):** one part. A 4 mm plate with the platform's M3 grid in the same coordinates, so
  the antenna adapter and the Pluto holder screw on exactly as on the platform. The plate is level (no tilt).
- **Hub:** a 16 mm hub under the plate with four ribs, the same D-bore as the yoke and an M3 set screw on the flat.
  The M3 nut goes into the slot at the hub's foot.
- **Fit:** the shaft goes in from below, its end 0.5 mm under the plate, and the hub's foot is 1.5 mm above the
  motor's boss. It depends only on the motor (`shaft_l`, `boss_h`), not on the servo.
- **Shape:** wide (140 mm) at the front under the antenna adapter, 90 mm at the rear under the Pluto holder.
- **Print:** top down (the grid face on the bed), no supports; ~66 cm³, ~85 g in PETG.
- **Check:** all three adapters (±10/15/20) and the Pluto holder fit on it, and all their screws land on its grid;
  the shaft fits the bore, and the table clears the foot and motor all the way round.
- **Assembly view:** `-D servo=false`.
- **Assembly:** foot and motor as in steps 1–2; push the table onto the shaft (flat to the set screw) and tighten
  the set screw; then the payload as in step 9.

## Not in v3 yet

- Pluto holder and cable routing are still the first sketch; room for 4 panels later;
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

**Estimated weight:** printed parts ~205 g in PETG at 25–30 % infill; the whole head is ~1 kg. Every part fits a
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
