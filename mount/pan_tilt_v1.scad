// Pan-tilt head v1, table version: NEMA17 17HS4401 pan + DS3218MG tilt, two Maple 14 dBi panels at +-20 deg and the
// PlutoSky R2 on the tilt cradle. Units mm. World: Z up, table at z=0, pan axis = Z axis, tilt axis along X, Y = forward.
// Pick a part with -D 'part="foot"' (foot | yoke | cradle | assembly); tilt angle for the assembly with -D tilt=30.

part = "assembly";
tilt = 0;            // assembly view only, front up = positive
$fn = 64;
eps = 0.01;

// ---- bought parts (check against the real ones before printing)
mot_w = 42.3;  mot_l = 40;  boss_d = 22;  boss_h = 2;
shaft_d = 5;  shaft_flat = 4.5;  shaft_l = 24;        // shaft length above the motor face: MEASURE
mot_hole_sq = 31;  m3 = 3.4;  m3_head = 3;             // M3 socket head height

srv_l = 40.5;  srv_w = 20.5;  srv_h = 40.5;            // DS3218MG case, L vertical in the arm
srv_shaft_from_end = 10;                               // output spline centre from the near end of the case
srv_top_to_flange = 14;                                // case top to the underside of the mounting ears: MEASURE
srv_ear_pitch = 49.5;  srv_ear_gap = 10;  srv_ear_hole = 4.2;
srv_top_to_horn = 6;                                   // case top to the outer face of the round horn: MEASURE
horn_hole_r = 7;  horn_hole_n = 4;  horn_hole = 3.2;   // round horn bolt circle: MEASURE before printing the cradle

brg_od = 22.1;  brg_w = 7;  brg_id = 8;                // 608 bearing (passive tilt side)

panel_w = 68;  panel_h = 60;  panel_d = 25;            // Maple panel: width along the face, height, depth
squint = 20;                                           // each panel turned outward from straight ahead
pluto_l = 105;  pluto_w = 64;  pluto_t = 20.5;         // length incl. SMA; stands on edge, length along X

// ---- layout
gap_under = 3;                     // motor bottom above the table
zf = gap_under + mot_l;            // motor face height
deck_t = 4;
plate_bot = zf + deck_t + m3_head + 1;
plate_t = 8;
plate_top = plate_bot + plate_t;
hub_top = zf + shaft_l;
z_axis = 116;                      // tilt axis height (>= 115 from the clearance sweep, tilt -30..+60)

wall = 2;
floor_t = 3;
payload_h = max(pluto_w, panel_h);
fl_top = -payload_h / 2;           // cradle floor top, relative to the tilt axis
apex_y = 50;                       // front edges of the panels, relative to the tilt axis
pluto_front_y = -6;                // Pluto front face (towards the panels); right-angle SMA adapters on the panels
lug_in = 73;  lug_t = 5;           // cradle side lugs, inner face and thickness
lug_r = 15;
arm_t = 6;  arm_y = 20;            // yoke arms: thickness, half width

// ============ foot: motor hangs from the deck, four diagonal ribs to the table. Print upside down (deck on the bed).
tube_in = mot_w + 1;  tube_out = tube_in + 2 * 3;
foot_reach = 60;                   // rib tips from the axis, along each diagonal

module foot() {
    difference() {
        union() {
            // square tube around the motor, from the table to the deck top
            translate([-tube_out/2, -tube_out/2, 0]) cube([tube_out, tube_out, zf + deck_t]);
            // diagonal ribs, sloped so they print without supports when upside down
            for (a = [45, 135, 225, 315]) rotate([0, 0, a])
                hull() {
                    translate([tube_out/2*sqrt(2) - 8, -2.5, 0]) cube([8, 5, zf + deck_t]);
                    translate([foot_reach - 8, -2.5, 0]) cube([8, 5, 4]);
                }
        }
        // motor pocket (open at the bottom) and boss
        translate([-tube_in/2, -tube_in/2, -eps]) cube([tube_in, tube_in, zf + eps]);
        translate([0, 0, zf - eps]) cylinder(d = boss_d + 0.6, h = deck_t + 2*eps);
        for (sx = [-1, 1], sy = [-1, 1])
            translate([sx * mot_hole_sq/2, sy * mot_hole_sq/2, zf - eps]) cylinder(d = m3, h = deck_t + 2*eps);
        // windows for the motor cable and air, on all four sides
        for (a = [0, 90, 180, 270]) rotate([0, 0, a])
            translate([tube_out/2 - 4, -12, 8]) cube([8, 24, 24]);
        // screw holes in the rib tips, to fix the foot to a board
        for (a = [45, 135, 225, 315]) rotate([0, 0, a])
            translate([foot_reach - 4, 0, -eps]) cylinder(d = 3.4, h = 10);
    }
}

// ============ yoke: pan plate with the shaft hub, servo arm (+X) and bearing arm (-X). Print plate down.
srv_case_x = lug_in + lug_t + srv_top_to_horn;                  // servo case top (towards the cradle)
srv_arm_x0 = srv_case_x + srv_top_to_flange - arm_t;             // arm sits under the ears
brg_arm_x0 = -(lug_in + lug_t + 1);                              // inner face of the bearing arm
brg_arm_t = brg_w + 2;
srv_body_zc = z_axis - srv_l/2 + srv_shaft_from_end;             // case centre height

module arm(x0, t) {
    translate([x0, -arm_y, plate_bot]) cube([t, 2*arm_y, z_axis + 22 - plate_bot]);
}

module yoke() {
    difference() {
        union() {
            // plate: a bar between the arms plus a disc around the hub
            translate([brg_arm_x0 - brg_arm_t, -arm_y, plate_bot])
                cube([srv_arm_x0 + arm_t - (brg_arm_x0 - brg_arm_t), 2*arm_y, plate_t]);
            translate([0, 0, plate_bot]) cylinder(r = 22, h = plate_t);
            translate([0, 0, plate_bot]) cylinder(d = 16, h = hub_top - plate_bot);
            arm(srv_arm_x0, arm_t);
            arm(brg_arm_x0 - brg_arm_t, brg_arm_t);
            // gussets on the outer side of each arm, at the Y edges
            for (sy = [-arm_y, arm_y - 5]) {
                hull() {
                    translate([srv_arm_x0 + arm_t - eps, sy, plate_bot]) cube([eps, 5, 30]);
                    translate([srv_arm_x0 + arm_t + 18, sy, plate_bot]) cube([eps, 5, plate_t]);
                }
                hull() {
                    translate([brg_arm_x0 - brg_arm_t, sy, plate_bot]) cube([eps, 5, 30]);
                    translate([brg_arm_x0 - brg_arm_t - 18, sy, plate_bot]) cube([eps, 5, plate_t]);
                }
            }
            // foot for the gussets
            translate([srv_arm_x0 + arm_t - eps, -arm_y, plate_bot]) cube([18, 2*arm_y, plate_t]);
            translate([brg_arm_x0 - brg_arm_t - 18, -arm_y, plate_bot]) cube([18 + eps, 2*arm_y, plate_t]);
        }
        // D-shaft bore, set screw on the flat with a nut slot from the top
        translate([0, 0, plate_bot - eps]) intersection() {
            cylinder(d = shaft_d + 0.2, h = hub_top);
            translate([-(shaft_d/2 + 1), -(shaft_d/2 + 1), 0]) cube([shaft_d + 2, shaft_flat + 0.1 + 1, hub_top]);
        }
        translate([0, 0, hub_top - 5]) rotate([-90, 0, 0]) cylinder(d = m3, h = 10);
        translate([-3, shaft_flat - shaft_d/2 + 1.5, hub_top - 8.5]) cube([6, 2.8, 10]);
        // servo cutout and ear holes (L vertical, spline at the top end)
        translate([srv_arm_x0 - eps, -srv_w/2, srv_body_zc - srv_l/2]) cube([arm_t + 2*eps, srv_w, srv_l]);
        for (sz = [-1, 1], sy = [-1, 1])
            translate([srv_arm_x0 - eps, sy * srv_ear_gap/2, srv_body_zc + sz * srv_ear_pitch/2])
                rotate([0, 90, 0]) cylinder(d = srv_ear_hole, h = arm_t + 2*eps);
        // 608 seat from the inner face, small lip outside so the bearing can't walk out
        translate([brg_arm_x0 + eps, 0, z_axis]) rotate([0, -90, 0]) cylinder(d = brg_od, h = brg_w + eps);
        translate([brg_arm_x0, 0, z_axis]) rotate([0, -90, 0]) cylinder(d = 14, h = brg_arm_t + 1);
    }
}

// ============ cradle: floor, panel shoes with back walls, Pluto shoe, side lugs. Print floor down.
module panel_place(side) {   // side = +1 right, -1 left; local panel: face at y=0, body y in [-d,0], x in [0,w]
    mirror([side < 0 ? 1 : 0, 0, 0])
        translate([panel_d * sin(squint), apex_y, fl_top]) rotate([0, 0, -squint]) children();
}

module panel_solid() { translate([0, -panel_d, 0]) cube([panel_w, panel_d, panel_h]); }

module panel_shoe() {      // low pocket around the panel and a back wall to tape it to; slot for the connector
    difference() {
        union() {
            translate([-wall, -panel_d - wall, 0]) cube([panel_w + 2*wall, panel_d + 2*wall, 6]);
            translate([-wall, -panel_d - wall, 0]) cube([panel_w + 2*wall, wall, panel_h * 0.75]);
        }
        translate([0, -panel_d - 0.3, -eps]) cube([panel_w, panel_d + 0.6, panel_h]);
        translate([0, -panel_d - wall - eps, -eps]) cube([panel_w, panel_d + wall + 1, 6 + 2*eps]) ;
        translate([panel_w/2 - 9, -panel_d - wall - 1, panel_h/2 - 9]) cube([18, wall + 2, panel_h]);
    }
}

module pluto_solid() {
    translate([-pluto_l/2, pluto_front_y - pluto_t, fl_top]) cube([pluto_l, pluto_t, pluto_w]);
}

cradle_back = pluto_front_y - pluto_t - wall;

module cradle_floor_2d() {
    hull() {
        for (s = [-1, 1]) panel_place(s) translate([-wall, -panel_d - wall, 0]) square([panel_w + 2*wall, panel_d + 2*wall]);
        translate([-(lug_in + lug_t), cradle_back]) square([2*(lug_in + lug_t), -cradle_back + 20]);
    }
}

module cradle() {
    difference() {
        union() {
            translate([0, 0, fl_top - floor_t]) linear_extrude(floor_t) cradle_floor_2d();
            for (s = [-1, 1]) panel_place(s) panel_shoe();
            // Pluto shoe: walls on both long sides
            for (y = [pluto_front_y, pluto_front_y - pluto_t - wall - 0.6])
                translate([-pluto_l/2 + 10, y + (y == pluto_front_y ? 0.3 : 0), fl_top]) cube([pluto_l - 20, wall, 14]);
            // lugs
            for (s = [-1, 1]) {
                x0 = s > 0 ? lug_in : -lug_in - lug_t;
                hull() {
                    translate([x0, -20, fl_top - floor_t]) cube([lug_t, 40, floor_t]);
                    translate([x0, 0, 0]) rotate([0, 90, 0]) cylinder(r = lug_r, h = lug_t);
                }
            }
            // stub axle on the bearing side: shoulder on the inner race, then the 8 mm pin
            translate([-lug_in - lug_t, 0, 0]) rotate([0, -90, 0]) {
                cylinder(d = 11, h = 1);
                cylinder(d = brg_id - 0.05, h = 1 + brg_w + 1);
            }
        }
        // keep each shoe out of the other panel at the apex
        for (s = [-1, 1]) panel_place(s) translate([-0.3, -panel_d - 0.3, 0]) cube([panel_w + 0.6, panel_d + 0.6, panel_h + 1]);
        // servo side: horn screw access in the middle, horn bolt circle
        translate([lug_in - eps, 0, 0]) rotate([0, 90, 0]) {
            cylinder(d = 7, h = lug_t + 2*eps);
            for (i = [0 : horn_hole_n - 1]) rotate([0, 0, i * 360 / horn_hole_n + 45])
                translate([horn_hole_r, 0, 0]) cylinder(d = horn_hole, h = lug_t + 2*eps);
        }
        // strap slots in front of and behind the Pluto
        for (y = [pluto_front_y + 2, pluto_front_y - pluto_t - wall - 6])
            for (x = [-25, 25]) translate([x - 10, y, fl_top - floor_t - eps]) cube([20, 3, floor_t + 2*eps]);
    }
}

// ============ stand-ins for the bought parts, assembly only
module motor_dummy() {
    color("dimgray") translate([-mot_w/2, -mot_w/2, gap_under]) cube([mot_w, mot_w, mot_l]);
    color("silver") translate([0, 0, zf]) { cylinder(d = boss_d, h = boss_h); cylinder(d = shaft_d, h = shaft_l); }
}
module servo_dummy() {
    color("black") translate([srv_case_x, -srv_w/2, srv_body_zc - srv_l/2]) cube([srv_h, srv_w, srv_l]);
}

module payload_dummy() {
    for (s = [-1, 1]) color("white") panel_place(s) panel_solid();
    color("orange") pluto_solid();
}

if (part == "foot") rotate([180, 0, 0]) translate([0, 0, -(zf + deck_t)]) foot();
else if (part == "yoke") translate([0, 0, -plate_bot]) yoke();
else if (part == "cradle") translate([0, 0, -(fl_top - floor_t)]) cradle();
else if (part == "assembly") {
    color("steelblue") foot();
    motor_dummy();
    color("seagreen") yoke();
    servo_dummy();
    translate([0, 0, z_axis]) rotate([tilt, 0, 0]) { color("goldenrod") cradle(); payload_dummy(); }
}
