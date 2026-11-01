// Pan-tilt head v2, table version: NEMA17 17HS4401 pan, DS3218MG tilt through a parallelogram pushrod, flat platform on
// two 608 bearings with a hole grid; the two Maple panels (+-20 deg) and the PlutoSky R2 sit in holders screwed to it.
// Units mm. World: Z up, table at z=0, pan axis = Z, tilt axis along X, Y = forward.
// Parts: -D 'part="foot"' | yoke | platform | panel_holder | pluto_holder | lever | pushrod | assembly; tilt with -D tilt=30.

part = "assembly";
tilt = 0;            // assembly view only, front up = positive
pan = 0;             // assembly view only
fast = false;        // skip the hole grids (quicker clearance checks)
// The assembly view always skips them: with every grid hole cut, OpenSCAD's preview gives up and shows nothing.
no_grid = fast || part == "assembly";
$fn = 64;
eps = 0.01;

// ---- bought parts (check against the real ones before printing)
mot_w = 42.3;  mot_l = 40;  boss_d = 22;
shaft_d = 5;  shaft_flat = 4.5;  shaft_l = 24;        // shaft length above the motor face: MEASURE
mot_hole_sq = 31;  m3 = 3.4;  m3_head = 3;  m3_nut = 6.4;
m3_tap = 2.8;                                          // M3 screwed straight into plastic

srv_l = 40.5;  srv_w = 20.5;  srv_h = 40.5;            // DS3218MG case; here L runs along Y, W along Z
srv_shaft_from_end = 10;                               // spline centre from the near end of the case
srv_top_to_flange = 14;                                // case top to the underside of the ears: MEASURE
srv_ear_pitch = 49.5;  srv_ear_gap = 10;  srv_ear_hole = 4.2;
srv_top_to_horn = 6;                                   // case top to the outer face of the horn: MEASURE
crank_r = 20;                                          // horn hole radius used for the pushrod: MEASURE, lever matches it

brg_od = 22.1;  brg_w = 7;  m8 = 8.4;  m8_nut_af = 13.2;  m8_nut_h = 6.8;  m8_head_af = 13.2;  m8_head_h = 5.5;

panel_w = 68;  panel_h = 60;  panel_d = 25;            // Maple panel: width along the face, height, depth
squint = 20;
pluto_l = 105;  pluto_w = 64;  pluto_t = 20.5;         // length incl. SMA; lies flat, length along X

// ---- layout
gap_under = 3;
zf = gap_under + mot_l;            // motor face height
deck_t = 4;
plate_bot = zf + deck_t + m3_head + 1;
plate_t = 8;
plate_top = plate_bot + plate_t;
hub_top = zf + shaft_l;
bar_hw = 16;                       // yoke bar half width (Y)

z_axis = 92;                       // tilt axis height, from the clearance sweep (tilt -10..+60)
pf_t = 5;                          // platform thickness; its underside is level with the tilt axis
pf_x = 80;                         // platform half width; the lugs are its outer 10 mm
pf_y0 = -38;  pf_y1 = 96;          // platform rear and front edge, from the tilt axis (short rear for +60 deg)
grid = 15;                         // M3 hole grid on the platform

arm_in = 81;  arm_t = 9;  arm_hw = 16;                 // yoke arms: inner face, thickness, half width
lug_t = 10;                                            // platform lugs (contain the M8 nut)

// linkage, all on the +X side, outside the arm
lever_x0 = arm_in + arm_t + 0.5;  lever_t = 5;
horn_t = 3;
srv_case_top = lever_x0;                               // servo case top (spline end); horn shares the lever plane
srv_flange_x = srv_case_top - srv_top_to_flange;      // ears rest on the bracket's +X face
srv_z = plate_bot - 1.5 - srv_w/2;                     // spline height: the case hangs just under the yoke bar
rod_x0 = srv_case_top + srv_top_to_horn + 0.5;  rod_t = 4;
link_d = z_axis - srv_z;                               // pushrod hole distance = pivot distance (parallelogram)

// ============ foot (same as v1): motor hangs from the deck, four sloped ribs. Print upside down.
tube_in = mot_w + 1;  tube_out = tube_in + 6;  foot_reach = 60;

module foot() {
    difference() {
        union() {
            translate([-tube_out/2, -tube_out/2, 0]) cube([tube_out, tube_out, zf + deck_t]);
            for (a = [45, 135, 225, 315]) rotate([0, 0, a]) hull() {
                translate([tube_out/2*sqrt(2) - 8, -2.5, 0]) cube([8, 5, zf + deck_t]);
                translate([foot_reach - 8, -2.5, 0]) cube([8, 5, 4]);
            }
        }
        translate([-tube_in/2, -tube_in/2, -eps]) cube([tube_in, tube_in, zf + eps]);
        translate([0, 0, zf - eps]) cylinder(d = boss_d + 0.6, h = deck_t + 2*eps);
        for (sx = [-1, 1], sy = [-1, 1])
            translate([sx * mot_hole_sq/2, sy * mot_hole_sq/2, zf - eps]) cylinder(d = m3, h = deck_t + 2*eps);
        for (a = [0, 90, 180, 270]) rotate([0, 0, a]) translate([tube_out/2 - 4, -12, 8]) cube([8, 24, 24]);
        for (a = [45, 135, 225, 315]) rotate([0, 0, a]) translate([foot_reach - 4, 0, -eps]) cylinder(d = 3.4, h = 10);
    }
}

// ============ yoke: bar with the shaft hub, two bearing arms, servo bracket hanging under the +X end. Print bar down.
srv_y0 = -srv_shaft_from_end;      // case spans Y from srv_y0 to srv_y0 + srv_l, spline at Y=0 (under the tilt axis)
srv_yc = srv_y0 + srv_l/2;
bk_x0 = srv_flange_x - 5;          // bracket plate, 5 thick, ears on its +X face

module arm(x0) {
    hull() {
        translate([x0, -arm_hw, plate_bot]) cube([arm_t, 2*arm_hw, 1]);
        translate([x0, 0, z_axis]) rotate([0, 90, 0]) cylinder(r = 15, h = arm_t);
    }
}

module yoke() {
    difference() {
        union() {
            translate([-(arm_in + arm_t), -bar_hw, plate_bot]) cube([2*(arm_in + arm_t), 2*bar_hw, plate_t]);
            translate([0, 0, plate_bot]) cylinder(r = 22, h = plate_t);
            translate([0, 0, plate_bot]) cylinder(d = 16, h = hub_top - plate_bot);
            for (s = [-1, 1]) arm(s > 0 ? arm_in : -arm_in - arm_t);
            // widen the bar over the servo, and the bracket plate hanging from it
            translate([bk_x0, srv_y0 - 12, plate_bot]) cube([arm_in + arm_t - bk_x0, srv_l + 24, plate_t]);
            translate([bk_x0, srv_y0 - 12, srv_z - srv_w/2 - 6]) cube([5, srv_l + 24, plate_bot - (srv_z - srv_w/2 - 6) + eps]);
            // two gussets between bracket and bar, outside the case
            for (y = [srv_y0 - 12, srv_y0 + srv_l + 7]) hull() {
                translate([bk_x0 - 12, y, plate_bot]) cube([12, 5, eps]);
                translate([bk_x0, y, srv_z - srv_w/2 - 6]) cube([eps, 5, plate_bot - srv_z + srv_w/2 + 6]);
            }
        }
        // D-shaft bore, set screw on the flat with a nut slot from the top
        translate([0, 0, plate_bot - eps]) intersection() {
            cylinder(d = shaft_d + 0.2, h = hub_top);
            translate([-(shaft_d/2 + 1), -(shaft_d/2 + 1), 0]) cube([shaft_d + 2, shaft_flat + 0.1 + 1, hub_top]);
        }
        translate([0, 0, hub_top - 5]) rotate([-90, 0, 0]) cylinder(d = m3, h = 10);
        translate([-3, shaft_flat - shaft_d/2 + 1.5, hub_top - 8.5]) cube([6, 2.8, 10]);
        // 608 seats from the outer face, 2 mm lip inside
        for (s = [-1, 1]) {
            xo = s > 0 ? arm_in + arm_t : -arm_in - arm_t;
            translate([xo, 0, z_axis]) rotate([0, s > 0 ? -90 : 90, 0]) {
                translate([0, 0, -eps]) cylinder(d = brg_od, h = brg_w + eps);
                cylinder(d = 14, h = arm_t + 1);
            }
        }
        // servo cutout and ear holes in the bracket
        translate([bk_x0 - eps, srv_y0 - 0.3, srv_z - srv_w/2 - 0.3]) cube([5 + 2*eps, srv_l + 0.6, srv_w + 0.6]);
        for (sy = [-1, 1], sz = [-1, 1])
            translate([bk_x0 - eps, srv_yc + sy * srv_ear_pitch/2, srv_z + sz * srv_ear_gap/2])
                rotate([0, 90, 0]) cylinder(d = srv_ear_hole, h = 5 + 2*eps);
    }
}

// ============ platform: flat plate with an M3 grid, lugs with M8 nut pockets. Print flat (lugs up: print upside down).
module platform() {
    difference() {
        union() {
            translate([-pf_x, pf_y0, 0]) cube([2*pf_x, pf_y1 - pf_y0, pf_t]);
            for (s = [-1, 1]) {
                x0 = s > 0 ? pf_x - lug_t : -pf_x;
                hull() {
                    translate([x0, -16, 0]) cube([lug_t, 32, pf_t]);
                    translate([x0, 0, 0]) rotate([0, 90, 0]) cylinder(r = 11, h = lug_t);
                }
                // spacer onto the bearing inner race
                translate([s > 0 ? pf_x : -pf_x, 0, 0]) rotate([0, s * 90, 0]) cylinder(d = 11, h = arm_in - pf_x + 2);
            }
        }
        for (s = [-1, 1]) translate([s > 0 ? pf_x - lug_t - 1 : -arm_in - 3, 0, 0]) rotate([0, 90, 0])
            cylinder(d = m8, h = arm_in - pf_x + lug_t + 4);
        for (s = [-1, 1]) translate([s > 0 ? pf_x - lug_t - eps : -pf_x + lug_t - m8_nut_h + eps, 0, 0])
            rotate([0, 90, 0]) rotate([0, 0, 30]) cylinder(d = m8_nut_af / cos(30), h = m8_nut_h, $fn = 6);
        // M3 grid, kept away from the lugs
        if (!no_grid) for (x = [-floor((pf_x - lug_t - 5) / grid) : floor((pf_x - lug_t - 5) / grid)],
             y = [ceil((pf_y0 + 5) / grid) : floor((pf_y1 - 5) / grid)])
            translate([x * grid, y * grid, -eps]) cylinder(d = m3_tap, h = pf_t + 2*eps);
    }
}

// ============ holders, placed on the platform top (z = pf_t)
apex_y = 93;                       // front edges of the panels, from the tilt axis
pluto_y = -3;                      // Pluto centre line (Y)

module panel_place(side) {   // local panel: face at y=0, body y in [-d,0], x in [0,w]
    mirror([side < 0 ? 1 : 0, 0, 0]) translate([panel_d * sin(squint), apex_y, 0]) rotate([0, 0, -squint]) children();
}
module panel_solid() { translate([0, -panel_d, 0]) cube([panel_w, panel_d, panel_h]); }

// grid points as [x, y] (the platform grid), and a countersunk hole for each (holders are 3 mm thick)
grid_pts = [for (x = [-5 : 5], y = [-5 : 7]) [x * grid, y * grid]];
module cs_holes(pts) {
    if (!no_grid) for (p = pts) translate([p[0], p[1], 0]) {
        translate([0, 0, -eps]) cylinder(d = m3, h = 3 + 2*eps);
        translate([0, 0, 3 - 1.7]) cylinder(d1 = m3, d2 = 6.4, h = 1.7 + eps);
    }
}
// world point -> panel local coordinates (face at ly=0, body ly in [-d,0], lx in [0,w])
function panel_local(p, side) = let(X = side * p[0] - panel_d * sin(squint), Y = p[1] - apex_y)
    [cos(squint) * X - sin(squint) * Y, sin(squint) * X + cos(squint) * Y];
function in_panel(p, side, m) = let(l = panel_local(p, side)) l[0] >= m && l[0] <= panel_w - m && l[1] >= -panel_d + m && l[1] <= -m;

module panel_holder() {     // one part for both panels, so the 40 deg between them can't change
    difference() {
        union() {
            linear_extrude(3) hull() for (s = [-1, 1]) panel_place(s)
                translate([-2, -panel_d - 2]) square([panel_w + 4, panel_d + 4]);
            for (s = [-1, 1]) panel_place(s) {
                translate([-2, -panel_d - 2, 0]) cube([panel_w + 4, 2, panel_h * 0.75]);      // back wall
                translate([-2, -2 + eps, 0]) cube([panel_w + 4, 2, 6]);                        // low front lip
            }
        }
        for (s = [-1, 1]) panel_place(s) {
            translate([-0.3, -panel_d - 0.3, 3]) cube([panel_w + 0.6, panel_d + 0.6, panel_h]);
            translate([panel_w/2 - 9, -panel_d - 3, panel_h/2 - 9]) cube([18, 4, panel_h]);   // connector slot
        }
        cs_holes([for (p = grid_pts) if (in_panel(p, 1, 5) || in_panel(p, -1, 5)) p]);
    }
}

module pluto_holder() {     // two rails with lips; the Pluto slides in from the side
    rail_l = pluto_l - 20;  rail_h = pluto_t + 3 + 0.4;
    difference() {
        union() {
            translate([-rail_l/2, pluto_y - pluto_w/2 - 2.3, 0]) cube([rail_l, pluto_w + 4.6, 3]);
            for (sy = [-1, 1]) translate([-rail_l/2, pluto_y + sy * (pluto_w/2 + 1.15) - 1.15, 0]) {
                cube([rail_l, 2.3, rail_h]);
                translate([0, sy > 0 ? -2 : 0, rail_h - 2]) cube([rail_l, 2 + 2.3, 2]);       // lip over the Pluto
            }
        }
        cs_holes([for (p = grid_pts) if (abs(p[0]) <= rail_l/2 - 5 && abs(p[1] - pluto_y) <= pluto_w/2 - 6) p]);
    }
}

module pluto_solid() { translate([-pluto_l/2, pluto_y - pluto_w/2, 3]) cube([pluto_l, pluto_w, pluto_t]); }

// ============ linkage: lever clamped on the M8 head, printed pushrod
lever_holes = [15, 17.5, 20, 22.5, 25];
module lever() {     // in the YZ plane, crank pointing +Y at tilt = tilt_mid
    difference() {
        union() {
            hull() {
                rotate([0, 90, 0]) cylinder(r = 11, h = lever_t);
                translate([0, 27, 0]) rotate([0, 90, 0]) cylinder(r = 5, h = lever_t);
            }
            translate([-0.5, 0, 0]) rotate([0, 90, 0]) cylinder(d = 11, h = 0.5 + eps);       // presses the inner race only
        }
        rotate([0, 90, 0]) translate([0, 0, -eps]) cylinder(d = m8, h = lever_t + 2*eps);
        translate([lever_t - 3.5, 0, 0]) rotate([0, 90, 0]) rotate([0, 0, 30])
            cylinder(d = m8_head_af / cos(30), h = 4, $fn = 6);                                // M8 head pocket
        for (r = lever_holes) translate([0, r, 0]) rotate([0, 90, 0]) translate([0, 0, -eps])
            cylinder(d = m3 - 0.3, h = lever_t + 2*eps);                                       // M3 thread-cut holes
    }
}
module pushrod() {   // along Z, holes link_d apart
    difference() {
        hull() { rotate([0, 90, 0]) cylinder(r = 4.5, h = rod_t); translate([0, 0, link_d]) rotate([0, 90, 0]) cylinder(r = 4.5, h = rod_t); }
        for (z = [0, link_d]) translate([-eps, 0, z]) rotate([0, 90, 0]) cylinder(d = m3, h = rod_t + 2*eps);
    }
}

// ============ stand-ins, assembly only
tilt_mid = 25;                     // crank horizontal (pointing forward) at this tilt; range -10..+60
module motor_dummy() {
    color("dimgray") translate([-mot_w/2, -mot_w/2, gap_under]) cube([mot_w, mot_w, mot_l]);
    color("silver") translate([0, 0, zf]) cylinder(d = shaft_d, h = shaft_l);
}
module servo_dummy() {
    color("black") translate([srv_case_top - srv_h, srv_y0, srv_z - srv_w/2]) cube([srv_h, srv_l, srv_w]);
}
module horn_dummy(a) {
    color("silver") translate([srv_case_top + srv_top_to_horn - horn_t, 0, srv_z]) rotate([a, 0, 0]) hull() {
        rotate([0, 90, 0]) cylinder(r = 7, h = horn_t);
        translate([0, crank_r + 3, 0]) rotate([0, 90, 0]) cylinder(r = 4, h = horn_t);
    }
}
module moving_payload() {
    color("goldenrod") platform();
    color("khaki") translate([0, 0, pf_t]) { panel_holder(); pluto_holder(); }
    color("white") translate([0, 0, pf_t + 3]) for (s = [-1, 1]) panel_place(s) panel_solid();
    color("orange") translate([0, 0, pf_t]) pluto_solid();
}
module head(t) {     // everything that pans; t = tilt
    color("seagreen") yoke();
    servo_dummy();
    a = t - tilt_mid;
    horn_dummy(a);
    translate([0, 0, z_axis]) rotate([t, 0, 0]) moving_payload();
    color("goldenrod") translate([lever_x0, 0, z_axis]) rotate([a, 0, 0]) lever();
    // pushrod stays vertical in a parallelogram; its lower hole follows the horn tip
    color("tomato") translate([rod_x0, crank_r * cos(a), srv_z + crank_r * sin(a)]) pushrod();
}

if (part == "foot") rotate([180, 0, 0]) translate([0, 0, -(zf + deck_t)]) foot();
else if (part == "yoke") translate([0, 0, -plate_bot]) yoke();
else if (part == "platform") rotate([180, 0, 0]) translate([0, 0, -pf_t]) platform();
else if (part == "panel_holder") panel_holder();
else if (part == "pluto_holder") pluto_holder();
else if (part == "lever") rotate([0, -90, 0]) lever();
else if (part == "pushrod") rotate([0, -90, 0]) pushrod();
else if (part == "assembly") {
    color("steelblue") foot();
    motor_dummy();
    rotate([0, 0, pan]) head(tilt);
}
