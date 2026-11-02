// Antenna mount for the pan-tilt head: two Maple 14 dBi panels squinted +-squint, held at the top and the bottom.
// Each panel stands in its own base half; the halves are identical (print 2), with 4 symmetric screw holes. They screw
// onto an adapter plate, one per squint angle, which screws to the platform's M3 grid and sets the angle. The panel
// stands in a shallow pocket on its half, and a cap over its top edge screws down onto two posts behind the panel's
// side edges, so the panel is clamped between the pocket and the cap and can neither slide nor tip. The cap is the
// same for every squint (print 2).
// Units mm. Same world as pan_tilt_v3.scad but z = 0 on the platform top: Y forward, tilt axis under y = 0.
// Parts: -D 'part="half"' | cap | adapter (with -D squint=10, 15 or 20) | assembly

part = "assembly";
squint = 20;         // 10, 15 or 20: the angle of each panel's boresight from forward
$fn = 48;
eps = 0.01;

// ---- Maple panel, measured 1 Nov: flat front, a low pyramid on the back, SMA in the middle of the back
ant_w = 60;  ant_h = 68;  ant_d = 13;                  // width, height, depth at the edges
ant_d_mid = 15;  sma_l = 10;                           // depth at the pyramid's top, SMA length beyond it

// ---- platform interface (must match pan_tilt_v3.scad)
grid = 15;                         // M3 tapped holes; this mount uses |x| <= 60, y = -30..90 from the tilt axis
front_y = 95;                      // front-most point of the mount (platform front edge at 96)
m3 = 3.4;  m3_tap = 2.8;

// ---- mount
cl = 0.4;                          // play around the panel in the pockets
pw = ant_w + cl;  pd = ant_d + cl; // pocket, also used for the cap
wall = 1.6;                        // 4 lines of 0.4
floor_t = 2.4;                     // base plate; it lies on the platform
lip_h = 8;                         // pocket and cap walls overlap the panel this much, the front ones too: thin
front_lip_h = 8;                   // PETG over the face's outer edge barely changes anything at 5.8 GHz
post = 7;                          // square posts behind the panel's side edges; the caps screw into them
clamp_gap = 2;                     // post tops this far below the panel top, so the cap clamps the panel, not the posts
cap_t = 2.4;
back = pd + wall + post;           // footprint depth behind the face
post_top = floor_t + ant_h - clamp_gap;
bar_h = 4;                         // bar joining the post tops
frame_d = 4;                       // depth (Y) of the bar, struts and V, centred on the posts
strut = 4;                         // diagonal struts from each post's foot up to the bar, clear of the SMA in the middle
strut_top = 12;                    // their top ends this far from the panel's centre line
v_z = post_top / 2;                // a V from each post's middle down to the back wall under the SMA
gus_l = 15;  gus_h = 35;  gus_t = 2.4;   // gusset behind each post, on the plate

// ---- printing: vertical corners rounded (inner ones filleted), frame members too; horizontal edges stay square. A 45 deg
// chamfer around every face that lies on the bed (against the first layer spreading out, "elephant's foot"), and
// chamfered pocket openings and hole mouths. The pocket's inner corners stay sharp so the panel seats.
corner_r = 1.5;
edge_r = 1;                        // rounding of the frame members' vertical edges
bed_c = 0.5;                       // chamfer on the bed
mouth_c = 0.5;                     // chamfer around the pocket openings and hole mouths
module round2d(r) { offset(r = r) offset(delta = -2*r) offset(r = r) children(); }
// linear_extrude(h) of the 2D children, bottom edge chamfered (cb) in 0.1 mm steps
module slab(h, cb = bed_c) {
    nc = round(cb / 0.1);
    for (i = [0 : nc - 1]) translate([0, 0, i * cb/nc]) linear_extrude(cb/nc + eps) offset(delta = -cb * (1 - (i + 0.5)/nc)) children();
    translate([0, 0, cb]) linear_extrude(h - cb) children();
}
// the same, upside down: from z = 0 down to -h, chamfered at z = 0 (the bed when printed flipped)
module slab_down(h, cb = bed_c) { mirror([0, 0, 1]) slab(h, cb) children(); }
// box from p with size s, vertical edges rounded r
module rbox(p, s, r = edge_r) {
    hull() for (x = [r, s[0] - r], y = [r, s[1] - r]) translate(p + [x, y, 0]) cylinder(r = r, h = s[2], $fn = 16);
}
// chamfer for a hole mouth at z0, opening up (dir 1) or down (-1)
module hole_mouth(z0, d, dir = 1) {
    translate([0, 0, z0]) mirror([0, 0, dir < 0 ? 1 : 0]) translate([0, 0, -mouth_c])
        cylinder(d1 = d, d2 = d + 2*mouth_c + 0.4, h = mouth_c + 0.2);
}

// ---- adapter plate between the halves and the platform
ad_t = 4;                          // the half's M3x6 screws thread 3.6 mm into it
ad_bar = 7;                        // width of its bars
ad_pad = 5.5;                      // pad radius around each hole
half_holes = [[12, -pd/2], [pw - 12, -pd/2], [16, -back - gus_l/2], [pw - 16, -back - gus_l/2]];

// Half footprint: the pocket and frame (x -wall..pw+wall), narrower behind the frame where only the gussets stand.
foot_lo = [-wall, -back];  foot_hi = [pw + wall, wall];
rear_x0 = post/2 - gus_t/2 - 1;    // rear part: x rear_x0..pw-rear_x0, y -back-gus_l..-back
module foot2d() {
    round2d(corner_r) {
        translate(foot_lo) square(foot_hi - foot_lo);
        translate([rear_x0, -back - gus_l]) square([pw - 2*rear_x0, gus_l + eps]);
    }
}
function in_foot(l, m) = (l[0] >= foot_lo[0] + m && l[0] <= foot_hi[0] - m && l[1] >= foot_lo[1] + m && l[1] <= foot_hi[1] - m)
                      || (l[0] >= rear_x0 + m && l[0] <= pw - rear_x0 - m && l[1] >= -back - gus_l + m && l[1] <= -back - m);

// Panel local coordinates: face at y = 0, body in y = -pd..0, x = 0..pw, z = 0 on the half's underside.
// The right panel (side +1) looks squint to the right. x_in keeps the caps, and the halves' gussets, 1 mm apart.
function x_in(s) = max(0.5 + wall * cos(s) + back * sin(s), 0.5 - rear_x0 * cos(s) + (back + gus_l) * sin(s));
function y_o(s) = front_y - wall * (sin(s) + cos(s));
function to_world(p, side, s) = [side * (x_in(s) + p[0] * cos(s) + p[1] * sin(s)), y_o(s) - p[0] * sin(s) + p[1] * cos(s)];
function to_local(q, side, s) = let(X = side * q[0] - x_in(s), Y = q[1] - y_o(s)) [X * cos(s) - Y * sin(s), X * sin(s) + Y * cos(s)];

module place(side, s) {
    mirror([side < 0 ? 1 : 0, 0, 0]) translate([x_in(s), y_o(s), 0]) rotate([0, 0, -s]) children();
}

// platform grid points under each half for the adapter's screws, clear of the half's holes
function grid_pts(s, sd) = [for (x = [-4 : 4], y = [-2 : 6]) let(q = [x * grid, y * grid], l = to_local(q, sd, s))
                            if (sd * q[0] > 4 && in_foot(l, 1) && min([for (h = half_holes) norm(l - h)]) >= 8) q];
function nearest(q, P) = let(d = [for (p = P) norm(q - p)], i = search(min(d), d)[0]) P[i];
// the panel's shape plus cl/2 all round, panel bottom at z = 0: the pocket and cap walls follow the pyramid's slope
module ant_pocket() {
    hull() {
        translate([0, -pd, -eps]) cube([pw, pd, ant_h + 2*eps]);
        translate([pw/2, -ant_d_mid - cl/2, ant_h/2]) cube(0.1, center = true);
    }
}
// 45 deg chamfer around the pocket's opening at height z (pocket coordinates), opening up (dir 1) or down (-1)
module pocket_mouth(z, dir = 1) {
    minkowski() {
        intersection() { ant_pocket(); translate([-1, -50, z - dir * mouth_c]) cube([pw + 2, 60, eps]); }
        mirror([0, 0, dir < 0 ? 1 : 0]) cylinder(r1 = 0, r2 = mouth_c + 0.2, h = mouth_c + 0.2, $fn = 16);
    }
}
module ring2d() { round2d(corner_r) translate([-wall, -pd - wall]) square([pw + 2*wall, pd + 2*wall]); }

// posts, the bar over them, the diagonal struts and the V form one frame in the plane behind the panel; a gusset behind
// each post stops it bending fore and aft
// (vertical edges rounded; their feet go down to z = -1 and half() cuts them off at the bed)
module posts() {
    for (x0 = [0, pw - post]) rbox([x0, -back, -1], [post, post, post_top + 1]);
    fy = -back + (post - frame_d)/2;
    rbox([0, fy, post_top - bar_h], [pw, frame_d, bar_h]);
    for (m = [0, 1]) translate([pw/2, 0, 0]) mirror([m, 0, 0]) translate([-pw/2, 0, 0]) {
        hull() {
            rbox([0, fy, -1], [post, frame_d, floor_t + lip_h + 1]);
            rbox([pw/2 - strut_top - strut, fy, post_top - bar_h], [strut, frame_d, bar_h]);
        }
        hull() {
            rbox([0, fy, v_z - strut/2], [post, frame_d, strut]);
            rbox([pw/2 - strut/2, fy, -1], [strut, frame_d, floor_t + lip_h + 1]);
        }
    }
    for (x0 = [0, pw - post]) translate([x0 + post/2 - gus_t/2, -back, 0]) hull() {
        rbox([0, -gus_l, -1], [gus_t, gus_l, floor_t + 1]);
        rbox([0, -2, -1], [gus_t, 3, gus_h + 1]);
    }
}

// one half, in panel local coordinates (the same part on both sides and for every squint)
module half() {
    difference() {
        union() {
            slab(floor_t) foot2d();
            slab(floor_t + lip_h) ring2d();
            intersection() { posts(); slab(post_top + 1) foot2d(); }
        }
        translate([0, 0, floor_t]) { ant_pocket(); pocket_mouth(lip_h); }
        translate([-wall - eps, -eps, floor_t + front_lip_h]) cube([pw + 2*wall + 2*eps, wall + 2*eps, lip_h]);
        for (x0 = [0, pw - post]) translate([x0 + post/2, -back + post/2, 0]) {
            translate([0, 0, post_top - 14]) cylinder(d = m3_tap, h = 14 + eps);
            hole_mouth(post_top, m3_tap);
        }
        // countersunk M3x6 into the adapter
        for (h = half_holes) translate([h[0], h[1], 0]) {
            translate([0, 0, -eps]) cylinder(d = m3, h = floor_t + 2*eps);
            hole_mouth(0, m3, -1);
            translate([0, 0, floor_t - 1.7]) cylinder(d1 = m3, d2 = 6.4, h = 1.7 + eps);
        }
    }
}

// adapter for one squint, in world coordinates: per half a ring of bars through its 4 holes, a spoke from each grid
// screw to the nearest of them, and a bar joining the two halves' front inner holes
module adapter(s) {
    function hw(sd) = [for (h = half_holes) to_world(h, sd, s)];
    order = [0, 1, 3, 2];
    module outline() round2d(1) {
        for (sd = [-1, 1]) {
            H = hw(sd);
            for (i = [0 : 3]) hull() for (p = [H[order[i]], H[order[(i + 1) % 4]]]) translate(p) circle(d = ad_bar);
            for (p = H) translate(p) circle(r = ad_pad);
            for (q = grid_pts(s, sd)) hull() { translate(q) circle(r = ad_pad); translate(nearest(q, H)) circle(d = ad_bar); }
        }
        hull() for (sd = [-1, 1]) translate(hw(sd)[0]) circle(d = ad_bar);
    }
    difference() {
        slab(ad_t) outline();
        for (sd = [-1, 1]) {
            for (p = hw(sd)) translate([p[0], p[1], 0]) {
                translate([0, 0, -eps]) cylinder(d = m3_tap, h = ad_t + 2*eps);
                hole_mouth(0, m3_tap, -1);
                hole_mouth(ad_t, m3_tap);
            }
            for (q = grid_pts(s, sd)) translate([q[0], q[1], 0]) {
                translate([0, 0, -eps]) cylinder(d = m3, h = ad_t + 2*eps);
                hole_mouth(0, m3, -1);
                translate([0, 0, ad_t - 1.7]) cylinder(d1 = m3, d2 = 6.4, h = 1.7 + eps);
            }
        }
        // squint label on the joining bar, 0.6 deep
        translate([0, (hw(1)[0][1] + hw(-1)[0][1]) / 2, ad_t - 0.6]) linear_extrude(1)
            text(str(s), size = 4.5, font = "Liberation Sans:style=Bold", halign = "center", valign = "center");
    }
}

// cap, in panel local coordinates with z = 0 on the panel's top edge
module cap2d() {     // outline seen from above
    round2d(corner_r) difference() {
        translate([-wall, -back]) square([pw + 2*wall, back + wall]);
        translate([post + 3, -back - eps]) square([pw - 2*post - 6, post + eps]);
    }
}
module cap() {     // the top plate with the tabs over the posts (clamp_gap above their tops), and the walls round the pocket
    difference() {
        translate([0, 0, cap_t]) union() {
            slab_down(cap_t) cap2d();
            slab_down(cap_t + lip_h) ring2d();
        }
        translate([0, 0, -ant_h]) { ant_pocket(); pocket_mouth(ant_h - lip_h, -1); }
        translate([-wall - eps, -eps, -lip_h - eps]) cube([pw + 2*wall + 2*eps, wall + 2*eps, lip_h - front_lip_h + eps]);
        for (x0 = [0, pw - post]) translate([x0 + post/2, -back + post/2, 0]) {
            translate([0, 0, -eps]) cylinder(d = m3, h = cap_t + 2*eps);
            hole_mouth(0, m3, -1);
            hole_mouth(cap_t, m3);
        }
    }
}

// ---- stand-ins
module panel_solid() {     // in its pocket, against the front of the pocket
    translate([cl/2, -cl/2, floor_t]) {
        hull() {
            translate([0, -ant_d, 0]) cube([ant_w, ant_d, ant_h]);
            translate([ant_w/2, -ant_d_mid, ant_h/2]) cube(0.1, center = true);
        }
        translate([ant_w/2, -ant_d_mid, ant_h/2]) rotate([90, 0, 0]) cylinder(d = 9, h = sma_l, $fn = 6);
    }
}
module antenna_mount_assembly(s) {
    color("peru") adapter(s);
    translate([0, 0, ad_t]) for (side = [-1, 1]) place(side, s) {
        color("khaki") half();
        color("tan") translate([0, 0, floor_t + ant_h]) cap();
        color("white") panel_solid();
    }
}

if (part == "half") half();
else if (part == "cap") rotate([180, 0, 0]) cap();
else if (part == "adapter") adapter(squint);
else if (part == "assembly") antenna_mount_assembly(squint);
