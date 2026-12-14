# 3D CAD (`mount/`) & Printing Conventions

`mount/` is a separate git submodule (`mavic_finder_3d_parts`). Always commit inside `mount/` first (checking its local git author config), push if requested, then bump the submodule pointer in the parent repo (`git commit -- mount`).

## OpenSCAD & Printing Setup

- **OpenSCAD:** Use **`openscad-nightly`** (AppImage with **Manifold** backend by default — ~100× faster than system OpenSCAD 2021.01; full 30-check clearance sweep runs in ~12 s instead of ~25 min).
  - *Manifold quirk:* Exact face contact is flagged as a zero-volume "overlap" (CGAL called it clear).
  - *OpenSCAD gotcha:* Top-level variables referenced before their definition evaluate to `undef` silently — always inspect `WARNING` lines during exports/clearance runs.
- **Printer & Slicer:** Bambu Lab A1 (256 mm bed), Bambu Studio (or OrcaSlicer), PETG (0.2 mm layers, 4 walls, 25–30% infill).
- **Supports are OK:** Design for compact function and clean geometry first; **do not** add 45° cones, extra depth, or awkward gussets solely to print support-free (flag a steep overhang in one line at most).
- **Edge rounding:** Round vertical edges for printability; keep horizontal edges square (user prefers the look) and functional pockets/nut traps sharp. Keep 0.5 mm 45° bed/hole-mouth chamfers.

## Fastener Rules (Updated 30 Nov 2026)

- **Allowed stock:** Use **only M3×8, M3×12, M3×20** (except M8×25 tilt axles) unless physically impossible; flag any unavoidable exception.
- **Head style (from 30 Nov 2026):** Moving from PZ countersunk screws to **DIN 912 / ISO 4762 hex socket (Allen) cap heads** (A2 stainless, Ø5.5 × 3.0 mm head, 2.5 mm hex key) + DIN 125 M3 washers (7 mm OD).
  - New designs: **flush counterbore ~6.5 mm wide × 3.2 mm deep + Ø3.4 mm clearance hole**; **no countersinks** (cones wedge and split printed plastic).
  - **Depth warning:** Socket screw length is measured *under the head* (countersunk length includes the head), so in a flush counterbore the tip reaches **~3 mm deeper** than a same-length countersunk screw — always recheck tap depths!
  - Legacy `pan_tilt.scad` and `antenna_mount.scad` still have old countersinks (bridged with DIN 125 washers on existing prints).

## 4-Antenna Inverted-T Helmet Mount (`mount/helmet_t_mount.scad`, revised 5 Dec 2026, ready to print)

- L / C / R at −30 / 0 / +30° + U at +25° above C on its centre line; reuses existing unchanged `antenna_half` ×3 (L, C, R) + `antenna_cap` ×3 (L, R, U — C's cap is `u_tower`). Three **support-free** printed parts (~77 cm³ total):
  - `base` (`helmet_t_base.stl`, 34.8 cm³, 183 × 56 × 7 mm): 7 mm lattice (12 top M3 taps for L/C/R, no tower foot) fastened **from below** to a shared device bottom plate (also carrying `pluto_mount`) via **4 × M3 through-tapped holes on a 40 × 30 mm rectangle** (`x = ±20`, `y = −18` & `−48`, matching `pluto_mount`'s 40 mm lateral pitch; min 11.44 mm from top M3 holes).
  - `u_tower` (`helmet_t_u_tower.stl`, 22.8 cm³, **32.5 mm tall**, prints upside down on its `2,289 mm²` flat tilted seat with **NO supports**): legless sleeved cap-adapter clamping C's panel top directly (`c_gap = 0`, `clamp_gap = 1.0 mm` above C's posts) with **30 mm deep column sleeves** (`3.2 mm` rear spine + `1.6 mm` outer wall down toward C's gussets; `18 mm` bar-notched inner wall clear of C's diagonal struts; `0.25 mm` slip fit) + **2× M3×12 into C's posts** (`2.5 mm` flange, flat `Ø6.6` counterbore working with both countersunk and DIN 912 heads) + flat `+25°` tilted 4× M3 seat (`u_tap_d = 6.2 mm`) + rear gussets. Total height **153.9 mm** above bottom plate; wide-open space behind C for coax.
  - `u_half` (`helmet_t_u_half.stl`, 19.7 cm³): identical to `antenna_half` (same 4 `half_holes` & cap fit, prints flat with zero supports) with two walled `Ø6.6 mm` underside relief pockets under its posts so C's 2× M3×12 heads sit cleanly underneath at zero extra height.
- All three STLs verified watertight with **0 non-manifold edges, 0 degenerate triangles, 1 component**. `part="check"` is empty with **ZERO exclusions** across all 6 solids (including the 30 mm sleeves on C's posts and DIN 912 C-post heads inside `u_half`'s relief pockets), checks `base` in shadow tests, and passes for `el_tilt=25` and `el_tilt=20`.
- Works with user's existing countersunk M3×8 / M3×12 bolts now, and DIN 912 Allen bolts later.
- OpenSCAD tricks used: `include <antenna_mount.scad>` also runs its part switch — neutralised by redefining `module antenna_mount_assembly(s, n) {}` after the include (last definition wins); module definitions are not allowed inside a child block `{}` (define them at module scope); for coloured section views wrap each coloured piece as `color() render() intersection()` or the cut faces show OpenCSG's back-face green.

## Key Measured Component Dimensions

- **Maple Wireless 5.8 GHz patch panel:** 60 W × 68 H mm, 13 mm deep at edges, 15 mm deep at rear center pyramid, rear-center SMA sticks out ~10 mm.
- **PlutoSky R2 body:** 97 × 64 mm flat bottom, 20.6 mm tall center; at SMA end both long sides step down to 12 mm wide × 13 mm tall shoulders for 60 mm (keep clear above shoulders for JP5 GPIO header); SMA jacks protrude 8 mm (105 mm overall).
- **Servos (calibration table):** DS3218MG 40.5 × 20.5 × 40.5 mm; FT6335M 40.4 mm long, spline 10.1 mm from end, cable housing 6.5 × 7 × 6.5 mm at spline-end bottom.
