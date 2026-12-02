// ChirpArray mic tower -- shared parametric library (proposal "fable")
// Units: mm. Coordinate system of the models:
//   z = 0  : outer top surface of the Takachi BCAP151509G lid
//   z axis : tower axis (lid centre), pointing up
//   +x     : direction of mic 1 (latch side of the box)
// Mic i (0..7) sits on face i of an octagonal prism, azimuth = 45 deg * i (CCW seen from above).
//
// Variant "A": 8 mics on one ring (planar circular array)
// Variant "B": 8 mics on four levels (twisted-pair stack on the same octagonal prism, 3D array)
//
// Wrapper files (variant_a_circular.scad / variant_b_3d.scad) include this file,
// override parameters and call show(part).

// ------------------------------------------------------------------ resolution
$fa = 3;
$fs = 0.4;

// ------------------------------------------------------------------ variant
variant = "A";            // "A" = planar ring, "B" = two staggered rings

// ------------------------------------------------------------------ array geometry
n_mic      = 8;
r_mic      = 30;          // radius of acoustic ports = inscribed radius of octagonal head
// Height of each mic relative to the array centroid (one entry per face, mic 1..8).
// B: four levels 14 mm apart, each level carries one diametral pair, successive pairs are
// rotated by 45 deg ("twisted-pair stack"). See array_analysis.py for why this beats two plain rings.
z_pat      = (variant == "B") ? [21, -7, 7, -21, 21, -7, 7, -21] : [0, 0, 0, 0, 0, 0, 0, 0];
z_span     = max(z_pat) - min(z_pat);
z_array    = 140;         // height of array centroid above lid top

// ------------------------------------------------------------------ Takachi BCAP151509G (from drawing TY-34, 2026/04/08)
box_w      = 150;         // outer width  (+-1)
box_d      = 150;         // outer depth  (+-1)
box_h      = 90;          // outer height incl. lid (+-1)
lid_h      = 20;          // lid (top cover) height
box_wall   = 3.0;         // lid top thickness (drawing: 3 / 3.2) -- VERIFY on the real part
box_rc     = 10;          // corner radius (estimated)  -- VERIFY
lid_flat   = 120;         // usable flat square on lid top (estimated) -- VERIFY

// ------------------------------------------------------------------ MEMS mic breakout (parametric pocket)
// Default: Switch Science "Digital MEMS MIC Breakout Board" (Knowles SPH0641LU4H-1, bottom port).
// Board outline is NOT given in the product page -> VERIFY and edit these three numbers.
pcb_w      = 12.0;        // board width  (horizontal, tangential)
pcb_l      = 16.0;        // board length (vertical)
pcb_t      = 1.6;         // board thickness
pcb_port_dx = 0;          // port offset from board centre, tangential
pcb_port_dz = 0;          // port offset from board centre, vertical
pcb_clear  = 0.25;        // pocket clearance per side
pocket_d   = 0.6;         // pocket depth into the wall (locates the board)

// ------------------------------------------------------------------ acoustic port
port_d     = 2.5;         // printed port diameter
memb_d     = 6.6;         // recess for ePTFE acoustic vent (6.0 mm OD class)
memb_rec   = 0.4;         // recess depth (vent sits flush with the face)

// ------------------------------------------------------------------ head
wall       = 2.6;         // head wall thickness
mic_below  = 15;          // lowest mic centre above collar top
mic_above  = 15;          // highest mic centre below band top
r_collar   = 37;          // drip collar radius (windscreen foam rests on it)
collar_land = 1.5;
r_foam     = 42;          // outer radius of windscreen foam band (= cap radius)

// ------------------------------------------------------------------ mast / base
r_mast     = 13;
r_bore     = 6.5;         // cable bore
r_base     = 46;
base_rim_h = 10;         // puck-shaped flange (machined-flange look, room for inserts)
base_sh_r  = 25;          // shoulder radius (flange top slopes 2 mm for drainage)
base_sh_z  = 13;
base_top_z = 25;          // mast starts here
bolt_r     = 30;          // bolt circle radius, 4 x M4 at 45/135/225/315 deg
insert_d   = 5.6;         // heat-set insert hole (M4, OD ~5.9 knurl) -- per insert datasheet
insert_h   = 9.0;
oring_r    = 38.25;       // O-ring centre radius: S-75 (ID 74.5 x W 2.0)
oring_w    = 2.7;         // groove width
oring_dep  = 1.5;         // groove depth (25 % squeeze on 2.0 mm cord)
lid_hole_d = 14;          // cable hole to drill in lid
pot_r      = 9;           // potting well radius at the bottom of the bore
pot_h      = 8;

// ------------------------------------------------------------------ cap / thread
th_r       = 30.0;        // thread mean radius
th_ecc     = 0.8;         // eccentricity -> thread depth 1.6 mm
th_pitch   = 4;
th_h       = 10;          // threaded neck height
th_clear   = 0.4;         // radial clearance male/female
shoulder_h = 2;
gasket_t   = 1.5;         // flat gasket between neck rim and cap roof
cap_roof   = 3;
cap_cham   = 8;

// ------------------------------------------------------------------ core (PCB retainer + desiccant well)
core_gap   = 4.4;         // gap between inner wall and core face (PCB + foam pad)
core_r0    = 10;          // radius at the bottom of the seating cone
well_r     = 15;

// ------------------------------------------------------------------ derived
oct_c      = 1 / cos(180 / n_mic);                 // circumradius factor
r_in       = r_mic - wall;                         // inscribed radius of cavity
z_band0    = z_array + min(z_pat) - mic_below;    // collar top = band bottom
z_band1    = z_array + max(z_pat) + mic_above;    // band top
z_f1       = z_band0 - collar_land - (r_collar - r_mic);  // top of 45 deg flare
z_f0       = z_f1 - (r_collar - r_mast);           // bottom of flare = top of mast
z_neck0    = z_band1 + shoulder_h;
z_top      = z_neck0 + th_h;                       // top rim of the tower part
z_cap0     = z_band1 + shoulder_h + 0.5;           // cap skirt bottom
z_cap1     = z_top + gasket_t + cap_roof;          // cap top
r_core     = r_in - core_gap;
z_core0    = z_f0 + (core_r0 - r_bore) + 0.4;      // core bottom (seated in funnel)
z_core_ft  = z_core0 + (r_core - core_r0);         // top of seating cone
z_core1    = z_top - 0.5;

function mic_az(i) = 360 / n_mic * i;
function mic_z(i)  = z_array + z_pat[i];

// ------------------------------------------------------------------ helpers
module ngon_prism(r_inscribed, h, n = n_mic) {
    rotate([0, 0, 180 / n]) cylinder(r = r_inscribed / cos(180 / n), h = h, $fn = n);
}

// Rounded "jar" thread: an eccentric circle swept along a helix. Prints without support.
module jar_thread(r, h) {
    linear_extrude(height = h, twist = -360 * h / th_pitch, slices = ceil(h / 0.2), convexity = 4)
        translate([th_ecc, 0]) circle(r = r);
}

module at_mic(i) {
    rotate([0, 0, mic_az(i)]) translate([r_mic, 0, mic_z(i)]) children();
}

// ------------------------------------------------------------------ printed part 1: tower (base + mast + head), printed as modelled
module tower_outer() {
    // base + mast + flare + collar (body of revolution)
    rotate_extrude()
        polygon([[0, 0], [r_base - 1, 0], [r_base, 1], [r_base, base_rim_h], [r_base - 1.5, base_rim_h + 1.5],
                 [base_sh_r, base_sh_z], [r_mast, base_top_z], [r_mast, z_f0],
                 [r_collar, z_f1], [r_collar, z_f1 + collar_land],
                 [r_mic - 2, z_f1 + collar_land + (r_collar - r_mic) + 2], [0, z_band0 + 2]]);
    // octagonal mic band
    translate([0, 0, z_f1]) ngon_prism(r_mic, z_band1 - 2.5 - z_f1);
    // octagon -> round shoulder (45 deg corbel)
    hull() {
        translate([0, 0, z_band1 - 2.5]) ngon_prism(r_mic, 0.01);
        translate([0, 0, z_band1]) cylinder(r = r_mic * oct_c, h = 0.01);
    }
    translate([0, 0, z_band1]) cylinder(r = r_mic * oct_c, h = shoulder_h);
    // threaded neck with a lead-in chamfer
    intersection() {
        translate([0, 0, z_neck0]) jar_thread(th_r, th_h);
        translate([0, 0, z_neck0])
            cylinder(r1 = th_r + th_ecc + th_h - 1.2, r2 = th_r + th_ecc - 1.2, h = th_h);
    }
}

module tower_cavity() {
    // cable bore + potting well
    translate([0, 0, -1]) cylinder(r = r_bore, h = z_f0 + 2);
    translate([0, 0, -1]) cylinder(r = pot_r, h = pot_h + 1);
    translate([0, 0, pot_h]) cylinder(r1 = pot_r, r2 = r_bore, h = pot_r - r_bore);
    // 45 deg funnel limited by the octagonal cavity
    intersection() {
        translate([0, 0, z_f0]) cylinder(r1 = r_bore, r2 = r_bore + 400, h = 400);
        translate([0, 0, z_f0]) ngon_prism(r_in, z_band1 - 2.3 - z_f0);
    }
    // octagon -> round neck opening (45 deg corbel)
    hull() {
        translate([0, 0, z_band1 - 2.3]) ngon_prism(r_in, 0.01);
        translate([0, 0, z_band1]) cylinder(r = r_in, h = 0.01);
    }
    translate([0, 0, z_band1 - 0.01]) cylinder(r = r_in, h = z_top - z_band1 + 1);
}

module mic_pocket_cut() {
    // local frame: origin on outer face at port centre, +x outward, z up
    // membrane recess (outside)
    translate([-memb_rec, 0, 0]) rotate([0, 90, 0]) cylinder(d = memb_d, h = memb_rec + 1);
    // acoustic port
    translate([-wall - 1, 0, 0]) rotate([0, 90, 0]) cylinder(d = port_d, h = wall + 2, $fn = 24);
    // PCB pocket (inside), 45 deg roof so it prints without support
    pw = pcb_w + 2 * pcb_clear;
    pl = pcb_l + 2 * pcb_clear;
    translate([-wall, -pcb_port_dx, -pcb_port_dz]) hull() {
        translate([-1, -pw / 2, -pl / 2]) cube([1 + pocket_d, pw, pl]);
        translate([-1, -pw / 2, -pl / 2]) cube([1, pw, pl + pocket_d]);
    }
}

module face_label(i) {
    rotate([0, 0, mic_az(i)]) translate([r_mic - 0.4, 0, z_band0 + 1.5])
        rotate([90, 0, 90]) linear_extrude(1)
            text(str(i + 1), size = 5, halign = "center", valign = "bottom",
                 font = "Liberation Sans:style=Bold");
}

module tower() {
    difference() {
        tower_outer();
        tower_cavity();
        for (i = [0 : n_mic - 1]) {
            at_mic(i) mic_pocket_cut();
            face_label(i);
        }
        // heat-set insert holes (from below) with a small lead-in
        for (a = [45 : 90 : 315]) rotate([0, 0, a]) translate([bolt_r, 0, -0.01]) {
            cylinder(d = insert_d, h = insert_h);
            cylinder(d1 = insert_d + 1, d2 = insert_d, h = 0.6);
        }
        // O-ring groove (S-75)
        translate([0, 0, -0.01]) difference() {
            cylinder(r = oring_r + oring_w / 2, h = oring_dep);
            cylinder(r = oring_r - oring_w / 2, h = oring_dep + 1);
        }
        // orientation notch on the base rim: marks +x = mic 1
        translate([r_base, 0, 2]) rotate([0, 0, 45]) translate([-1.5, -1.5, 0]) cube([3, 3, 10]);
    }
}

// ------------------------------------------------------------------ printed part 2: rain cap (print upside down, roof on the bed)
r_cap = r_foam;
module cap() {
    difference() {
        rotate_extrude()
            polygon([[0, z_cap0], [r_cap, z_cap0], [r_cap, z_cap1 - cap_cham],
                     [r_cap - cap_cham, z_cap1], [0, z_cap1]]);
        // female thread + gasket seat
        translate([0, 0, z_neck0 - th_pitch]) jar_thread(th_r + th_clear, th_h + th_pitch + gasket_t);
        translate([0, 0, z_top]) cylinder(r = th_r + th_ecc + th_clear, h = gasket_t);
        // entry chamfer
        translate([0, 0, z_cap0 - 0.01]) cylinder(r1 = th_r + th_ecc + 1.6, r2 = th_r + th_ecc, h = 1.6);
        // annular drip groove -> sharp drip edge on the rim
        translate([0, 0, z_cap0 - 0.01]) difference() {
            cylinder(r = r_cap - 2, h = 4);
            cylinder(r1 = th_r + th_ecc + 4.5, r2 = th_r + th_ecc + 6.5, h = 4.01);
        }
        // grip flutes on the rim
        for (a = [0 : 15 : 359]) rotate([0, 0, a + 7.5])
            translate([r_cap + 0.9, 0, z_cap0 - 1]) cylinder(r = 1.5, h = z_cap1 - cap_cham - z_cap0 + 0.2, $fn = 20);
    }
}

// ------------------------------------------------------------------ printed part 3: core (presses the 8 boards, holds desiccant)
module core() {
    difference() {
        intersection() {
            translate([0, 0, z_core0]) ngon_prism(r_core, z_core1 - z_core0);
            union() {
                translate([0, 0, z_core0]) cylinder(r1 = core_r0, r2 = core_r0 + 40, h = 40);
                translate([0, 0, z_core0 + 30]) cylinder(r = 100, h = 300);
            }
        }
        // desiccant well (open top) with a breathing hole
        translate([0, 0, z_core_ft + 6]) cylinder(r = well_r, h = 300);
        translate([0, 0, z_core0 - 1]) cylinder(d = 4, h = 100, $fn = 20);
        // 4 wire slots through the seating cone (cables go under the core into the mast bore)
        for (a = [22.5 : 90 : 359]) rotate([0, 0, a])
            translate([3, -5, z_core0 - 1]) cube([40, 10, z_core_ft + 4 - z_core0 + 1]);
        // weight-saving / wire-dress windows are not needed; keep faces plain for the foam pads
    }
}

// ------------------------------------------------------------------ printed part 4: lid drill jig
module drill_jig() {
    difference() {
        union() {
            cylinder(r = r_base, h = 2);
            for (a = [0, 90]) rotate([0, 0, a]) translate([-lid_flat / 2, -4, 0]) cube([lid_flat, 8, 2]);
        }
        translate([0, 0, -1]) cylinder(d = 3.2, h = 5, $fn = 24);
        for (a = [45 : 90 : 315]) rotate([0, 0, a]) translate([bolt_r, 0, -1]) cylinder(d = 3.2, h = 5, $fn = 24);
        // arrow pointing to +x (mic 1 / latch side)
        translate([r_base - 12, 0, 1.4]) linear_extrude(1) polygon([[0, -4], [8, 0], [0, 4]]);
        // lightening windows
        for (a = [0 : 90 : 359]) rotate([0, 0, a]) translate([0, 0, -1]) linear_extrude(5)
            polygon([for (t = [20 : 5 : 70]) [bolt_r * 0.55 * cos(t), bolt_r * 0.55 * sin(t)],
                     for (t = [70 : -5 : 20]) [(r_base - 6) * cos(t) * 0.0 + 12 * cos(t), 12 * sin(t)]]);
    }
}

// ------------------------------------------------------------------ non-printed items (for visualisation only)
module foam_band() {
    difference() {
        translate([0, 0, z_f1 + collar_land + 1]) cylinder(r = r_foam, h = z_cap0 - (z_f1 + collar_land + 1) - 0.3);
        translate([0, 0, z_f1]) ngon_prism(r_mic + 0.05, 300);
        translate([0, 0, z_f1]) cylinder(r1 = r_collar + 1 + 0.05, r2 = r_mic - 2, h = collar_land + r_collar - r_mic + 3);
    }
}

module pcb(i) {
    at_mic(i) translate([-wall + pocket_d, -pcb_port_dx, -pcb_port_dz]) {
        color([0.1, 0.45, 0.2]) translate([-pcb_t, -pcb_w / 2, -pcb_l / 2]) cube([pcb_t, pcb_w, pcb_l]);
        color([0.8, 0.8, 0.82]) translate([-pcb_t - 1.0, -1.8 + pcb_port_dx, -1.4 + pcb_port_dz]) cube([1.0, 3.6, 2.8]);
        // closed-cell foam pad between board and core
        color([0.2, 0.2, 0.22]) translate([-core_gap + pocket_d + 0.05, -pcb_w / 2, pcb_l / 2 - 5]) cube([core_gap - pocket_d - pcb_t - 0.1, pcb_w, 5]);
        color([0.2, 0.2, 0.22]) translate([-core_gap + pocket_d + 0.05, -pcb_w / 2, -pcb_l / 2]) cube([core_gap - pocket_d - pcb_t - 0.1, pcb_w, 5]);
    }
}

module membrane(i) {
    color([0.97, 0.97, 0.97]) at_mic(i) translate([-memb_rec, 0, 0]) rotate([0, 90, 0])
        cylinder(d = memb_d - 0.6, h = memb_rec - 0.05);
}

module cap_gasket() {
    color([0.15, 0.15, 0.15]) translate([0, 0, z_top]) difference() {
        cylinder(r = th_r + th_ecc + 0.2, h = gasket_t);
        translate([0, 0, -1]) cylinder(r = r_in - 0.5, h = gasket_t + 2);
    }
}

module oring() {
    color([0.1, 0.1, 0.1]) translate([0, 0, 0.75 - 0.25])
        rotate_extrude() translate([oring_r, 0]) scale([1, 0.75]) circle(d = 2.0, $fn = 20);
}

module screws() {
    color([0.75, 0.75, 0.78]) for (a = [45 : 90 : 315]) rotate([0, 0, a]) translate([bolt_r, 0, 0]) {
        translate([0, 0, -box_wall - 0.8]) cylinder(d = 3.9, h = box_wall + 0.8 + 7, $fn = 20);
        translate([0, 0, -box_wall - 0.8]) cylinder(d = 9, h = 0.8, $fn = 30);        // washer
        translate([0, 0, -box_wall - 0.8 - 2.6]) cylinder(d = 7.5, h = 2.6, $fn = 30); // pan head
    }
}

module inserts() {
    color([0.85, 0.7, 0.3]) for (a = [45 : 90 : 315]) rotate([0, 0, a]) translate([bolt_r, 0, 0.3])
        difference() { cylinder(d = insert_d + 0.1, h = 8.1, $fn = 24); translate([0, 0, -1]) cylinder(d = 3.9, h = 12, $fn = 20); }
}

module rbox(w, d, h, r) {
    hull() for (sx = [-1, 1], sy = [-1, 1]) translate([sx * (w / 2 - r), sy * (d / 2 - r), 0]) cylinder(r = r, h = h);
}

// Simplified BCAP151509G: body + hinged lid (hinge on -x, latches on +x)
module box(drilled = true) {
    // lid
    color([0.80, 0.81, 0.80]) difference() {
        hull() {
            translate([0, 0, -lid_h]) rbox(box_w, box_d, lid_h - 3, box_rc);
            translate([0, 0, -lid_h]) rbox(box_w - 6, box_d - 6, lid_h, box_rc - 2);
        }
        translate([0, 0, -lid_h - 1]) rbox(box_w - 2 * box_wall, box_d - 2 * box_wall, lid_h + 1 - box_wall, box_rc - 2);
        if (drilled) {
            translate([0, 0, -10]) cylinder(d = lid_hole_d, h = 20);
            for (a = [45 : 90 : 315]) rotate([0, 0, a]) translate([bolt_r, 0, -10]) cylinder(d = 4.5, h = 20, $fn = 20);
        }
    }
    // body
    color([0.76, 0.77, 0.76]) difference() {
        union() {
            translate([0, 0, -box_h]) hull() {
                rbox(box_w - 8, box_d - 8, 1, box_rc - 2);
                translate([0, 0, 6]) rbox(box_w - 4, box_d - 4, box_h - lid_h - 7.5, box_rc);
            }
            translate([0, 0, -lid_h - 7]) rbox(box_w, box_d, 6, box_rc);   // gasket flange
        }
        translate([0, 0, -box_h + 3.2]) rbox(box_w - 4 - 2 * box_wall, box_d - 4 - 2 * box_wall, box_h, box_rc - 2);
    }
    // latches (+x) and hinge (-x)
    color([0.7, 0.7, 0.72]) for (sy = [-55, 55]) translate([box_w / 2 - 0.5, sy - 7, -lid_h - 15]) cube([2.5, 14, 22]);
    color([0.72, 0.73, 0.72]) for (sy = [-55, 55]) translate([-box_w / 2 - 2, sy, -lid_h + 2]) rotate([90, 0, 0]) cylinder(r = 4, h = 22, center = true);
}

// Spresense main + extension board stack, very rough, for context in section views
module electronics() {
    color([0.1, 0.35, 0.6]) translate([-45, -45, -box_h + 3.2 + 8]) cube([90, 90, 1.6]);
    color([0.15, 0.15, 0.15]) translate([-10, -30, -box_h + 3.2 + 9.6]) cube([25, 50, 12]);
    color([0.1, 0.4, 0.25]) translate([-8, -25, -box_h + 3.2 + 21.6]) cube([21, 50, 1.2]);
}

c_print = [0.93, 0.93, 0.90];
c_cap   = [0.93, 0.93, 0.90];
c_core  = [0.52, 0.60, 0.70];
c_foam  = [0.16, 0.17, 0.19];

// Removes the wedge between azimuth a0 and a1 (deg) -> section views
module cut_wedge(a0 = 225, a1 = 360, on = true) {
    if (on) difference() {
        children();
        translate([0, 0, -200]) linear_extrude(600)
            polygon(concat([[0, 0]], [for (a = [a0 : 5 : a1]) [300 * cos(a), 300 * sin(a)]]));
    } else children();
}

module assembly(explode = 0, cut = false, foam = true, with_box = true) {
    e = explode;
    ex = (explode > 0) ? 2.4 * z_span : 0;   // extra lift for the taller head of variant B
    // every item is cut separately so that cut faces keep the colour of their part
    color(c_print) cut_wedge(on = cut) tower();
    translate([0, 0, 2.5 * e + ex]) color(c_cap) cut_wedge(on = cut) cap();
    translate([0, 0, 1.6 * e + ex]) color(c_core) cut_wedge(on = cut) core();
    translate([0, 0, 2.25 * e + ex]) color([0.15, 0.15, 0.15]) cut_wedge(on = cut) cap_gasket();
    // exploded: the foam band is shown beside the head (it is a strip wrapped around it)
    if (foam) translate([1.7 * e * cos(40), 1.7 * e * sin(40), 0]) color(c_foam) cut_wedge(on = cut) foam_band();
    translate([0, 0, -0.25 * e]) color([0.1, 0.1, 0.1]) cut_wedge(on = cut) oring();
    if (with_box) translate([0, 0, -0.6 * e]) {
        if (cut) color([0.78, 0.79, 0.78]) cut_wedge() box(); else box();
    }
    if (with_box && cut) translate([0, 0, -0.6 * e]) electronics();
    // in section views the boards inside the removed wedge are hidden, the others are shown whole
    for (i = [0 : n_mic - 1]) if (!cut || mic_az(i) <= 225) {
        translate([0, 0, 0.72 * e + 0.5 * ex]) pcb(i);
        rotate([0, 0, mic_az(i)]) translate([0.3 * e, 0, 0]) rotate([0, 0, -mic_az(i)]) membrane(i);
    }
    translate([0, 0, -0.12 * e]) color([0.85, 0.7, 0.3]) cut_wedge(on = cut) inserts();
    translate([0, 0, -1.0 * e]) color([0.75, 0.75, 0.78]) cut_wedge(on = cut) screws();
}

// Dispatcher used by the wrapper files and build.sh
module show(part) {
    if (part == "tower") tower();
    else if (part == "cap") translate([0, 0, z_cap1]) rotate([180, 0, 0]) cap();     // print orientation
    else if (part == "core") translate([0, 0, -z_core0]) core();
    else if (part == "drill_jig") drill_jig();
    else if (part == "assembly") assembly();
    else if (part == "assembly_nofoam") assembly(foam = false);
    else if (part == "exploded") assembly(explode = 70, foam = true);
    else if (part == "section") assembly(cut = true);
    else if (part == "section_head") assembly(cut = true, with_box = false);
    else echo(str("unknown part: ", part));
}
