// ChirpArray A21 mic tower for Takachi BCAP151509G -- merged design (Fable head/ports/4-level B x Astra cassettes)
//   * self-indexing: no angle in the stack is set by hand
//   * fully printed mounting: threaded stem + printed nut + lock clip
//   * every seal is silicone sealant in a defined groove (no gasket, no O-ring, no gland, no insert)
//   * real hardware: IM73D122 PDM mic boards (18 x 18), carrier 100 x 94, PWR12 50 x 38
//
// The box STANDS on one of its plain sides' opposite: the tower sits on the upward plain wall of the BODY,
// the 150 x 150 lid faces the front and opens sideways without moving any mic cable.
//
// Units: mm. Tower coordinate system (in use):
//   z = 0 : outer surface of the upward plain wall, z up; tower axis at the wall centre in x, seat_y from the back
//   +x    : CH1 axis = towards the LATCH side (right when facing the lid), parallel to the 150 mm edges
//   +y    : towards the box back (= outside of the box floor); the lid is at -y
// Mic i (0..7) = CH(i+1) sits on face i of the octagonal head, azimuth 45 deg * i (counter-clockwise from above).
//
// Usage:  openscad -D 'variant="B"' -D 'part="tower"' -o tower_B.stl chirptower.scad
//   variant : "A" (planar ring) | "B" (4-level staggered opposing pairs)
//   part    : tower | cap | cassette | cassette_nomembrane | nut | lock_clip | potting_dam | drill_template |
//             board_tray | power_gland | power_nut                                   (print orientation)
//             assembly | assembly_nofoam | exploded | section | section_head | tray_installed | tray_exploded |
//             align_template | align_base | align_cassette | align_top | mount_detail | fitcheck   (pictures / checks)
//             step (with step_n = 1..14) | item (with item = "...")       (assembly manual, see figures.py)

$fa = 3;
$fs = 0.4;

variant = "A";
part    = "assembly";

// ------------------------------------------------------------------ array geometry
n_mic   = 8;
r_mic   = 40;      // radius of the acoustic ports (= inscribed radius of the octagonal head); >= 36 with the IM73 board
// height of each mic relative to the array centroid, CH1..CH8
z_pat   = (variant == "B") ? [21, -7, 7, -21, 21, -7, 7, -21] : [0, 0, 0, 0, 0, 0, 0, 0];
z_mic_min = 100;   // lowest port above the box wall (reflection from the box)

// ------------------------------------------------------------------ Takachi BCAP151509G (ABS, IP65; drawing TY-34)
box_w  = 150;      // +-1, along x                                   -- VERIFY on the real part
box_d  = 90;       // +-1, lid + body, along y                       -- VERIFY
box_l  = 150;      // +-1, along z when standing                     -- VERIFY
lid_h  = 20;       // lid part of box_d
wall_t = 3.0;      // wall thickness (drawing: 3 / 3.2)              -- VERIFY
box_rc = 10;       // corner radius (estimated)                      -- VERIFY
seat_y = 31;       // tower axis from the back face (seat 84 x 54 as verified on the earlier head)
box_in = 126;      // usable inner width / height (drawing: 125.5 .. 126)
box_nut_pitch = 110;   // "2-M4 insert nut": two of the four points (+-55, 0) / (0, +-55) on the floor -- VERIFY which pair

// ------------------------------------------------------------------ printed stem + nut (the only penetration for the mics)
// Round (knuckle) thread = eccentric circle swept along a helix. Steepest flank = atan(2*pi*ecc/pitch) from vertical.
st_rmaj   = 15;      // stem thread major radius  -> "Rd 30 x 5"
st_pitch  = 5;
st_ecc    = 0.75;    // thread depth 1.5 mm, steepest flank 43 deg
st_clear  = 0.40;    // radial clearance stem / nut (0.4 mm nozzle)
st_bore   = 9.5;     // cable + potting bore radius (a GH plug passes)
wall_hole = 32;      // hole in the box wall (step drill)
nut_h     = 8;       // nut body
nut_r     = 21;
crown_h   = 6.5;     // slotted crown for the lock clip
crown_r   = 18.5;
n_slot    = 12;      // crown slots: 30 deg steps
st_groove_r  = 12.6;       // groove bottom radius
stem_len  = wall_t + nut_h + crown_h + 1.5;
nut_phase = 360 * (stem_len - wall_t + 1) / st_pitch;      // rotation that meshes the model nut with the model stem (pictures / fit check)
st_groove_az = [nut_phase % 30 + 60, nut_phase % 30 + 165]; // two axial grooves in the stem, 105 deg apart -> 15 deg lock resolution

// ------------------------------------------------------------------ anti-rotation pins (printed, tapered = zero play)
// Both pins are on the +y side of the x axis, so the tower cannot go on turned by 180 deg.
pins     = [[-34, 8], [34, 8]];
pin_d0   = 6.2;    // root diameter (interference in a 6.0 hole)
pin_d1   = 5.6;    // tip diameter
pin_h    = 2.8;    // shorter than the wall thickness
pin_hole = 6.0;    // hole to drill in the wall

// ------------------------------------------------------------------ base (flats parallel to the box edges)
base_w   = 84;     // along x: the two long flats are the compass reference (parallel to CH1)
base_d   = 54;     // along y
base_rc  = 10;
base_rim = 5;      // vertical part of the flats at the corners
seal_w   = 2.0;    // sealant groove width
seal_d   = 1.0;    // sealant groove depth

// ------------------------------------------------------------------ mast
r_mast  = 16;
r_bore  = 9;

// ------------------------------------------------------------------ IM73D122 PDM mic board (A21 order, PDM-mic)
// Cassette print frame: origin = acoustic port, x tangential, y up. Bottom port dia 0.8 on the back of the board.
pcb_w = 18;                  // tangential
pcb_l = 18;                  // vertical
pcb_t = 1.6;
pcb_up   = 13.68;            // board edge above the port (JST GH connector side, connector centre 8.68 above the port)
pcb_down = 4.32;             // board edge below the port
pcb_holes = [[-6, -1.82], [6, -1.82]];   // two dia 2.2 holes, 12 mm apart, 1.82 mm from the port away from the connector
pcb_pilot = 1.6;             // M2 x 4 pan screws, 3 mm deep (as verified on the earlier coupons)
pcb_gap  = 0.5;              // board stand-off = height of the sealant dam ring around the port

// ------------------------------------------------------------------ cassette (one identical part for all 8 channels)
// "Shield" outline: flat top, 45 deg point at the bottom = one-way key, sheds water, prints without support.
cas_cl_u = 0.10;   // tangential clearance per side (locating fit)
cas_cl_v = 0.25;   // vertical clearance
cas_t    = 3.6;    // plate thickness (3 mm blind M2 holes + 0.6 skin under the vent)
cas_pad  = 0.6;    // stand-off pads = defined sealant gap
win_hw   = pcb_w / 2 + 0.4;                // window in the head wall: the board passes through it
win_vt   = pcb_up + 0.6;
win_va   = -(pcb_down + 0.6) - win_hw;
bead_in  = 0.9;    // sealant groove on the cassette back: 0.9 .. 2.5 mm outside the window
bead_w   = 1.6;
bead_d   = 0.8;
cas_hw   = win_hw + bead_in + bead_w + 0.9;
scr_v    = [win_vt + bead_in + bead_w + 3.2, win_va - (bead_in + bead_w) * sqrt(2) - 3.2];   // M2 x 10 on the centre line
cas_vt   = scr_v[0] + 3.6;
cas_va   = scr_v[1] - 3.6;
scr_d    = 2.4;    // clearance for M2
scr_pilot = 1.6;   // tapped straight into the print
scr_depth = 6.4;
port_d   = 2.5;    // port: dia 2.5 x 3.6 long (+ 0.5 dam)
port_tilt_nomem = 25;        // downward port angle of the no-membrane fallback cassette

// ------------------------------------------------------------------ head
rec_d    = cas_t + cas_pad;  // recess depth -> cassette face flush with the head face
wall     = rec_d + 2.8;      // head wall
rib_t    = 4.5;              // internal rib behind each bay (takes the screws)
rib_w    = 8;
mic_below = -cas_va + cas_cl_v + cas_cl_u + 2;   // lowest port above collar top
mic_above = max(cas_vt + cas_cl_v + 6.6, scr_v[0] + rib_t + 7.5);   // highest port below band top (bay number, rib run-out above the screw)
collar_land = 1.5;

// ------------------------------------------------------------------ cap / thread
th_ecc   = 0.6;    // depth 1.2 mm, steepest flank 43 deg
th_pitch = 4;
th_h     = 8;
th_clear = 0.4;
cap_gap  = 0.6;    // sealant gap between neck rim and cap roof
cap_roof = 4.5;
cap_cham = 8;
level_d  = 15.4;   // seat for a dia 15 bull's-eye level on top of the cap

// ------------------------------------------------------------------ drill template
tpl_t     = 6.0;   // plate thickness = length of the drill guides
tpl_fence = 12;    // fence depth below the wall surface
tpl_pilot = 3.0;   // pilot drill

// ------------------------------------------------------------------ boards (A21 order; x/y of the placement files, y up)
carrier_size  = [100, 94];
carrier_holes = [[3, 3], [87.5, 2], [3, 73.5], [87, 73.5]];           // dia 2.2
pwr_size      = [50, 38];
pwr_holes     = [[3, 3], [47, 3], [3, 35], [47, 35]];                 // dia 2.2
tray_t   = 2.4;
car_so   = 7;      // carrier stand-off height
pwr_so   = 16;     // PWR12 stand-off height (clears JA1 on the carrier)
// carrier: service edge (USB, microSD, y = 0) to the latch side, board +x up
car_x0   = 37;     // tray X of the service edge
car_y0   = -55;    // tray Y of board x = 0
pwr_x0   = 23.5;   // tray X of PWR12 y = 0
pwr_y1   = 59;     // tray Y of PWR12 x = 0
pw_hole  = 16.5;   // power entry hole in the bottom wall
pw_pos   = [48, 30];   // tray X, depth above the floor

// ------------------------------------------------------------------ derived
oct_c    = 1 / cos(180 / n_mic);
r_in     = r_mic - wall;
r_collar = r_mic + 7;
r_foam   = r_mic + 12;
th_rmaj  = r_mic * oct_c - 1.2;
th_r     = th_rmaj - th_ecc;
r_neck   = min(th_r - th_ecc - 2.0, r_in * oct_c + 0.3);
r_c0     = sqrt(pow(base_w / 2 - base_rc, 2) + pow(base_d / 2 - base_rc, 2)) + base_rc;   // corner distance of the base
z_cone   = base_rim + r_c0 - r_mast;                        // top of the 45 deg base cone
// centroid height: lowest port >= z_mic_min, and the flare must clear the base cone
z_array  = ceil(max(z_mic_min - min(z_pat),
                    z_cone + 1 + (r_collar - r_mast) + collar_land + (r_collar - r_mic) + mic_below - min(z_pat)));
z_band0  = z_array + min(z_pat) - mic_below;
z_band1  = z_array + max(z_pat) + mic_above;
z_f1     = z_band0 - collar_land - (r_collar - r_mic);
z_f0     = z_f1 - (r_collar - r_mast);
z_neck0  = z_band1 + 1.5;
z_top    = z_neck0 + th_h;
z_cap0   = z_neck0 + 0.5;
z_cap1   = z_top + cap_gap + cap_roof;

assert(z_f0 >= z_cone, "flare collides with the base cone");
assert(2 * r_mic * tan(180 / n_mic) >= 2 * (cas_hw + cas_cl_u) + 4, "face too narrow for the IM73 cassette: r_mic >= 36");
echo(str("variant ", variant, "  r_mic ", r_mic, "  z_array ", z_array, "  top of cap ", z_cap1, "  print height ", z_top + stem_len));

function mic_az(i) = 360 / n_mic * i;
function mic_z(i)  = z_array + z_pat[i];
function car_xy(p) = [car_x0 - p[1], car_y0 + p[0]];     // carrier (x, y) -> tray (X, Y), board rotated +90 deg
function pwr_xy(p) = [pwr_x0 + p[1], pwr_y1 - p[0]];     // PWR12  (x, y) -> tray (X, Y), board rotated -90 deg

// ------------------------------------------------------------------ helpers
module ngon2d(r_inscribed, n = n_mic) { rotate(180 / n) circle(r = r_inscribed / cos(180 / n), $fn = n); }
module ngon_prism(r_inscribed, h) { linear_extrude(h) ngon2d(r_inscribed); }
module shield2d(hw, vt, va) { polygon([[-hw, vt], [hw, vt], [hw, va + hw], [0, va], [-hw, va + hw]]); }
module rrect2d(s, r) { offset(r = r) square([s[0] - 2 * r, s[1] - 2 * r], center = true); }
module ridge2d(w) { difference() { children(); offset(delta = -w) children(); } }
// extrude a 2D shape (x = tangential, y = vertical) along the local +x (radial) axis
module ex_x(h) { rotate([90, 0, 90]) linear_extrude(h) children(); }
// round thread, r = mean radius
module rd_thread(r, h, pitch, ecc) {
    linear_extrude(height = h, twist = -360 * h / pitch, slices = ceil(h / 0.2), convexity = 4)
        translate([ecc, 0]) circle(r = r);
}
// local frame of bay i: origin = port centre on the head face, +x outward, +y tangential, +z up
module at_mic(i) { rotate([0, 0, mic_az(i)]) translate([r_mic, 0, mic_z(i)]) children(); }
// cassette print frame (z = 0 outer face, x tangential, y vertical) -> bay frame
module cas_mount() { rotate([90, 0, -90]) children(); }

// ================================================================== printed part 1: tower (stem + base + mast + head)
// Printed UPSIDE DOWN (neck rim on the bed, stem and pins on top), so every in-use upward surface is >= 45 deg
// and the stem thread is printed with its axis vertical.
module base2d() { rrect2d([base_w, base_d], base_rc); }
module tower_outer() {
    intersection() {   // threaded stem with a lead-in at its free end
        translate([0, 0, -stem_len]) rd_thread(st_rmaj - st_ecc, stem_len + 0.01, st_pitch, st_ecc);
        translate([0, 0, -stem_len]) cylinder(r1 = st_rmaj - 1.6, r2 = st_rmaj + stem_len - 1.6, h = stem_len + 0.01);
    }
    for (p = pins) translate([p[0], p[1], -pin_h]) cylinder(d1 = pin_d1, d2 = pin_d0, h = pin_h + 0.01, $fn = 32);
    intersection() {   // base: rectangle whose top is a 45 deg cone
        linear_extrude(z_cone + 1) base2d();
        rotate_extrude() polygon([[0, 0], [r_c0, 0], [r_c0, base_rim], [r_mast, z_cone], [0, z_cone]]);
    }
    rotate_extrude()
        polygon([[0, 0], [r_mast, 0], [r_mast, z_f0], [r_collar, z_f1], [r_collar, z_f1 + collar_land],
                 [r_mic - 2, z_f1 + collar_land + (r_collar - r_mic) + 2], [0, z_band0 + 2]]);
    translate([0, 0, z_f1]) ngon_prism(r_mic, z_band1 - 2.5 - z_f1);
    hull() {
        translate([0, 0, z_band1 - 2.5]) ngon_prism(r_mic, 0.01);
        translate([0, 0, z_band1]) cylinder(r = r_mic * oct_c, h = 0.01);
    }
    hull() {
        translate([0, 0, z_band1]) cylinder(r = r_mic * oct_c, h = 0.01);
        translate([0, 0, z_neck0]) cylinder(r = th_rmaj, h = 0.01);
    }
    intersection() {
        translate([0, 0, z_neck0]) rd_thread(th_r, th_h, th_pitch, th_ecc);
        translate([0, 0, z_neck0]) cylinder(r1 = th_rmaj + th_h - 1.0, r2 = th_rmaj - 1.0, h = th_h);
    }
}

module rib_solids(z0, z1) {   // ribs behind every bay, with a 45 deg run-out at their in-use top (support-free upside down)
    for (i = [0 : n_mic - 1]) rotate([0, 0, mic_az(i)]) {
        translate([r_in - rib_t, -rib_w / 2, z0]) cube([rib_t + 2, rib_w, z1 - z0]);
        hull() {
            translate([r_in - rib_t, -rib_w / 2, z1 - 0.01]) cube([rib_t + 2, rib_w, 0.01]);
            translate([r_in + 0.5, -rib_w / 2, z1 + rib_t + 0.5]) cube([1.5, rib_w, 0.01]);
        }
    }
}

module tower_cavity() {
    z_rt = z_band1 - 5.5 - rib_t;
    translate([0, 0, -stem_len - 1]) cylinder(r = st_bore, h = stem_len + 1.01);   // stem bore = potting zone
    translate([0, 0, -0.01]) cylinder(r = r_bore, h = z_f0 + 3);                   // mast bore; the step holds the potting dam
    difference() {
        intersection() {
            translate([0, 0, z_f0 + 2]) cylinder(r1 = r_bore, r2 = r_bore + 400, h = 400);   // 45 deg funnel
            translate([0, 0, z_f0]) ngon_prism(r_in, z_band1 - 4.3 - z_f0);
        }
        rib_solids(z_f0 - 1, z_rt);
    }
    hull() {
        translate([0, 0, z_band1 - 4.5]) ngon_prism(r_in, 0.01);
        translate([0, 0, z_band1]) cylinder(r = r_neck, h = 0.01);
    }
    translate([0, 0, z_band1 - 0.01]) cylinder(r = r_neck, h = z_top - z_band1 + 1);
}

module bay_cut(i) {
    at_mic(i) {
        // keyed recess (shield outline) and the window behind it
        translate([-rec_d, 0, 0]) ex_x(rec_d + 1)
            shield2d(cas_hw + cas_cl_u, cas_vt + cas_cl_v, cas_va - cas_cl_v - cas_cl_u);
        translate([-wall - rib_t - 1, 0, 0]) ex_x(wall + rib_t + 2) shield2d(win_hw, win_vt, win_va);
        // pilot holes for the two M2 x 10 screws
        for (v = scr_v) translate([-rec_d - scr_depth, 0, v]) rotate([0, 90, 0]) cylinder(d = scr_pilot, h = scr_depth + 0.1, $fn = 20);
        // pry slot: a blade goes in here to peel a sealed cassette
        translate([-rec_d, cas_hw - 6, cas_vt]) cube([rec_d + 1, 5, cas_cl_v + 2]);
        // bay (channel) number above the recess
        translate([-0.5, -3, cas_vt + cas_cl_v + 1.4]) rotate([90, 0, 90]) linear_extrude(1)
            text(str(i + 1), size = 4.2, halign = "center", valign = "bottom", font = "Liberation Sans:style=Bold");
    }
}

module flat_text(t, az) {   // engraved on a long base flat
    rotate([0, 0, az]) translate([0, -base_d / 2 + 0.5, 1.5]) rotate([90, 0, 0]) linear_extrude(1)
        text(t, size = 6, halign = "center", valign = "bottom", font = "Liberation Sans:style=Bold");
}

module tower() {
    difference() {
        tower_outer();
        tower_cavity();
        for (i = [0 : n_mic - 1]) bay_cut(i);
        // axial grooves in the stem for the lock clip
        for (a = st_groove_az) rotate([0, 0, a]) translate([st_groove_r, -2.1, -stem_len - 1]) cube([10, 4.2, stem_len - wall_t - 1]);
        // sealant grooves on the seat: one loop near the edge (encloses stem and pins), one ring around the stem
        translate([0, 0, -0.01]) linear_extrude(seal_d) {
            ridge2d(seal_w) offset(delta = -2.6) base2d();
            ridge2d(seal_w) circle(r = wall_hole / 2 + 4.5);
        }
        // CH1 marks on the long flats (the arrow always points to +x)
        flat_text("CH1 >", 0);
        flat_text("< CH1", 180);
    }
}

// ================================================================== printed part 2: rain cap (printed roof-down)
r_cap = r_foam;
module cap() {
    difference() {
        rotate_extrude()
            polygon([[0, z_cap0], [r_cap, z_cap0], [r_cap, z_cap1 - cap_cham], [r_cap - cap_cham, z_cap1], [0, z_cap1]]);
        translate([0, 0, z_neck0 - th_pitch]) rd_thread(th_r + th_clear, th_h + th_pitch + cap_gap, th_pitch, th_ecc);
        translate([0, 0, z_top]) cylinder(r = th_rmaj + th_clear, h = cap_gap);
        translate([0, 0, z_cap0 - 0.01]) cylinder(r1 = th_rmaj + 1.6, r2 = th_rmaj, h = 1.6);
        // sealant groove above the neck rim (bead is cured in the cap, so the cap stays removable)
        translate([0, 0, z_top + cap_gap - 0.01]) linear_extrude(seal_d) ridge2d(seal_w) circle(r = (th_rmaj + r_neck) / 2 + 1);
        // annular drip groove
        translate([0, 0, z_cap0 - 0.01]) difference() {
            cylinder(r = r_cap - 2, h = 4);
            cylinder(r1 = th_rmaj + 3.5, r2 = th_rmaj + 5.5, h = 4.01);
        }
        for (a = [0 : 15 : 359]) rotate([0, 0, a + 7.5])
            translate([r_cap + 0.9, 0, z_cap0 - 1]) cylinder(r = 1.5, h = z_cap1 - cap_cham - z_cap0 + 0.2, $fn = 20);
        // seat for a bull's-eye level, with a drain slot
        translate([0, 0, z_cap1 - 2]) cylinder(d = level_d, h = 3);
        translate([0, -1.5, z_cap1 - 2]) cube([r_cap, 3, 3]);
    }
}

// ================================================================== printed part 3: mic cassette (print frame, outer face on the bed)
module cassette(membrane = true) {
    tilt = membrane ? 0 : port_tilt_nomem;
    difference() {
        union() {
            linear_extrude(cas_t) shield2d(cas_hw, cas_vt, cas_va);
            // stand-off pads around the cassette screws: defined sealant gap and radial position
            intersection() {
                for (v = scr_v) translate([0, v, 0]) cylinder(d = 5.6, h = cas_t + cas_pad, $fn = 32);
                linear_extrude(cas_t + cas_pad) shield2d(cas_hw, cas_vt, cas_va);
            }
            // board seats: two screw bosses and the sealant dam ring around the port
            for (p = pcb_holes) translate([p[0], p[1], 0]) cylinder(d = 4.6, h = cas_t + pcb_gap, $fn = 32);
            cylinder(d = 5.0, h = cas_t + pcb_gap, $fn = 32);
        }
        // acoustic port (tilted downwards towards the outside in the no-membrane version)
        hull() {
            translate([0, 0, cas_t + pcb_gap + 0.5]) cylinder(d = port_d, h = 0.01, $fn = 24);
            translate([0, -(cas_t + pcb_gap + 1) * tan(tilt), -0.5]) cylinder(d = port_d, h = 0.01, $fn = 24);
        }
        if (!membrane)   // gutter above the port leads the water film to both sides
            translate([0, 1.6 - cas_t * tan(tilt), -0.01]) linear_extrude(0.6) polygon([[-7, -5], [0, 2], [7, -5], [7, -6.4], [0, 0.6], [-7, -6.4]]);
        // M2 x 4 pilots for the board
        for (p = pcb_holes) translate([p[0], p[1], cas_t + pcb_gap - 3.2]) cylinder(d = pcb_pilot, h = 4, $fn = 20);
        // cassette screws with counterbores on the outside
        for (v = scr_v) translate([0, v, -1]) {
            cylinder(d = scr_d, h = 10, $fn = 20);
            cylinder(d = 4.4, h = 1 + 1.6, $fn = 24);
        }
        // sealant groove around the window
        translate([0, 0, cas_t - bead_d]) linear_extrude(bead_d + 0.01) ridge2d(bead_w)
            shield2d(win_hw + bead_in + bead_w, win_vt + bead_in + bead_w, win_va - (bead_in + bead_w) * sqrt(2));
    }
}

// ================================================================== printed part 4: nut (print frame: wall-side face on the bed)
module nut() {
    z_g0 = nut_h + 2.2;                 // lock-clip groove
    z_g1 = z_g0 + 2.6;
    difference() {
        union() {
            cylinder(r = nut_r, h = nut_h);
            cylinder(r = crown_r, h = nut_h + crown_h);
        }
        translate([0, 0, -1]) rd_thread(st_rmaj - st_ecc + st_clear, nut_h + crown_h + 2, st_pitch, st_ecc);
        translate([0, 0, -0.01]) cylinder(r1 = st_rmaj + st_clear + 1.2, r2 = st_rmaj + st_clear - 0.3, h = 1.5);
        for (a = [0 : 45 : 359]) rotate([0, 0, a + 22.5]) translate([nut_r + 4.5, 0, -1]) cylinder(r = 7.5, h = nut_h + 2);   // grip
        for (a = [0 : 360 / n_slot : 359]) rotate([0, 0, a]) translate([0, -2.1, z_g0]) cube([crown_r + 1, 4.2, crown_h]);    // slots
        translate([0, 0, z_g0]) difference() {     // groove for the clip, 45 deg upper wall
            cylinder(r = crown_r + 1, h = z_g1 - z_g0 + 1.4);
            cylinder(r = crown_r - 1.4, h = z_g1 - z_g0);
            translate([0, 0, z_g1 - z_g0 - 0.01]) cylinder(r1 = crown_r - 1.4, r2 = crown_r + 0.01, h = 1.41);
        }
    }
}

// ================================================================== printed part 5: lock clip (flat)
// C-ring that snaps into the crown groove; its tongue passes a crown slot and sits in a stem groove,
// so the nut cannot turn relative to the stem (creep / vibration cannot back it off).
module lock_clip() {
    ri = crown_r - 1.3; ro = crown_r + 1.8;
    linear_extrude(2.3) {
        difference() {
            circle(r = ro);
            circle(r = ri);
            polygon([[0, 0], [60 * cos(38), 60 * sin(38)], [60, 0], [60 * cos(38), -60 * sin(38)]]);
        }
        translate([-ri - 0.5, -1.8]) square([ri + 0.5 - st_groove_r - 0.3, 3.6]);   // tongue
        translate([-ro - 5, -3]) square([6, 6]);                                    // pull tab
    }
}

// ================================================================== printed part 6: potting dam (sits on the bore step)
module potting_dam() {
    difference() {
        cylinder(r = st_bore - 0.2, h = 2.4);
        hull() { translate([0, 0, -1]) cylinder(d = 11, h = 5); translate([st_bore, 0, -1]) cylinder(d = 11, h = 5); }
    }
}

// ================================================================== printed part 7: drill template (printed fences-up)
// Registers on the box itself: two pads on the BACK face (angle datum, 110 mm apart), one pad on the latch-side face.
module template_body() {
    yb = seat_y;                       // back face
    xr = box_w / 2;                    // latch-side face
    difference() {
        union() {
            translate([-62, -24, 0]) cube([xr + 4 + 62, yb + 4 + 24, tpl_t]);
            for (px = [-55, 55]) translate([px - 7, yb, -tpl_fence]) cube([14, 4, tpl_fence + tpl_t]);
            translate([xr, 6, -tpl_fence]) cube([4, 14, tpl_fence + tpl_t]);
        }
        // clearance for the rounded edges of the box
        for (px = [-55, 55]) translate([px - 8, yb, -2.5]) rotate([45, 0, 0]) translate([0, -2, -2]) cube([16, 4, 4]);
        translate([xr, 5, -2.5]) rotate([0, 45, 0]) translate([-2, 0, -2]) cube([4, 16, 4]);
        // pilot holes: stem centre + two pins
        translate([0, 0, -1]) cylinder(d = tpl_pilot + 0.2, h = 30, $fn = 24);
        for (p = pins) translate([p[0], p[1], -1]) cylinder(d = tpl_pilot + 0.2, h = 30, $fn = 24);
        // markings
        translate([xr - 9, 2, tpl_t - 0.6]) rotate([0, 0, -90]) linear_extrude(1)
            text("LATCH", size = 6, halign = "center", valign = "center", font = "Liberation Sans:style=Bold");
        translate([0, yb - 6, tpl_t - 0.6]) linear_extrude(1)
            text("BACK", size = 6, halign = "center", valign = "center", font = "Liberation Sans:style=Bold");
        translate([0, -15, tpl_t - 0.6]) linear_extrude(1)
            text("LID SIDE", size = 5, halign = "center", valign = "center", font = "Liberation Sans:style=Bold");
        // lightening windows
        for (cx = [-40, 54]) translate([cx, -11, -1]) linear_extrude(tpl_t + 2) rrect2d([26, 22], 5);
    }
}

// ================================================================== printed part 8: board tray (print flat, posts up)
// Tray frame: X right / Y up when facing the open box, z = height above the box floor, origin = floor centre.
tray_w = 124;
comb_x0 = -60; comb_n = 8; comb_pitch = 4.4;
key_pins = [[-59.5, 9, 4], [58, -8, 6], [12, -59.5, 5]];   // [X, Y, dia]: block the tower nut in any wrong orientation
module tray() {
    difference() {
        union() {
            linear_extrude(tray_t) difference() {
                rrect2d([tray_w, tray_w], 6);
                for (sx = [-1, 1], sy = [-1, 1]) translate([sx * 62, sy * 62]) square(30, center = true);   // box corner bosses -- VERIFY
            }
            for (p = carrier_holes) translate(car_xy(p)) cylinder(d = 6, h = tray_t + car_so, $fn = 32);
            for (p = [pwr_holes[0], pwr_holes[3]]) translate(pwr_xy(p)) cylinder(d1 = 7, d2 = 6, h = tray_t + pwr_so, $fn = 32);
            translate([59, 36, 0]) cylinder(d = 5, h = tray_t + pwr_so, $fn = 24);                         // rest for the third corner of PWR12
            for (k = key_pins) translate([k[0], k[1], 0]) cylinder(d = k[2], h = tray_t + 12, $fn = 24);
            // harness comb with 8 labelled slots, in the margin beside the tower nut
            translate([comb_x0, 55, 0]) cube([comb_n * comb_pitch + 1.4, 3, tray_t + 14]);
            // strain-relief bridge for the 12 V cable (cable tie goes through)
            translate([40, -60, 0]) difference() { cube([10, 5, tray_t + 7]); translate([2, -1, tray_t + 1.5]) cube([6, 7, 3]); }
        }
        // screws into the box floor: the M4 x 8 screws supplied with the box go into the two insert nuts
        for (p = [[55, 0], [-55, 0], [0, 55], [0, -55]]) translate([p[0], p[1], -1]) cylinder(d = 4.5, h = 10, $fn = 24);
        // board pilots (M2 x 6)
        for (p = carrier_holes) translate(concat(car_xy(p), [tray_t + car_so - 5.6])) cylinder(d = 1.6, h = 6, $fn = 20);
        for (p = [pwr_holes[0], pwr_holes[3]]) translate(concat(pwr_xy(p), [tray_t + pwr_so - 5.6])) cylinder(d = 1.6, h = 6, $fn = 20);
        // keep the BLE antenna area free of plastic (board slot x 4.25..33.75, y 80.5..91.8)
        translate([car_x0 - 94, car_y0 + 2, -1]) cube([17, 34, 5]);
        // lightening windows under the carrier
        translate([-8, -8, -1]) linear_extrude(5) rrect2d([56, 56], 6);
        // comb slots and labels
        for (i = [0 : comb_n - 1]) {
            translate([comb_x0 + 1.4 + i * comb_pitch, 54, tray_t + 4]) cube([3, 6, 20]);
            translate([comb_x0 + 2.9 + i * comb_pitch, 51, tray_t - 0.5]) linear_extrude(1)
                text(str(i + 1), size = 3.2, halign = "center", valign = "center", font = "Liberation Sans:style=Bold");
        }
        translate([-18, 51.5, tray_t - 0.5]) linear_extrude(1) text("JD", size = 4, halign = "center", valign = "center", font = "Liberation Sans:style=Bold");
        // orientation marks
        translate([36, 50, tray_t - 0.5]) linear_extrude(1) text("TOWER", size = 4.5, halign = "center", valign = "center", font = "Liberation Sans:style=Bold");
        translate([53, -30, tray_t - 0.5]) rotate([0, 0, 90]) linear_extrude(1) text("SD / USB", size = 4, halign = "center", valign = "center", font = "Liberation Sans:style=Bold");
        translate([28, -57.5, tray_t - 0.5]) linear_extrude(1) text("12V", size = 3.6, halign = "center", valign = "center", font = "Liberation Sans:style=Bold");
    }
}

// ================================================================== printed parts 9, 10: 12 V cable feed-through
pw_rmaj = 8; pw_pitch = 4; pw_ecc = 0.6;
module power_gland() {     // print flange-down; flange outside the box, stem inside
    len = wall_t + 8 + 2;
    difference() {
        union() {
            cylinder(r = 14, h = 4);
            translate([0, 0, 4]) intersection() {
                rd_thread(pw_rmaj - pw_ecc, len, pw_pitch, pw_ecc);
                cylinder(r1 = pw_rmaj + len - 1.2, r2 = pw_rmaj - 1.2, h = len);
            }
        }
        translate([0, 0, -1]) cylinder(d = 8.5, h = 30);                       // cable + potting
        translate([0, 0, 4 - seal_d]) linear_extrude(seal_d + 0.01) ridge2d(seal_w) circle(r = 12.2);   // sealant groove on the seat
        for (s = [-1, 1]) translate([s * 13.5 - 2, -20, -1]) cube([4, 40, 6]);  // two flats to hold it
    }
}
module power_nut() {
    difference() {
        cylinder(d = 26 / cos(30), h = 8, $fn = 6);
        translate([0, 0, -1]) rd_thread(pw_rmaj - pw_ecc + st_clear, 10, pw_pitch, pw_ecc);
        translate([0, 0, -0.01]) cylinder(r1 = pw_rmaj + st_clear + 1, r2 = pw_rmaj + st_clear - 0.3, h = 1.3);
    }
}

// ================================================================== non-printed items (pictures only)
c_print = [0.92, 0.92, 0.89];
c_cas   = [0.86, 0.56, 0.22];
c_foam  = [0.16, 0.17, 0.19];
c_nut   = [0.42, 0.55, 0.68];
c_clip  = [0.80, 0.25, 0.20];
c_seal  = [0.93, 0.36, 0.42];
c_dark  = [0.14, 0.14, 0.15];
c_steel = [0.75, 0.76, 0.78];
c_pcb   = [0.10, 0.45, 0.22];
c_tpl   = [0.20, 0.55, 0.60];
c_tray  = [0.95, 0.80, 0.35];
c_box   = [0.78, 0.79, 0.78];

module foam_band() {
    difference() {
        translate([0, 0, z_f1 + collar_land + 1]) cylinder(r = r_foam, h = z_cap0 - (z_f1 + collar_land + 1) - 0.3);
        translate([0, 0, z_f1]) ngon_prism(r_mic + 0.05, 400);
        translate([0, 0, z_f1]) cylinder(r1 = r_collar + 1.05, r2 = r_mic - 2, h = collar_land + r_collar - r_mic + 3);
    }
}
module mic_board() {        // print frame, sitting on the cassette seats
    translate([0, 0, cas_t + pcb_gap]) {
        color(c_pcb) difference() {
            translate([-pcb_w / 2, -pcb_down, 0]) cube([pcb_w, pcb_l, pcb_t]);
            for (p = pcb_holes) translate([p[0], p[1], -1]) cylinder(d = 2.2, h = 5, $fn = 20);
        }
        color(c_steel) translate([-2, -1.5, pcb_t]) cube([4, 3, 1.0]);                         // IM73D122
        color([0.93, 0.92, 0.85]) translate([-5.4, 8.68 - 2.1, pcb_t]) cube([10.8, 4.2, 4.3]);  // JST GH 6-pin
        color(c_steel) for (p = pcb_holes) translate([p[0], p[1], pcb_t]) cylinder(d = 3.8, h = 1.3, $fn = 20);
    }
}
module cas_bead() {         // sealant in the cassette groove and gap
    translate([0, 0, cas_t - bead_d]) linear_extrude(bead_d + cas_pad) ridge2d(bead_w - 0.1)
        shield2d(win_hw + bead_in + bead_w - 0.05, win_vt + bead_in + bead_w - 0.05, win_va - (bead_in + bead_w - 0.05) * sqrt(2));
}
module cas_vent() { translate([0, 0, -0.25]) difference() { cylinder(d = 10, h = 0.25); translate([0, 0, -1]) cylinder(d = 1.6, h = 3); } }
module cas_screws(lift = 0) {
    for (v = scr_v) translate([0, v, -lift]) { translate([0, 0, 0.1]) cylinder(d = 3.8, h = 1.4, $fn = 24); cylinder(d = 1.9, h = 10, $fn = 16); }
}
// half = true removes the print-frame x > 0 half (section through CH1)
module halfcut(on) { difference() { children(); if (on) translate([0, -100, -50]) cube([100, 200, 100]); } }
module cassette_full(lift = 0, half = false) {
    color(c_cas) halfcut(half) cassette();
    color(c_seal) translate([0, 0, lift * 0.3]) halfcut(half) cas_bead();
    translate([0, 0, lift * 0.8]) { if (half) color(c_pcb) halfcut(true) mic_board(); else mic_board(); }
    translate([0, 0, -lift * 0.25]) color([0.98, 0.98, 0.98]) halfcut(half) cas_vent();
    color(c_steel) halfcut(half) cas_screws(lift * 0.6);
}
module nut_placed()  { translate([0, 0, -wall_t]) rotate([0, 0, nut_phase]) rotate([180, 0, 0]) nut(); }
module clip_placed() { translate([0, 0, -wall_t - nut_h - 2.25]) rotate([180, 0, 0]) rotate([0, 0, 180 - st_groove_az[0]]) lock_clip(); }
module dam_placed()  { translate([0, 0, -2.4]) potting_dam(); }
module potting()     { translate([0, 0, -2.4 - 13]) cylinder(r = st_bore - 0.05, h = 13); }
module seat_bead()   {
    translate([0, 0, -0.05]) linear_extrude(seal_d) { ridge2d(seal_w - 0.1) offset(delta = -2.65) base2d(); ridge2d(seal_w - 0.1) circle(r = wall_hole / 2 + 4.45); }
}
module harness()     { for (a = [0 : 45 : 359]) rotate([0, 0, a + 22]) translate([5.2, 0, -wall_t - 34]) cylinder(d = 2.6, h = z_f0 + 34, $fn = 12); }

module rbox2(w, d, h, r) { linear_extrude(h) rrect2d([w, d], r); }
// Simplified BCAP151509G standing on its side. Box frame = tower frame.
//   body : y from -(box_d - seat_y - lid_h) to seat_y,   lid : the front 20 mm,   hinge on -x, latches on +x
y_back  = seat_y;
y_seam  = seat_y - (box_d - lid_h);
y_front = seat_y - box_d;
module yslab(y0, y1, w, l, r) { translate([0, y1, -box_l / 2]) rotate([90, 0, 0]) linear_extrude(y1 - y0) rrect2d([w, l], r); }
module box_body(drilled = true) {
    difference() {
        union() {
            yslab(y_seam, y_back, box_w, box_l, box_rc);
            yslab(y_seam, y_seam + 4, box_w + 3, box_l + 3, box_rc + 1.5);      // seam flange (schematic)
        }
        yslab(y_seam - 1, y_back - wall_t, box_w - 2 * wall_t, box_l - 2 * wall_t, box_rc - 2);
        if (drilled) {
            translate([0, 0, -10]) cylinder(d = wall_hole, h = 20);
            for (p = pins) translate([p[0], p[1], -10]) cylinder(d = pin_hole, h = 20, $fn = 24);
            translate([pw_pos[0], y_back - wall_t - pw_pos[1], -box_l - 5]) cylinder(d = pw_hole, h = 20);
        }
    }
    for (sz = [-20, -130]) translate([box_w / 2 + 1, y_seam - 8, sz - 7]) cube([2.5, 22, 14]);                 // latches
    for (sz = [-20, -130]) translate([-box_w / 2 - 3.5, y_seam, sz]) cylinder(r = 4, h = 22, center = true);    // hinge
}
module box_lid() {
    difference() {
        yslab(y_front, y_seam - 0.6, box_w, box_l, box_rc);
        yslab(y_front + wall_t, y_seam, box_w - 2 * wall_t, box_l - 2 * wall_t, box_rc - 2);
    }
}
module box(lid = true, drilled = true) { color(c_box) box_body(drilled); if (lid) color([0.82, 0.83, 0.82]) box_lid(); }

// tray frame -> tower frame
module tray_place() { translate([0, y_back - wall_t, -box_l / 2]) rotate([90, 0, 0]) children(); }
module boards(lift = 0) {
    // carrier (rotated +90 deg): outline incl. the antenna slot, and the parts that matter for access
    translate([car_x0, car_y0, tray_t + car_so + lift]) rotate([0, 0, 90]) {
        color(c_pcb) difference() { cube([100, 94, 1.6]); translate([4.25, 80.5, -1]) cube([29.5, 11.3, 4]);
                                    for (p = carrier_holes) translate([p[0], p[1], -1]) cylinder(d = 2.2, h = 4, $fn = 16); }
        color([0.20, 0.30, 0.34]) translate([7, 0, 4.6]) cube([20.6, 50, 1.6]);          // Spresense main board, USB at y = 0
        color(c_steel) translate([13.3, -1.5, 6.2]) cube([8, 6, 2.8]);                    // USB
        color(c_steel) translate([28.5, 1.5, 1.6]) cube([15, 15, 1.9]);                   // microSD, card goes in from y = 0
        color([0.75, 0.83, 0.70]) translate([11, 58.5, 1.6]) cube([16, 26, 2.5]);         // BLE module, antenna over the slot
        color([0.93, 0.92, 0.85]) for (x = [40, 53, 66, 79], y = [62, 71]) translate([x - 5.4, y - 2.1, 1.6]) cube([10.8, 4.2, 4.3]);   // JD1..8
        color([0.93, 0.92, 0.85]) for (y = [8, 18, 28, 38]) translate([83 - 2.1, y - 4.2, 1.6]) cube([4.2, 8.4, 4.3]);                  // JA1..4
        color([0.93, 0.92, 0.85]) { translate([0.5, 53, 1.6]) cube([5, 6, 6]); translate([27, 54, 1.6]) cube([10, 5, 6]); }             // J2, J4
    }
    // PWR12 (rotated -90 deg)
    translate([pwr_x0, pwr_y1, tray_t + pwr_so + lift * 1.6]) rotate([0, 0, -90]) {
        color(c_pcb) difference() { cube([50, 38, 1.6]); for (p = pwr_holes) translate([p[0], p[1], -1]) cylinder(d = 2.2, h = 4, $fn = 16); }
        color([0.93, 0.92, 0.85]) { translate([0.5, 23, 1.6]) cube([9, 10, 9.4]); translate([40, 14, 1.6]) cube([6, 6, 6]); translate([31, 3.5, 1.6]) cube([10, 5, 6]); }
    }
}
module power_feed(lift = 0) {   // in the tray frame: bottom wall
    translate([pw_pos[0], -box_l / 2 - lift, pw_pos[1]]) rotate([-90, 0, 0]) translate([0, 0, -4]) color(c_nut) power_gland();
    translate([pw_pos[0], -box_l / 2 + wall_t + lift * 0.8, pw_pos[1]]) rotate([-90, 0, 0]) color(c_clip) power_nut();
    color(c_dark) translate([pw_pos[0], -box_l / 2 - 40 - lift, pw_pos[1]]) rotate([-90, 0, 0]) cylinder(d = 5.5, h = 60 + lift, $fn = 16);
}

module cut_wedge(a0 = 225, a1 = 360, on = true) {
    if (on) difference() {
        children();
        translate([0, 0, -300]) linear_extrude(800)
            polygon(concat([[0, 0]], [for (a = [a0 : 5 : a1]) [400 * cos(a), 400 * sin(a)]]));
    } else children();
}

module tower_stack(e = 0, cut = false, foam = true) {
    color(c_print) cut_wedge(on = cut) tower();
    translate([0, 0, 1.1 * e]) color(c_print) cut_wedge(on = cut) cap();
    if (foam) translate([3.4 * e * cos(40), -3.4 * e * sin(40), 0]) color(c_foam) cut_wedge(on = cut) foam_band();
    if (e == 0) color(c_seal) cut_wedge(on = cut) seat_bead();
    translate([0, 0, -1.3 * e]) color(c_nut) cut_wedge(on = cut) nut_placed();
    translate([0, 0, -1.7 * e]) color(c_clip) { if (cut) cut_wedge() clip_placed(); else clip_placed(); }
    translate([0, 0, -2.1 * e]) color(c_print) cut_wedge(on = cut) dam_placed();
    if (cut) { color(c_seal) cut_wedge() potting(); color(c_dark) harness(); }
    for (i = [0 : n_mic - 1]) if (!cut || mic_az(i) <= 225)
        rotate([0, 0, mic_az(i)]) translate([1.0 * e, 0, 0]) rotate([0, 0, -mic_az(i)])
            at_mic(i) cas_mount() cassette_full(lift = e / 4, half = cut && i == 0);
}

module assembly(explode = 0, cut = false, foam = true) {
    e = explode;
    tower_stack(e, cut, foam);
    translate([0, 0, -0.7 * e]) {
        if (cut) { color(c_box) cut_wedge() box_body(); color([0.82, 0.83, 0.82]) cut_wedge() box_lid(); }
        else if (e > 0) color(c_box) wall_plate();
        else box();
        if (cut) tray_place() { color(c_tray) tray(); boards(); }
        if (e == 0) tray_place() power_feed();
    }
}

module wall_plate() {       // the upward wall only (exploded views)
    translate([0, 0, -wall_t]) difference() {
        translate([0, (y_seam + y_back) / 2, 0]) linear_extrude(wall_t) rrect2d([box_w, y_back - y_seam], 4);
        translate([0, 0, -1]) cylinder(d = wall_hole, h = 9);
        for (p = pins) translate([p[0], p[1], -1]) cylinder(d = pin_hole, h = 9, $fn = 24);
    }
}
module align_tray() {       // tray seen from the open front: screw points, key pins, nut zone
    color(c_tray) tray();
    color(c_clip) for (k = key_pins) translate([k[0], k[1], tray_t + 12]) cylinder(d = k[2] + 0.4, h = 0.6, $fn = 24);
    color(c_steel) for (p = [[0, 55], [0, -55]]) translate([p[0], p[1], tray_t]) cylinder(d = 8, h = 3, $fn = 24);
    color(c_nut) translate([-nut_r, box_in / 2 - stem_len + wall_t, 7]) cube([2 * nut_r, stem_len - wall_t, 30]);
    boards();
}

// ------------------------------------------------------------------ board tray pictures (lid removed, seen from the front)
module tray_scene(e = 0) {
    box(lid = false);
    color(c_print) tower();
    for (i = [0 : n_mic - 1]) at_mic(i) cas_mount() cassette_full();
    color(c_print) cap();
    color(c_nut) nut_placed();
    color(c_clip) clip_placed();
    translate([0, -1.6 * e, 0]) tray_place() color(c_tray) tray();
    translate([0, -2.6 * e, 0]) tray_place() boards(lift = e * 0.0);
    tray_place() power_feed(e * 0.5);
}

// ------------------------------------------------------------------ alignment / detail pictures
module align_template() { box(); color(c_tpl) template_body(); }
module align_base() { color(c_print) tower(); }          // seen from below: stem, grooves, tapered pins, sealant grooves
module align_cassette() {   // one cassette pulled out of its keyed bay
    color(c_print) tower();
    for (i = [0 : n_mic - 1])
        rotate([0, 0, mic_az(i)]) translate([(i == 7) ? 30 : 0, 0, 0]) rotate([0, 0, -mic_az(i)])
            at_mic(i) cas_mount() cassette_full(lift = (i == 7) ? 9 : 0);
}
module align_top() {        // plan view of the base (head removed): flats parallel to the box edges, pin positions
    box();
    color(c_print) intersection() { tower(); translate([-100, -100, -1]) cube([200, 200, z_cone + 6]); }
    color(c_clip) for (p = pins) translate([p[0], p[1], z_cone + 8]) cylinder(d = pin_d0, h = 1);
}
module mount_detail() {     // nut, lock clip, sealant and potting, cut open
    color(c_print) cut_wedge() intersection() { tower(); translate([-100, -100, -60]) cube([200, 200, 60 + z_cone + 16]); }
    color(c_seal) cut_wedge() seat_bead();
    color(c_box) cut_wedge() translate([0, 0, -wall_t]) difference() { linear_extrude(wall_t) rrect2d([120, 70], 4); translate([0, 0, -1]) cylinder(d = wall_hole, h = 9);
                                                                         for (p = pins) translate([p[0], p[1], -1]) cylinder(d = pin_hole, h = 9, $fn = 24); }
    color(c_nut) cut_wedge() nut_placed();
    color(c_clip) clip_placed();
    color(c_print) cut_wedge() dam_placed();
    color(c_seal) cut_wedge() potting();
    color(c_dark) harness();
}
module fitcheck() {         // must be empty: cassettes, mic boards and the nut must not collide with the tower
    intersection() {
        tower();
        union() {
            for (i = [0 : n_mic - 1]) at_mic(i) translate([0.01, 0, 0]) cas_mount() { cassette(); translate([0, 0, cas_t + pcb_gap]) translate([-pcb_w / 2, -pcb_down, 0]) cube([pcb_w, pcb_l, 7]); }
            translate([0, 0, -0.01]) nut_placed();
        }
    }
}


// ================================================================== assembly-manual scenes (pictures only; no printable geometry)
// part = "step", step_n = 1..14  -> one scene per assembly step (highlighted = parts used in the step, grey = already done)
// part = "item", item = "..."    -> thumbnails of purchased / owned items for the parts map
step_n = 1;
item   = "micboard";
c_done = [0.80, 0.80, 0.78];
c_hl   = [0.98, 0.62, 0.12];
c_hl2  = [0.25, 0.60, 0.85];
c_lvl  = [0.30, 0.75, 0.30];
module gr() { color(c_done) children(); }
module screw(d, l, hd = 0) { h = hd > 0 ? hd : d * 1.9; translate([0, 0, 0]) cylinder(d = h, h = d * 0.7, $fn = 24); translate([0, 0, -l]) cylinder(d = d, h = l, $fn = 16); }
module drill_bit() { color(c_steel) { cylinder(d1 = 0.2, d2 = 3, h = 2, $fn = 16); translate([0, 0, 2]) cylinder(d = 3, h = 40, $fn = 16); translate([0, 0, 42]) cylinder(d = 9, h = 24, $fn = 24); } }
module done_stack(cass = true, capon = false, foam = false, fix = true) {
    gr() tower();
    if (cass) gr() for (i = [0 : n_mic - 1]) at_mic(i) cas_mount() cassette();
    if (foam) color([0.30, 0.31, 0.33]) foam_band();
    if (capon) gr() cap();
    if (fix) { gr() nut_placed(); gr() clip_placed(); }
}
module tray_in_box(lift = 0) { translate([0, -lift, 0]) tray_place() children(); }
module level_vial() { color(c_lvl) translate([0, 0, z_cap1 - 2]) cylinder(d = 15, h = 8); }
module step_scene(n) {
    if (n == 1) {            // print and check: cassette in a bay, nut on the stem, pins
        gr() tower();
        rotate([0, 0, mic_az(7)]) translate([28, 0, 0]) rotate([0, 0, -mic_az(7)]) at_mic(7) cas_mount() color(c_hl) cassette();
        translate([0, 0, -30]) color(c_hl2) nut_placed();
        color(c_clip) for (p = pins) translate([p[0], p[1], -pin_h - 0.2]) cylinder(d1 = pin_d1 + 0.3, d2 = pin_d0 + 0.3, h = pin_h, $fn = 32);
    } else if (n == 2) {     // drill template on the box
        gr() box();
        translate([0, 0, 0]) color(c_tpl) template_body();
        translate([0, 0, tpl_t + 14]) drill_bit();
    } else if (n == 3) {     // board tray into the box
        gr() box(lid = false);
        tray_in_box(70) color(c_tray) tray();
        tray_in_box(95) color(c_steel) for (p = [[0, 55], [0, -55]]) translate([p[0], p[1], tray_t + 4]) screw(4, 8, 8);
    } else if (n == 4) {     // boards onto the tray
        gr() box(lid = false);
        tray_in_box(0) gr() tray();
        tray_in_box(55) boards();
    } else if (n == 5) {     // 12 V entry
        gr() box(lid = false);
        tray_in_box(0) { gr() tray(); gr() boards(); }
        tray_place() power_feed(26);
    } else if (n == 6) {     // build one cassette (bench, cassette back up)
        color(c_cas) cassette();
        color(c_seal) translate([0, 0, cas_t]) difference() { cylinder(d = 9, h = pcb_gap); translate([0, 0, -1]) cylinder(d = 5.2, h = 3); }
        translate([0, 0, 14]) mic_board();
        color(c_steel) for (p = pcb_holes) translate([p[0], p[1], cas_t + pcb_gap + pcb_t + 30]) screw(2, 4);
        translate([0, 0, -12]) color([0.98, 0.98, 0.98]) cas_vent();
    } else if (n == 7) {     // tower onto the wall
        gr() box();
        translate([0, 0, 48]) { color(c_hl) tower(); color(c_seal) seat_bead(); }
    } else if (n == 8) {     // nut and lock clip from inside (cut open)
        gr() cut_wedge() intersection() { tower(); translate([-100, -100, -60]) cube([200, 200, 60 + z_cone + 12]); }
        gr() cut_wedge() wall_plate();
        translate([0, 0, -22]) color(c_nut) nut_placed();
        translate([0, 0, -44]) color(c_clip) clip_placed();
    } else if (n == 9) {     // cables, dam, potting (cut open)
        gr() cut_wedge() intersection() { tower(); translate([-100, -100, -60]) cube([200, 200, 60 + z_cone + 12]); }
        gr() cut_wedge() wall_plate();
        gr() cut_wedge() nut_placed();
        gr() clip_placed();
        color(c_hl2) cut_wedge() dam_placed();
        color(c_seal) cut_wedge() potting();
        color(c_dark) harness();
    } else if (n == 10) {    // cassettes into the bays
        gr() box();
        gr() tower();
        for (i = [0 : n_mic - 1]) rotate([0, 0, mic_az(i)]) translate([24, 0, 0]) rotate([0, 0, -mic_az(i)]) at_mic(i) cas_mount() cassette_full();
    } else if (n == 11) {    // foam band
        gr() box();
        done_stack(fix = false);
        translate([150, 100, 0]) color(c_foam) foam_band();
    } else if (n == 12) {    // cap and level
        gr() box();
        done_stack(fix = false, foam = true);
        translate([0, 0, 34]) color(c_hl) cap();
        translate([0, 0, 62]) level_vial();
    } else if (n == 13) {    // spray test
        gr() box();
        done_stack(fix = false, foam = true, capon = true);
    } else if (n == 14) {    // compass heading (plan view, head removed for clarity)
        gr() box();
        color(c_hl) intersection() { tower(); translate([-100, -100, -1]) cube([200, 200, z_cone + 6]); }
        translate([0, -base_d / 2 - 22, 0]) { color([0.95, 0.95, 0.97]) translate([-34, -22, 0]) cube([68, 44, 3]);
            color([0.25, 0.25, 0.28]) translate([0, 0, 3]) difference() { cylinder(d = 38, h = 2); translate([0, 0, 1]) cylinder(d = 34, h = 2); }
            color(c_clip) translate([0, 0, 4.2]) rotate([0, 0, 62]) translate([-1.2, 0, 0]) cube([2.4, 15, 0.8]); }
    }
}
module item_scene(k) {
    if (k == "micboard") translate([0, 0, -cas_t - pcb_gap]) mic_board();
    else if (k == "vent") color([0.98, 0.98, 0.98]) scale([1, 1, 4]) cas_vent();
    else if (k == "screws") color(c_steel) { translate([-8, 0, 0]) rotate([0, 90, 0]) screw(2, 10); translate([0, 0, 0]) rotate([0, 90, 0]) screw(2, 6); translate([8, 0, 0]) rotate([0, 90, 0]) screw(2, 4); }
    else if (k == "m4") color(c_steel) rotate([0, 90, 0]) screw(4, 8, 8);
    else if (k == "foam") color(c_foam) foam_band();
    else if (k == "silicone") { color([0.95, 0.95, 0.93]) cylinder(d = 46, h = 150); color(c_seal) translate([0, 0, 150]) cylinder(d1 = 18, d2 = 5, h = 60); }
    else if (k == "cable") { color(c_dark) rotate_extrude(angle = 300) translate([40, 0]) circle(d = 3, $fn = 12);
                             color([0.93, 0.92, 0.85]) { translate([40 - 5, -3, -2]) cube([10, 6, 4]); rotate([0, 0, 300]) translate([40 - 5, -3, -2]) cube([10, 6, 4]); } }
    else if (k == "boards") boards();
    else if (k == "box") box();
    else if (k == "explode") { tower_stack(46, false, false); translate([0, 0, -32]) color(c_box) wall_plate(); }
}

if (part == "tower") translate([0, 0, z_top]) rotate([180, 0, 0]) tower();
else if (part == "cap") translate([0, 0, z_cap1]) rotate([180, 0, 0]) cap();
else if (part == "cassette") cassette();
else if (part == "cassette_nomembrane") cassette(membrane = false);
else if (part == "nut") nut();
else if (part == "lock_clip") lock_clip();
else if (part == "potting_dam") potting_dam();
else if (part == "drill_template") translate([0, 0, tpl_t]) rotate([180, 0, 0]) template_body();
else if (part == "board_tray") tray();
else if (part == "power_gland") power_gland();
else if (part == "power_nut") power_nut();
else if (part == "assembly") assembly();
else if (part == "assembly_nofoam") assembly(foam = false);
else if (part == "exploded") assembly(explode = 50);
else if (part == "section") assembly(cut = true);
else if (part == "section_head") tower_stack(0, true, true);
else if (part == "tray_installed") tray_scene(0);
else if (part == "tray_exploded") tray_scene(45);
else if (part == "align_template") align_template();
else if (part == "align_base") align_base();
else if (part == "align_cassette") align_cassette();
else if (part == "align_top") align_top();
else if (part == "mount_detail") mount_detail();
else if (part == "align_tray") align_tray();
else if (part == "fitcheck") fitcheck();
else if (part == "step") step_scene(step_n);
else if (part == "item") item_scene(item);
else assert(false, str("unknown part: ", part));
