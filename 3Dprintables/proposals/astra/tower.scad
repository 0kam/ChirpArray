// ChirpArray wet-side tower. Units: mm. Lid upper surface is Z = 0.
variant = "A";               // A: octagon; B: staggered squares
scene = "assembly";          // assembly, exploded, section, part, coords
part = "crown8";             // foot, crown8, crown4, spacer, cap, cassette
box_w = 150;
box_d = 150;
box_h = 90;
radius_a = 46;
radius_b = 42;
tier_pitch = 59.4;
pcb = [12,12,1.0];           // radial, tangential, thickness
port_offset = [0,0];         // PCB sound hole from board centre
body_clear = 0.25;           // per side around PCB
cassette_clear = 0.35;       // per side around replaceable cassette
port_d = 3.0;                // GAW3343.06.0 active diameter
vent_od = 6;
vent_id = 3;
face = 1.6;
gland_hole = 32.5;           // confirm against gland and lid before drilling
locknut_af = 36;             // M32 brass locknut across flats
foot_h = 52;
hub_h = 10.4;
port_level = 10;             // below crown upper surface
pcb_seal = 0.4;
tray_h = face + pcb_seal + pcb[2] + 2.0;
ear_t = 2;
ear_x = pcb[0]/2 + body_clear + 6;
slot_w = 5.4;                // 4 mm jacket
wall = 1.8;
drip = 1.8;
pilot_m25 = 3.7;             // match insert vendor and calibration coupon
pilot_m3 = 4.2;
$fn = 48;
eps = 0.02;

ink = "#24454e";
arm_color = "#46747a";
cap_color = "#d78b48";
tray_color = "#d49a58";
steel = "#a9b6ba";
dark = "#33414a";
brass = "#bc9451";
green = "#337d68";
film = "#394441";

assert(variant=="A" || variant=="B");
assert(min(pcb[0],pcb[1]) >= 9 && tray_h <= port_level-2.6);
assert(abs(port_offset[0])+port_d/2+1 < pcb[0]/2 &&
       abs(port_offset[1])+port_d/2+1 < pcb[1]/2);
assert(tier_pitch>hub_h+6 && foot_h>=47);
assert(min(radius_a*sin(22.5),radius_b*sin(45)) >
       pcb[1]/2+body_clear+wall+cassette_clear+wall+1);
assert(min(radius_a,radius_b) - pcb[0]/2 - 2*wall > 22);
function ch_angle(i) = variant=="A" ? i*45 : (i%4)*90+(i>=4?45:0);
function mic_xyz(i) = let(a=ch_angle(i), r=(variant=="A"?radius_a:radius_b)+port_offset[0], t=port_offset[1])
    [r*cos(a)-t*sin(a), r*sin(a)+t*cos(a), ch_level(i)]/1000;
function ch_level(i) = variant=="B" ? (i<4 ? -tier_pitch/2 : tier_pitch/2) : 0;

module at_bolts(n=4) {
    for (i=[0:n-1]) rotate(22.5+i*360/n) translate([15.4,0]) children();
}
module profile(points) { rotate_extrude($fn=64) polygon(points); }
module cut_cylinder(d,z,h) { translate([0,0,z]) cylinder(d=d,h=h); }
module plate(d,h,inner) {
    difference(){ cylinder(d=d,h=h); cut_cylinder(inner,-eps,h+2*eps); }
}
module tray_outline() {
    offset(r=wall) square([pcb[0]+2*body_clear,pcb[1]+2*body_clear],center=true);
}
module pod_outline() {
    hull(){ tray_outline(); translate([ear_x,0]) circle(r=3.8); }
}
module cassette() {
    difference() {
        union(){
            linear_extrude(ear_t) pod_outline();
            linear_extrude(tray_h) tray_outline();
        }
        translate([-(pcb[0]/2+body_clear),-(pcb[1]/2+body_clear),face])
            cube([pcb[0]+2*body_clear,pcb[1]+2*body_clear,tray_h]);
        translate([port_offset[0],port_offset[1],-eps]) cylinder(d=port_d,h=face+2*eps);
        translate([ear_x,0,-eps]) cylinder(d=2.9,h=ear_t+2*eps);
        translate([-pcb[0],-slot_w/2,face+pcb_seal+pcb[2]]) cube([pcb[0],slot_w,tray_h]);
    }
}
// All crowns are exported with their rain face on the bed.
module rim_slice(margin,z) {
    translate([0,0,z]) linear_extrude(eps) offset(r=margin) pod_outline();
}
module hood() {
    reach = cassette_clear+wall;
    difference(){
        union(){
            hull(){
                translate([0,0,0]) linear_extrude(eps) offset(delta=-1.6) pod_outline();
                rim_slice(reach,4);
            }
            translate([0,0,4]) linear_extrude(port_level+drip-4) offset(r=reach) pod_outline();
        }
        translate([0,0,4.05]) linear_extrude(20) offset(r=cassette_clear) pod_outline();
    }
    translate([ear_x,0,1.7]) difference(){
        cylinder(r=3.7,h=port_level-ear_t-1.7);
        cut_cylinder(pilot_m25,port_level-ear_t-1.7-4.4,4.4+eps);
    }
}
module spoke(r) {
    end=r-pcb[0]/2-body_clear-wall-cassette_clear-0.2;
    // Carry the top skin into the hood without encroaching on the cassette.
    hull(){
        translate([12,-3,0]) cube([r-14,6,eps]);
        translate([12,-5.2,2.4]) cube([r-14,10.4,0.3]);
    }
    hull(){
        translate([12,-3.0,0]) cube([end-12,6,eps]);
        translate([12,-5.2,2.4]) cube([end-12,10.4,4.8]);
    }
}
module crown(n,r) {
    difference(){
        union(){
            cylinder(r=19.6,h=hub_h,$fn=64);
            for(i=[0:n-1]) rotate(360*i/n) {
                spoke(r);
                translate([r,0]) hood();
            }
        }
        cut_cylinder(22,-eps,hub_h+2*eps);
        at_bolts(n==4 ? 8 : 4) cut_cylinder(3.6,-eps,hub_h+2*eps);
        for(i=[0:n-1]) rotate(360*i/n) translate([0,-slot_w/2,2.8])
            cube([r+0.2,slot_w,port_level+drip]);
    }
}
module foot() {
    difference(){
        profile([[gland_hole/2,0],[37,0],[38,1],[38,3.2],[33,9],[27,22],
                 [17.5,38],[17.5,foot_h-11],[20.1,foot_h-8],[20.1,foot_h],
                 [11,foot_h],[11,39],[24,24],[31,10],[32,3.2],[gland_hole/2,3.2]]);
        // Opposed spanner bays close at 45 degrees and drain to the base edge.
        rotate([90,0,0]) linear_extrude(90,center=true)
            polygon([[-24,3.2],[24,3.2],[24,11],[0,35],[-24,11]]);
        translate([-2.5,-45,2]) cube([5,90,1.3]);
        at_bolts() cut_cylinder(pilot_m3,foot_h-6.4,6.4+eps);
    }
    // Slide the loose locknut between these flats before inserting the gland.
    for(side=[-1,1]) scale([side,1,1])
        translate([locknut_af/2+0.3,-13,3]) cube([3.2,26,4.0]);
}
module spacer(){
    h=tier_pitch-hub_h;
    difference(){
        union(){
            cylinder(r=19.6,h=2,$fn=64);
            hull(){ cylinder(r=19.6,h=0.1); translate([0,0,5.5]) cylinder(r=16,h=0.1); }
            hull(){ translate([0,0,h-5.6]) cylinder(r=16,h=0.1);
                    translate([0,0,h-0.1]) cylinder(r=19.6,h=0.1); }
            cylinder(r=16,h=h);
            at_bolts() cylinder(r=3.9,h=h);
        }
        cut_cylinder(22,-eps,h+2*eps);
        at_bolts() cut_cylinder(3.6,-eps,h+2*eps);
    }
}
module cap() {
    difference(){
        profile([[0,0],[19.6,0],[19.6,2],[18.4,3.2],[10.2,3.2],[6.5,5.2],[0,5.2]]);
        at_bolts() cut_cylinder(3.6,-eps,8);
    }
}
// Context solids are never exported as printable parts.
module rbox(w,d,h,r){
    linear_extrude(h) offset(r=r) square([w-2*r,d-2*r],center=true);
}
module enclosure(lid_only=false){
    if(!lid_only) color("#b5c0bc") translate([0,0,-box_h]) difference(){
        rbox(box_w-1.6,box_d-1.6,box_h-20,6);
        translate([0,0,3]) rbox(box_w-8,box_d-8,box_h,4);
    }
    if(!lid_only) color("#48575b") translate([0,0,-20]) difference(){
        rbox(box_w-1,box_d-1,1.4,6);
        translate([0,0,-eps]) rbox(box_w-8,box_d-8,2,4);
    }
    color("#d7dfd9") difference(){
        hull(){
            translate([0,0,-18.6]) rbox(box_w,box_d,15.5,6);
            translate([0,0,-0.15]) rbox(box_w-4,box_d-4,0.15,5);
        }
        translate([0,0,-19]) rbox(box_w-8,box_d-8,16,4);
        cut_cylinder(gland_hole,-20,21);
    }
    if(!lid_only) for(x=[-39,39]) color(steel) translate([x,box_d/2-1,-24]) rbox(21,6,13,2);
    if(!lid_only) color(steel) translate([0,-box_d/2-0.8,-33]) rbox(34,5.4,19,2);
    if(!lid_only) color(dark) translate([0,-box_d/2-2,-20]) rbox(29,4.8,3,1);
}
module hexring(af,h,id){
    difference(){ cylinder(d=af/cos(30),h=h,$fn=6); cut_cylinder(id,-eps,h+2*eps); }
}
module gland_nut(){ color(steel) rotate(30) hexring(locknut_af,4,32); }
module gland(){
    color(steel) difference(){ cylinder(d=32,h=15); cut_cylinder(26,-eps,15+2*eps); }
    color(steel) translate([0,0,-7]) hexring(36,7,26);
    color(dark) translate([0,0,-29]) plate(32,22,26);
    color(steel) translate([0,0,-36.5]) hexring(36,7.5,26);
    color("#556062") translate([0,0,-36.4]) difference(){
        cylinder(d=26,h=3);
        for(i=[0:7]) rotate(i*45) translate([7.3,0,-eps]) cylinder(d=4,h=4);
    }
}
module washer_nut(){
    color(steel) plate(7,0.6,3.2);
    color("#a7b5b7") translate([0,0,0.6]) hexring(5.5,3.8,2.9);
}
module material(c) {
    color(c) if(is_undef($section) || !$section) children();
    else intersection(){ children(); translate([-200,port_offset[1],-200]) cube([400,200,400]); }
}
module components(){
    translate([port_offset[0],port_offset[1],0]){
        material("#93ad9e") translate([0,0,-0.25]) plate(vent_od,0.25,vent_id);
        material(film) cut_cylinder(vent_od,-0.31,0.06);
    }
    material("#7d968d") translate([0,0,face]) difference(){
        linear_extrude(pcb_seal) square([pcb[0]-0.1,pcb[1]-0.1],center=true);
        translate([port_offset[0],port_offset[1],-eps]) cylinder(d=port_d,h=2);
    }
    material(green) translate([0,0,face+pcb_seal]) difference(){
        linear_extrude(pcb[2]) square([pcb[0],pcb[1]],center=true);
        translate([port_offset[0],port_offset[1],-eps]) cylinder(d=0.8,h=pcb[2]+0.1);
    }
    material(steel) translate([port_offset[0]-1.10,port_offset[1]-1.325,face+pcb_seal+pcb[2]]) cube([3.5,2.65,1]);
}
module pod_unit(){
    material(tray_color) cassette();
    components();
    translate([ear_x,0,0]) material(steel) {
        cut_cylinder(4.5,-1.65,1.65);
        cylinder(d=2.5,h=6);
    }
}
module strand(p,q,d) {
    hull(){ translate(p) sphere(d=d,$fn=12); translate(q) sphere(d=d,$fn=12); }
}
module arm_wire(r){
    color(dark){
        strand([8,0,8],[13,0,5.0],4);
        strand([13,0,5.0],[r-12.6,0,5.0],4);
    }
    for(j=[-1.5,-0.5,0.5,1.5])
        color(j<0?"#887968":"#667977") strand([r-12.6,j,5.0],[r-3,j,port_level-face-pcb_seal-pcb[2]],0.8);
    // The removable silicone wrap follows the rectangular arm section.
    color(dark) translate([(19.6+r-pcb[0]/2-4)/2,-5.55,0]) difference(){
        cube([2.8,11.1,7.7]);
        translate([-eps,0.35,0.4]) cube([3,10.4,6.9]);
    }
}
module tier(n,r,angle,z,spread=0){
    translate([0,0,z+hub_h]) mirror([0,0,1]) rotate(angle) {
        color(arm_color) crown(n,r);
        for(i=[0:n-1]) rotate(i*360/n) {
            if(spread==0) arm_wire(r);
            translate([r,0,port_level+spread]) mirror([0,0,1]) pod_unit();
            translate([ear_x+r,0,port_level-ear_t-4.1]) color(brass) plate(3.8,4.1,2.5);
        }
    }
}
module installed(expl=false){
    e=expl?1:0;
    z0=foot_h+e*112;
    z1=z0+tier_pitch+e*72;
    cap_z=(variant=="A"?z0:z1)+hub_h+e*25;
    enclosure(expl);
    translate([0,0,-3-e*53]) gland();
    translate([0,0,3.2+e*18]) gland_nut();
    translate([0,0,e*46]) color(ink) foot();
    if(!expl) for(i=[0:7]) rotate(45*i) color(dark) {
        strand([7.3,0,1],[7.3,0,foot_h-7],4);
        strand([7.3,0,foot_h-7],[8,0,foot_h+2.4],4);
        if(variant=="B" && i%2==1) strand([8,0,foot_h],[8,0,foot_h+tier_pitch+2.4],4);
    }
    tier(variant=="A"?8:4,variant=="A"?radius_a:radius_b,0,z0,e*18);
    if(variant=="B"){
        translate([0,0,z0+hub_h+e*24]) color(ink) spacer();
        tier(4,radius_b,45,z1,e*18);
    }
    translate([0,0,cap_z]) color(cap_color) cap();
    rod_l=(variant=="A"?0:tier_pitch)+hub_h+13.3;
    at_bolts() translate([0,0,cap_z+3.2+e*10]) washer_nut();
    translate([e*95,e*16,expl?z0-8:foot_h-5]) at_bolts() color(steel) cylinder(d=3,h=rod_l);
}
// A radial cut through the sound inlet. Keep the front of the cut open to camera.
module pocket_section(){
    r=variant=="A"?radius_a:radius_b;
    translate([0,0,hub_h]) mirror([0,0,1]) {
        color(arm_color) intersection(){
            crown(variant=="A"?8:4,r);
            translate([r-17,port_offset[1],-2]) cube([42,16,20]);
        }
        // Reapply each material to its exposed section face.
        intersection(){
            arm_wire(r);
            translate([r-17,port_offset[1],-2]) cube([42,16,20]);
        }
        translate([r+ear_x,0,port_level-ear_t-4.1]) let($section=true) material(brass) plate(3.8,4.1,2.5);
    }
    translate([r,0,hub_h-port_level]) let($section=true) pod_unit();
}
module printable(){
    assert(part=="foot" || part=="crown8" || part=="crown4" || part=="spacer" || part=="cap" || part=="cassette");
    if(part=="crown8") crown(8,radius_a);
    if(part=="crown4") crown(4,radius_b);
    if(part=="foot") foot();
    if(part=="spacer") spacer();
    if(part=="cap") cap();
    if(part=="cassette") cassette();
}
if(scene=="part") printable();
if(scene=="assembly" || scene=="exploded") installed(scene=="exploded");
if(scene=="section") pocket_section();
if(scene=="coords")
    for(i=[0:7]) echo(i+1,mic_xyz(i));
