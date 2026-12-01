// A21 side-facing IM73 array. Dimensions in mm; outside ports define coordinates.
use <../field_case.scad>
part = "assembly"; // base, deck, head, sample, latch_trial, hinge_trial, neck_gasket, assembly, service, section
$fn = 72;
tilt = 8;
port_r = 40;
z_low = 27;
level_step = 18;
wall = 4.4;            // shared IM73 seat and screw geometry from field_case.scad
neck_h = 15;
base_h = 52;
eave_z = 57;
head_h = 76;
eps = 0.02;
function port_z(i) = z_low + (i%2)*level_step;
function face_r(i,z,margin) = port_r + (z-port_z(i))*tan(tilt) + margin;
// Intersection of two consecutive octagon face planes at height z.
function corner(i,z,m) = let(a=i*45, r=face_r(i,z,m),
    t=(face_r((i+1)%8,z,m)-r*cos(45))/sin(45))
    [r*cos(a)-t*sin(a),r*sin(a)+t*cos(a)];
// Each ring uses the same vertex order. Facet planes and round end rings
// share edges through the shoulder, eave and crown.
function face_ring(z,m=0) = [for(k=[0:63]) let(i=floor(k/8), f=(k%8)/8,
    p=(1-f)*corner((i+7)%8,z,m)+f*corner(i,z,m)) [p.x,p.y,z]];
function round_ring(z,r) = [for(k=[0:63]) let(a=k*360/64-22.5) [r*cos(a),r*sin(a),z]];
module loft(rings) {
    n=len(rings[0]); last=len(rings)-1;
    polyhedron(points=[for(row=rings) each row],faces=concat(
        [[for(k=[0:n-1]) k]], [[for(k=[n-1:-1:0]) last*n+k]],
        [for(j=[0:last-1],k=[0:n-1]) let(a=j*n+k,b=j*n+(k+1)%n)
            each [[a,a+n,b+n],[a,b+n,b]]]),convexity=8);
}
module disk(z,d,h=eps) { translate([0,0,z]) cylinder(h=h,d=d); }
module neck_mounts() {
    // The first fastener is offset to give the eight channels one indexing position.
    for(a=[15,112.5,202.5,292.5])
        rotate(a) translate([29.7,0,0]) children();
}
module latch_sites() {
    for(y=[-43,43]) translate([0,y,0]) children();
}
module side_hole(x,y,z,d,h) {
    translate([x,y,z]) rotate([0,90,0]) cylinder(d=d,h=h);
}
function keys() = [[-19,-75],[60,75]];
// External hinge. Two ears on the box flank a central ear on the deck.
pivot_x = -104;
pivot_z = 5.5;          // above the mating surface
service_angle = 45;
module hinge_axis(y,z,length,d) {
    translate([pivot_x,y,z]) rotate([-90,0,0]) cylinder(d=d,h=length);
}
module hinge_ear(y,width,on_deck) {
    z = on_deck ? pivot_z : base_h+pivot_z;
    difference() {
        hull() {
            hinge_axis(y,z,width,10);
            if(on_deck) {
                translate([pivot_x-2,y,0]) cube([4,width,1]);
                translate([-96,y,0]) cube([5,width,4.4]);
            } else {
                translate([-96,y,base_h-9]) cube([3,width,4]);
                translate([-99.8,y,base_h-2]) cube([1,width,2]);
            }
        }
        // Limit vertical play relative to the 0.5 mm gasket compression.
        hinge_axis(y-eps,z,width+2*eps,on_deck ? 4.3 : 4.2);
        if(!on_deck) translate([-98.35,y-eps,base_h-0.2]) cube([8,width+2*eps,15]);
    }
}
module hinges(on_deck) {
    for(y=[-43,43]) {
        if(on_deck) hinge_ear(y-5.1,10.2,true);
        else for(delta=[-12,5.6]) hinge_ear(y+delta,6.4,false);
    }
}
// One external cord limits opening before the GH harness is pulled taut.
module stay_eye(on_deck) {
    z=on_deck ? 0 : 40;
    difference() {
        hull() {
            translate([92,8,z]) cube([6,6,2]);
            translate([95,8,z+5]) cube([11,6,5]);
        }
        translate([102.5,7.9,z+7]) rotate([-90,0,0]) cylinder(d=3.2,h=6.2);
    }
}
module deck_rib() {
    difference() {
        translate([0,0,4.3]) linear_extrude(6.7) seal_ring(4.2);
        // Low outlets let water on the sloping cover pass under the top rib.
        for(x=[-65,65],y=[-68,68]) translate([x-4,y-5,4.27]) cube([8,10,3.4]);
    }
}
module keeper_ear() {
    difference() {
        union() {
            translate([85,-15,0]) cube([15,30,4.4]);
            translate([96,-15,4.3]) cube([4,30,17.2]);
            for(y=[-15,12]) hull() {
                translate([86,y,4]) cube([11,3,1]);
                translate([95.8,y,18.5]) cube([1,3,1]);
            }
        }
        // Through-slots are entirely above the cover, outside its water seal.
        for(y=[-8,8]) hull() {
            side_hole(95.8,y,14.5,3.4,4.4);
            side_hole(95.8,y,16.5,3.4,4.4);
        }
    }
}
module annulus(ro,ri) { difference() {circle(r=ro);circle(r=ri);} }
module m_frame(i) {
    // Local X is tangential, +Y follows the face upward, +Z points into the head.
    rotate([0,0,i*45]) translate([port_r,0,port_z(i)])
        multmatrix([[0,sin(tilt),-cos(tilt),0],[-1,0,0,0],
                    [0,cos(tilt),sin(tilt),0],[0,0,0,1]]) children();
}
module head_outline() {
    loft([round_ring(0,41),round_ring(7,41),face_ring(12),face_ring(eave_z-1),
          face_ring(eave_z,2),round_ring(head_h,28)]);
}
module head(neck_fasteners=true) {
    inner = -wall/cos(tilt);
    difference() {
        head_outline();
        loft([round_ring(-eps,25),round_ring(7,25),face_ring(7,inner),
              face_ring(eave_z-0.5,inner),round_ring(head_h-3.4,26.5)]);
        if(neck_fasteners) neck_mounts() disk(-eps,4.0,6.2+eps);
        for(i=[0:7]) m_frame(i) {
            mic_cuts();
            translate([0,-13,-eps]) linear_extrude(0.36+eps)
                text(str(i+1),size=3.0,halign="center",valign="center");
        }
    }
}
module deck() {
    difference() {
        union() {
            slab([196,160],8,0,4.4);
            hull() {slab([170,132],8,4.3,eps);disk(8,79);}
            disk(7.9,79,neck_h-7.9);
            deck_rib();
            latch_sites() keeper_ear();
            stay_eye(true);
            hinges(true);
        }
        for(p=enclosure_bolts()) drill([p[0],-p[1]],-eps,4.4+2*eps,3.4);
        disk(-eps,50,neck_h+2*eps);
        neck_mounts() disk(-eps,3.4,neck_h+2*eps);
        for(p=keys()) drill(p,-eps,2.3+eps,3.8);
        translate([0,0,neck_h-1.5]) linear_extrude(1.5+eps) annulus(37.75,33.25);
    }
}
module base() {
    difference() {
        union() {
            body();
            latch_sites() translate([84,-10,0]) cube([16,20,51]);
            stay_eye(false);
            hinges(false);
            for(p=keys()) translate([p.x,p.y,base_h-0.1]) cylinder(h=1.9,d1=3.2,d2=2.6);
        }
        translate([45,-70,19]) rotate([-90,0,0]) cylinder(d=12.2,h=11);
        // Two blind M3 insert bores in each outer lug, C-1007-2 drawing.
        latch_sites() for(z=[8,22]) side_hole(93.8,0,z,4,6.3);
    }
}
// C-1007-2, schematic outer shape. Its lower plate and keeper share
// the X=100 mounting plane. Drawing hole distance 43.5 mm at zero draw.
module latch_preview() {
    color("#94a3aa") {
        translate([100,-6.5,2]) cube([1.5,13,39]);
        translate([100,-12,62.5]) cube([1.5,24,10]);
        translate([102,-6,2]) cube([5.5,12,24]);
        for(s=[-1,1]) {
            hull() for(p=[[106,5*s,18.5],[108,14*s,26]])
                translate(p) sphere(d=2,$fn=16);
            hull() for(p=[[108,14*s,26],[106,15*s,49],[105,8*s,58]])
                translate(p) sphere(d=2,$fn=16);
            for(z=[33:2.5:47]) translate([106.5,15*s,z]) cylinder(d=6,h=1.4,$fn=16);
        }
        translate([103.5,-8,57]) cube([3,16,2.6]);
    }
}
module boards(i) {
    m_frame(i) translate([-9,-13.68,wall]) {
        pcb([18,18],[[3,15.5],[15,15.5]],[9,13.68]);
        component([9,13],[3,4,1.2],"#bea971");
        component([9,5],[11,5.6,4.5],"#f2e7cd");
        component([5.2,12.2],[1.6,0.8,0.8],"#627577");
        component([7,9.6],[1.6,0.8,0.8],"#627577");
    }
}
module illustrated_vents() {
    for(i=[0:7]) m_frame(i) translate([0,0,-0.13])
        color("#b28751") linear_extrude(0.13) annulus(4.6,1);
}
module upper() {
    color("#78939b") deck();
    translate([0,0,neck_h]) {
        color("#c4d3cd") head();
        illustrated_vents();
    }
}
module open_deck(angle) {
    translate([pivot_x,0,base_h+pivot_z]) rotate([0,-angle,0])
        translate([-pivot_x,0,-pivot_z]) children();
}
module assembly(section=false, angle=0) {
    if(!section) {
        color("#536f78") base();
        open_deck(angle) upper();
        color("#a2adb1") for(y=[-43,43]) hinge_axis(y-14,base_h+pivot_z,35,4);
        if(angle==0) latch_sites() latch_preview();
        else {
            illustrated_electronics();
            color("#997243") hull() {
                translate([102.5,11,47]) sphere(d=1.8,$fn=12);
                open_deck(angle) translate([102.5,11,7]) sphere(d=1.8,$fn=12);
            }
        }
    } else {
        difference() {
            translate([0,0,base_h]) upper();
            translate([-120,-110,-1]) cube([240,110,160]);
        }
        translate([0,0,base_h+neck_h]) for(i=[0:4]) boards(i);
    }
}
module sample() {
    // The narrow cross section preserves the actual tilted face and blind holes.
    intersection() {
        head();
        m_frame(0) translate([-11,-15,-1]) cube([22,24,wall+2]);
    }
}
module latch_trial() {
    // Two separate mating sections on one print bed; keep a 36 mm gasket strip.
    translate([-90,64,0]) intersection() {
        base(); translate([81,-61,-eps]) cube([20,36,55]);
    }
    translate([-90,22,0]) intersection() {
        deck(); translate([81,-61,-eps]) cube([20,36,23]);
    }
}
module hinge_trial() {
    // Cut sections through one complete hinge. Flat bases rest on the bed.
    translate([100,-26,-43]) intersection() {
        base(); translate([-111,27,43]) cube([22,32,24]);
    }
    translate([100,-64,0]) intersection() {
        deck(); translate([-111,27,-eps]) cube([22,32,14]);
    }
}
assert(tilt>0 && tilt<20 && z_low>16 && port_z(1)+8<eave_z);
if(part=="head") translate([0,0,head_h]) rotate([180,0,0]) head();
else if(part=="sample") {
    // Inverse of m_frame(0): put the flat weather face directly on the bed.
    multmatrix([[0,-1,0,0],[sin(tilt),0,cos(tilt),-port_r*sin(tilt)-z_low*cos(tilt)],
             [-cos(tilt),0,sin(tilt),port_r*cos(tilt)-z_low*sin(tilt)],[0,0,0,1]]) sample();
}
else if(part=="base") base();
else if(part=="deck") deck();
else if(part=="latch_trial") latch_trial();
else if(part=="hinge_trial") hinge_trial();
else if(part=="neck_gasket") annulus(37,34);
else if(part=="assembly") assembly();
else if(part=="service") assembly(false,service_angle);
else if(part=="section") assembly(true);
else if(part=="open_head") {
    difference() {color("#c4d3cd") head();translate([-100,-100,-1]) cube([200,100,90]);}
    for(i=[0:4]) boards(i);
}
else assert(false,"Unknown part");
