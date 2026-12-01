// ChirpArray A21 field enclosure, dimensions in mm.
// Body prints roof-down; flat lid wet face down; stepped lid dry face down.
// The lid design frame looks from the dry side, +Z towards the electronics.
part = "body"; // body, lid_flat, lid_3d, coupon, gasket, inside, outside, flat_view
$fn = 64;
eps = 0.02;
shell_h = 52;
roof = 3.2;
lid_t = 4.4;
flange = [196,160];
bore = 2.0;            // match the actual membrane and test acoustically
mic_gasket_od = 5.8;   // max 6x6 mm reserved on PCB
mic_gasket_depth = 0.8;
radius = 40;
drop = 18;
gland_xy = [66,-39];
gland_d = 12.2;
insert_d = 4.0;        // adjust to M3 heat-set insert and printed coupon
insert_depth = 6.3;
m2_pilot = 1.6;
gasket_xy = [174,136]; // centreline rectangle, corners R9
gasket_w = 4;
groove_w = 5.5;
groove_depth = 1.5;
carrier_holes = [[3,3],[87.5,2],[3,73.5],[87,73.5]];
pwr_holes = [[3,3],[47,3],[3,35],[47,35]];
function enclosure_bolts() = concat([for (x=[-85,-43,0,43,85]) [x,-75]],
               [for (x=[-85,-35,0,43,85]) [x,75]],
               [[-94,0],[94,0]]);
bolts = enclosure_bolts();

module rr(s,r) {
    offset(r=r) square([s[0]-2*r,s[1]-2*r], center=true);
}
module slab(s,r,z,h) {
    translate([0,0,z]) linear_extrude(h) rr(s,r);
}
module seal_ring(w) {
    difference() {
        rr(gasket_xy+[w,w],9+w/2);
        rr(gasket_xy-[w,w],9-w/2);
    }
}
module drill(p,z,h,d) {
    translate([p[0],p[1],z]) cylinder(h=h,d=d);
}
module carrier_frame() { translate([-77,-38,0]) children(); }
module power_frame() { translate([72,-24,0]) rotate([0,0,90]) children(); }
module bolt_site(p) { translate([p[0],-p[1],0]) children(); }
module standoffs(holes) {
    for (p=holes) {
        difference() {
            drill(p,roof-eps,7+eps,5);
            drill(p,roof+7-5.6,5.6+eps,m2_pilot);
        }
    }
}
// Belt travels along X through both bridges on the rear exterior.
module strap_lug(x) {
    translate([x-5,0,0]) rotate([90,0,90]) linear_extrude(10)
        difference() {
            polygon([[64,4],[66,4],[83,21],[83,42],[64,42]]);
            translate([73,23]) square([5,16]);
        }
}
module body() {
    difference() {
        union() {
            slab([170,132],8,0,shell_h);
            hull() {
                slab([170,132],8,31,0.1);
                slab(flange,8,45,0.1);
            }
            slab(flange,8,45,shell_h-45);
            for(x=[-46,46]) strap_lug(x);
        }
        slab([164,126],5,roof,shell_h-roof+eps);
        translate([0,0,shell_h-groove_depth]) linear_extrude(groove_depth+eps)
            seal_ring(groove_w);
        for (p=bolts) bolt_site(p) drill([0,0],shell_h-insert_depth,insert_depth+eps,insert_d);
    }
    carrier_frame() standoffs(carrier_holes);
    power_frame() standoffs(pwr_holes);
}
function step_height(i,staggered) = staggered && i%2==1 ? drop : 0;
module mic_frame(i) {
    a=i*45;
    translate([radius*cos(a),radius*sin(a),0]) rotate([0,0,a+90]) children();
}
// Hole coordinates relative to = acoustic port. Backside of the IM73 PCB seats
// on the dry face. The foam pocket limits compression when the board is seated.
module mic_cuts(h=0) {
    drill([0,0],-h-eps,lid_t+2*eps,bore);
    drill([0,0],lid_t-h-mic_gasket_depth,mic_gasket_depth+eps,mic_gasket_od);
    for (x=[-6,6]) drill([x,1.82],lid_t-h-3.0,3.0+eps,m2_pilot);
}
// Nut access on the dry side. 2.8 mm remains under the gland sealing washer.
module gland_cut(p) {
    drill(p,-eps,lid_t+2*eps,gland_d);
    drill(p,lid_t-1.6,1.6+eps,23);
}
module pod_section(size,r,z,h) {
    translate([0,-4.68,0]) slab(size,r,z,h);
}
module lid(staggered) {
    difference() {
        union() {
            slab(flange,8,0,lid_t);
            if (staggered) for(i=[1:2:7])
                mic_frame(i) pod_section([28,28],4,-drop,drop+eps);
        }
        if (staggered) for(i=[1:2:7])
            mic_frame(i) pod_section([22.8,22.8],2,lid_t-drop,drop+eps);
        for(i=[0:7]) mic_frame(i) mic_cuts(step_height(i,staggered));
        for(i=[0:7]) {
            a=i*45;
            translate([22*cos(a),22*sin(a),lid_t-0.4])
                linear_extrude(0.4+eps) text(str(i+1),size=3.4,halign="center",valign="center");
        }
        for(p=bolts) drill(p,-eps,lid_t+2*eps,3.4);
        gland_cut(gland_xy);
    }
}
module print_lid(staggered) {
    translate([0,0,lid_t]) rotate([180,0,0]) lid(staggered);
}
module coupon() {
    difference() {
        union() {
            slab([62,32],3,0,lid_t);
            translate([25,10,0]) slab([9,9],1.5,0,8);
        }
        translate([-14,0,0]) mic_cuts();
        gland_cut([12,0]);
        drill([25,10],8-insert_depth,insert_depth+eps,insert_d);
    }
}

// Assembly preview only. PCBs use fabrication coordinates. Component blocks
// mark cable/SD/antenna locations; they are illustrative and are not print parts.
module pcb(size,holes,port=[]) {
    color("#247966") difference() {
        cube([size[0],size[1],1.6]);
        for(p=holes) drill(p,-eps,1.6+2*eps,2.2);
        if(len(port)>0) drill(port,-eps,1.6+2*eps,0.8);
    }
}
module component(p,s,c) {
    color(c) translate([p[0]-s[0]/2,p[1]-s[1]/2,1.6]) cube(s);
}
module illustrated_electronics() {
    translate([0,0,roof+7]) {
        carrier_frame() {
            color("#247966") difference() {
                cube([100,94,1.6]);
                for(p=carrier_holes) drill(p,-eps,1.6+2*eps,2.2);
                translate([4.25,80.5,-eps]) cube([29.5,11.3,1.6+2*eps]);
            }
            component([36,9],[15,17,2],"#9ba7a9");
            component([19,68.135],[16,20,2.5],"#bfd3b0");
            component([18,26],[20,51,5],"#274b56");
            for(x=[40,53,66,79],y=[62,71]) component([x,y],[10,5,5],"#eee5c6");
        }
        power_frame() {
            pcb([50,38],pwr_holes);
            component([5,28],[9,8,8],"#eee5c6");
            component([43,17],[6,5,6],"#eee5c6");
            component([36,6],[9,5,6],"#eee5c6");
        }
    }
}
module inside() {
    color("#9cabb2") body();
    illustrated_electronics();
}
module exterior(staggered) {
    color("#9cabb2") body();
    // All displayed in body print orientation so the viewer sees the underside.
    translate([0,0,shell_h+lid_t]) rotate([180,0,0]) {
        color("#536f7a") lid(staggered);
        for(i=[0:7]) mic_frame(i) translate([0,0,-step_height(i,staggered)-0.16])
            color("#d5c394") difference() {cylinder(h=0.16,d=10); cylinder(h=0.2,d=bore);}
    }
}
if (part=="body") body();
else if (part=="lid_flat") lid(false);
else if (part=="lid_3d") print_lid(true);
else if (part=="coupon") coupon();
else if (part=="gasket") seal_ring(gasket_w);
else if (part=="inside") inside();
else if (part=="outside") exterior(true);
else if (part=="flat_view") exterior(false);
else assert(false,"Unknown part");
