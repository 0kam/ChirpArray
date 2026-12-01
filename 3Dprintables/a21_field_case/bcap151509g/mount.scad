// BCAP151509G fixed upper wall. X is parallel to the 150 mm side.
// Assembly frame: outside panel face Z=0; +Y is the fixed back; CH1 is +X.
use <../side_head/side_head.scad>
use <../field_case.scad>
part = "head";  // head, cover, stop_pad, seal_spacer, mic_trial, backing, trial, guide, gasket, seam_gasket, holes, marking, assembly, service
$fn = 96;
neck = 25;
flare_start = 10;
chamber_h = 106; // upright pitched roof, 4 mm flat at the crown
eps = 0.02;
panel = 3;      // schematic panel in the assembly view
screw_x = 29;
rear_y = 31;            // normal distance from neck axis to the two back contacts
array_y = rear_y - 90/2; // center of the closed enclosure, in the panel-hole frame
stop_x = 32;
stop_w = 8;
panel_screw_d = 7;
cut_d = 38;
hole_error = 1;          // allowed radial error per panel hole, nominal tool sizes
entry_d = 34;
spacer_h = 1.5;

module capsule(length, width) {
    hull() for(s=[-1,1]) translate([s*(length-width)/2,0]) circle(d=width);
}
module seal_band(extra=0) {
    difference() {
        capsule(80+2*extra,50+2*extra);
        capsule(72-2*extra,42-2*extra);
    }
}
module screws() {
    for(s=[-1,1]) translate([s*screw_x,0,0]) children();
}
module panel_holes() {
    circle(d=cut_d);
    screws() circle(d=panel_screw_d);
}
// Relief above the short contact lands clears the molded rear corner.
module back_stops() {
    for(x=[-stop_x,stop_x])
        multmatrix([[0,0,1,x-stop_w/2],[1,0,0,rear_y],[0,1,0,0],[0,0,0,1]])
            linear_extrude(stop_w)
                polygon([[0,-9],[0,-6],[1.2,-4.8],[1.2,2],[4.5,2],
                         [4.5,-9],[3.5,-10],[1,-10]]);
}
// Removable rear datum pads let the enclosure mounting face sit on the bed.
// Each pad registers in a shallow rectangular socket and takes one M2 screw.
pad_y = rear_y+2.6;
module pad_key(clearance=0) {
    translate([-2.5-clearance,pad_y-1.2-clearance,spacer_h-eps])
        cube([5+2*clearance,2.4+2*clearance,1.45+eps+clearance]);
}
module stop_pad() {
    difference() {
        union() {
            intersection() {
                translate([-stop_x,0,0]) back_stops();
                translate([-stop_w/2,rear_y,-11]) cube([stop_w,4.5,11+spacer_h]);
            }
            pad_key();
        }
        translate([0,pad_y,-7]) cylinder(d=1.6,h=11);
    }
}
module stop_arms(flat_jig=false) {
    for(x=[-stop_x,stop_x]) {
        hull() {
            translate([x-stop_w/2,12,flat_jig ? 0.8 : 0]) cube([stop_w,rear_y+4.5-12,flat_jig ? 4 : 6.4]);
            if(flat_jig)
                translate([x-stop_w/2,12,7.5]) cube([stop_w,rear_y+4.5-12,1]);
            else
                translate([x-stop_w/2,12,16]) cube([stop_w,4,1]);
        }
    }
    if(flat_jig) back_stops();
}
module seal_groove() {
    translate([0,0,-eps]) linear_extrude(1.5+eps) seal_band(0.45);
}
// U points towards the fixed half. V runs along the joint. The parting plane
// bisects two pairs of microphone faces and does not touch any acoustic port.
seam_angle = 67.5;
module seam_frame() { rotate(seam_angle) children(); }
module wire_outlet() {
    seam_frame() translate([18,0]) rotate(90) capsule(36,22);
}
module foot() {
    difference() {
        union() {
            // Rise above the cover rim before shifting the acoustic head towards the lid.
            linear_extrude(flare_start) capsule(84,54);
            hull() {
                translate([0,0,flare_start-eps]) linear_extrude(eps) capsule(84,54);
                translate([0,array_y,neck]) intersection() {
                    linear_extrude(0.35) polygon([for(p=round_ring(0,40.9)) [p.x,p.y]]);
                    seam_frame() translate([0.3,-50,0]) cube([50,100,0.35]);
                }
            }
            stop_arms();
        }
        translate([0,0,-eps]) cylinder(d=entry_d,h=flare_start+2*eps);
        hull() {
            translate([0,0,flare_start-eps]) cylinder(d=entry_d,h=eps);
            translate([0,array_y,neck-3]) linear_extrude(eps) wire_outlet();
        }
        translate([0,array_y,neck-3-eps]) linear_extrude(3.4+eps) wire_outlet();
        // Stop the moving side just below the floor of the cover.
        translate([0,array_y,neck-0.5]) seam_frame()
            translate([-70,-70,0]) cube([70,140,1]);
        for(x=[-stop_x,stop_x]) translate([x,0,0]) {
            pad_key(0.15);
            translate([0,pad_y,-eps]) cylinder(d=2.3,h=8);
            translate([0,pad_y,5.5]) cylinder(d=4.4,h=6);
        }
        // Print the gasket contact face flat on the bed. A separate flat shim
        // around the fasteners limits gasket compression after installation.
        translate([-70,-70,-eps]) cube([140,140,spacer_h+eps]);
        screws() {
            translate([0,0,spacer_h-eps]) cylinder(d=5.6,h=7.5+eps);
            translate([0,0,spacer_h+7.5-eps]) cylinder(d1=5.6,d2=0.8,h=2.7);
        }
    }
}
// A closed planar foam ring surrounds the whole service opening. These 2D
// profiles are in (V,height) coordinates relative to the acoustic chamber.
module service_window() {
    offset(r=3) polygon([[-27.8,10.8],[27.8,10.8],[27.8,51],[1.2,79],[-1.2,79],[-27.8,51]]);
}
module seam_ring(extra=0) {
    difference() {
        offset(r=4.9+extra) service_window();
        offset(r=1.5-extra) service_window();
    }
}
module across_joint(start,length) {
    multmatrix([[0,0,1,start],[1,0,0,0],[0,1,0,0],[0,0,0,1]])
        linear_extrude(length) children();
}
// Keep a flat 1.5 mm deep seat. Flare its upper edges toward the
// opening so that the lips can grow out from the wall one layer at a time.
module seal_recess() {
    depth=1.5;
    ramp=1.8;
    difference() {
        hull() {
            across_joint(-eps,eps) offset(r=5.2) service_window();
            across_joint(-eps,eps) translate([0,ramp]) offset(r=5.2) service_window();
            across_joint(depth-eps,eps) offset(r=5.2) service_window();
        }
        intersection() {
            across_joint(-2*eps,depth+3*eps) offset(r=1.2) service_window();
            hull() {
                across_joint(-2*eps,2*eps) translate([0,ramp]) offset(r=1.2) service_window();
                across_joint(depth-eps,2*eps) offset(r=1.2) service_window();
            }
        }
    }
}
module clamp_sites() {
    for(v=[-49,49],z=[18,51]) translate([v,z]) children();
}
// The PCB rests on the lower ledge while the first M2 screw is started.
// The two short side guides flare towards the installer and leave the GH latch free.
module board_guides() {
    for(i=[0:7]) m_frame(i) {
        hull() {
            translate([-4.5,-18.4,3.85]) cube([9,0.5,0.7]);
            translate([-5,-15.9,3.9]) cube([10,1.9,1.7]);
            translate([-4.5,-15.9,6.6]) cube([9,1.3,0.2]);
        }
        for(s=[-1,1]) scale([s,1,1]) hull() {
            translate([9.6,-12.2,3.85]) cube([1.5,0.5,0.7]);
            translate([9.4,-9.8,3.9]) cube([1.9,4.5,1.7]);
            translate([10.0,-9.5,6.6]) cube([1.3,3.9,0.2]);
        }
    }
}
// The 8-degree microphone seats retain their original acoustic axes.
// Above them, every successive roof ring grows inward by less than one layer
// height. The small flat at the apex closes the cavity in a short bridge.
module printable_outline() {
    loft([round_ring(0,41),round_ring(7,41),face_ring(12),face_ring(55),
          face_ring(57,1),round_ring(chamber_h,2)]);
}
module printable_shell() {
    difference() {
        printable_outline();
        loft([face_ring(7,-4.4/cos(8)),face_ring(56,-4.4/cos(8)),
              round_ring(chamber_h-5,1.4)]);
        for(i=[0:7]) m_frame(i) {
            mic_cuts();
            translate([0,-13,-eps])
                multmatrix([[1,0,0,0],[0,1,-1.5,0],[0,0,1,0],[0,0,0,1]])
                    linear_extrude(0.36+eps)
                        text(str(i+1),size=3,halign="center",valign="center");
        }
    }
}
module chamber(fixed) {
    intersection() {
        seam_frame() translate([fixed ? 0 : -70,-70,-1]) cube([70,140,chamber_h+2]);
        difference() {
            union() {
                printable_shell();
                board_guides();
                intersection() {
                    printable_outline();
                    seam_frame() difference() {
                        across_joint(-3.4,6.8) translate([-55,0]) square([110,chamber_h]);
                        // Keep the sealing face flat and flare the inner lip
                        // towards the four nearby PCB corners.
                        across_joint(-2.1,4.2) service_window();
                        for(s=[-1,1]) scale([s,1,1]) hull() {
                            across_joint(2.08,eps) service_window();
                            across_joint(3.4,eps) offset(r=5) service_window();
                        }
                    }
                }
                difference() {
                    seam_frame() across_joint(-7,14.5)
                        for(v=[-1,1],z=[18,51]) hull() {
                            translate([v*36,z]) circle(d=9.5);
                            translate([v*49,z]) circle(d=9.5);
                            translate([v*37,z-13]) circle(d=7);
                        }
                    scale([0.95,0.95,1]) printable_outline();
                }
            }
            translate([0,0,-eps]) linear_extrude(7+2*eps) wire_outlet();
            if(fixed) seam_frame() seal_recess();
            seam_frame() across_joint(-7-eps,7+2*eps) clamp_sites() circle(d=3.4);
            seam_frame() across_joint(-eps,5.8+eps) clamp_sites() circle(d=4.0);
        }
    }
}
// CH1 in mic-face coordinates, outside face flat on the print bed.
module mic_trial() {
    tilt=8; r=40; z=27;
    multmatrix([[0,-1,0,0],[sin(tilt),0,cos(tilt),-r*sin(tilt)-z*cos(tilt)],
                [-cos(tilt),0,sin(tilt),r*cos(tilt)-z*sin(tilt)],[0,0,0,1]])
        intersection() {
            chamber(true);
            m_frame(0) translate([-12,-16.4,0]) cube([24,26.4,7]);
        }
}
module head_site() { translate([0,array_y,neck]) children(); }
module bcap_head() {
    union() { foot(); head_site() chamber(true); }
}
module loaded_half(fixed) {
    if(fixed) {
        color("#548780") render() bcap_head();
        for(x=[-stop_x,stop_x]) color("#548780") translate([x,0,0]) stop_pad();
    }
    else color("#c1d4ca") head_site() render() chamber(false);
    head_site() for(i=[0:7])
        if((cos(i*45-seam_angle)>0)==fixed) boards(i);
}
module seal_spacer() {
    linear_extrude(spacer_h) difference() {
        capsule(71.2,41.2);
        circle(d=38);
        screws() circle(d=4.7);
    }
}
module backing() {
    linear_extrude(4) difference() {
        capsule(80,50);
        circle(d=38);
        screws() circle(d=4.5);
    }
}
// Same seating plane and stops as the head. The three small holes transfer
// centers onto the panel before machining. Print the flat upper face down.
module marking_jig() {
    difference() {
        union() {
            linear_extrude(8.5) capsule(84,54);
            stop_arms(flat_jig=true);
        }
        seal_groove();
        for(x=[-screw_x,0,screw_x]) translate([x,0,-eps]) cylinder(d=2,h=8.5+2*eps);
        for(sign=[-1,1]) intersection() {
            translate([0,0,-eps]) cylinder(d=entry_d,h=8.5+2*eps);
            translate([-20,sign>0 ? 3 : -23,-eps]) cube([40,20,9]);
        }
    }
}
// Removable centering guide. It locates the outer edges of the rear stops on
// either insert (the marking jig or the final head) and slides off to the rear.
guide_top = 4;
side_tip_x = 66;       // 132 mm free jaw gap, equal preload on the two sides
key_play = 0.3;        // per side of the pair of head stops
module guide_half() {
    // Beam is behind the stops. These pads seat on the top and fixed back walls.
    translate([0,rear_y+5.7,-2]) cube([72,6,guide_top+2]);
    translate([43,rear_y-11,0]) cube([6,21,guide_top]);
    translate([43,rear_y,-7]) cube([6,10,7+guide_top]);
    // Both cheeks are open to the front. No material traps the head on removal.
    translate([stop_x+stop_w/2+key_play,rear_y+1.2,-8])
        cube([3.2,8.4,guide_top+8]);
    // Cantilever bends laterally, with a flared lead-in below the contact land.
    translate([70,9,-6.5]) cube([1.75,rear_y,guide_top+6.5]);
    multmatrix([[1,0,0,0],[0,0,-1,15],[0,1,0,0],[0,0,0,1]])
        linear_extrude(6.25)
            polygon([[side_tip_x,-7],[side_tip_x,-4.5],[68.3,0.8],
                     [70,guide_top],[72,guide_top],[72,-10],
                     [70.5,-12],[69.5,-12]]);
}
module centering_guide() {
    guide_half();
    mirror([1,0,0]) guide_half();
}
// Closed upright BCAP, simplified to the nominal outside dimensions. Show
// the whole box in assembly and only its upper portion in the fixture detail.
module enclosure_preview(drilled, full_height) {
    body_h = full_height ? 133.8 : 35;
    color("#bbc1b9") render() difference() {
        translate([-66.9,rear_y-63.5,-body_h]) cube([133.8,63.5,body_h]);
        translate([-63.9,rear_y-60.5,-body_h+panel])
            cube([127.8,57.5,body_h-2*panel]);
        if(drilled) translate([0,0,-panel-eps])
            linear_extrude(panel+2*eps) panel_holes();
    }
    lid_low = full_height ? 8.1-150 : -body_h;
    color("#dbd7cb") translate([-75,rear_y-90,lid_low])
        cube([150,26.5,8.1-lid_low]);
    if(full_height)
        for(z=[-20,-114]) {
            color("#6d7879") translate([72,-57,z-7]) cube([5,27,14]);
            color("#8b9494") translate([-77,-41,z-9]) cylinder(d=6,h=18);
        }
}
assert((panel_screw_d-4)/2 > hole_error && (cut_d-entry_d)/2 > hole_error);
assert(42/2-cut_d/2-hole_error >= 1); // panel under the gasket's inner edge
if(part=="head") translate([0,0,-spacer_h]) bcap_head();
else if(part=="seal_spacer") seal_spacer();
else if(part=="cover") chamber(false);
else if(part=="stop_pad") translate([0,0,stop_w/2]) rotate([0,90,0])
    translate([0,-pad_y,0]) stop_pad();
else if(part=="mic_trial") mic_trial();
else if(part=="seam_gasket") seam_ring();
else if(part=="service") {
    loaded_half(true);
    // Both interiors face the viewer, as when laid out on a bench.
    head_site() seam_frame() translate([0,118,0]) rotate([0,0,180])
        rotate(-seam_angle) translate([0,-array_y,-neck]) loaded_half(false);
}
else if(part=="guide") translate([0,0,guide_top]) rotate([180,0,0]) centering_guide();
else if(part=="backing") backing();
else if(part=="trial") translate([0,0,8.5]) rotate([180,0,0]) marking_jig();
else if(part=="gasket") seal_band();
else if(part=="holes") panel_holes();
else if(part=="assembly") {
    enclosure_preview(true,true);
    color("#43867f") render() bcap_head();
    color("#777c78") seal_spacer();
    for(x=[-stop_x,stop_x]) color("#43867f") translate([x,0,0]) stop_pad();
    color("#82a49a") head_site() render() chamber(false);
    translate([0,array_y,neck]) illustrated_vents();
    color("#687277") translate([0,0,-panel-4]) backing();
} else if(part=="marking") {
    enclosure_preview(false,false);
    color("#d58b51") render() centering_guide();
    color("#43867f") render() marking_jig();
} else assert(false,"Unknown part");
