// Variant B: 8-channel 3D array, four levels x diametral pair, 45 deg twist per level -> azimuth + elevation
// Usage: openscad -D 'part="tower"' -o tower_B.stl variant_b_3d.scad
include <chirptower_lib.scad>
variant = "B";
part = "assembly";   // tower | cap | core | drill_jig | assembly | assembly_nofoam | exploded | section | section_head
show(part);
