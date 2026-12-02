// Variant A: 8-channel planar circular array (azimuth DOA)
// Usage: openscad -D 'part="tower"' -o tower_A.stl variant_a_circular.scad
include <chirptower_lib.scad>
variant = "A";
part = "assembly";   // tower | cap | core | drill_jig | assembly | assembly_nofoam | exploded | section | section_head
show(part);
