#!/bin/sh
# Rebuild all STLs and PNGs of this proposal. Usage: sh build.sh
set -e
cd "$(dirname "$0")"
S=${OPENSCAD:-/opt/homebrew/bin/openscad}
mkdir -p stl img
IMG="--render --imgsize=1600,1200 --colorscheme=Tomorrow"

for V in A B; do
  # ZM = height of mic 1 (pocket close-up), ZH = centre of the head (head section)
  if [ $V = A ]; then F=variant_a_circular.scad; ZM=140; ZH=138; DH=330; CE=25,20,175,74,0,40,1400; else F=variant_b_3d.scad; ZM=161; ZH=136; DH=430; CE=30,25,195,74,0,40,1700; fi
  # printable parts (already in print orientation)
  $S -D 'part="tower"' --export-format binstl -o stl/tower_$V.stl $F
  $S -D 'part="core"'  --export-format binstl -o stl/core_$V.stl  $F
  # pictures
  $S $IMG -D 'part="assembly"'        --camera=0,0,50,72,0,40,800   -o img/${V}_assembled.png        $F
  $S $IMG -D 'part="assembly_nofoam"' --camera=0,0,50,72,0,40,800   -o img/${V}_assembled_nofoam.png $F
  $S $IMG -D 'part="exploded"'        --camera=$CE -o img/${V}_exploded.png       $F
  $S $IMG -D 'part="section"'         --camera=0,0,60,76,0,25,700   -o img/${V}_section.png          $F
  $S $IMG -D 'part="section_head"'    --camera=0,0,$ZH,80,0,25,$DH  -o img/${V}_section_head.png     $F
  $S $IMG -D 'part="section_head"'    --projection=o --camera=27,0,$ZM,90,0,0,70 -o img/${V}_mic_pocket.png $F
  python3 annotate.py img/${V}_mic_pocket.png
done
# common parts
$S -D 'part="cap"'       --export-format binstl -o stl/cap.stl       variant_a_circular.scad
$S -D 'part="drill_jig"' --export-format binstl -o stl/drill_jig.stl variant_a_circular.scad
