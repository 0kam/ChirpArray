#!/bin/sh
# Rebuild STLs, renders and the assembly-manual figures.  Usage: sh build.sh [stl|img|fig|all]
set -e
cd "$(dirname "$0")"
S=${OPENSCAD:-/opt/homebrew/bin/openscad}
WHAT=${1:-all}
mkdir -p stl img/raw
IMG="--render --imgsize=1600,1200 --colorscheme=Tomorrow"
F=chirptower.scad

if [ "$WHAT" = stl ] || [ "$WHAT" = all ]; then
  for V in A B; do
    $S -D "variant=\"$V\"" -D 'part="tower"' --export-format binstl -o stl/tower_$V.stl $F
  done
  for P in cap cassette cassette_nomembrane nut lock_clip potting_dam drill_template board_tray power_gland power_nut; do
    $S -D "part=\"$P\"" --export-format binstl -o stl/$P.stl $F
  done
fi

if [ "$WHAT" = img ] || [ "$WHAT" = all ]; then
  for V in A B; do
    # ZM = height of CH1, used for the cassette section
    if [ $V = A ]; then ZM=103; CA=0,-14,-10,72,0,35,950; CE=30,-30,45,74,0,35,1000; CH=0,0,100,80,0,25,440
    else                ZM=145; CA=0,-14,10,72,0,35,1050; CE=30,-30,60,74,0,35,1120; CH=0,0,118,80,0,25,520; fi
    D="-D variant=\"$V\""
    $S $IMG $D -D 'part="assembly"'        --camera=$CA -o img/raw/${V}_assembled.png        $F
    $S $IMG $D -D 'part="assembly_nofoam"' --camera=$CA -o img/raw/${V}_assembled_nofoam.png $F
    $S $IMG $D -D 'part="exploded"'        --camera=$CE -o img/raw/${V}_exploded.png         $F
    $S $IMG $D -D 'part="section"'         --camera=0,-14,-5,76,0,25,1050 -o img/raw/${V}_section.png $F
    $S $IMG $D -D 'part="section_head"'    --camera=$CH -o img/raw/${V}_section_head.png     $F
    $S $IMG $D -D 'part="section_head"'    --projection=o --camera=33,0,$((ZM-1)),90,0,0,150 -o img/raw/${V}_cassette_section.png $F
  done
  # board tray (variant A)
  $S $IMG -D 'part="tray_installed"' --camera=0,-14,-70,82,0,12,620 -o img/raw/tray_installed.png $F
  $S $IMG -D 'part="tray_exploded"'  --camera=0,-70,-70,75,0,35,780 -o img/raw/tray_exploded.png  $F
  # alignment panels (variant A)
  $S $IMG -D 'part="align_template"' --camera=5,-14,-30,50,0,30,620  -o img/raw/align_template.png $F
  $S $IMG -D 'part="align_base"'     --camera=0,0,20,125,0,20,330    -o img/raw/align_base.png     $F
  $S $IMG -D 'part="align_cassette"' --camera=25,-25,100,72,0,20,360 -o img/raw/align_cassette.png $F
  $S $IMG -D 'part="align_top"'      --projection=o --camera=0,-14,0,0,0,0,520 -o img/raw/align_top.png $F
  $S $IMG -D 'part="mount_detail"'   --camera=0,0,-6,112,0,25,300    -o img/raw/mount_detail.png   $F
  $S $IMG -D 'part="align_tray"'     --projection=o --camera=0,0,0,0,0,0,460 -o img/raw/align_tray.png $F
  [ -f sheets.py ] && python3 sheets.py
fi

# assembly manual: parts maps and step figures (img/parts_*.png, img/step_*.png)
if [ "$WHAT" = fig ] || [ "$WHAT" = all ]; then
  python3 figures.py all
fi
