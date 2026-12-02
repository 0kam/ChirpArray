#!/bin/sh
# Slice every print plate for Bambu Lab P2S (0.4 nozzle, Bambu ASA, Textured PEI) with the Bambu Studio CLI.
# Output: out/<plate>.gcode.3mf, ready to open in Bambu Studio and send with "Print".
set -e
cd "$(dirname "$0")"
B=${BAMBU:-/Applications/BambuStudio.app/Contents/MacOS/BambuStudio}
S=../stl
sed '826,$d' ../chirptower.scad > _lib.scad            # library without the part switch
for c in base bay; do /opt/homebrew/bin/openscad -D "coupon=\"$c\"" --export-format binstl -o coupon_$c.stl coupons.scad; done
python3 resolve_profiles.py
rm -rf out; mkdir -p out
sl() { name=$1; shift
  "$B" --arrange 1 --allow-rotations --orient 0 --slice 0 \
    --load-settings "profiles/machine.json;profiles/process.json" --load-filaments "profiles/filament_asa.json" \
    --outputdir "$PWD/out" --export-3mf "$name.gcode.3mf" "$@" >/dev/null 2>&1 || true
  python3 -c "import json;r=json.load(open('out/result.json'));print('$name', r['return_code'], r['error_string'])"
  rm -f out/plate_*.gcode out/result.json; }
C=$S/cassette.stl
# Plate 1 (A and B): test-fit coupons + parts that do not depend on the fit (tray, drill template)
sl plate1_trial_tray_template coupon_base.stl coupon_bay.stl $C $S/nut.stl $S/lock_clip.stl $S/board_tray.stl $S/drill_template.stl
# Plate 2: tower + everything else for one complete unit (print after plate 1 confirms the fits)
REST="$S/cap.stl $C $C $C $C $C $C $C $C $S/nut.stl $S/lock_clip.stl $S/potting_dam.stl $S/power_gland.stl $S/power_nut.stl"
sl plate2_A_tower_and_parts $S/tower_A.stl $REST
sl plate2_B_tower_and_parts $S/tower_B.stl $REST
# Re-print plates (towers only): B + A together, or B alone
sl plate3_towers_B_and_A $S/tower_B.stl $S/tower_A.stl
sl plate3_tower_B_only $S/tower_B.stl
