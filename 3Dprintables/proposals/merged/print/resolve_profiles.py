"""Flatten Bambu Studio system presets (resolve 'inherits') for CLI slicing, with project overrides."""
import json, os, sys
R = "/Applications/BambuStudio.app/Contents/Resources/profiles/BBL"

def load(kind, name):
    d = json.load(open(os.path.join(R, kind, name + ".json")))
    if "inherits" in d and d["inherits"]:
        base = load(kind, d["inherits"])
        base.update({k: v for k, v in d.items() if k != "inherits"})
        d = base
    return d

def write(kind, name, out, overrides=None):
    d = load(kind, name)
    d.pop("inherits", None)
    d.update(overrides or {})
    d["from"] = "system"
    json.dump(d, open(out, "w"), indent=1)
    print(out, d.get("name"))

os.makedirs("profiles", exist_ok=True)
write("machine", "Bambu Lab P2S 0.4 nozzle", "profiles/machine.json", {"curr_bed_type": "Textured PEI Plate"})
# Settings verified for the earlier A21 parts: ASA, 0.20 mm, 5 walls, 6 top/bottom, 5 mm brim, no support.
write("process", "0.20mm Standard @BBL P2S", "profiles/process.json", {
    "name": "0.20mm ChirpArray ASA @BBL P2S",
    "wall_loops": "5", "top_shell_layers": "6", "bottom_shell_layers": "6",
    "sparse_infill_density": "25%", "enable_support": "0",
    "brim_type": "outer_only", "brim_width": "5", "curr_bed_type": "Textured PEI Plate"})
write("filament", "Bambu ASA @BBL P2S 0.4 nozzle", "profiles/filament_asa.json")
