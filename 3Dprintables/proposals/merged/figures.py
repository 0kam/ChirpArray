#!/usr/bin/env python3
"""Assembly-manual figures: parts maps (img/parts_A.png, img/parts_B.png) and one image per step (img/step_NN_*.png).

Every scene is rendered by OpenSCAD with an orthographic camera, so model coordinates can be projected onto the
picture here and all labels, leader lines and arrows are placed from 3D points (no hand-tuned pixel positions).
Usage: python3 figures.py [parts|steps|all]
"""
import math
import os
import subprocess
import sys
import textwrap

from PIL import Image, ImageDraw

from sheets import ACC, BG, INK, MUTED, RULE, font

HERE = os.path.dirname(os.path.abspath(__file__))
SCAD = os.path.join(HERE, "chirptower.scad")
RAW = os.path.join(HERE, "img", "raw")
OUT = os.path.join(HERE, "img")
OPENSCAD = os.environ.get("OPENSCAD", "/opt/homebrew/bin/openscad")
W, H = 1600, 1200
RW, RH = 1600, 1200                 # raw render size
AREA = (40, 190, 1140, 1015)        # where the render goes on a step sheet (4:3)
BLUE = (40, 120, 200)

# heights that depend on the variant (echoed by chirptower.scad)
Z = {"A": dict(mic=103, cap1=149.6, band1=135.0), "B": dict(mic=145, cap1=191.6, band1=177.0)}


def render(name, defs, cam=None, size=(RW, RH), force=False):
    """cam = (tx, ty, tz, rx, rz, dist) -> orthographic render; cam = None -> perspective, view-all thumbnail."""
    path = os.path.join(RAW, name)
    key = repr((sorted(defs.items()), cam, size))          # re-render when the scene, the camera or the model changed
    keyfile = path + ".key"
    if (os.path.exists(path) and os.path.exists(keyfile) and not force and open(keyfile).read() == key
            and os.path.getmtime(path) > os.path.getmtime(SCAD)):
        return path
    cmd = [OPENSCAD, "--render", f"--imgsize={size[0]},{size[1]}", "--colorscheme=Tomorrow"]
    for k, v in defs.items():
        cmd += ["-D", f'{k}="{v}"' if isinstance(v, str) else f"{k}={v}"]
    if cam is None:
        cmd += ["--viewall", "--autocenter", "--camera=0,0,0,62,0,32,300"]
    else:
        tx, ty, tz, rx, rz, d = cam
        cmd += ["--projection=o", f"--camera={tx},{ty},{tz},{rx},0,{rz},{d}"]
    cmd += ["-o", path, SCAD]
    subprocess.run(cmd, check=True, capture_output=True)
    with open(keyfile, "w") as fh:
        fh.write(key)
    return path


def projector(cam, area=AREA):
    """Returns f(x, y, z) -> sheet pixel for an orthographic camera (tx, ty, tz, rx, rz, dist)."""
    tx, ty, tz, rx, rz, d = cam
    k = RH / (2 * d * math.tan(math.radians(11.25)))
    cz, sz = math.cos(math.radians(rz)), math.sin(math.radians(rz))
    cx, sx = math.cos(math.radians(rx)), math.sin(math.radians(rx))
    s = (area[2] - area[0]) / RW

    def f(x, y, z):
        x, y, z = x - tx, y - ty, z - tz
        x1, y1 = x * cz + y * sz, -x * sz + y * cz
        y2 = y1 * cx + z * sx
        return (area[0] + (RW / 2 + k * x1) * s, area[1] + (RH / 2 - k * y2) * s)
    return f


def flat(path, size=None):
    """Loads a render and replaces the OpenSCAD background by the sheet colour."""
    im = Image.open(path).convert("RGB")
    px = im.load()
    for y in range(im.height):
        for x in range(im.width):
            p = px[x, y]
            if abs(p[0] - 248) + abs(p[1] - 248) + abs(p[2] - 248) <= 6:
                px[x, y] = BG
    if size:
        im = im.resize(size, Image.LANCZOS)
    return im


def crop_content(im, pad=10):
    mask = Image.new("L", im.size, 0)
    mp, px = mask.load(), im.load()
    for y in range(im.height):
        for x in range(im.width):
            if px[x, y] != BG:
                mp[x, y] = 255
    b = mask.getbbox() or (0, 0, im.width, im.height)
    return im.crop((max(0, b[0] - pad), max(0, b[1] - pad), min(im.width, b[2] + pad), min(im.height, b[3] + pad)))


def fit(im, w, h):
    k = min(w / im.width, h / im.height)
    return im.resize((max(1, int(im.width * k)), max(1, int(im.height * k))), Image.LANCZOS)


def arrow(d, a, b, col=ACC, width=8):
    d.line([a, b], fill=col, width=width)
    ang = math.atan2(b[1] - a[1], b[0] - a[0])
    L = 26
    p1 = (b[0] + L * math.cos(ang), b[1] + L * math.sin(ang))
    p2 = (b[0] + 13 * math.cos(ang + math.pi / 2), b[1] + 13 * math.sin(ang + math.pi / 2))
    p3 = (b[0] + 13 * math.cos(ang - math.pi / 2), b[1] + 13 * math.sin(ang - math.pi / 2))
    d.polygon([p1, p2, p3], fill=col)


def place_labels(d, labels, area, fnt, avoid=None):
    """labels = [(anchor_px, text, side)], side 'L' / 'R'. Labels are stacked in a column on their side, sorted by the
    anchor height and spread so that no two overlap; `avoid` = (y0, y1) range per side that must stay free (insets)."""
    lh = fnt.size + 5
    for side in ("L", "R"):
        items = sorted([l for l in labels if l[2] == side], key=lambda l: l[0][1])
        if not items:
            continue
        heights = [lh * (t.count("\n") + 1) + 16 for _, t, _ in items]
        lo, hi = area[1] + 14, area[3] - 14
        if avoid and side in avoid:
            a0, a1 = avoid[side]
            if a0 <= lo + 5:
                lo = a1 + 10
            else:
                hi = a0 - 10
        ys, y = [], lo
        for (anc, _, _), h in zip(items, heights):          # first pass: as close to the anchor as possible, top-down
            y = max(y, min(anc[1] - h / 2, hi - h))
            ys.append(y)
            y += h
        over = ys[-1] + heights[-1] - hi                      # second pass: push up if the column ran past the bottom
        if over > 0:
            y = hi
            for i in range(len(items) - 1, -1, -1):
                ys[i] = min(ys[i], y - heights[i])
                y = ys[i]
        for (anc, text, _), h, y in zip(items, heights, ys):
            tw = max(d.textlength(t, font=fnt) for t in text.split("\n"))
            x = area[0] + 16 if side == "L" else area[2] - 16 - tw
            d.rectangle([x - 6, y, x + tw + 6, y + h - 8], fill=BG)
            d.multiline_text((x, y + 3), text, font=fnt, fill=INK, spacing=5)
            end = (x + tw + 8, y + (h - 8) / 2) if side == "L" else (x - 8, y + (h - 8) / 2)
            d.line([end, anc], fill=INK, width=2)
            d.ellipse([anc[0] - 5, anc[1] - 5, anc[0] + 5, anc[1] + 5], fill=INK, outline=BG)


def header(d, kicker, title, tag, h=H, foot=""):
    d.text((64, 42), kicker, font=font(21, True), fill=MUTED)
    d.text((62, 76), title, font=font(44, True), fill=INK)
    d.text((W - 64, 78), tag, font=font(27, True), fill=ACC, anchor="ra")
    d.line([(64, 154), (W - 64, 154)], fill=RULE, width=2)
    d.line([(64, h - 82), (W - 64, h - 82)], fill=RULE, width=2)
    d.text((64, h - 56), "CHIRPARRAY A21  /  MERGED MIC TOWER  /  ASSEMBLY", font=font(19, True), fill=MUTED)
    d.text((W - 64, h - 56), foot, font=font(19, True), fill=MUTED, anchor="ra")


def column(d, x, y, blocks, width=38):
    """blocks = [(heading, [lines], numbered)]"""
    for head, lines, numbered in blocks:
        d.text((x, y), head, font=font(19, True), fill=ACC)
        y += 32
        for i, line in enumerate(lines):
            wrapped = textwrap.wrap(line, width)
            if numbered:
                d.text((x, y), f"{i + 1}.", font=font(18, True), fill=INK)
            else:
                d.ellipse([x + 3, y + 8, x + 9, y + 14], fill=MUTED)
            for w in wrapped:
                d.text((x + 28, y), w, font=font(18), fill=INK)
                y += 25
            y += 7
        y += 16
    return y


# ====================================================================== step sheets
CAM_ALL = (0, -14, 5, 72, 35, 1000)
CAM_CUT = (0, 0, -18, 112, 25, 330)
STEPS = [
    dict(n=1, slug="print_and_check", title="Print and test-fit",
         cam=(0, 0, 55, 70, 35, 580),
         labels=[((-30, 20, 70), "stl/tower_A.stl  (B: tower_B.stl)\nprinted upside down, no support", "L"),
                 ((48, -48, 103), "stl/cassette.stl\nslides into a bay by hand", "R"),
                 ((34, 8, -1.5), "tapered pins: enter a 6.0 mm\ntest hole about half way", "R"),
                 ((14, -14, -40), "stl/nut.stl\nruns over the whole stem by hand", "R")],
         arrows=[((84, -84, 132), (60, -60, 132)), ((-34, 0, -52), (-34, 0, -26))],
         do=["Print all parts in ASA, 0.2 mm layers, no support (see the parts map).",
             "Push one cassette into a bay: it must seat flush without rattle.",
             "Run the nut over the full stem; snap the lock clip into the crown groove.",
             "Drill a 6.0 mm hole in scrap: a pin must wedge before the base touches."],
         parts=["all printed parts", "scrap sheet + 6.0 mm drill"],
         check=["Too tight? Adjust cas_cl_u / st_clear / pin_d0 and reprint only that part."]),
    dict(n=2, slug="drill_template", title="Fit the drill template and drill",
         cam=(5, 0, -45, 58, 135, 700),
         labels=[((30, 12, 6), "stl/drill_template.stl", "L"),
                 ((55, 35, -6), "2 pads on the BACK face", "L"),
                 ((79, 13, -6), "1 pad on the LATCH side", "R"),
                 ((0, 0, 55), "3 mm pilot drill, 3 holes", "R"),
                 ((-30, 31, -85), "BACK face of the box", "R"),
                 ((75, 5, -95), "latch side", "L")],
         arrows=[((-25, 78, 4), (-25, 46, 4)), ((122, 13, 4), (92, 13, 4)), ((14, -6, 86), (14, -6, 40))],
         do=["Stand the box with the plain wall of the BODY up, lid to the front, latches to the right.",
             "Push the template against the back face (2 pads) and the latch side (1 pad); tape or clamp it.",
             "Drill three 3 mm pilots through the guides, remove the template.",
             "Open up: centre 32 mm (step drill), the two outer holes 6.0 mm. Deburr both sides.",
             "Bottom wall: one 16.5 mm hole, 48 mm right of centre, 30 mm from the box floor."],
         parts=["stl/drill_template.stl", "drills 3 / 6.0 mm, step drill 32 mm"],
         check=["All three pads touch while drilling.", "Pin holes are 6.0 mm, not larger."]),
    dict(n=3, slug="board_tray", title="Fit the board tray",
         cam=(15, -45, -75, 68, 42, 860),
         labels=[((-40, -42, -105), "stl/board_tray.stl", "L"),
                 ((0, -71, -20), "2 x M4 x 8\n(supplied with the box)", "R"),
                 ((-40, -42, -18), "harness comb 1..8 at the top", "L"),
                 ((50, 24, -75), "box, lid open\n(M4 insert nuts are in its floor)", "R")],
         arrows=[((0, -125, -150), (0, -60, -150))],
         do=["Open the lid. Hold the tray with the word TOWER at the top right.",
             "Find which two of the four tray holes meet the box's M4 insert nuts.",
             "Fix the tray with the two M4 x 8 screws from the box.",
             "If the nuts are top / bottom: fit this tray before the tower nut (step 8)."],
         parts=["stl/board_tray.stl", "M4 x 8 x 2 (from the box)"],
         check=["Tray lies flat on the floor.", "Comb at the top, 'SD / USB' on the latch side."]),
    dict(n=4, slug="boards", title="Mount the main board and PWR12",
         cam=(15, -45, -75, 68, 42, 860),
         labels=[((-45, -36, -100), "main board (carrier) 100 x 94\n4 x M2 x 6", "L"),
                 ((44, -45, -40), "PWR12 50 x 38\n2 x M2 x 6 (diagonal) + rest", "R"),
                 ((35, -36, -112), "USB / microSD edge\ntowards the latch side", "R"),
                 ((-30, -36, -68), "JD1..8", "L"),
                 ((-40, 26, -18), "stl/board_tray.stl (fitted)", "L")],
         arrows=[((0, -125, -150), (0, -60, -150))],
         do=["Screw the main board on its four posts (M2 x 6), USB / microSD edge to the right.",
             "Screw PWR12 on the two tall posts (diagonal holes); the third corner rests on the pin.",
             "Plug MAIN (J102 - J2) and AON (J103 - J4)."],
         parts=["main board + Spresense", "PWR12", "M2 x 6 x 6"],
         check=["Nothing touches the BLE antenna corner (bottom left).",
                "A microSD card and a USB plug can be inserted from the right."]),
    dict(n=5, slug="power_entry", title="Fit the 12 V entry",
         cam=(30, -20, -135, 100, 20, 520),
         labels=[((48, -2, -178), "stl/power_gland.stl\nsilicone in the flange groove", "R"),
                 ((48, -2, -124), "stl/power_nut.stl", "R"),
                 ((48, -2, -200), "12 V cable (battery outside)", "L"),
                 ((44, 20, -134), "tie the cable to the bridge", "L")],
         arrows=[((70, -2, -196), (70, -2, -170)), ((70, -2, -108), (70, -2, -132))],
         do=["Fill the groove on the flange of the feed-through with silicone.",
             "Push it through the 16.5 mm hole from below and tighten the nut by hand from inside.",
             "Pass the cable, tie it to the bridge on the tray, plug J101 on PWR12.",
             "Fill the bore around the cable with silicone from outside."],
         parts=["stl/power_gland.stl", "stl/power_nut.stl", "silicone, cable tie"],
         check=["Check the polarity at J101 with a meter before connecting the battery.",
                "Leave a drip loop below the box."]),
    dict(n=6, slug="cassette", title="Build the cassettes (x 8)",
         cam=(0, -2, 12, 62, 30, 250),
         labels=[((9, -18, 2), "stl/cassette.stl\n(outer face down)", "L"),
                 ((-4.5, 0, 4), "silicone ring OUTSIDE\nthe dam ring only", "L"),
                 ((7, 9, 19), "IM73D122 board\nconnector side at the flat end", "R"),
                 ((6, -1.8, 36), "2 x M2 x 4", "R"),
                 ((3, 0, -12), "GAW334 vent on the outer face", "R")],
         arrows=[((-20, 8, 44), (-20, 8, 26)), ((-16, -4, -26), (-16, -4, -12))],
         inset=dict(defs={"part": "cassette"}, name="inset_cassette_back.png", cam=(0, 0, 0, 0, 0, 150),
                    caption="Cassette back: dam ring at the port,\ntwo bosses, sealant groove"),
         do=["Lay the cassette outer face down. Put a thin silicone ring around the dam ring - none inside it.",
             "Seat the board on the two bosses, GH connector towards the flat (top) end.",
             "Fix with two M2 x 4 screws, just snug.",
             "Look through the port from outside: the 0.8 mm hole of the board must be visible and clean.",
             "Stick the vent centred on the port on the outer face. Plug the GH cable, mark CH1..8 on both ends."],
         parts=["stl/cassette.stl x 8", "IM73D122 board x 8", "M2 x 4 x 16", "GAW334 vent x 8", "GH cable x 8"],
         check=["No silicone in the port.", "The foam ring of the earlier design is NOT used here."]),
    dict(n=7, slug="tower_on_box", title="Seat the tower on the box",
         cam=CAM_ALL,
         labels=[((-30, 20, 150), "stl/tower_A.stl\n(B: stl/tower_B.stl)", "L"),
                 ((-34, 8, 46), "tapered pins", "L"),
                 ((0, -27, 48), "silicone in both seat grooves", "R"),
                 ((34, 8, 0), "32 mm hole + two 6.0 mm holes", "R")],
         arrows=[((75, -55, 62), (75, -55, 18))],
         inset=dict(raw="align_base.png", caption="Underside: groove loop near the edge\n+ ring around the stem"),
         do=["Fill both grooves on the underside of the base with silicone.",
             "Lower the tower: stem into the 32 mm hole, both pins into the 6.0 mm holes.",
             "It only fits one way: 'CH1 >' on the base points to the latch side.",
             "Press down until the base sits on the wall all round."],
         parts=["stl/tower_A.stl or stl/tower_B.stl", "silicone"],
         check=["Pins are wedged: the tower cannot be turned by hand.", "A thin line of silicone shows all round the base."]),
    dict(n=8, slug="nut_and_clip", title="Tighten the nut, fit the lock clip",
         cam=CAM_CUT,
         labels=[((-16, -14, -32), "stl/nut.stl", "L"),
                 ((-18, -8, -61), "stl/lock_clip.stl", "L"),
                 ((55, -30, -3), "box wall", "R"),
                 ((13, -6, -12), "stem with 2 grooves", "R")],
         arrows=[((40, -16, -66), (40, -16, -38))],
         inset=dict(defs={"part": "lock_clip"}, name="inset_lock_clip.png", cam=None,
                    caption="Lock clip: tongue through a crown\nslot into a stem groove"),
         do=["From inside the box, screw the nut on by hand: firm, no tool.",
             "Turn on until a crown slot lines up with a stem groove (every 15 deg).",
             "Snap the clip into the crown groove with its tongue in that slot."],
         parts=["stl/nut.stl", "stl/lock_clip.stl"],
         check=["The nut cannot turn with the clip in place.", "Wipe squeezed-out silicone outside while wet."]),
    dict(n=9, slug="cables_and_potting", title="Route the cables, pot the stem",
         cam=CAM_CUT,
         labels=[((-6, -6, -1.2), "stl/potting_dam.stl\non the step in the bore", "L"),
                 ((-6, -5, -10), "silicone, about 13 mm deep", "L"),
                 ((6, 0, -32), "8 GH cables to the comb / JD1..8", "R")],
         arrows=[],
         do=["Feed the eight GH cables from the bays down through the stem, one plug at a time.",
             "Leave about 40 mm of slack in the head so a cassette can be pulled out and unplugged.",
             "Slide the dam up the stem bore until it stops on the step.",
             "Fill the bore below the dam with silicone around the cables.",
             "Lay the cables in comb slots 1..8 and plug JD1..8."],
         parts=["stl/potting_dam.stl", "silicone", "GH cables x 8"],
         check=["Cable numbers match the bay numbers and JD numbers.", "No cable is pinched at the lid seam."]),
    dict(n=10, slug="insert_cassettes", title="Insert cassettes CH1..CH8",
         cam=(0, -14, 100, 72, 35, 600),
         labels=[((45, -45, 103), "cassette with board\n(point down)", "R"),
                 ((62, 0, 82), "2 x M2 x 10 each", "R"),
                 ((24, -31, 130), "bay number = channel", "L"),
                 ((-46, -46, 103), "silicone bead in the groove\naround the window", "L")],
         arrows=[((92, -92, 132), (66, -66, 132))],
         inset=dict(defs={"part": "step", "step_n": 10, "variant": "B"}, name="inset_step10_B.png", cam=(0, -14, 115, 72, 35, 760),
                    caption="Variant B: bays at four heights\n(CH1/5 top, CH4/8 bottom)"),
         do=["Plug the cable of bay n into cassette n while it is still outside.",
             "Lay a silicone bead in the groove on the back of the cassette.",
             "Push the cassette in, point down, and fix with two M2 x 10 - stop when it sits flush.",
             "Repeat for all eight bays."],
         parts=["built cassettes x 8", "M2 x 10 x 16", "silicone"],
         check=["Every cassette is flush with the head face.", "Vents are clean, no silicone on them."]),
    dict(n=11, slug="foam_band", title="Wrap the foam band",
         cam=(105, 68, 60, 72, 35, 1000),
         labels=[((185, 65, 105), "open-cell foam, about 12 mm\nA: 67 x 330 mm  B: 109 x 330 mm", "R"),
                 ((-20, -42, 73), "rests on the drip collar", "L")],
         arrows=[((112, 75, 165), (62, 42, 165))],
         do=["Cut the foam strip to size.",
             "Wrap it round the head on top of the drip collar.",
             "Butt the two ends and join them with a few dots of silicone or a stitch."],
         parts=["foam strip"],
         check=["Foam covers all eight vents.", "The seam is not in front of a port."]),
    dict(n=12, slug="cap_and_level", title="Screw on the cap, check the level",
         cam=(0, -14, 95, 72, 35, 720),
         labels=[((30, -30, 180), "stl/cap.stl", "R"),
                 ((0, 0, 213), "bull's-eye level (optional)", "R"),
                 ((-40, 0, 137), "silicone bead, cured in the cap groove", "L")],
         arrows=[((75, -55, 196), (75, -55, 160))],
         do=["Cure a silicone bead in the groove inside the cap first (film on the neck rim, close lightly, wait).",
             "Screw the cap on by hand until it stops on the bead.",
             "Put the level in the seat on top and note the tilt."],
         parts=["stl/cap.stl", "silicone", "level dia 15 (optional)"],
         check=["Cap rim is level with the foam.", "Tilt noted (the box wall may lean about 0.8 deg)."]),
    dict(n=13, slug="spray_test", title="Spray test before the electronics go outside",
         cam=CAM_ALL,
         labels=[((0, -27, 2), "seat joint", "L"),
                 ((40, -40, 103), "8 cassettes", "R"),
                 ((75, -39, -75), "lid seam", "R"),
                 ((48, -2, -152), "12 V entry", "R")],
         arrows=[],
         spray=[((-95, -45, 225), (-42, -20, 180)), ((190, -150, 150), (95, -75, 115)), ((-150, -150, 40), (-70, -75, 12))],
         do=["Wait for the silicone to cure (see ASSEMBLY.md).",
             "Take the boards out or cover them; put dry paper under the stem, behind a cassette and at the 12 V entry.",
             "Spray from above and from the sides for about 10 minutes in the mounting position.",
             "Dry the outside, open, and check every paper."],
         parts=["hose or watering can", "paper towels"],
         check=["All papers dry.", "If not: find the joint, cut the bead, reseal, repeat."]),
    dict(n=14, slug="compass_heading", title="Field: record the heading",
         cam=(0, -22, 0, 0, 0, 430),
         labels=[((-25, -27, 5), "long flat of the base\n= CH1 axis", "L"),
                 ((20, -52, 5), "compass edge against the flat", "R"),
                 ((0, 31, 0), "box back", "L"),
                 ((-62, -55, 0), "lid (front)", "L")],
         arrows=[((0, 0, 30), (62, 0, 30))],
         north=True,
         do=["Mount the box. Check the level on the cap.",
             "Hold the straight edge of a compass against a long flat of the base.",
             "Read the bearing along the flat in the direction of 'CH1 >' and write it down.",
             "The box back face is parallel to the same axis and can be used for a longer edge."],
         parts=["baseplate compass"],
         check=["Keep the compass away from the battery, the pole and tools.",
                "Bearing and tilt are recorded with the deployment."]),
]


def step_sheet(st, total):
    n = st["n"]
    raw = render(f"step_{n:02d}.png", {"part": "step", "step_n": n}, st["cam"])
    s = Image.new("RGB", (W, H), BG)
    s.paste(flat(raw, (AREA[2] - AREA[0], AREA[3] - AREA[1])), (AREA[0], AREA[1]))
    d = ImageDraw.Draw(s)
    header(d, f"STEP {n:02d} / {total:02d}", st["title"], "A + B", foot=f"STEP {n:02d}")
    f = projector(st["cam"])
    for a, b in st.get("arrows", []):
        arrow(d, f(*a), f(*b))
    for a, b in st.get("spray", []):
        arrow(d, f(*a), f(*b), col=BLUE, width=10)
    if st.get("north"):
        c = f(0, -49, 6)
        ang = math.radians(62)
        tip = f(-46 * math.sin(ang), -49 + 46 * math.cos(ang), 6)
        arrow(d, c, tip, col=(200, 40, 40), width=5)
        d.text((tip[0] - 34, tip[1] - 34), "N", font=font(24, True), fill=(200, 40, 40))
        e = f(62, 0, 30)
        d.text((e[0] + 70, e[1] - 12), "+X = CH1", font=font(20, True), fill=ACC)
    avoid = None
    ins = st.get("inset")
    if ins:
        iw, ih = 330, 250
        if "raw" in ins:
            im = flat(os.path.join(RAW, ins["raw"]))
        else:
            im = flat(render(ins["name"], ins["defs"], ins.get("cam"), size=(800, 600)))
        im = fit(crop_content(im), iw - 16, ih - 16)
        x0, y0 = AREA[0] + 12, AREA[3] - ih - 12
        d.rectangle([x0, y0, x0 + iw, y0 + ih], fill=BG, outline=RULE, width=2)
        s.paste(im, (x0 + (iw - im.width) // 2, y0 + (ih - im.height) // 2))
        cy = y0 - 8 - 22 * (ins["caption"].count("\n") + 1)
        d.multiline_text((x0, cy), ins["caption"], font=font(16, True), fill=MUTED, spacing=4)
        avoid = {"L": (cy - 8, AREA[3])}
    place_labels(d, [(f(*a), t, sd) for a, t, sd in st["labels"]], AREA, font(17, True), avoid)
    d.line([(1160, 196), (1160, H - 110)], fill=RULE, width=2)
    column(d, 1184, 205, [("DO", st["do"], True), ("PARTS", st["parts"], False), ("CHECK BEFORE MOVING ON", st["check"], False)], width=38)
    out = os.path.join(OUT, f"step_{n:02d}_{st['slug']}.png")
    s.save(out)
    return out


# ====================================================================== parts maps
PRINTED = [  # (number, part, file, qty, orientation, material, note)
    (1, "tower", "stl/tower_{v}.stl", "1", "upside down: neck rim on the bed", "ASA", "stem + pins on top"),
    (2, "cap", "stl/cap.stl", "1", "roof on the bed", "ASA", ""),
    (3, "cassette", "stl/cassette.stl", "8", "outer face on the bed", "ASA", "smooth plate for the vent"),
    (4, "nut", "stl/nut.stl", "1", "wall-side face on the bed", "ASA", ""),
    (5, "lock_clip", "stl/lock_clip.stl", "1", "flat", "ASA", ""),
    (6, "potting_dam", "stl/potting_dam.stl", "1", "flat", "ASA", ""),
    (7, "drill_template", "stl/drill_template.stl", "1 (tool)", "flat face on the bed, pads up", "any", "reusable"),
    (8, "board_tray", "stl/board_tray.stl", "1", "flat, posts up", "ASA", ""),
    (9, "power_gland", "stl/power_gland.stl", "1", "flange on the bed", "ASA", ""),
    (10, "power_nut", "stl/power_nut.stl", "1", "flat", "ASA", ""),
    (11, "cassette_nomembrane", "stl/cassette_nomembrane.stl", "8 (alt.)", "outer face on the bed", "ASA", "only if no vents are used"),
]
ITEMS = [  # (item scene, name, qty, note)
    ("micboard", "IM73D122 mic board", "x 8", "owned (A21 order, PDM-mic)"),
    ("boards", "main board + Spresense, PWR12", "x 1 + 1", "owned (A21 order)"),
    ("box", "Takachi BCAP151509G", "x 1", "owned; its 2 x M4 x 8 screws hold the tray"),
    ("vent", "GAW334 vent (AudioMoth spare)", "x 8 + spares", "not needed with cassette_nomembrane"),
    ("screws", "M2 pan screws", "M2 x 10: 16\nM2 x 6: 6\nM2 x 4: 16", "cassettes / boards / mic boards"),
    ("cable", "JST GH 6-pin cable", "x 8", "A: 300 mm   B: 350 mm"),
    ("silicone", "neutral-cure silicone sealant", "1 tube", "every seal"),
    ("foam", "open-cell foam, about 12 mm", "1 strip", "A: 67 x 330   B: 109 x 330 mm"),
]


def parts_sheet(v):
    hh = 2400
    s = Image.new("RGB", (W, hh), BG)
    d = ImageDraw.Draw(s)
    header(d, "PARTS MAP", "Every part, where it goes, how to print it", "A  /  PLANAR RING" if v == "A" else "B  /  4-LEVEL 3D", h=hh, foot=f"PARTS {v}")
    # --- exploded overview with numbered balloons
    cam = (15, -15, 62, 72, 35, 860) if v == 'A' else (15, -15, 84, 72, 35, 960)
    area = (300, 180, 1300, 930)
    raw = render(f"parts_explode_{v}.png", {"part": "item", "item": "explode", "variant": v}, cam)
    s.paste(flat(raw, (area[2] - area[0], area[3] - area[1])), (area[0], area[1]))
    f = projector(cam, area)
    zc = Z[v]["cap1"]
    anchors = [
        (1, (-32, 30, 60), "L"), (2, (30, -30, zc + 44), "R"), (3, (61, -61, 103), "R"),
        (4, (-15, -15, -70), "L"), (5, (20, -8, -93), "R"), (6, (-6, -6, -100), "L"),
    ]
    names = {n: fl.format(v=v) for n, _, fl, *_ in PRINTED}
    qty = {n: q for n, _, _, q, *_ in PRINTED}
    labels = [(f(*a), f"{n:02d}  {names[n]}   x {qty[n]}", sd) for n, a, sd in anchors]
    labels.append((f(-60, 10, -33), "top wall of the box", "L"))
    place_labels(d, labels, (70, area[1], W - 70, area[3]), font(18, True))
    d.text((70, area[3] - 30), "Not in this view: 07 drill_template, 08 board_tray, 09 power_gland, 10 power_nut, foam band (see the grid and the steps).",
           font=font(16), fill=MUTED)
    # --- grid of printed parts
    y0 = 960
    d.text((64, y0), "PRINTED PARTS", font=font(21, True), fill=ACC)
    cw, ch, cols = 364, 262, 4
    for i, (n, part, fl, q, orient, mat, note) in enumerate(PRINTED):
        cx, cy = 64 + (i % cols) * (cw + 5), y0 + 36 + (i // cols) * (ch + 5)
        d.rectangle([cx, cy, cx + cw, cy + ch], outline=RULE, width=2)
        defs = {"part": part}
        if part == "tower":
            defs["variant"] = v
        im = fit(crop_content(flat(render(f"thumb_{part}{'_' + v if part == 'tower' else ''}.png", defs, None, size=(800, 600)))), 150, 150)
        s.paste(im, (cx + 10 + (150 - im.width) // 2, cy + 12 + (150 - im.height) // 2))
        d.text((cx + 174, cy + 14), f"{n:02d}", font=font(26, True), fill=ACC)
        d.text((cx + 174, cy + 50), f"x {q}", font=font(20, True), fill=INK)
        d.text((cx + 174, cy + 82), mat, font=font(17), fill=MUTED)
        d.text((cx + 12, cy + 170), fl.format(v=v), font=font(18, True), fill=INK)
        d.text((cx + 12, cy + 197), "print: " + orient, font=font(15), fill=MUTED)
        if note:
            d.text((cx + 12, cy + 220), note, font=font(15), fill=MUTED)
    # last cell: A / B difference
    cx, cy = 64 + 3 * (cw + 5), y0 + 36 + 2 * (ch + 5)
    d.rectangle([cx, cy, cx + cw, cy + ch], outline=ACC, width=2)
    d.text((cx + 12, cy + 14), "A / B DIFFERENCE", font=font(18, True), fill=ACC)
    d.multiline_text((cx + 12, cy + 46),
                     "Only part 01 differs:\n  A  stl/tower_A.stl   163.5 mm tall\n  B  stl/tower_B.stl   205.5 mm tall\n"
                     "B has the bays at four heights.\nAll other parts are identical.\nB needs longer cables and a\ntaller foam strip.",
                     font=font(16), fill=INK, spacing=6)
    # --- purchased / owned
    y1 = y0 + 36 + 3 * (ch + 5) + 20
    d.text((64, y1), "BOUGHT OR OWNED", font=font(21, True), fill=ACC)
    ch2 = 196
    for i, (key, name, q, note) in enumerate(ITEMS):
        cx, cy = 64 + (i % cols) * (cw + 5), y1 + 36 + (i // cols) * (ch2 + 5)
        d.rectangle([cx, cy, cx + cw, cy + ch2], outline=RULE, width=2)
        im = fit(crop_content(flat(render(f"item_{key}.png", {"part": "item", "item": key}, None, size=(800, 600)))), 120, 100)
        s.paste(im, (cx + 10 + (120 - im.width) // 2, cy + 10 + (100 - im.height) // 2))
        d.multiline_text((cx + 142, cy + 14), q, font=font(18, True), fill=INK, spacing=4)
        d.text((cx + 12, cy + 120), name, font=font(17, True), fill=INK)
        d.multiline_text((cx + 12, cy + 146), "\n".join(textwrap.wrap(note, 42)), font=font(15), fill=MUTED, spacing=3)
    d.multiline_text((64, y1 + 36 + 2 * (ch2 + 5) + 10),
           "Also: cable ties, drills (3 / 6.0 / 16.5 mm, step drill 32 mm), optional dia 15 bull's-eye level.\n"
           "The foam rings (OD 5.5 / ID 2.5) of the earlier design are not used: the dam ring + silicone replace them.",
           font=font(16), fill=MUTED, spacing=5)
    out = os.path.join(OUT, f"parts_{v}.png")
    s.save(out)
    return out


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    os.makedirs(RAW, exist_ok=True)
    if what in ("parts", "all"):
        for v in ("A", "B"):
            print(parts_sheet(v))
    if what in ("steps", "all"):
        for st in STEPS:
            print(step_sheet(st, len(STEPS)))


if __name__ == "__main__":
    main()
