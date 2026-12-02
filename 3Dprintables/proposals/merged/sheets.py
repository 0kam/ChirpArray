#!/usr/bin/env python3
"""Composes the annotated presentation sheets (img/*.png) from the raw OpenSCAD renders (img/raw/*.png)."""
import math
import os
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
RAW = os.path.join(HERE, "img", "raw")
OUT = os.path.join(HERE, "img")
BG = (244, 243, 238)
INK = (30, 52, 58)
MUTED = (92, 110, 112)
ACC = (166, 88, 40)
RULE = (176, 188, 184)
W, H = 1600, 1200

C_PRINT = (214, 214, 206)
C_CAS = (219, 143, 56)
C_FOAM = (41, 43, 48)
C_NUT = (107, 140, 173)
C_CLIP = (204, 64, 51)
C_SEAL = (237, 92, 107)
C_TRAY = (242, 204, 89)
C_DARK = (60, 62, 66)
C_PCB = (26, 115, 56)
C_TPL = (51, 140, 153)
C_BOX = (176, 178, 176)
C_LEVEL = (77, 191, 77)


def font(size, bold=False):
    try:
        return ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", size, index=1 if bold else 0)
    except OSError:
        return ImageFont.load_default()


def load_raw(name):
    """Returns the render with its background replaced by the sheet colour, cropped to content, plus the crop box."""
    im = Image.open(os.path.join(RAW, name)).convert("RGB")
    px = im.load()
    bg0 = (248, 248, 248)   # background of the OpenSCAD 'Tomorrow' colour scheme
    mask = Image.new("L", im.size, 0)
    mp = mask.load()
    for y in range(im.height):
        for x in range(im.width):
            p = px[x, y]
            if abs(p[0] - bg0[0]) + abs(p[1] - bg0[1]) + abs(p[2] - bg0[2]) > 6:
                mp[x, y] = 255
    box = mask.getbbox() or (0, 0, im.width, im.height)
    flat = Image.new("RGB", im.size, BG)
    flat.paste(im, (0, 0), mask)
    return flat.crop(box), box


def place(sheet, name, area):
    """Pastes a raw render into area=(x0,y0,x1,y1); returns a function mapping raw px -> sheet px."""
    im, box = load_raw(name)
    aw, ah = area[2] - area[0], area[3] - area[1]
    k = min(aw / im.width, ah / im.height)
    im = im.resize((max(1, int(im.width * k)), max(1, int(im.height * k))), Image.LANCZOS)
    ox = area[0] + (aw - im.width) // 2
    oy = area[1] + (ah - im.height) // 2
    sheet.paste(im, (ox, oy))
    return lambda x, y: (ox + (x - box[0]) * k, oy + (y - box[1]) * k)


def frame(title, tag, foot):
    s = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(s)
    d.text((64, 42), "CHIRPARRAY  /  MERGED MIC TOWER", font=font(21, True), fill=MUTED)
    d.text((62, 76), title, font=font(46, True), fill=INK)
    d.text((W - 64, 78), tag, font=font(27, True), fill=ACC, anchor="ra")
    d.line([(64, 154), (W - 64, 154)], fill=RULE, width=2)
    d.line([(64, H - 82), (W - 64, H - 82)], fill=RULE, width=2)
    d.text((64, H - 56), "FABLE x ASTRA  /  CHIRPARRAY", font=font(19, True), fill=MUTED)
    d.text((W // 2, H - 56), "BCAP151509G   -   8 x IM73D122 PDM   -   r = 40 mm", font=font(19), fill=MUTED, anchor="ma")
    d.text((W - 64, H - 56), foot, font=font(19, True), fill=MUTED, anchor="ra")
    return s, d


def legend(d, items, x=1146, y=215, numbered=False, note=None, gap=20):
    d.line([(1112, 196), (1112, H - 136)], fill=RULE, width=2)
    for i, (col, head, sub) in enumerate(items):
        if numbered:
            d.text((x, y + 1), f"{i + 1:02d}", font=font(21, True), fill=ACC)
            tx = x + 50
        else:
            d.rectangle([x, y + 4, x + 17, y + 21], fill=col)
            tx = x + 34
        d.text((tx, y), head, font=font(22, True), fill=INK)
        yy = y + 32
        for line in sub.split("\n"):
            d.text((tx, yy), line, font=font(18), fill=MUTED)
            yy += 24
        y = yy + gap
    if note:
        d.multiline_text((x, H - 190), note, font=font(17), fill=MUTED, spacing=5)


def marker(d, p, n):
    r = 15
    d.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=ACC, outline=BG, width=2)
    d.text(p, str(n), font=font(18, True), fill=(255, 255, 255), anchor="mm")


def simple(raw, out, title, tag, foot, items, note=None, numbered=False):
    s, d = frame(title, tag, foot)
    place(s, raw, (70, 180, 1090, H - 100))
    legend(d, items, numbered=numbered, note=note)
    s.save(os.path.join(OUT, out))


def cassette_section(v, zm):
    """Orthographic section through CH1; camera at (33, 0, zm - 1), distance 150."""
    s, d = frame("Cassette / port section", TAG[v], f"{v}  /  CASSETTE")
    tf = place(s, f"{v}_cassette_section.png", (70, 180, 1090, H - 100))
    k = 1200 / (150 * 2 * math.tan(math.radians(11.25)))

    def m(x, dz):
        return tf(800 + (x - 33) * k, 600 - (dz + 1) * k)

    calls = [
        ((40.4, 3.4), "ePTFE acoustic vent", "AudioMoth GAW334 spare, on the flat face"),
        ((38.2, -0.2), "Port", "dia 2.5 x 3.6 mm, straight"),
        ((38.2, -8.0), "Cassette plate (keyed)", "3.6 mm, shield outline = one way up"),
        ((36.5, 16.0), "Silicone bead", "1.6 x 0.8 groove + 0.6 mm gap, peelable"),
        ((36.1, -2.6), "Dam ring", "keeps sealant out of the port"),
        ((35.1, 5.0), "IM73D122 board", "18 x 18, 2 x M2 x 4, bottom port"),
        ((32.3, 8.7), "JST GH 6-pin", "cable to JD1..8, unplugs outside"),
        ((34.5, 20.0), "M2 x 10 screw", "2 per cassette, tapped into the print"),
        ((34.0, -27.0), "Head wall + rib", "7.0 mm wall, 4.5 mm rib behind the screws"),
        ((47.0, -14.0), "Windscreen foam", "open-cell, about 12 mm"),
    ]
    for i, (pt, head_, sub) in enumerate(calls):
        marker(d, m(*pt), i + 1)
    legend(d, [(None, h, sb) for _, h, sb in calls], numbered=True, y=205, gap=10,
           note="Radial cut through CH1.\nSound enters from the right.")
    s.save(os.path.join(OUT, f"{v}_cassette_section.png"))


def panels(out, title, tag, foot, items, cols, ph):
    rows = (len(items) + cols - 1) // cols
    pw = (W - 128 - (cols - 1) * 24) // cols
    hh = 180 + rows * (ph + 24) + 90
    s = Image.new("RGB", (W, hh), BG)
    d = ImageDraw.Draw(s)
    d.text((64, 42), "CHIRPARRAY  /  MERGED MIC TOWER", font=font(21, True), fill=MUTED)
    d.text((62, 76), title, font=font(46, True), fill=INK)
    d.text((W - 64, 78), tag, font=font(27, True), fill=ACC, anchor="ra")
    d.line([(64, 154), (W - 64, 154)], fill=RULE, width=2)
    tfs = []
    for i, (raw, head_, sub) in enumerate(items):
        cx = 64 + (i % cols) * (pw + 24)
        cy = 180 + (i // cols) * (ph + 24)
        d.rectangle([cx, cy, cx + pw, cy + ph], outline=RULE, width=2)
        tfs.append(place(s, raw, (cx + 16, cy + 14, cx + pw - 16, cy + ph - 118)))
        d.text((cx + 18, cy + ph - 104), head_, font=font(21, True), fill=INK)
        d.multiline_text((cx + 18, cy + ph - 72), sub, font=font(15), fill=MUTED, spacing=4)
    d.line([(64, hh - 82), (W - 64, hh - 82)], fill=RULE, width=2)
    d.text((64, hh - 56), "FABLE x ASTRA  /  CHIRPARRAY", font=font(19, True), fill=MUTED)
    d.text((W - 64, hh - 56), foot, font=font(19, True), fill=MUTED, anchor="ra")
    return s, d, tfs


def label(d, a, off, text):
    b = (a[0] + off[0], a[1] + off[1])
    d.line([a, b], fill=INK, width=2)
    d.ellipse([a[0] - 4, a[1] - 4, a[0] + 4, a[1] + 4], fill=INK)
    d.text((b[0] + (6 if off[0] > 0 else -6), b[1]), text, font=font(15, True), fill=INK, anchor="lm" if off[0] > 0 else "rm")


def alignment():
    items = [
        ("align_template.png", "1  Box -> holes: drill template",
         "Two pads on the BACK face (110 mm apart) set the\nangle, one pad on the latch side sets X.\nThree 3 mm pilots: stem centre + two pins."),
        ("align_base.png", "2  Wall -> tower: two tapered pins",
         "Printed pins at (-34, +8) and (+34, +8), 68 mm apart,\nboth on the +Y side: no 180 deg flip. Taper 5.6 -> 6.2\nin a 6.0 hole = zero play. The nut only clamps."),
        ("mount_detail.png", "3  Nut + lock clip (cut open)",
         "Printed Rd 30 x 5 stem and nut. The clip tongue\npasses a crown slot into a stem groove (15 deg\nsteps). Sealant in the seat grooves and the bore."),
        ("align_cassette.png", "4  Head -> cassette -> mic board",
         "Shield-shaped bay: one way up, 0.10 mm side fit.\nThe board is fixed by its two M2 holes.\nBay number = channel number."),
        ("align_top.png", "5  Heading and tilt",
         "Long base flats are parallel to the CH1 axis\n(+X = latch side) and to the 150 mm box edges.\nBull's-eye level seat on top of the cap."),
        ("align_tray.png", "6  Board tray in the box",
         "Screwed to the box's own M4 insert nuts.\nThree key pins (red) hit the tower nut (blue)\nin any wrong orientation."),
    ]
    s, d, tfs = panels("alignment.png", "Self-indexing alignment: every key", "NO HAND-SET ANGLE", "ALIGNMENT", items, 3, 560)
    # axes on the plan view: orthographic camera at (0, -14, 0), distance 520
    k = 1200 / (520 * 2 * math.tan(math.radians(11.25)))
    tf = tfs[4]

    def m(x, y):
        return tf(800 + x * k, 600 - (y + 14) * k)

    o = m(0, 0)
    for p, lab, an in ((m(66, 0), "+X  CH1", "lb"), (m(0, 38), "+Y back", "lb")):
        d.line([o, p], fill=ACC, width=4)
        d.ellipse([p[0] - 5, p[1] - 5, p[0] + 5, p[1] + 5], fill=ACC)
        d.text((p[0] + 8, p[1] - 4), lab, font=font(15, True), fill=ACC, anchor=an)
    label(d, m(-20, -27), (-40, 52), "flat = compass edge")
    label(d, m(-34, 8), (-46, -40), "pin")
    label(d, m(0, -50), (60, 26), "lid (front)")
    s.save(os.path.join(OUT, "alignment.png"))


def tray_sheet():
    items = [
        ("tray_installed.png", "Installed (lid open, seen from the front)",
         "Carrier: service edge (USB, microSD) to the latch side, JD1..8 next to the harness comb.\nPWR12 on two posts above the carrier corner. 12 V enters through the bottom wall."),
        ("tray_exploded.png", "Exploded",
         "Tray -> box floor: the two M4 x 8 screws supplied with the box.\nBoards -> tray: M2 x 6 into printed pilots. Printed feed-through + nut for the 12 V cable."),
    ]
    s, d, tfs = panels("board_tray.png", "Board tray and 12 V entry", "INSIDE THE BOX", "TRAY", items, 2, 760)
    s.save(os.path.join(OUT, "board_tray.png"))


TAG = {"A": "A  /  PLANAR RING", "B": "B  /  4-LEVEL 3D"}


def main():
    for v, heights, total, zm in (("A", "all ports 103 mm above the box", "150 mm above the box incl. cap", 103),
                                  ("B", "ports 103 / 117 / 131 / 145 mm above the box", "192 mm above the box incl. cap", 145)):
        tag = TAG[v]
        body = [
            (C_PRINT, "Tower (one print)", "threaded stem + base + octagonal head\n" + total),
            (C_CAS, "8 identical mic cassettes", "replaceable from outside\n" + heights),
            (C_FOAM, "Windscreen foam band", "between rain cap and drip collar"),
            (C_PRINT, "Screw-on rain cap", "12 mm overhang, drip groove, level seat"),
            (C_BOX, "Takachi BCAP151509G, standing", "tower on the fixed top wall of the body\nlid opens sideways, cables do not move"),
        ]
        simple(f"{v}_assembled.png", f"{v}_assembled.png", "Assembled on the box", tag, f"{v}  /  ASSEMBLED", body)
        simple(f"{v}_assembled_nofoam.png", f"{v}_assembled_nofoam.png", "Head without windscreen", tag, f"{v}  /  NO FOAM",
               body[:2] + [(C_PRINT, "Base", "long flats parallel to CH1 and to the box edges")] + body[3:])
        simple(f"{v}_exploded.png", f"{v}_exploded.png", "Exploded assembly", tag, f"{v}  /  EXPLODED", [
            (None, "Rain cap", "screw-on, silicone bead cured in its groove"),
            (None, "Tower with 8 keyed bays", "printed upside down, stem and pins on top"),
            (None, "8 cassettes", "M2 x 10, plate, bead, IM73 board, vent"),
            (None, "Windscreen foam band", "shown beside the head"),
            (None, "Top wall of the box", "one 32 mm hole + two 6 mm pin holes"),
            (None, "Printed nut", "Rd 30 x 5, hand tight"),
            (None, "Lock clip", "tongue into a stem groove"),
        ], numbered=True, note="Parts listed top to bottom.\nOnly the top wall of the box is shown.")
        simple(f"{v}_section.png", f"{v}_section.png", "Section through CH1 and CH6", tag, f"{v}  /  SECTION", [
            (C_PRINT, "Dry cable path", "head cavity -> bore -> stem -> box"),
            (C_SEAL, "Silicone sealant", "seat grooves, bore potting, cassette beads"),
            (C_NUT, "Printed nut + 12 V feed-through", "no purchased gland"),
            (C_TRAY, "Board tray", "carrier + PWR12, keyed to the box"),
            (C_CAS, "Cassettes", "CH1 cut on its centre line"),
        ])
        simple(f"{v}_section_head.png", f"{v}_section_head.png", "Head section", tag, f"{v}  /  HEAD", [
            (C_PRINT, "Octagonal head", "7.0 mm wall, ribs behind every bay"),
            (C_CAS, "Cassette", "plate 3.6 mm, port dia 2.5 x 3.6 mm"),
            (C_PCB, "IM73D122 board", "GH cable leaves towards the bore"),
            (C_SEAL, "Silicone", "bead around every window"),
            (C_PRINT, "Rain cap", "round thread, pitch 4 mm"),
        ])
        cassette_section(v, zm)
    alignment()
    tray_sheet()


if __name__ == "__main__":
    main()
