#!/usr/bin/env python3
"""Adds dimension labels to the orthographic mic-pocket section rendered by build.sh.
The camera looks along +y at (x = 27, z = z_mic) with distance 70 -> 1200 px = 70 * 2 * tan(11.25 deg) mm."""
import math
import sys
from PIL import Image, ImageDraw, ImageFont

PX = 1200 / (70 * 2 * math.tan(math.radians(11.25)))   # px per mm
X0 = 27.0                                               # model x at image centre


def px(x, dz):
    return (800 + (x - X0) * PX, 600 - dz * PX)


def main(path):
    im = Image.open(path).convert("RGB")
    d = ImageDraw.Draw(im)
    try:
        font = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 30)
    except OSError:
        font = ImageFont.load_default()
    labels = [  # (target x [mm], target dz [mm], text x px, text y px, text)
        (30.0, 0.9, 1010, 330, "ePTFE acoustic vent, flush\nin a 6.6 x 0.4 mm recess"),
        (28.8, -0.6, 1010, 760, "printed port: dia 2.5 x 1.6 mm"),
        (28.7, 6.5, 870, 150, "head wall 2.6 mm (PETG / ASA)"),
        (26.6, -6.0, 60, 1030, "bottom-port PDM MEMS breakout\nin a 0.6 mm locating pocket"),
        (25.2, 5.5, 60, 70, "closed-cell foam pad"),
        (14.0, -1.0, 60, 420, "core (retainer +\ndesiccant well)"),
        (37.0, -8.5, 1130, 1030, "windscreen foam band"),
    ]
    for x, dz, tx, ty, text in labels:
        a = px(x, dz)
        d.multiline_text((tx, ty), text, fill=(200, 30, 30), font=font, stroke_width=4, stroke_fill=(255, 255, 255))
        bb = d.multiline_textbbox((tx, ty), text, font=font)
        b = ((bb[0] + bb[2]) / 2, bb[3] + 6 if ty < 600 else bb[1] - 6)
        d.line([b, a], fill=(200, 30, 30), width=3)
        d.ellipse([a[0] - 6, a[1] - 6, a[0] + 6, a[1] + 6], fill=(200, 30, 30))
    im.save(path)


if __name__ == "__main__":
    main(sys.argv[1])
