#!/usr/bin/env python3
"""Numbers quoted in DESIGN.md: mic coordinates, spatial aliasing for several radii, GH cable lengths, error budget.

Free-field model (no scattering by the head). Usage: python3 array_analysis.py
"""
import itertools
import math
import numpy as np

C = 343.0                                                    # m/s at 20 degC
Z_B = np.array([21, -7, 7, -21, 21, -7, 7, -21]) * 1e-3     # z_pat in chirptower.scad
BANDS = [2000, 3000, 4000, 5000, 6000, 7000, 8000, 10000, 12000]


def array(r, z=None):
    az = np.deg2rad(45.0 * np.arange(8))
    return np.c_[r * np.cos(az), r * np.sin(az), np.zeros(8) if z is None else z]


def directions(planar):
    if planar:
        az = np.deg2rad(np.arange(0, 360, 2.0))
        return np.c_[np.cos(az), np.sin(az), np.zeros_like(az)]
    out = []
    for el in np.arange(-90, 91, 6.0):
        n = max(1, int(round(60 * np.cos(np.deg2rad(el)))))
        for a in np.arange(n) * 360.0 / n:
            out.append([np.cos(np.deg2rad(el)) * np.cos(np.deg2rad(a)),
                        np.cos(np.deg2rad(el)) * np.sin(np.deg2rad(a)), np.sin(np.deg2rad(el))])
    return np.array(out)


def sidelobe_table(p, planar, sep_deg=60.0):
    """Worst steering-vector correlation |a(u1)^H a(u2)| / N between directions more than sep_deg apart,
    per band (max over f +-10 %). 1.00 = true grating lobe; high values at low f = main lobe still wide."""
    u = directions(planar)
    far = (u @ u.T) < np.cos(np.deg2rad(sep_deg))
    tau = p @ u.T / C
    out = []
    for f in BANDS:
        m = 0.0
        for ff in np.linspace(0.9 * f, 1.1 * f, 5):
            a = np.exp(2j * np.pi * ff * tau)
            m = max(m, (np.abs(a.conj().T @ a) / len(p))[far].max())
        out.append(m)
    return out


def spacing(p):
    d = [np.linalg.norm(p[i] - p[j]) for i, j in itertools.combinations(range(len(p)), 2)]
    return min(d), max(d)


def aliasing():
    print("== spatial aliasing, f = c / (2 d) ==")
    print(f"{'array':34s} {'d_min':>7s} {'f(d_min)':>9s} {'d_max':>7s} {'f(d_max)':>9s} {'UCA N c/(4 pi R)':>17s}")
    cur = np.c_[0.04 * np.cos(np.deg2rad(90 * np.arange(4))), 0.04 * np.sin(np.deg2rad(90 * np.arange(4))), np.zeros(4)]
    rows = [("current 4ch, r = 40 mm", cur, 4 * C / (4 * np.pi * 0.04))]
    for r in (0.030, 0.036, 0.040, 0.046):
        rows.append((f"A  r = {r*1e3:.0f} mm", array(r), 8 * C / (4 * np.pi * r)))
        rows.append((f"B  r = {r*1e3:.0f} mm, z = +-7 / +-21", array(r, Z_B), None))
    for name, p, uca in rows:
        lo, hi = spacing(p)
        print(f"{name:34s} {lo*1e3:6.1f}  {C/(2*lo):8.0f}  {hi*1e3:6.1f}  {C/(2*hi):8.0f}  " + (f"{uca:15.0f}" if uca else "              -"))
    print("\n== worst correlation between directions > 60 deg apart ==")
    print(f"{'array':34s} " + " ".join(f"{f/1000:5.0f}k" for f in BANDS))
    print(f"{'current 4ch (azimuth)':34s} " + " ".join(f"{x:6.2f}" for x in sidelobe_table(cur, True)))
    for r in (0.030, 0.036, 0.040, 0.046):
        print(f"{'A r=%.0f (azimuth)' % (r*1e3):34s} " + " ".join(f"{x:6.2f}" for x in sidelobe_table(array(r), True)))
        print(f"{'B r=%.0f (full sphere)' % (r*1e3):34s} " + " ".join(f"{x:6.2f}" for x in sidelobe_table(array(r, Z_B), False)))


def coordinates():
    print("\n== mic coordinates [m], r = 40 mm; origin = array centroid on the tower axis, +x = CH1 (latch side), +y = box back, +z up ==")
    for name, p in (("A", array(0.040)), ("B", array(0.040, Z_B))):
        print(name)
        for i, q in enumerate(p, 1):
            print(f"  CH{i}: [{q[0]:+.5f}, {q[1]:+.5f}, {q[2]:+.5f}]")


def cables():
    """GH cable length per channel: mic connector -> tower axis -> down the bore -> stem end -> JDn, plus slack."""
    print("\n== GH cable length estimate [mm] (r = 40 mm) ==")
    stem_end = np.array([0.0, 63.0 - 16.0, 28.0])                       # tray frame: X, Y, height above the floor
    jd = {1: (40, 71), 2: (53, 71), 3: (66, 71), 4: (79, 71), 5: (40, 62), 6: (53, 62), 7: (66, 62), 8: (79, 62)}
    radial, route, slack = 25.0, 1.2, 40.0                               # connector to axis, routing factor in the box, pull-out slack
    for name, z_array, zp in (("A", 103, np.zeros(8)), ("B", 124, Z_B * 1e3)):
        out = []
        for ch in range(1, 9):
            x, y = jd[ch]
            p = np.array([37.0 - y, -55.0 + x, 16.0])
            down = z_array + zp[ch - 1] + 8.68 + 3.0 + 16.0             # connector height -> stem end
            out.append(radial + down + route * np.linalg.norm(p - stem_end) + slack)
        print(f"  {name}: " + " ".join(f"CH{i+1} {v:4.0f}" for i, v in enumerate(out)) + f"   max {max(out):.0f}")


def budget():
    print("\n== azimuth error budget [deg] ==")
    for r in (36, 40, 46):
        items = [
            ("box back face -> template (0.2 mm / 110 mm)", 0.2 / 110),
            ("template pilots + drill wander (0.3 mm / 68 mm)", 0.3 / 68),
            ("tapered pins in the holes (0.06 mm / 68 mm)", 0.06 / 68),
            ("pin position on the tower (0.1 mm / 68 mm)", 0.1 / 68),
            (f"head faces vs pins, one print (0.1 mm / {r} mm)", 0.1 / r),
            (f"cassette in its bay (0.10 mm / {r} mm)", 0.10 / r),
        ]
        deg = [math.degrees(v) for _, v in items]
        print(f"  r = {r} mm")
        for (n, _), dg in zip(items, deg):
            print(f"    {n:52s} {dg:.3f}")
        print(f"    array heading (first five): worst {sum(deg[:5]):.2f}, RSS {math.sqrt(sum(x*x for x in deg[:5])):.2f}")
        print(f"    single port (all six):      worst {sum(deg):.2f}, RSS {math.sqrt(sum(x*x for x in deg)):.2f}")


if __name__ == "__main__":
    aliasing()
    coordinates()
    cables()
    budget()
