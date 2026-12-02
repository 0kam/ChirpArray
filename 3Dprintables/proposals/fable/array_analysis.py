#!/usr/bin/env python3
"""Mic coordinates and spatial-aliasing numbers for the ChirpArray tower proposals.

Free-field (no body scattering) model. Prints:
  * mic coordinates [m], origin = array centroid on the tower axis, +x = mic 1, +z = up
  * pair spacings and half-wavelength limits f = c / (2 d)
  * worst steering-vector correlation |a(u1)^H a(u2)|/N between directions more than 60 deg
    apart, per frequency band: 1.0 means a true grating lobe that fools MUSIC / SRP-PHAT.
Usage: python3 array_analysis.py
"""
import itertools
import numpy as np

C = 343.0          # m/s at 20 degC
R = 0.030          # port radius [m]           (r_mic in chirptower_lib.scad)


def variant_a():
    az = np.deg2rad(45.0 * np.arange(8))
    return np.c_[R * np.cos(az), R * np.sin(az), np.zeros(8)]


Z_B = np.array([21, -7, 7, -21, 21, -7, 7, -21]) * 1e-3   # z_pat in chirptower_lib.scad


def variant_b(z=Z_B):
    az = np.deg2rad(45.0 * np.arange(8))
    return np.c_[R * np.cos(az), R * np.sin(az), z]


def two_ring_antiprism(dz=0.036):
    """Rejected alternative: two plain rings of 4, rotated by 45 deg."""
    return variant_b(np.where(np.arange(8) % 2 == 0, dz / 2, -dz / 2))


def current_4ch():
    az = np.deg2rad(90.0 * np.arange(4))
    return np.c_[0.04 * np.cos(az), 0.04 * np.sin(az), np.zeros(4)]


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


BANDS = [2000, 3000, 4000, 5000, 6000, 7000, 8000, 10000, 12000]


def sidelobe_table(p, planar, sep_deg=60.0):
    """Worst steering-vector correlation |a(u1)^H a(u2)| / N between two directions more than
    sep_deg apart, per band (max over f +-10 %). 1.00 = perfect grating lobe (true ambiguity),
    values near 1 at low frequency only mean that the main lobe is still wider than sep_deg."""
    u = directions(planar)
    far = (u @ u.T) < np.cos(np.deg2rad(sep_deg))
    tau = p @ u.T / C                                   # (mic, dir)
    out = []
    for f in BANDS:
        m = 0.0
        for ff in np.linspace(0.9 * f, 1.1 * f, 5):
            a = np.exp(2j * np.pi * ff * tau)
            m = max(m, (np.abs(a.conj().T @ a) / len(p))[far].max())
        out.append(m)
    return out


def report(name, p, planar):
    print(f"\n=== {name} ===")
    for i, q in enumerate(p, 1):
        print(f"  mic{i}: [{q[0]:+.4f}, {q[1]:+.4f}, {q[2]:+.4f}]")
    d = sorted(np.linalg.norm(p[i] - p[j]) for i, j in itertools.combinations(range(len(p)), 2))
    uniq = sorted(set(np.round(d, 5)))
    print("  pair spacings [mm] -> c/(2d) [Hz]:")
    for x in uniq:
        print(f"    {x*1e3:6.2f} mm x{int(np.sum(np.isclose(d, x, atol=1e-5))):2d} -> {C/(2*x):7.0f} Hz")
    if planar:
        print(f"  UCA mode criterion  N*c/(4*pi*R) = {len(p)*C/(4*np.pi*np.linalg.norm(p[0,:2])):.0f} Hz")
    print("  worst correlation between directions > 60 deg apart ("
          + ("azimuth only" if planar else "full sphere") + "):")
    print("    f [kHz] " + " ".join(f"{f/1000:5.0f}" for f in BANDS))
    print("    corr    " + " ".join(f"{x:5.2f}" for x in sidelobe_table(p, planar)))
    if not planar:
        print("    corr (horizontal plane only) " + " ".join(f"{x:5.2f}" for x in sidelobe_table(p, True)))


if __name__ == "__main__":
    report("Current 4ch, 80 mm circle", current_4ch(), True)
    report("Variant A: 8ch ring, R = 30 mm", variant_a(), True)
    report("Variant B: 4-level twisted-pair stack, R = 30 mm, levels +-7 / +-21 mm", variant_b(), False)
    report("(rejected) two plain rings of 4, R = 30 mm, dz = 36 mm", two_ring_antiprism(), False)
