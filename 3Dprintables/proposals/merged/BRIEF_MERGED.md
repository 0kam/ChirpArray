# Brief: merged mic-tower design (Fable x Astra) with self-indexing alignment

Read first: `../BRIEF.md`, `../fable/DESIGN.md` + scad, `../astra/DESIGN.md` + `tower.scad`.
Write everything to `3Dprintables/proposals/merged/` only. Do not commit. DESIGN.md in Japanese, code comments in English.

## Corrections to the original brief
- BCAP151509G is **ABS, IP65** (not PC / IP66-67). Keep box dims as parameters flagged "verify".

## Merge direction (owner-approved)
Take from Fable:
- Octagonal compact head on a slim mast, mics **horizontal, facing outward**, mic plane **>= 100 mm above the lid**
  (lid reflection). Short wide port (~dia 2.5 x 1.6 mm) + flush ePTFE vent. Foam windscreen band.
- Variant B uses Fable's **4-level staggered opposing pairs** (not two 4-mic rings) to avoid zenith/nadir ambiguity.
- Threaded rain cap with drip edge; few printed parts; one cable bundle inside the mast.
Take from Astra:
- **Single central lid penetration with an off-the-shelf cable gland / locknut** (M32 or similar) instead of 4 bolts.
- **Externally replaceable mic cassettes**: each face of the head takes a cassette carrying one PDM breakout + membrane,
  inserted/removed from outside, sealed by its own gasket/O-ring, channel number embossed.
- Polished presentation renders (Astra-style annotated sheets are welcome).
Radius: make `r_mic` a parameter, **default r = 40 mm (8 cm diameter, same as current ChirpArray)**; check that the
head still renders/assembles at r = 30 and r = 46 and report aliasing numbers for all three.

## NEW hard requirement: no manual angle alignment anywhere
In both previous proposals the array azimuth had to be aligned by hand and would drift
(Astra: round gland hole -> tower can rotate, friction only; Fable: hand-placed holes/jig; cassettes/heads
not uniquely keyed). Design so that every angle is fixed by geometry, poka-yoke style:
1. **Lid -> tower**: the lid machining must be located from the box itself (e.g. a printed drill template that
   registers on the lid's outer edges/corners and drills the gland hole + an anti-rotation feature such as a
   second small pin hole, or a D/double-D hole). The tower base engages this feature so it can mount in
   **exactly one orientation**, with mic ch1 axis parallel to a named box edge (define it, e.g. +X = latch side).
   The gland/locknut only clamps; it must not be responsible for angle.
2. **Every printed interface** (mast-head, head-cap if it matters, cassette-head, mic PCB-cassette) is keyed
   asymmetrically so it assembles one way only. Cassettes: either identical and one-way keyed per face, or
   different per channel — justify.
3. **Field heading / tilt**: a reference flat or sighting groove parallel to ch1 for compass alignment, and a
   seat for a small bubble level (tilt matters for B elevation). If the box mount (existing
   `3Dprintables/off_the_shelf_cases/CaseMount_for_TakachiBox.stl`) needs a keyed interface, propose it.
4. **Angular error budget**: estimate the worst-case azimuth error from clearances in the stack
   (template -> hole -> pin -> tower -> head -> cassette -> port), target <= 1 deg, and list it in DESIGN.md.

## Outputs
- Parametric `.scad` (one variant switch), STLs for every printed part (CGAL clean, single shell, support-free,
  <= 45 deg overhangs, 220 mm bed), drill template STL.
- Renders for A and B: assembled, exploded, cassette section, and **an "alignment" figure showing every key**.
  Look at them and fix anything ugly.
- `DESIGN.md` (Japanese): what was taken from which proposal and why, mic coordinate table (origin and axes defined
  relative to the box edges), aliasing for r = 30/40/46, the 5 criteria, alignment scheme + error budget, BOM,
  print settings, assembly steps (including drilling the lid with the template), risks to test.
