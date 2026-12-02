# Design brief: ChirpArray mic-tower enclosure (redesign)

You are one of two independent designers. Produce your own proposal; do not look at the other
proposal directory (`3Dprintables/proposals/fable/` or `3Dprintables/proposals/astra/`, whichever is not yours).

## Context
- Repo: ChirpArray, a low-cost outdoor microphone array for long-term ecoacoustic monitoring
  (Sony Spresense main board + Spresense Extension Board). Read `README.md` first.
- Current version: 4 analog mics (CUI CME-1538-100LB, 9.7 mm dia electret) on an 8 cm diameter circle.
  Previous 3D-printed enclosure (judged unsatisfactory by the owner) is in `3Dprintables/` (STL only;
  see `Figures/cases.jpg`, `Figures/mic1.jpg`, `Figures/mic2.jpg`, `Figures/overview.jpg`).
- Spresense Extension Board: up to 4 analog mics OR up to 8 digital (PDM) MEMS mics.
  **8ch therefore implies digital PDM MEMS microphones**, e.g. small breakout PCBs (~10–15 mm square)
  carrying a bottom-port or top-port MEMS mic, cabled back to the extension board. State the mic/
  breakout you assume, and make the mic pocket parametric so other breakouts fit.
- Base box: **Takachi BCAP151509G** (polycarbonate, grey, IP66/67 class). Nominal outer size
  approx. W150 x D150 x H90 mm (verify against
  https://www.takachi-el.co.jp/assets/attachments/images/BCAP151509G.pdf if you can; otherwise make the
  box dimensions parameters at the top of the file and flag them as "verify"). The Spresense +
  extension board (~ 90 x 90 x 30 mm stack) and possibly a battery/cable gland live inside the box.
- The new design: a **3D-printed mic tower that grows out of the box lid** (or mounts on the lid via
  one sealed penetration), holding the microphones.

## Deliverables (two variants)
A. **8ch circular (planar) array** — 8 mics equally spaced on a circle (azimuth DOA).
B. **8ch 3D array** — 8 mics in a 3D arrangement enabling azimuth + elevation localization.

For each variant, decide and justify: aperture/radius and inter-mic spacing (spatial aliasing
f = c / (2 d), low-frequency resolution, the 2.14 kHz limit of the current 8 cm array), mic orientation,
geometry (e.g. two staggered rings, cube vertices, tetrahedral pairs, etc.).

## Evaluation criteria (address each explicitly in the design note)
1. **Acoustics**: minimize body scattering/diffraction near mics, avoid cavity (Helmholtz) resonances
   in mic port channels (short, wide acoustic port; give port length/diameter), symmetry, wind noise
   (foam/fur windscreen strategy), rain noise (drops hitting surfaces near mics).
2. **Waterproofing**: mic membrane (e.g. ePTFE acoustic vent membrane like Gore/Saati), drip edges,
   mics facing down or sideways under a rain hood, sealing the tower-to-lid joint (O-ring/gasket,
   cable gland, or potting), condensation, UV (material: PETG / ASA recommended).
3. **Assembly & parts layout**: few parts, no support-heavy tricks, captive nuts / heat-set inserts,
   cable routing for 8 mic cables to the extension board, serviceability, mic replacement.
4. **FDM printability**: printable on a 220 x 220 mm bed with 0.4 mm nozzle, minimize supports,
   overhangs <= 45 deg, min wall 1.6–2.0 mm, print orientation for each part, tolerances.
5. **Visual quality** of the finished device (clean silhouette, proportion with the box,
   "looks like a scientific instrument", not a hobby blob).

## Required outputs (put everything in YOUR proposal directory)
- `*.scad` parametric OpenSCAD sources (OpenSCAD is installed at /opt/homebrew/bin/openscad).
  Use a shared library file if useful. Include a simplified BCAP151509G box model for context.
- STL export of every printable part (`openscad -o part.stl ...`), and make sure they render
  without CGAL errors.
- Rendered PNG images (`openscad --render -o x.png --imgsize=1600,1200 --camera=... --colorscheme=...`):
  at least, for each variant: assembled view on the box, exploded view, and a section/close-up of the
  mic pocket. Check the images yourself (read them) and fix ugly or broken geometry.
- `DESIGN.md` in **Japanese**: concept, mic coordinates table (x,y,z in metres, with the coordinate
  origin defined; ready to paste into a MUSIC/SRP-PHAT script), spatial-aliasing numbers, the 5 criteria
  discussion, parts/BOM (printed + off-the-shelf: mics, membranes, gland, O-ring, screws/inserts),
  print settings and orientation, assembly steps, known risks / things to verify by test.
  Code comments in English.
- Do not modify any files outside your proposal directory. Do not commit.
