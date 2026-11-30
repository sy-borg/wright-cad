# Racing bottle cage

A one-piece, top-load bottle cage for a road/racing bike, designed to print
upright without supports. The frame is a 280° C-shell with a 74.6 mm bore, large
diamond side windows, a diamond lightening window through the back spine, and two
bevelled M5 mounting bosses at the standard 64 mm spacing.

<img src="iso.png" width="420" alt="The blue bottle cage in a three-quarter view">
<img src="fit.png" width="420" alt="A bottle exploded above the cage, showing the fit">

## Files

| File | What it is |
|---|---|
| `../bottle_cage.py` | Parametric source; regenerates everything below |
| `bottle_cage.stl` | Slicer-ready mesh (world space) |
| `bottle_cage.3mf` | Slicer-ready 3MF with the object colour |
| `bottle_cage.wcad` | Replayable snapshot with the embedded source |
| `iso.png` | Three-quarter hero view |
| `front.png` | Front view |
| `side.png` | Side view showing the diamond window |
| `top.png` | Top view showing the drained cradle |
| `detail.png` | Rear detail of the beveled bosses and spine window |
| `fit.png` | Exploded bottle-fit render (demo bottle only, not exported) |

## Design

- **Bottle:** 74 mm body with 0.3 mm radial clearance → 74.6 mm bore.
- **Frame:** 145 mm tall, 2.0 mm walls, 280° wrap and an 80° front gap.
- **Cradle:** 1.8 mm floor with six 14 mm drain holes plus a 16 mm centre drain.
- **Mounts:** two M5 × 0.8 bosses, 64 mm apart, 5.5 mm clearance holes with
  90° countersinks on the bottle side. Flat-head bolts seat inside the cage and
  pass through the wall and raised pads into the frame.
- **Weight:** ≈ 49 cm³ / ≈ 62 g in PETG.

The frame is one tube shell with the loading gap and window prisms cut out of
it. Cutting material instead of unioning separate overlapping rails avoids the
coincident-surface seams that make a manifold union non-manifold, and it leaves
the front fingers and back spine smoothly blended into the rings.

## Print settings

- Material: PETG (PLA also works; PETG is tougher for the snap fit)
- Layer height: 0.2 mm
- Walls/perimeters: 5 (2.0 mm)
- Infill: 30–40 % or more; the part is mostly perimeters
- Orientation: as modelled — flat cradle on the bed
- Supports: none required
- Bed adhesion: brim optional for the 78.5 × 83.8 mm footprint

The preflight in the build script reports a watertight, manifold mesh with no
self-intersections, a 1.54 mm minimum wall, 270 mm² of overhang and a 7 mm
longest bridge.

## Regenerate

From the repository root:

```bash
.venv/bin/python examples/bottle_cage.py
```

The script also turns the `bottle_d` knob from 74 to 75 mm and back, reopens the
saved `.wcad`, and revalidates it.
