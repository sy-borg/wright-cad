# Wright CAD Snowman

![The finished Christmas snowman](snowman_hero.png)

A cute, 3D-printable Christmas snowman built entirely with Wright CAD's command
bus, and the source script that rebuilds it from scratch.

The model is a classic snowman with a Christmas twist:

- three stacked snow spheres with a **flat printable foot**
- black top hat with a chunky red band, holly leaves, and three berries
- red scarf with a solid rolled collar, hanging tail, and four fringe tabs
- swept cone **carrot nose** and a swept coal **smile**
- coal eyes and buttons, and softly flattened rosy cheeks
- two twig arms, each forked into an upward-pointing finger
- a red gift box tied with a gold ribbon and bow, sitting against the base

The flat feet of both the snowman and the present rest on `z = 0`, so the model
prints in its assembly orientation.

## Files

| File | Description |
| --- | --- |
| `snowman.py` | The canonical recipe. Resets the `snowman` document in the Wright engine and rebuilds everything, then validates, renders, and exports. |
| `snowman.wcad` | Replayable snapshot (program + this script embedded as `source`). Opening it never executes the script. |
| `snowman.3mf` | Multi-object colored build in assembled coordinates — 19 named solids. Best for multi-material / multi-color printing. |
| `snowman.stl` | Single fused mesh for one-material printing — 31,314 triangles, one connected shell, no internal cavities. |
| `snowman_hero.png` | Three-quarter hero render. |
| `snowman_front.png` | Front render. |

## Printing

- **Assembled size:** 137.8 × 79.4 × 170.5 mm
- **Minimum feature:** 2.20 mm (hat band wall)
- **First layer:** flat snowman foot and flat gift-box bottom
- **Supports:** the hat brim, twig arms, and nose overhangs need supports in the
  upright pose; the spherical snow body itself is self-supporting
- **Solid PLA mass:** about 526 g (rendered solid; a real print uses less with
  infill and walls)

### Multi-color printing

Load `snowman.3mf`. Every colored piece is a separate watertight object already
in its assembled position, so the slicer can assign each object to an extruder
or filament color:

| Color | Objects |
| --- | --- |
| Snow white | `snow_body` |
| Hat black / coal black | `black_top_hat`, eyes, smile, buttons |
| Scarf / gift red | `red_scarf`, `red_hat_band`, `holly_berries`, `gift_box` |
| Orange | `carrot_nose` |
| Holly green | `holly_leaves` |
| Twig brown | `twig_arm_left`, `twig_arm_right` |
| Blush pink | `rosy_cheek_left`, `rosy_cheek_right` |
| Gold | `gift_ribbon` |

The objects interpenetrate slightly where they meet, as intended for a
multi-object colored build. Use the single-material STL if you would rather
print one fused body and paint it.

### Single-material printing

Load `snowman.stl`. All 19 pieces were rebuilt into one fused solid with the
overlaps resolved; the present joins the snowman at the base, and there are no
trapped internal voids.

## Verification

The generated model passes Wright's printability validation:

- 19 solids, all **watertight**, each a **single shell**
- 0 open edges, 0 non-manifold edges, 0 degenerate triangles,
  0 self-intersections
- minimum wall / feature **2.20 mm** at `min_wall_mm = 1.5` and
  `min_feature_mm = 2.0`
- fused STL: 1 outer shell, 0 cavities

The assembly-pose validation includes expected "floating island" warnings for
loose colored parts (they are placed high in the assembled scene, not on the
bed); each individual part is a closed manifold solid.

## Rebuilding

From the repository root, with the project venv:

```sh
.venv/bin/python examples/snowman/snowman.py
```

`Wright.open()` joins a running shared engine for live preview and otherwise
starts a private one. The script is idempotent: it resets the `snowman`
document, rebuilds every part, validates it, rewrites the two PNG renders, and
regenerates `snowman.3mf`, `snowman.wcad`, and `snowman.stl` next to itself.

To browse the model in the engine instead of using the files:

```sh
wright up   # then open the "snowman" document in the viewer
```

## How it is built

Everything goes through the same command bus as the rest of Wright CAD — no
side channels or baked exotic geometry:

- **Snow body** — three 48-segment spheres unioned, then cut by a box below
  `z = 0` to make the flat foot.
- **Hat and band** — stacked brim/crown cylinders; the band is an outer cylinder
  minus an inner bore, leaving a 2.2 mm printed ring around the crown.
- **Holly** — two flattened, rotated ellipsoid leaves unioned into one solid,
  plus three merged berries.
- **Scarf** — solid collar cylinder, tilted box tail, and four small fringe
  boxes all fused into one piece. The solid collar avoids trapping an air pocket
  around the neck when the parts are fused for STL.
- **Nose and smile** — small circular profiles swept along 3D paths. The nose
  tapers through `scale_end = 0.43`; the smile follows points projected onto the
  head sphere.
- **Arms** — cylinders aligned between 3D endpoints with Euler rotations, then
  unioned per arm.
- **Gift** — yawed box, two crossed ribbon strips, two flattened bow loops, and
  a knot, unioned into one gold object.
