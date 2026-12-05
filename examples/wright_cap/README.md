<p align="center">
  <img src="hero.png" width="820" alt="Wright CAD merchandise baseball cap — 3D render">
</p>

<h1 align="center">Wright CAD Baseball Cap</h1>

<p align="center">
  A small, fully parametric merchandise cap built in <b>Wright CAD</b> —<br>
  a shelled dome crown, a flat visor, and raised <b>W</b> / <b>WRIGHT</b> lettering.
  We don't have a real merchandise cap, but we a have model of one!
</p>

<p align="center">
  <img alt="status" src="https://img.shields.io/badge/wright-printable-2ea44f">
  <img alt="material" src="https://img.shields.io/badge/material-PLA-1f6feb">
  <img alt="mesh" src="https://img.shields.io/badge/mesh-watertight-8b5cf6">
  <img alt="knobs" src="https://img.shields.io/badge/knobs-4-f59e0b">
</p>

---

## The idea

A cap that reads as merchandise at a glance, not a CAD exercise. The geometry is
deliberately simple: one hollow dome, one clean visor, and two pieces of type.
The crown is a squashed ellipsoid cut at the brim line and shelled to a
print-friendly 3 mm wall, so it keeps the open-bottom shape of a real cap
instead of being a solid lump.

The model is driven by four parameters. The visor outline and the lettering
scale with the crown radius, and the button and logo follow the crown through
expressions, so resizing the cap does not leave the branding buried or floating.

## At a glance

| | |
|---|---|
| **Overall size** | 108 × 149 × 68.5 mm (W × L × H) |
| **Crown** | Ø108 mm at the base, 64 mm tall, 3 mm shell |
| **Visor** | 4 mm thick, 41 mm beyond the crown, 104 mm wide at the back |
| **Front logo** | Raised **W**, 16 mm tall, 2.5 mm proud |
| **Visor text** | Raised **WRIGHT**, 8.5 mm cap height, 1.4 mm stroke |
| **Button** | Ø12 mm dome on top |
| **Colors** | Royal blue crown, navy visor, cream lettering and button |
| **Mesh** | 5 watertight solids, 14,100 triangles, 0 open / non-manifold edges |
| **Volume** | 95.0 cm³ solid — ≈ 118 g at 100 % PLA infill |
| **Print orientation** | As modeled: crown rim and visor on the bed |

## Renders

| Front three-quarter | Side profile |
|---|---|
| <img src="front.png" width="460" alt="Front three-quarter render showing the W and WRIGHT"> | <img src="side.png" width="460" alt="Side elevation showing the crown and visor"> |

## How it is built

1. **Crown.** A 64-segment sphere of radius `crown_r` is scaled vertically to
   `crown_h / crown_r`, cut flat at the brim line, then shelled to `wall` with
   the bottom face open.
2. **Visor.** A closed plan profile — a straight back edge plus a spline around
   the front — is extruded to `brim_t`. Its key stations are expressions over
   `crown_r`, so a wider crown gets a wider, longer visor.
3. **Visor text.** `WRIGHT` is extruded 2 mm from a sketch 1 mm inside the visor
   top. The sketch is rotated 180° in its plane, so the word reads correctly
   from the front — the way visor embroidery does — and scales with `crown_r`.
4. **Front logo.** The `W` sits on the crown's tangent plane at `LOGO_Z = 20`:
   the plane origin is recomputed from the dome ellipsoid with an expression, the
   letter is started 2.5 mm inside the wall and extruded 5 mm, leaving it 2.5 mm
   proud with a deep root.
5. **Button.** A sphere centred 1.5 mm below the crown apex, so it reads as a
   dome rather than a cylinder.

The full recipe is in [`../wright_cap.py`](../wright_cap.py) and is embedded in
the `.wcad` file.

## Files

| File | What it is |
|---|---|
| [`wright_cap.wcad`](wright_cap.wcad) | Parametric Wright document — 4 knobs, replayable, script embedded |
| [`wright_cap.stl`](wright_cap.stl) | Binary STL, slicer-ready |
| [`wright_cap.3mf`](wright_cap.3mf) | Named, colored 3MF package — the better multi-color export |
| [`wright_cap.py`](../wright_cap.py) | The parametric source — edit, run, done |
| [`hero.png`](hero.png) | Three-quarter hero render |
| [`front.png`](front.png) | Front three-quarter, branding visible |
| [`side.png`](side.png) | Orthographic side elevation |

Rebuild everything from the repository root:

```bash
.venv/bin/python examples/wright_cap.py
```

## Make it yours

Open the document and turn a knob:

```jsonc
{ "method": "open_document", "path": "examples/wright_cap/wright_cap.wcad" }
{ "method": "set_parameter", "doc": 1, "name": "crown_r", "value": 62 }
{ "method": "set_parameter", "doc": 1, "name": "crown_h", "value": 74 }
```

| Parameter | Default | Controls |
|---|---:|---|
| `crown_r` | 54 | Crown radius (mm); also scales the visor outline and lettering |
| `crown_h` | 64 | Crown height (mm) |
| `brim_t` | 4 | Visor thickness (mm) |
| `wall` | 3 | Crown shell thickness (mm) |

`crown_r` is the big one: the visor, both pieces of text, and the button follow
it. `crown_h` keeps the logo attached through the sketch-origin expression, but
the sketch plane's *normal* is fixed at the default tangent — the raised relief
is deliberately deep enough that the letter still meets the wall across the
tested knob range. For extreme `crown_h` changes, retune by editing the script
and re-running.

## Printing

| Setting | Recommendation |
|---|---|
| Nozzle / layers | 0.4 mm nozzle, 0.2 mm layers |
| Perimeters | 3 (the crown is a 3 mm shell) |
| Infill | 15–20 % |
| Material | PLA; PETG if you want it to live somewhere warm |
| Supports | Inside the hollow crown only |
| Orientation | As modeled — crown rim and visor flat on the bed |
| Scale | 100 % |

- The visor and the crown rim both sit on the bed, so the cap is stable and the
  outside needs no supports.
- The one support decision is the **inside of the crown**: the hollow dome has a
  ceiling about 3,970 mm² above 45° with a 64 mm widest span. If your slicer
  does not bridge dome ceilings cleanly, enable supports from the build plate
  inside the crown — the wide open bottom gives access.
- The finest feature is the **1.4 mm visor lettering stroke**; the crown wall is
  3 mm and the visor is 4 mm. A 0.2 mm layer keeps the raised type crisp.
- The `.3mf` is the nicer file for a multi-color print (blue crown, navy visor,
  cream lettering and button). The single-material `.stl` contains the same five
  overlapping solids; most slicers union them automatically.

## Validation

| Check | Result |
|---|---|
| Watertight | ✅ yes |
| Open / non-manifold edges | 0 / 0 |
| Self-intersections | 0 |
| Degenerate triangles | 0 |
| Thinnest wall | 1.40 mm (visor text); crown 3.0 mm |
| Overhang at 45° | 3,970 mm² (≈ 10 % of the crown surface, internal dome ceiling) |
| Bounding box | 108 × 149 × 68.5 mm |
| Solid volume | 95.0 cm³ |
| Wright verdict | **printable** |

---

<p align="center"><sub>Modeled, rendered, and validated with <b>Wright CAD</b>. The document, renders, and exports all come from the same parametric program.</sub></p>
