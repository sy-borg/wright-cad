<p align="center">
  <img src="wright-mug-hero.png" width="760" alt="The Wright Mug — 3D render">
</p>

<h1 align="center">The Wright Mug</h1>

<p align="center">
  A 440 ml, fully parametric coffee mug designed in <b>Wright CAD</b> —<br>
  smooth one-piece handle, clean interior, and a wordmark on the base.
</p>

<p align="center">
  <img alt="status" src="https://img.shields.io/badge/wright-printable-2ea44f">
  <img alt="material" src="https://img.shields.io/badge/material-PETG-1f6feb">
  <img alt="mesh" src="https://img.shields.io/badge/mesh-watertight-8b5cf6">
</p>

---

## The idea

A promotional mug that actually looks like a mug. No chunky primitive handle, no
visible seam, no stepped interior — just a clean cylindrical silhouette, a comfortable
oval grip, and a hidden piece of branding that shows up when you turn the mug over.

The whole thing is one watertight solid built from nine parameters. Change the
height, wall, or handle geometry and the model rebuilds deterministically.

## At a glance

| | |
|---|---|
| **Capacity** | ≈ 440 ml |
| **Overall size** | 117 × 84 × 96 mm (with handle × body Ø × height) |
| **Body** | Ø84 mm, 3 mm walls, 3.5 mm floor |
| **Handle** | 27 mm ring radius, 16 × 13 mm oval section |
| **Details** | 0.8 mm rim chamfer, 2.5 mm base fillet |
| **Base engraving** | “WRIGHT”, 0.8 mm deep |
| **Mesh** | 18,486 triangles, 0 open / non-manifold edges |
| **Material** | PETG — 102.4 cm³, ≈ 130 g |
| **Print orientation** | Base on the bed, supports under the handle |

## Design notes

- **One-piece handle.** The handle is a 360° revolved elliptical torus. Its inboard
  half is buried in the body wall and removed by the cavity cut, so the finished mug
  shows a smooth C-shaped grip with no end caps, no join seam, and no bump on the
  inside of the cup.
- **Clean interior.** The cavity is cut after the handle is united with the body, so
  the inner wall stays a perfect Ø78 mm cylinder right up to the rim.
- **Comfortable rim and foot.** A 0.8 mm chamfer softens both lip edges; a 2.5 mm
  fillet rounds the base for a stable, elephant-foot-friendly first layer.
- **Branding in the right place.** “WRIGHT” is engraved 0.8 mm into the underside and
  oriented to read correctly when the mug is turned over.

## The base

<p align="center">
  <img src="wright-mug-base-detail.png" width="520" alt="Engraved WRIGHT wordmark on the base">
</p>

<p align="center"><i>The wordmark is cut into the sole of the mug — visible on the shelf, invisible while drinking.</i></p>

## Files

| File | What it is |
|---|---|
| [`wright-mug.stl`](wright-mug.stl) | Binary STL — slicer-ready, 18,486 triangles |
| [`wright-mug.3mf`](wright-mug.3mf) | Named, colored 3MF package |
| [`wright-mug.wcad`](wright-mug.wcad) | Parametric Wright document — 9 knobs, replayable |
| [`wright-mug-drawing.pdf`](wright-mug-drawing.pdf) | Dimensioned orthographic sheet (PDF) |
| [`wright-mug-drawing.svg`](wright-mug-drawing.svg) | Same sheet as vector SVG |
| [`wright-mug-drawing.png`](wright-mug-drawing.png) | Quick preview of the drawing |
| [`wright-mug-hero.png`](wright-mug-hero.png) | 3/4 render |
| [`wright-mug-base-detail.png`](wright-mug-base-detail.png) | Base engraving close-up |

## Technical drawing

<p align="center">
  <img src="wright-mug-drawing.png" width="860" alt="Orthographic drawing: top, front, right and isometric views">
</p>

<p align="center"><i>Top, front, right, and isometric views, dimensioned in millimetres. The wordmark is oriented for reading from the base, so it appears mirrored in the top view.</i></p>

## Make it yours

Every dimension lives in a parameter. Open the document and turn a knob:

```jsonc
// open the parametric source (returns a document id)
{ "method": "open_document", "path": "wright-mug.wcad" }

// then edit and rebuild
{ "method": "set_parameter", "doc": 1, "name": "height", "value": 104 }
{ "method": "set_parameter", "doc": 1, "name": "wall",   "value": 4 }
{ "method": "set_parameter", "doc": 1, "name": "handle_reach", "value": 32 }
```

| Parameter | Default | Controls |
|---|---:|---|
| `height` | 96 | Overall mug height (mm) |
| `outer_r` | 42 | Outer body radius (mm) |
| `wall` | 3 | Side wall thickness (mm) |
| `floor_t` | 3.5 | Floor thickness (mm) |
| `handle_radial` | 8 | Handle half-size in the ring plane (mm) |
| `handle_width` | 6.5 | Handle half-width across the ring (mm) |
| `handle_reach` | 27 | Handle ring radius (mm) |
| `handle_z` | 51 | Handle ring center height (mm) |
| `brand_depth` | 0.8 | Engraving depth (mm) |

The `.wcad` file stores the replayable program, not a frozen mesh — change a value
and the geometry, engraving, and validation all rebuild from the same recipe.

## Printing

| Setting | Recommendation |
|---|---|
| Nozzle / layers | 0.4 mm nozzle, 0.2 mm layers |
| Perimeters | 4 (the mug is mostly wall) |
| Infill | 15–20 % |
| Material | PETG, 235–250 °C / 80 °C bed |
| Supports | Under the handle only, build-plate contact |
| Scale | 100 % |

- The body needs **no supports**; only the underside of the handle overhangs
  (≈ 688 mm², 1.1 % of the surface, with a 9.2 mm bridge at the upper joint).
- The 2.5 mm base fillet gives a clean first layer — no raft or brim required.
- Finest feature is the **0.82 mm engraving web**; the structural walls are 3 mm.
- Print it as modeled: base down, handle to the side. A 0.2 mm layer height keeps
  the chamfer and engraving crisp.

> **Food safety:** like any FDM print, the layer lines are not food-safe and can
> harbour bacteria. This mug is a merchandise/desk piece unless the interior is
> sealed with a food-safe coating. PETG is the better choice for warm drinks.

## Validation

| Check | Result |
|---|---|
| Watertight | ✅ yes |
| Open / non-manifold edges | 0 / 0 |
| Self-intersections | 0 |
| Thinnest wall | 0.82 mm (engraving); body 3 mm |
| Overhang at 45° | 688 mm² (1.1 %) |
| Wright verdict | **printable** |

---

<p align="center"><sub>Modeled, measured, and validated with <b>Wright CAD</b>. Renders, drawing, and exports all come from the same parametric document.</sub></p>
