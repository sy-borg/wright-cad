# Teapot with Lid

<p align="center">
  <img src="teapot_hero.png" alt="Teal ceramic-style teapot with ivory lid and brass finial" width="860">
</p>

<p align="center">
  <strong>Wright CAD</strong> · watertight · 3 printable solids · 84,526 triangles · fully parametric rebuild script included
</p>

A showcase teapot modelled from scratch in **Wright CAD**:
a deep-teal glazed-style body, a gently curved pouring spout, a smooth ear
handle, and a removable warm-ivory lid finished with a brass-colored turned
finial.

The body is genuinely hollow with an open top, and the spout is not just a
closed cone — a continuous internal passage runs from the cavity through the
spout to the mouth. The lid drops into the neck with clearance and seats on a
flat rim.

---

## Highlights

- **Hollow revolved body** — thick ceramic-style walls, a recessed foot ring,
  rounded belly, narrow neck, and a 4.2 mm-wide flat rim seat at `z = 115.2 mm`.
- **Functional spout** — a 14-station loft along a cubic Bézier, tapering from
  Ø27 mm at the root to Ø11.6 mm at the tip. A matching inner tube is cut out
  of the body, creating a real pouring passage with a 1.9 mm spout wall.
- **Seamless ear handle** — a custom watertight tube mesh swept along a cubic
  Bézier in the XZ plane, gently tapering from Ø14.4 mm to Ø13.2 mm and fused
  into the body wall at both ends.
- **Removable two-part lid** — plug, flange, rounded rim, and shallow dome in
  ivory, with a separately colored brass finial turned from a revolved profile.
- **Showcase-ready assembly** — body and lid are authored as reusable parts and
  placed in a clean assembly document, so renders and exports contain only the
  finished solids — no construction sketches or orphaned boolean tool bodies.
- **Verified printable** — every solid passes Wright's watertightness,
  self-intersection, and printability checks.

---

## Gallery

| Assembled | Lid removed |
| :---: | :---: |
| ![Assembled teapot](teapot_hero.png) | ![Teapot with lid lifted to show hollow body and locating plug](teapot_exploded.png) |

The right-hand view lifts the lid 45 mm, revealing the open cavity, the flat
seating rim, and the stepped plug underneath the lid.

---

## At a glance

| Property | Value |
| --- | --- |
| Overall size (W × D × H) | 250.6 × 144.2 × 147.8 mm |
| Belly diameter | 144.2 mm |
| Foot ring outer diameter | 88.0 mm |
| Rim seating height | 115.2 mm |
| Lid body diameter | Ø91.0 mm |
| Lid locating plug | Ø63.0 mm (31.5 mm radius) |
| Overall height with finial | 147.8 mm |
| Spout root → tip | Ø27.0 mm → Ø11.6 mm |
| Spout pouring passage wall | 1.9 mm nominal |
| Handle cross-section | Ø14.4 mm at top → Ø13.2 mm at bottom |
| Solids | 3 (body, lid, knob) |
| Triangles | 84,526 |
| Total volume | 550.5 cm³ |
| Est. mass (assigned materials) | ≈ 696 g |

### Bill of materials

| Part | Solids | Material | Volume | Est. mass | Est. cost |
| --- | :---: | --- | ---: | ---: | ---: |
| Body (shell + spout + handle) | 1 | PETG | 458.2 cm³ | 581.9 g | $13.97 |
| Lid (lid + finial) | 2 | PLA | 92.4 cm³ | 114.5 g | $2.29 |
| **Total** | **3** | PETG + PLA | **550.5 cm³** | **696.4 g** | **$16.26** |

Costs use Wright's built-in material presets and are indicative only.

---

## Validation

| Check | Result |
| --- | --- |
| Watertight | ✅ all 3 solids |
| Open edges | 0 |
| Non-manifold edges | 0 |
| Self-intersections | 0 |
| Degenerate triangles | 0 |
| Floating islands | 0 |
| Overhang / bridge / first-layer preflight | ✅ pass |

The assembly reopens from `teapot.wcad` and reproduces the same 3 solids and
84,526 triangles.

---

## Files

| File | Purpose |
| --- | --- |
| `teapot.py` | Canonical build recipe — generates the parts, assembly, exports, render, and `.wcad` files |
| `teapot.wcad` | Self-contained assembly program with the source script embedded; opens as a clean 3-solid model |
| `teapot_body.wcad` | Reusable body part (hollow shell, spout, handle, pouring bore) |
| `teapot_lid.wcad` | Reusable lid part (ivory lid + brass finial) |
| `teapot.stl` | Slicer-ready binary STL of the assembled model |
| `teapot.3mf` | Colored multi-object 3MF package (teal body, ivory lid, brass knob) |
| `teapot_hero.png` | 1100 × 820 hero render |
| `teapot_exploded.png` | 1100 × 820 render with the lid lifted |

---

## Rebuild

From this `teapot/` directory:

```bash
# using the repository virtual environment
../.venv/bin/python teapot.py
```

or, with Wright available on your active Python path:

```bash
python teapot.py
```

The script uses relative output paths and rewrites all deliverables beside
itself. It needs only the Wright Python client; no external mesh tools or
libraries are required.

---

## How it is built

1. **Shell** — a closed profile on the XZ plane (outer belly, foot ring, rim,
   inner cavity, floor) is revolved 360° around the vertical axis.
2. **Spout** — 14 circular sections are placed on custom planes along a cubic
   Bézier and lofted into a tapered tube.
3. **Handle and bore** — the build script computes two watertight triangle
   meshes directly: the tapered handle tube and an inner spout tube (cavity →
   mouth). They are added with `add_mesh`.
4. **Fusing** — `boolean union` joins shell + spout + handle; `boolean
   difference` subtracts the inner bore to open the pouring passage.
5. **Lid** — two closed profiles (lid body and finial) are revolved separately
   so the dome stays ivory and the finial stays brass.
6. **Assembly** — the finished body and lid parts are imported into a separate
   `teapot` assembly document. This keeps sketches and boolean tool bodies out
   of the final scene, and lets `export_stl` / `export_3mf` emit the finished
   three solids directly.

### Printing notes

- Print the **body foot-down** as modelled; normal tree supports are
  recommended beneath the handle's upper arc and the underside of the spout.
- Print the **lid flange-down, dome-up**; the finial prints cleanly as part of
  the same job.
- The body is sized for PETG and the lid for PLA in the BOM, but any rigid
  filament works — the geometry itself is material-agnostic.

---

<p align="center"><sub>Built with <strong>Wright CAD</strong> — programmable, verification-first CAD for 3D printing.</sub></p>
