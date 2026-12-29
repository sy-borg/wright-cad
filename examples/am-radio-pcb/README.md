# AM Radio PCB — TA7642 + 2N3904

A simple, single-sided, all-through-hole printed circuit board for a 1.5 V AM
broadcast receiver. The radio is a tuned-radio-frequency (TRF) design built
around the **TA7642** AM receiver IC (RF amplifier + detector + AGC in a TO-92
package) followed by a single **2N3904** audio stage that drives a 32 Ω
earphone.

![3D isometric render of the AM Radio PCB](renders/am_radio_pcb_iso.png)

![Top view of the AM Radio PCB](renders/am_radio_pcb_top.png)

The project was authored with **Wright CAD** in the `am-radio-pcb` project.
It contains a replayable 3D board model (substrate, drilled pads, raised
copper, silkscreen), 3D exchange files, an engineering drawing, and 2D copper
artwork for home fabrication.

---

## At a glance

| Item | Value |
| --- | --- |
| Board size | 88 mm × 56 mm, rounded corners R3 mm |
| Substrate | FR4, 1.6 mm (modelled as a single watertight solid) |
| Copper layers | 1 — top copper only, no vias, no bottom copper |
| Copper thickness in model | traces raised 0.07 mm above substrate, pads 0.10 mm, for visibility/printing (real copper would normally be 35 µm) |
| Silkscreen | top side, white; component outlines, values, pin/wiring legends |
| Drills | 30 plated through-holes (0.6 / 0.7 / 0.8 / 0.9 mm) + 4 non-plated 3.2 mm mounting holes |
| Minimum trace / clearance | 0.8 mm signal fanouts; up to 1.5 mm rails; minimum cross-net clearance 0.22 mm (DRC rule 0.20 mm) |
| Supply | 1.5 V AA/AAA cell; TA7642 node P3 sits near 1.3 V via R1 |
| Audio output | 32 Ω earphone, connected from VCC to Q1 collector |
| Mounting | 4 × M3 (3.2 mm) holes at (4.5, 4.5), (83.5, 4.5), (4.5, 51.5), (83.5, 51.5) mm |
| Design revision | Rev A, 2026-12-29 |

Board coordinates throughout the project are in millimetres with the origin at
the lower-left corner, +X right, +Y up, +Z out of the top face.

---

## Circuit and schematic

![Schematic of the AM radio receiver](renders/schematic.png)

The vector version is [`exports/schematic.svg`](exports/schematic.svg).
This is a documentation drawing; the netlist below matches both it and the
copper layout.

### How it works

* **Tuned tank:** external ferrite-rod coil **L1** and variable capacitor
  **C5** are connected in parallel across `TANK_HOT` and `TANK_COLD` through
  J1. `TANK_HOT` drives U1 pin 2 (RF input).
* **TA7642 bias and AGC return:** **R1** (1 kΩ) drops the 1.5 V rail down to
  the U1 output/supply pin 3 (`P3`). **R2** (100 kΩ) connects `P3` to the cold
  end of the tank, and **C2** (10 nF) AC-grounds that cold end. **C1**
  (0.1 µF) decouples `P3` to ground.
* **Detector output:** the demodulated audio at U1 pin 3 is coupled through
  **C3** (0.1 µF) to the base of Q1.
* **Audio stage:** Q1 (2N3904) is self-biased by **R3** (100 kΩ) from
  collector to base. **R4** (270 Ω) sets the DC emitter current and **C4**
  (47 µF) bypasses it for audio. The 32 Ω earphone is the collector load,
  wired between VCC (`J3.1`) and the collector (`J3.2`).

> **Tuning note:** with L1 ≈ 370 µH, about 24–244 pF is needed to cover the
> 530–1700 kHz AM band, so a ~140 pF variable capacitor tunes the lower/middle
> part of the band; use a 20–250 pF variable capacitor for full-band coverage,
> or experiment with the turns on L1. Keep L1 a few centimetres away from the
> audio stage if the receiver whistles or motorboats.

### Netlist

| Net | Pads on the net |
| --- | --- |
| `VCC` (+1.5 V) | J2.1, J3.1, R1.2 |
| `GND` | J2.2, U1.1, C1.1, C2.1, R4.2, C4.− |
| `TANK_HOT` | J1.1, J1.2, U1.2 |
| `TANK_COLD` | J1.3, J1.4, R2.1, C2.2 |
| `P3` (U1 out / supply) | U1.3, R1.1, R2.2, C1.2, C3.1 |
| `BASE` | C3.2, R3.1, Q1.2 |
| `COLL` | Q1.3, R3.2, J3.2 |
| `EMIT` | Q1.1, R4.1, C4.+ |

### Connectors and orientation

| Connector | Location | Pin 1 | Pin 2 | Pin 3 | Pin 4 |
| --- | --- | --- | --- | --- | --- |
| **J1** TANK (1×4, 2.54 mm) | left edge | `TANK_HOT` (square) | `TANK_HOT` | `TANK_COLD` | `TANK_COLD` |
| **J2** BAT (1×2, 2.54 mm) | top edge | `VCC` +1.5 V (square) | `GND` | — | — |
| **J3** EAR (1×2, 2.54 mm) | top edge | `VCC` (square) | `COLL` (Q1 collector) | — | — |

* Wire the **ferrite coil L1** across **J1 pins 1 and 4**.
* Wire the **variable tuning capacitor C5** across **J1 pins 2 and 3**.
* J2: pin 1 = battery +, pin 2 = battery −. The silkscreen shows `−`/`+`
  marks near J2.
* J3: connect the 32 Ω earphone between the two pins (pin 1 is VCC, pin 2 is
  the collector). This is not a ground-referenced output.
* **U1 (TA7642):** flat side faces the bottom edge of the board; pins are
  1 = GND, 2 = IN, 3 = OUT/PWR from left to right. The silkscreen marks pins
  `1` and `3`.
* **Q1 (2N3904):** flat side faces the bottom edge; pins are 1 = E, 2 = B,
  3 = C from left to right.
* **C4:** the square pad at the left of the can is `+` (EMIT); the round pad
  at the right is `−` (GND). The silk `+` is next to the positive side.

---

## Bill of materials

A machine-readable copy is in [`exports/bom.csv`](exports/bom.csv).

| Ref | Value | Footprint / connection | Notes |
| --- | --- | --- | --- |
| U1 | TA7642 (MK484 / ZN414 equivalent) | TO-92, 3 pins, 1.27 mm pitch | AM RF amp + detector + AGC |
| Q1 | 2N3904 (or BC548) | TO-92, 3 pins, 1.27 mm pitch | NPN audio amplifier |
| R1 | 1 kΩ, 1/4 W | axial, 10.16 mm | U1 supply dropper |
| R2 | 100 kΩ, 1/4 W | axial, 10.16 mm | `P3` to `TANK_COLD` |
| R3 | 100 kΩ, 1/4 W | axial, 10.16 mm | Q1 collector-to-base bias |
| R4 | 270 Ω, 1/4 W | axial, 10.16 mm | Q1 emitter resistor |
| C1 | 0.1 µF ceramic (104) | radial, 7.62 mm | `P3` decoupling |
| C2 | 10 nF ceramic (103) | radial, 7.62 mm | tank cold-end AC ground |
| C3 | 0.1 µF ceramic (104) | radial, 7.62 mm | audio coupling |
| C4 | 47 µF, 16 V electrolytic | radial, 2.5 mm, 6.3 mm can | emitter bypass; observe polarity |
| J1 | 1×4, 2.54 mm header/terminal | through-hole | tank / antenna connections |
| J2 | 1×2, 2.54 mm header/terminal | through-hole | 1.5 V battery |
| J3 | 1×2, 2.54 mm header/terminal | through-hole | 32 Ω earphone |
| L1 | off-board ferrite-rod coil, ≈300–400 µH | across J1 pins 1 + 4 | ≈55–70 turns of 0.3 mm enamelled wire on a 10 × 100 mm rod; tune experimentally |
| C5 | off-board variable capacitor, ≈140 pF | across J1 pins 2 + 3 | use 20–250 pF for full-band coverage with ≈370 µH |
| BT1 | 1.5 V AA/AAA cell or holder | across J2 | do not exceed 1.5 V in this design |
| HP1 | 32 Ω earphone | across J3 | low-impedance earpiece only; no loudspeaker directly |

---

## Files in this project

### Wright document and recipe

| File | Description |
| --- | --- |
| `am_radio_pcb.wcad` | Replayable Wright document: substrate, drilled pads, copper traces/joints, silkscreen graphics and labels. Embeds the canonical Python source. |
| `scripts/build_am_radio_pcb.py` | Canonical authoring script. Connects to the Wright engine, rebuilds document 1, saves the `.wcad`, and exports the 3D files. |
| `scripts/check_drc.py` | Pure-geometry DRC + connectivity checker for the layout tables. |
| `scripts/export_artwork.py` | Generates `copper_top.svg`, `copper_top_preview.svg`, `copper_top.dxf`, `drill.csv`, and `bom.csv`. |
| `scripts/export_schematic.py` | Generates the documentation schematic `exports/schematic.svg`. |

### Exports

| File | Use |
| --- | --- |
| `exports/am_radio_pcb.3mf` | Multi-part coloured model: substrate, 30 pads, 37 trace segments, 23 joint discs, silkscreen legends and text (93 solids). Best for viewing/printing a colour mock-up. |
| `exports/am_radio_pcb.stl` | All visible solids in one STL (overlapping layers, not fused). |
| `exports/am_radio_pcb_board.stl` | **Board-only, single watertight solid**: 88 × 56 × 1.6 mm with all 34 drills. Use this as a drilling/print mock-up or as the base for a CNC/etch workflow. |
| `exports/am_radio_pcb.step` | Faceted STEP AP214 exchange file of the visible solids. |
| `exports/am_radio_pcb_drawing.pdf` | One-sheet engineering drawing with top and iso views and title block. |
| `exports/copper_top.svg` | **1:1 top-view copper etch artwork, exactly 88 × 56 mm**, black on white, pads filled. Pure artwork — no drills, outline is a thin grey line. |
| `exports/copper_top.dxf` | ASCII DXF R12 outline drawing of the same copper layer (board outline on layer `EDGE`, copper on `COPPER`). |
| `exports/copper_top_preview.svg` | 10 px/mm preview of the copper artwork with drill holes and title strip. |
| `exports/drill.csv` | All 34 drill hits with X/Y, diameter and kind (plated component hole vs non-plated mounting hole). |
| `exports/bom.csv` | Bill of materials. |
| `exports/schematic.svg` | Vector schematic. |

### Renders

| File | View |
| --- | --- |
| `renders/am_radio_pcb_iso.png` | 1800 × 1125 isometric 3D view. |
| `renders/am_radio_pcb_top.png` | 1600 × 1020 top view. |
| `renders/copper_top_preview.png` | Rasterized copper artwork preview with drills. |
| `renders/schematic.png` | Rasterized schematic. |

### Fabrication notes for the copper artwork

* The artwork is a **top view**, not mirrored. Mirror `copper_top.svg`
  horizontally only if your toner-transfer process requires a mirrored mask.
* `copper_top.svg` has pads filled; use `drill.csv` for the drill positions and
  diameters. Copper thickness is not encoded.
* 30 component holes: 6 × 0.6 mm (TO-92), 2 × 0.7 mm (C4), 14 × 0.8 mm
  (R1–R4, C1–C3), 8 × 0.9 mm (J1–J3). Four 3.2 mm mounting holes are
  non-plated and have no copper pad.
* Minimum copper clearance measured by the DRC is **0.22 mm** (between the
  adjacent TO-92 pads); the design rule for the check is 0.20 mm. Home etching
  with 0.2 mm clearance is feasible but tight; commercial fab is comfortable.

---

## Verification

### Layout DRC / connectivity (`scripts/check_drc.py`)

```text
AM Radio PCB layout DRC - 88 x 56 mm, 30 component pads, 37 trace segments, 23 joints
Nets: BASE(1 island), COLD(1 island), COLL(1 island), EMIT(1 island),
      GND(1 island), HOT(1 island), P3(1 island), VCC(1 island)
Minimum cross-net clearance: 0.22 mm (GND:U1.1 GND <-> HOT:U1.2 IN)
Cross-net overlaps: 0; DRC rule: >= 0.20 mm
PASS - connected nets, no shorts, clearance rule met, all drills/labels inside board.
```

### Wright validation

* **All visible solids:** `ok = true`, `printable = true`; 93 solids, 3
  construction sketches, 23,852 triangles, total volume 7857.71 mm³, bbox
  88 × 56 × 1.70 mm; open edges = 0, non-manifold edges = 0, self-intersections
  = 0, degenerate triangles = 0.
* **Substrate only (entity 2):** `ok = true`, `printable = true` with
  1.0 mm minimum wall / 0.4 mm minimum feature / 0.2 mm layer height checks;
  3,508 triangles, volume 7797.96 mm³, bbox 88 × 56 × 1.60 mm.
  At FR4 density 1.85 g/cm³ the bare substrate mass is **14.43 g**.
* The copper/pad/silk overlays start 20 µm inside the substrate so they do not
  z-fight with the board top in the renderer. This is why the combined bbox is
  1.70 mm tall; the substrate itself is exactly 1.60 mm.

### What has not been verified

* No SPICE simulation, bench prototype, or RF alignment was performed. The
  circuit follows the standard TA7642 application topology plus a 2N3904
  self-biased headphone stage; check the pinout of the parts you actually buy.
* No foundry-ready Gerber/Excellon package is included. `copper_top.svg/.dxf`
  and `drill.csv` are fabrication helpers for home etching/prototyping, not a
  commercial CAM sign-off.
* An enclosure, battery holder, antenna coil, tuning capacitor, and earphone
  are off-board and must be wired to J1–J3.

---

## Rebuild

From the project directory, with the Wright engine running (the hosted project
engine can be addressed by its TCP port; this build used port 56661):

```bash
export WRIGHT_PORT=56661
python3 scripts/build_am_radio_pcb.py      # rebuilds doc 1, saves .wcad + 3D exports
python3 scripts/export_artwork.py          # 2D copper artwork, drill CSV, BOM CSV
python3 scripts/export_schematic.py        # schematic SVG
python3 scripts/check_drc.py               # layout DRC + connectivity check
```

`build_am_radio_pcb.py` uses the Wright Python client from
`/home/sa/src/wright-cad/python`; adjust `_WRIGHT_PY` at the top of the script
if the checkout lives elsewhere. The hosted project engine must be reachable;
if no port is set the script falls back to `Wright.open()` (session descriptor
or `127.0.0.1:7860`).
