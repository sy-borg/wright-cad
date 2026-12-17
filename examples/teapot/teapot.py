"""Teapot with lid — a hollow, printable ceramic-style tea pot.

Geometry
--------
* body: watertight revolved shell (flat foot ring, bulbous belly, narrow neck,
  flat rim, open top, thick inner cavity)
* spout: smooth 14-station loft along a cubic Bezier, tapering from 27 mm at
  the root to 11.6 mm at the tip, with a matching hollow bore cut from the
  cavity right through to the mouth (a real pouring passage)
* handle: smooth triangulated tube swept along an ear-shaped cubic Bezier and
  fused into the body wall at both ends
* lid: separate revolved plug/rim/dome part with a brass-coloured finial;
  the plug drops into the neck with clearance and the rim rests on the pot rim

The assembly document ("teapot") imports the body and lid parts, so it shows
only the three finished solids (body, lid, knob) and exports cleanly to STL /
3MF / STEP. Rebuild with:

    python teapot.py
"""
from __future__ import annotations

import math
from pathlib import Path

from wright import Wright

# ---------------------------------------------------------------------------
# Palette (RGBA 0..1)
# ---------------------------------------------------------------------------
TEAL = [0.07, 0.36, 0.40, 1.0]
IVORY = [0.94, 0.89, 0.80, 1.0]
BRASS = [0.86, 0.64, 0.24, 1.0]

# ---------------------------------------------------------------------------
# Construction constants (mm)
# ---------------------------------------------------------------------------
RIM_TOP_Z = 115.2
LID_UNDERSIDE_Z = 115.2
LID_PLUG_R = 31.5

SPOUT_P0 = (66.0, 0.0, 46.0)
SPOUT_P1 = (92.0, 0.0, 40.0)
SPOUT_P2 = (91.0, 0.0, 98.0)
SPOUT_P3 = (115.0, 0.0, 122.0)
SPOUT_ROOT_R = 13.5
SPOUT_TIP_R = 5.8
SPOUT_WALL = 1.9
SPOUT_TS = [0.0, 0.06, 0.14, 0.23, 0.33, 0.43, 0.53, 0.63, 0.72, 0.80, 0.87, 0.93, 0.97, 1.0]

HANDLE_P0 = (-45.5, 0.0, 96.0)
HANDLE_P1 = (-145.0, 0.0, 116.0)
HANDLE_P2 = (-150.0, 0.0, 18.0)
HANDLE_P3 = (-64.0, 0.0, 36.0)
HANDLE_R_TOP = 7.2
HANDLE_R_BOTTOM = 6.6


def call(cad: Wright, method: str, **params):
    """Raw bus call helper (keeps every step explicit and replayable)."""
    return cad.call(method, params)


# ---------------------------------------------------------------------------
# Curve / mesh helpers
# ---------------------------------------------------------------------------
def bezier(P0, P1, P2, P3, t: float):
    u = 1.0 - t
    return [
        u**3 * P0[i] + 3 * u * u * t * P1[i] + 3 * u * t * t * P2[i] + t**3 * P3[i]
        for i in range(3)
    ]


def bezier_tangent(P0, P1, P2, P3, t: float):
    u = 1.0 - t
    d = [
        3 * u * u * (P1[i] - P0[i]) + 6 * u * t * (P2[i] - P1[i]) + 3 * t * t * (P3[i] - P2[i])
        for i in range(3)
    ]
    length = math.sqrt(sum(x * x for x in d))
    return [x / length for x in d]


def spout_radius(t: float) -> float:
    """Outer spout radius along the Bezier (slightly eased taper)."""
    return SPOUT_ROOT_R - (SPOUT_ROOT_R - SPOUT_TIP_R) * (t**0.95)


def tube_mesh(stations, ring_count: int):
    """Closed tube mesh from (centre, tangent, radius) stations.

    Ring vertices are laid out in a right-handed frame (world +Y, tangent x +Y,
    tangent), so the winding below is outward-facing. Both ends are closed with
    triangle fans, giving a watertight solid.
    """
    positions = []
    indices = []
    m = ring_count
    for centre, tangent, radius in stations:
        ex = (0.0, 1.0, 0.0)
        ey = (
            tangent[1] * ex[2] - tangent[2] * ex[1],
            tangent[2] * ex[0] - tangent[0] * ex[2],
            tangent[0] * ex[1] - tangent[1] * ex[0],
        )
        for j in range(m):
            th = 2.0 * math.pi * j / m
            c, s = math.cos(th), math.sin(th)
            positions.append(
                [round(centre[k] + radius * (c * ex[k] + s * ey[k]), 4) for k in range(3)]
            )

    def vid(i, j):
        return i * m + (j % m)

    for i in range(len(stations) - 1):
        for j in range(m):
            a, b, c, d = vid(i, j), vid(i + 1, j), vid(i + 1, j + 1), vid(i, j + 1)
            indices.extend([a, d, c, a, c, b])

    start_centre = len(positions)
    positions.append([round(v, 4) for v in stations[0][0]])
    end_centre = len(positions)
    positions.append([round(v, 4) for v in stations[-1][0]])
    last = len(stations) - 1
    for j in range(m):
        indices.extend([start_centre, vid(0, j + 1), vid(0, j)])
        indices.extend([end_centre, vid(last, j), vid(last, j + 1)])
    return positions, indices


def handle_mesh():
    """Smooth 72-segment handle tube with a gentle taper toward the bottom."""
    segments, around = 72, 32
    stations = []
    for i in range(segments + 1):
        t = i / segments
        centre = bezier(HANDLE_P0, HANDLE_P1, HANDLE_P2, HANDLE_P3, t)
        tangent = bezier_tangent(HANDLE_P0, HANDLE_P1, HANDLE_P2, HANDLE_P3, t)
        radius = HANDLE_R_TOP + (HANDLE_R_BOTTOM - HANDLE_R_TOP) * t
        stations.append((centre, tangent, radius))
    return tube_mesh(stations, around)


def spout_bore_mesh():
    """Hollow pouring passage: starts inside the body cavity, follows the
    spout centreline, and exits just past the tip with a 1.9 mm wall."""
    start_t, end_t = 0.0, 1.0
    c0 = bezier(SPOUT_P0, SPOUT_P1, SPOUT_P2, SPOUT_P3, start_t)
    t0 = bezier_tangent(SPOUT_P0, SPOUT_P1, SPOUT_P2, SPOUT_P3, start_t)
    c1 = bezier(SPOUT_P0, SPOUT_P1, SPOUT_P2, SPOUT_P3, end_t)
    t1 = bezier_tangent(SPOUT_P0, SPOUT_P1, SPOUT_P2, SPOUT_P3, end_t)

    # Extend 18 mm back into the cavity and 4 mm past the mouth so the cut
    # opens cleanly without touching either outer surface.
    stations = [
        (
            tuple(c0[k] - t0[k] * 18.0 for k in range(3)),
            t0,
            spout_radius(0.0) - SPOUT_WALL,
        )
    ]
    for t in SPOUT_TS:
        c = bezier(SPOUT_P0, SPOUT_P1, SPOUT_P2, SPOUT_P3, t)
        td = bezier_tangent(SPOUT_P0, SPOUT_P1, SPOUT_P2, SPOUT_P3, t)
        stations.append((tuple(c), td, spout_radius(t) - SPOUT_WALL))
    stations.append(
        (
            tuple(c1[k] + t1[k] * 4.0 for k in range(3)),
            t1,
            spout_radius(1.0) - SPOUT_WALL,
        )
    )
    return tube_mesh(stations, 48)


# ---------------------------------------------------------------------------
# Part 1: hollow body + spout + handle (one fused printable solid)
# ---------------------------------------------------------------------------
def build_body(cad: Wright) -> int:
    doc = cad.document("teapot_body_part", reset=True)

    # ---- revolved shell profile on the XZ plane (u = radius, v = height) ----
    sk = call(cad, "add_sketch", doc=doc, name="body_profile", plane={"datum": {"plane": "xz"}})["entity"]

    def line(p1, p2):
        call(cad, "add_sketch_line", doc=doc, sketch=sk, p1=p1, p2=p2)

    def spline(points):
        call(cad, "add_sketch_spline", doc=doc, sketch=sk, points=points)

    # foot ring and recessed underside
    line([0.0, 2.6], [28.5, 2.6])
    line([28.5, 2.6], [31.5, 0.0])
    line([31.5, 0.0], [44.0, 0.0])
    line([44.0, 0.0], [47.5, 3.5])
    # outer body: belly, shoulder, gently flared neck that turns into the rim
    spline([
        [47.5, 3.5], [57.0, 11.0], [66.0, 25.0], [71.0, 41.0], [72.0, 55.0],
        [69.0, 71.0], [61.5, 87.0], [50.0, 99.0], [40.5, 106.5], [37.0, 110.2],
        [37.1, 111.6], [38.0, 113.4], [39.8, 114.6], [42.0, RIM_TOP_Z],
    ])
    # flat rim (the lid seats on this 4.2 mm-wide band at z = 115.2)
    line([42.0, RIM_TOP_Z], [37.8, RIM_TOP_Z])
    line([37.8, RIM_TOP_Z], [36.6, 114.6])
    # inner cavity wall down to the flat floor, then close on the axis
    spline([
        [36.6, 114.6], [34.8, 111.5], [32.8, 108.2], [33.0, 104.5], [36.5, 100.0],
        [44.5, 93.0], [55.0, 80.0], [60.5, 64.0], [62.0, 49.0], [60.5, 35.0],
        [55.5, 22.0], [47.0, 12.5], [36.0, 7.5], [20.0, 6.2], [0.0, 6.0],
    ])
    line([0.0, 6.0], [0.0, 2.6])

    shell = call(cad, "revolve", doc=doc, sketch=sk, angle_deg=360, axis="y", segments=128,
                 name="body_shell", color=TEAL)["entity"]

    # ---- spout: lofted tapered tube along the Bezier ------------------------
    spout_sketches = []
    for k, t in enumerate(SPOUT_TS):
        c = bezier(SPOUT_P0, SPOUT_P1, SPOUT_P2, SPOUT_P3, t)
        td = bezier_tangent(SPOUT_P0, SPOUT_P1, SPOUT_P2, SPOUT_P3, t)
        s = call(
            cad, "add_sketch", doc=doc, name=f"spout_section_{k:02d}",
            plane={"custom": {
                "origin": [round(v, 4) for v in c],
                "normal": [round(v, 6) for v in td],
                "x_axis": [0, 1, 0],
            }},
        )["entity"]
        call(cad, "add_sketch_circle", doc=doc, sketch=s, center=[0, 0], radius=round(spout_radius(t), 4))
        spout_sketches.append(s)

    spout = call(cad, "loft", doc=doc, sketches=spout_sketches, segments=64,
                 name="spout", color=TEAL)["entity"]

    # ---- handle: smooth swept tube mesh -------------------------------------
    h_pos, h_idx = handle_mesh()
    handle = call(cad, "add_mesh", doc=doc, name="handle", positions=h_pos, indices=h_idx,
                  color=TEAL)["entity"]

    # ---- fuse body + spout + handle, then bore the pouring passage ----------
    fused = call(cad, "boolean", doc=doc, op="union", entities=[shell, spout, handle],
                 name="teapot_body_fused", color=TEAL)["entity"]

    b_pos, b_idx = spout_bore_mesh()
    bore = call(cad, "add_mesh", doc=doc, name="spout_bore_cutter", positions=b_pos, indices=b_idx,
                color=[0.5, 0.5, 0.5, 1.0])["entity"]

    body = call(cad, "boolean", doc=doc, op="difference", entities=[fused, bore],
                name="teapot_body", color=TEAL)["entity"]

    # Keep only the finished solid in the part document.
    for eid in (shell, spout, handle, fused, bore):
        call(cad, "delete", doc=doc, entity=eid)

    call(cad, "set_material", doc=doc, entity=body, material="petg")
    return doc


# ---------------------------------------------------------------------------
# Part 2: lid with plug, flange, dome and finial
# ---------------------------------------------------------------------------
def build_lid(cad: Wright) -> int:
    doc = cad.document("teapot_lid_part", reset=True)

    # ---- lid body ------------------------------------------------------------
    sk = call(cad, "add_sketch", doc=doc, name="lid_profile", plane={"datum": {"plane": "xz"}})["entity"]

    def line(p1, p2):
        call(cad, "add_sketch_line", doc=doc, sketch=sk, p1=p1, p2=p2)

    # plug bottom -> plug side -> flange underside -> flange side -> rounded edge
    line([0.0, 110.0], [LID_PLUG_R, 110.0])
    line([LID_PLUG_R, 110.0], [LID_PLUG_R, LID_UNDERSIDE_Z])
    line([LID_PLUG_R, LID_UNDERSIDE_Z], [45.5, LID_UNDERSIDE_Z])
    line([45.5, LID_UNDERSIDE_Z], [45.5, 119.2])
    line([45.5, 119.2], [44.5, 120.4])
    # shallow dome down to the axis
    call(cad, "add_sketch_spline", doc=doc, sketch=sk, points=[
        [44.5, 120.4], [42.2, 122.1], [38.2, 124.8], [32.0, 127.3],
        [24.0, 129.3], [15.0, 130.4], [7.0, 130.75], [0.0, 130.8],
    ])
    line([0.0, 130.8], [0.0, 110.0])

    lid = call(cad, "revolve", doc=doc, sketch=sk, angle_deg=360, axis="y", segments=128,
               name="lid", color=IVORY)["entity"]

    # ---- turned finial (brass) ----------------------------------------------
    ksk = call(cad, "add_sketch", doc=doc, name="knob_profile", plane={"datum": {"plane": "xz"}})["entity"]

    def kline(p1, p2):
        call(cad, "add_sketch_line", doc=doc, sketch=ksk, p1=p1, p2=p2)

    kline([0.0, 130.3], [5.2, 130.3])
    kline([5.2, 130.3], [5.2, 131.7])
    kline([5.2, 131.7], [3.3, 132.2])
    call(cad, "add_sketch_spline", doc=doc, sketch=ksk, points=[
        [3.3, 132.2], [2.9, 134.2], [4.2, 136.0], [7.2, 137.6], [8.8, 139.8],
        [8.6, 142.4], [6.8, 144.8], [3.8, 146.8], [0.0, 147.8],
    ])
    kline([0.0, 147.8], [0.0, 130.3])

    knob = call(cad, "revolve", doc=doc, sketch=ksk, angle_deg=360, axis="y", segments=96,
                name="knob", color=BRASS)["entity"]

    call(cad, "set_material", doc=doc, entity=lid, material="pla")
    call(cad, "set_material", doc=doc, entity=knob, material="pla")
    return doc


# ---------------------------------------------------------------------------
# Assembly + delivery
# ---------------------------------------------------------------------------
def build_assembly(cad: Wright, body_doc: int, lid_doc: int) -> int:
    asm = cad.document("teapot", reset=True)

    call(cad, "import_part", **{"doc": asm, "from": body_doc, "name": "body"})
    call(cad, "import_part", **{"doc": asm, "from": lid_doc, "name": "lid"})

    body_inst = call(cad, "add_instance", doc=asm, part="body", name="body")["instance"]
    lid_inst = call(cad, "add_instance", doc=asm, part="lid", name="lid")["instance"]

    # Useful named attachment points for downstream assembly work.
    call(cad, "add_connector", doc=asm, instance=body_inst, name="lid_seat",
         point=[0, 0, RIM_TOP_Z], axis=[0, 0, 1])
    call(cad, "add_connector", doc=asm, instance=body_inst, name="spout_outlet",
         point=list(SPOUT_P3), axis=[0.70710678, 0, 0.70710678])
    call(cad, "add_connector", doc=asm, instance=lid_inst, name="knob_top",
         point=[0, 0, 147.8], axis=[0, 0, 1])
    return asm


def main() -> None:
    cad = Wright.open()
    body_doc = build_body(cad)
    lid_doc = build_lid(cad)
    asm = build_assembly(cad, body_doc, lid_doc)

    source_text = Path(__file__).read_text(encoding="utf-8") if "__file__" in globals() else None
    source = {"language": "python", "text": source_text} if source_text else None

    # Part files (for reuse / inspection) and the clean assembly deliverables.
    part_source = {"source": source} if source else {}
    call(cad, "save_document", doc=body_doc, path="teapot_body.wcad", **part_source)
    call(cad, "save_document", doc=lid_doc, path="teapot_lid.wcad", **part_source)
    call(cad, "export_stl", doc=asm, path="teapot.stl")
    call(cad, "export_3mf", doc=asm, path="teapot.3mf")
    call(cad, "render_offscreen", doc=asm, width=1100, height=820,
         eye=[220, -365, 205], target=[-6, 0, 72], fov_deg=34, path="teapot_hero.png")
    save_args = {"doc": asm, "path": "teapot.wcad"}
    if source is not None:
        save_args["source"] = source
    call(cad, "save_document", **save_args)

    # Truth checks on the deliverable assembly.
    report = call(cad, "validate", doc=asm, entities=[e["id"] for e in call(cad, "get_scene", doc=asm)["entities"]])
    print(f"teapot: {len(report['solids'])} solids, ok={report['ok']}, "
          f"volume={report['totals']['volume']:.0f} mm^3")
    for s in report["solids"]:
        print(f"  {s['name']}: {'OK' if s['ok'] else 'FAIL'}, {s['tris']} tris, "
              f"volume {s['volume']:.0f} mm^3, printable={s['print']['printable']}")


if __name__ == "__main__":
    main()
