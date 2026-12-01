#!/usr/bin/env python3
"""Out-front bike computer mount for a 31.8 mm road handlebar.

Single printed part: split bar clamp (one M5 bolt) + out-front arm ending in a
Garmin-compatible quarter-turn cradle.

Run `python mount.py` to rebuild the document and write mount.stl / mount.wcad.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "python"))

from wright import Wright  # noqa: E402

DOC = "handlebar_mount"
HERE = Path(__file__).resolve().parent

GREY = (0.62, 0.64, 0.67, 1.0)

# ---------------------------------------------------------------- parameters
P = {
    # bar clamp
    "bar_d": 31.8,       # handlebar clamp diameter (road "oversize")
    "bore_clr": 0.3,     # radial print clearance in the bore
    "wall": 3.5,         # clamp wall thickness
    "clamp_w": 16.0,     # clamp width along the bar
    "slit_w": 1.8,       # clamp gap closed by the bolt
    "bolt_d": 5.0,       # M5 bolt
    "bolt_y": -23.0,     # bolt position behind the bar
    "ear_r": 8.0,
    # arm
    "arm_w": 20.0,
    "arm_z": 15.0,       # arm underside height at the clamp
    "arm_root_y": 10.0,  # where the arm leaves the clamp
    # cradle
    "floor_z": 22.0,     # cradle floor / arm top
    "head_z": 19.0,      # underside of the cradle plate
    "head_r": 17.5,      # cradle outside radius (Ø35)
    "head_cy": 52.0,
    "lip_in_r": 13.0,    # Ø26 lip opening
    "lip_bot": 23.8,     # 1.8 slot above the floor
    "top_z": 25.5,
    "tab_w": 11.0,
    "notch_clr": 0.4,
    "bed_flat_z": -18.76,  # bottom land the print stands on
    "head_chamfer": 1.0,   # bevel under the cradle plate

    # detent: a spring tongue cut into the cradle floor, carrying a ramp that the
    # device's tab rides over on the last few degrees of the quarter turn.
    # Tuned as a rib: deep in the bending direction (3 mm floor) but thin across,
    # so it springs in Z without a thin membrane that is awkward to print.
    "det_rib_x0": 12.5,    # tongue inner edge (radial)
    "det_rib_x1": 13.7,    # tongue outer edge  (under the lip band 13..14.5)
    "det_root_y": -7.0,    # continuous with the floor here
    "det_tip_y": 7.0,      # free end
    "det_slot": 0.8,       # width of the cut that frees the tongue
    "det_crest_y": 4.8,    # ramp crest, local to the cradle centre (+Y = entry side)
    "det_bump_h": 0.4,     # crest height above the floor = size of the click
    "det_bump_x0": 12.5,   # ramp ridge, runs radially under the tab
    "det_bump_x1": 13.7,
}


def build(cad) -> int:
    doc = cad.document(DOC, reset=True)
    for name, value in P.items():
        cad.set_parameter(doc, name, value)

    bore_r = "bar_d/2+bore_clr"
    ring_r = f"{bore_r}+wall"
    cad.set_parameter(doc, "bore_r", bore_r)
    cad.set_parameter(doc, "ring_r", ring_r)

    def cyl(name, c, r, h):
        return cad.add_cylinder(doc, name=name, center=c, radius=r, height=h, color=GREY)["entity"]

    def box(name, c, s):
        return cad.add_box(doc, name=name, center=c, size=s, color=GREY)["entity"]

    def axis_x(e):
        cad.transform(doc, e, rotation_deg=(0, 90, 0))

    # ---- solids
    ring = cyl("ring", (0, 0, 0), "ring_r", "clamp_w")
    axis_x(ring)

    # arm + head, one silhouette: underside tapers up into the cradle plate
    sk = cad.add_sketch(doc, name="arm_profile", plane="yz")["entity"]
    pts = [("arm_root_y", "arm_z"),
           ("head_cy-head_r", "head_z"),
           ("head_cy+14", "head_z"),
           ("head_cy+14", "floor_z"),
           ("arm_root_y", "floor_z")]
    for i in range(len(pts)):
        p1, p2 = pts[i], pts[(i + 1) % len(pts)]
        cad.add_sketch_line(doc, sk, p1, p2)
    arm = cad.extrude(doc, sk, "arm_w", name="arm", color=GREY)["entity"]
    cad.transform(doc, arm, translation=("-arm_w/2", 0, 0)) 

    head = cyl("head", (0, "head_cy", "floor_z-1.5"), "head_r", 3)
    cad.chamfer(doc, head, "head_chamfer", edges={"normals": [[0, 0, -1]]})
    wall_o = cyl("wall_o", (0, "head_cy", "(floor_z+top_z)/2"), "head_r", "top_z-floor_z")
    lip_o = cyl("lip_o", (0, "head_cy", "(lip_bot+top_z)/2"), "head_r", "top_z-lip_bot")

    ear_up = cyl("ear_up", (0, "bolt_y", 4.25), "ear_r", 6.7)
    ear_dn = cyl("ear_dn", (0, "bolt_y", -4.25), "ear_r", 6.7)

    body = cad.boolean(doc, "union",
                       [ring, arm, head, wall_o, lip_o, ear_up, ear_dn],
                       name="mount")["entity"]

    # ---- cutters
    bore = cyl("bore_cut", (0, 0, 0), "bore_r", 60)
    axis_x(bore)

    wall_in = cyl("wall_in", (0, "head_cy", "(floor_z+top_z+1)/2"),
                  "lip_in_r+1.5", "top_z+1-floor_z")
    lip_in = cyl("lip_in", (0, "head_cy", "(lip_bot+top_z+1)/2"),
                 "lip_in_r", "top_z+1-lip_bot")

    # entry notches, 180 deg apart, front and back of the cradle
    notch_y = "head_cy+14.75"
    notch1 = box("notch1", (0, notch_y, "(floor_z+top_z)/2+0.1"),
                 ("tab_w+notch_clr", 9.5, "top_z-floor_z+0.3"))
    notch2 = box("notch2", (0, "head_cy-14.75", "(floor_z+top_z)/2+0.1"),
                 ("tab_w+notch_clr", 9.5, "top_z-floor_z+0.3"))

    bolt = cyl("bolt_hole", (0, "bolt_y", 0), "bolt_d/2+0.2", 30)
    cbore = cyl("cbore", (0, "bolt_y", 5.3), "bolt_d/2+2.4", 4.6)
    slit = box("slit", (0, "bolt_y", 0), (26, 22, "slit_w"))

    bed = box("bed", (0, 0, "bed_flat_z-21"), (90, 180, 42))

    # detent tongue: a U-shaped slot frees a thin rib of the floor; the root
    # (lower Y) stays attached, so the free end can spring down under the tab
    mid_y = "(det_tip_y+det_root_y)/2"
    len_y = "det_tip_y-det_root_y+2*det_slot"
    det_in = box("det_slot_in", ("det_rib_x0-det_slot/2", f"head_cy+{mid_y}", 20.0),
                 ("det_slot", len_y, 4.06))
    det_out = box("det_slot_out", ("det_rib_x1+det_slot/2", f"head_cy+{mid_y}", 20.0),
                  ("det_slot", len_y, 4.06))
    det_end = box("det_slot_end", ("(det_rib_x0+det_rib_x1)/2+det_slot/2",
                                   "head_cy+det_tip_y+det_slot/2", 20.0),
                  ("det_rib_x1-det_rib_x0+2*det_slot", "det_slot", 4.06))

    cut = cad.boolean(doc, "difference",
                      [body, bore, wall_in, lip_in, notch1, notch2,
                       bolt, cbore, slit, bed, det_in, det_out, det_end],
                      name="mount")["entity"]

    # ---- detent ramp: a ridge embossed on the freed tongue, thick enough to
    # merge into it but not to bridge the slot.  Gentle climb from +Y, steep
    # drop on the far side: the tab holds it down for the last few degrees and
    # it pops up behind the tab when the device is locked.
    dsk = cad.add_sketch(doc, name="detent_profile", plane="yz")["entity"]
    # the ramp's foot sits on the tongue's edge, so the feather edge is a boundary
    dpts = [("head_cy+det_tip_y", "floor_z"),
            ("head_cy+det_crest_y", "floor_z+det_bump_h"),
            ("head_cy+det_crest_y-0.3", "floor_z"),
            ("head_cy+det_crest_y-0.3", "floor_z-0.6"),
            ("head_cy+det_tip_y", "floor_z-0.6")]
    for i in range(len(dpts)):
        cad.add_sketch_line(doc, dsk, dpts[i], dpts[(i + 1) % len(dpts)])
    bump = cad.extrude(doc, dsk, "det_bump_x1-det_bump_x0", name="detent_bump",
                       color=GREY)["entity"]
    cad.transform(doc, bump, translation=("det_bump_x0", 0, 0))
    solid = cad.boolean(doc, "union", [cut, bump], name="mount")["entity"]

    # ---- tidy: drop the construction sources, keep the result
    for e in (ring, arm, head, wall_o, lip_o, ear_up, ear_dn,
              bore, wall_in, lip_in, notch1, notch2, bolt, cbore, slit, bed,
              det_in, det_out, det_end, bump, dsk, cut, body):
        cad.delete(doc, e)
    # anything still in the scene besides the result is construction leftovers
    for e in cad.get_scene(doc)["entities"]:
        if e["id"] != solid:
            cad.delete(doc, e["id"])
    return solid


def main() -> None:
    with Wright.open() as cad:
        solid = build(cad)
        doc = cad.document(DOC)

        # drop it onto the bed, centred in X/Y (transform places the bbox centre)
        b = cad.validate(doc, entities=[solid])["solids"][0]["bbox"]
        cad.transform(doc, solid, translation=(0, 0, (b["max"][2] - b["min"][2]) / 2))
        cad.set_material(doc, solid, "asa")

        rep = cad.validate(doc, entities=[solid], overhang_angle_deg=45,
                           layer_height_mm=0.2, min_feature_mm=0.8)
        s = rep["solids"][0]
        p = s["print"]
        print(f"watertight={s['watertight']} printable={s['printable']} "
              f"min_wall={s['min_wall']:.2f} vol={s['volume'] / 1000:.1f}cm3")
        print(f"bbox {s['bbox']['min']} -> {s['bbox']['max']}")
        print(f"overhang {p['overhang_fraction'] * 100:.0f}%  bridge<= {p['max_bridge_span']:.1f}mm  "
              f"on_bed={p['first_layer']['on_bed']} contact={p['first_layer']['contact_area']:.0f}mm2")

        # detent spring: a rectangular leaf, so the click is easy to predict
        w = P["det_rib_x1"] - P["det_rib_x0"]
        t = P["floor_z"] - P["head_z"]
        L = P["det_crest_y"] - (P["det_root_y"] - P["det_slot"])
        E = 2000.0  # ASA, first-order
        I = w * t ** 3 / 12
        k = 3 * E * I / L ** 3
        d = P["det_bump_h"]
        print(f"detent leaf {w:.1f} x {t:.1f} x {L:.1f} mm: k={k:.1f} N/mm, "
              f"click at {d}mm = {k * d:.1f} N, peak stress {3 * E * t * d / (2 * L ** 2):.0f} MPa")

        cad.export_stl(doc, str(HERE / "mount.stl"), entities=[solid])
        cad.export_3mf(doc, str(HERE / "mount.3mf"), entities=[solid])
        cad.save_document(doc, str(HERE / "mount.wcad"),
                          source={"language": "python", "text": Path(__file__).read_text()})

        cad.export_drawing(doc, str(HERE / "mount_drawing.svg"), format="svg",
                           views=["front", "top", "right", "iso"], dimensions=True,
                           balloons=False, title="Out-front computer mount, 31.8 mm bar")

        out = Path("/tmp/opencode")
        out.mkdir(parents=True, exist_ok=True)
        c = (0, 20, 20)
        # render from a replay of the saved file: deleting construction sketches
        # leaves their wires in the live engine's render cache
        fresh = cad.open_document(str(HERE / "mount.wcad"), name="render")["doc"]
        cad.render_offscreen(fresh, 1100, 760, path=str(out / "m_iso.png"))
        cad.render_offscreen(fresh, 1100, 760, eye=(190, 10, 30), target=c,
                             path=str(out / "m_side.png"), ortho=True)
        cad.render_offscreen(fresh, 900, 900, eye=(0, 20, 300), target=c, up=(0, 1, 0),
                             path=str(out / "m_top.png"), ortho=True)
        cad.render_offscreen(fresh, 1000, 750, eye=(55, 20, 78), target=(0, 32.7, 40),
                             path=str(HERE / "docs_cradle.png"))
        cad.close_document(fresh)
        print("wrote mount.stl mount.3mf mount.wcad mount_drawing.svg")


if __name__ == "__main__":
    main()
