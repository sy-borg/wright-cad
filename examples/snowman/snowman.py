"""Build the Wright CAD Christmas snowman mascot.

The public ``wright`` client attaches to the shared engine when one is running
(``wright up`` / the MCP server), otherwise it starts a private one. The script
is idempotent: it resets the ``snowman`` document and rebuilds every piece.

Outputs, next to this script:
  snowman.3mf    multi-object, per-colour build in assembled coordinates
  snowman.stl    single fused mesh (snowman + gift) for one-material printing
  snowman.wcad   replayable snapshot with this script embedded as the recipe
  snowman_hero.png, snowman_front.png

Usage: .venv/bin/python examples/snowman/snowman.py
"""

import base64
import math
import os

from wright import Wright

OUT = os.path.dirname(os.path.abspath(__file__))

SNOW = (0.93, 0.96, 1.0, 1.0)
BLACK = (0.07, 0.07, 0.09, 1.0)
HAT_BLACK = (0.09, 0.09, 0.11, 1.0)
SCARF_RED = (0.78, 0.07, 0.10, 1.0)
GIFT_RED = (0.80, 0.07, 0.10, 1.0)
BERRY_RED = (0.84, 0.06, 0.09, 1.0)
HOLLY_GREEN = (0.10, 0.50, 0.19, 1.0)
CARROT = (1.0, 0.42, 0.05, 1.0)
GOLD = (1.0, 0.72, 0.12, 1.0)
TWIG_BROWN = (0.42, 0.25, 0.12, 1.0)
BLUSH_PINK = (1.0, 0.52, 0.60, 1.0)
TOOL_GREY = (0.5, 0.5, 0.5, 1.0)
TOOL_RED = (1.0, 0.0, 0.0, 1.0)


def main() -> None:
    cad = Wright.open()
    doc = cad.document("snowman", reset=True)

    # --- small helpers ----------------------------------------------------
    def sphere(name, center, radius, color, segments=32):
        return cad.add_sphere(
            doc, name=name, center=center, radius=radius,
            segments=segments, color=color,
        )["entity"]

    def cyl(name, center, radius, height, color, segments=48):
        return cad.add_cylinder(
            doc, name=name, center=center, radius=radius, height=height,
            segments=segments, color=color,
        )["entity"]

    def box(name, center, size, color):
        return cad.add_box(doc, name=name, center=center, size=size, color=color)["entity"]

    def union(name, parts, color):
        merged = cad.boolean(doc, "union", parts, name=name, color=color)["entity"]
        for part in parts:
            cad.delete(doc, part)
        return merged

    def difference(name, base, cutters, color):
        merged = cad.boolean(doc, "difference", [base, *cutters], name=name, color=color)["entity"]
        cad.delete(doc, base)
        for cutter in cutters:
            cad.delete(doc, cutter)
        return merged

    def cyl_between(name, a, b, radius, color, segments=24):
        """A cylinder whose local +Z runs from point ``a`` to point ``b``."""
        dx, dy, dz = (b[i] - a[i] for i in range(3))
        length = (dx * dx + dy * dy + dz * dz) ** 0.5
        mid = [(a[i] + b[i]) / 2.0 for i in range(3)]
        ry = math.degrees(math.acos(dz / length))
        rz = math.degrees(math.atan2(dy, dx))
        part = cyl(name, mid, radius, round(length, 4), color, segments=segments)
        cad.transform(doc, part, rotation_deg=(0.0, round(ry, 4), round(rz, 4)))
        return part

    # --- snow body: three stacked spheres with a flat printable foot ------
    base = sphere("base_snow", (0, 0, 32), 38, SNOW, segments=48)
    mid = sphere("mid_snow", (0, 0, 80), 28, SNOW, segments=48)
    head = sphere("head_snow", (0, 0, 115), 21, SNOW, segments=48)
    stack = union("snow_stack", [base, mid, head], SNOW)
    foot_cut = box("bottom_cut_tool", (0, 0, -10), (140, 140, 20), TOOL_RED)
    body = difference("snow_body", stack, [foot_cut], SNOW)

    # --- top hat with a red band and a holly sprig ------------------------
    brim = cyl("hat_brim", (0, 0, 137), 25, 4, HAT_BLACK)
    crown = cyl("hat_crown", (0, 0, 153.5), 17, 34, HAT_BLACK)
    union("black_top_hat", [brim, crown], HAT_BLACK)

    band_outer = cyl("band_outer", (0, 0, 143), 19.0, 6, SCARF_RED, segments=64)
    band_inner = cyl("band_inner", (0, 0, 143), 16.8, 12, TOOL_GREY, segments=64)
    difference("red_hat_band", band_outer, [band_inner], SCARF_RED)

    leaf_a = sphere("leaf_a", (-3.8, -18.3, 146.0), 5, HOLLY_GREEN)
    cad.transform(doc, leaf_a, scale=(0.68, 0.42, 1.3), rotation_deg=(0, 38, 0))
    leaf_b = sphere("leaf_b", (3.8, -18.3, 146.0), 5, HOLLY_GREEN)
    cad.transform(doc, leaf_b, scale=(0.68, 0.42, 1.3), rotation_deg=(0, -38, 0))
    union("holly_leaves", [leaf_a, leaf_b], HOLLY_GREEN)

    berries = [
        sphere("berry_a", (0, -20.2, 143.9), 2.2, BERRY_RED, segments=24),
        sphere("berry_b", (-3.0, -19.8, 142.4), 2.2, BERRY_RED, segments=24),
        sphere("berry_c", (3.0, -19.8, 142.4), 2.2, BERRY_RED, segments=24),
    ]
    union("holly_berries", berries, BERRY_RED)

    # --- chunky red scarf: solid collar, tilted tail, four fringe tabs ----
    collar = cyl("scarf_collar", (0, 0, 101), 29, 9, SCARF_RED, segments=64)
    tail = box("scarf_tail", (-12, -26, 84), (13, 5, 38), SCARF_RED)
    cad.transform(doc, tail, rotation_deg=(8, 0, 8))
    fringes = [
        box("fringe_1", (-17.17, -23.35, 62.4), (2.6, 4.5, 6.5), SCARF_RED),
        box("fringe_2", (-13.97, -23.35, 62.4), (2.6, 4.5, 6.5), SCARF_RED),
        box("fringe_3", (-10.77, -23.35, 62.4), (2.6, 4.5, 6.5), SCARF_RED),
        box("fringe_4", (-7.57, -23.35, 62.4), (2.6, 4.5, 6.5), SCARF_RED),
    ]
    union("red_scarf", [collar, tail, *fringes], SCARF_RED)

    # --- carrot nose: a tapered circular sweep pointing out of the face ---
    nose_profile = cad.add_sketch(
        doc, name="nose_profile", plane={"datum": {"plane": "xy"}}
    )["entity"]
    cad.add_sketch_circle(doc, nose_profile, center=(0, 0), radius=4.2)
    cad.sweep(
        doc, nose_profile,
        path={"polyline": {"points": [[0, -18.0, 117.5], [0, -40.5, 115.6]], "closed": False}},
        scale_end=0.43, name="carrot_nose", color=CARROT,
    )

    # --- coal smile: a tiny tube swept along a curve on the head ----------
    smile_profile = cad.add_sketch(
        doc, name="smile_profile", plane={"datum": {"plane": "xy"}}
    )["entity"]
    cad.add_sketch_circle(doc, smile_profile, center=(0, 0), radius=1.5)
    smile_points = []
    for x in (-8.2, -5.8, -3.0, 0.0, 3.0, 5.8, 8.2):
        z = 110.6 + 2.2 * (x / 8.2) ** 2
        y = -(21.0 ** 2 - x * x - (z - 115.0) ** 2) ** 0.5 - 0.1
        smile_points.append([round(x, 3), round(y, 3), round(z, 3)])
    cad.sweep(
        doc, smile_profile,
        path={"polyline": {"points": smile_points, "closed": False}},
        name="coal_smile", color=BLACK,
    )

    # --- face details and buttons (each a solid coal/cheek piece) ---------
    sphere("coal_eye_left", (-7.2, -19.3, 120.5), 3.1, BLACK)
    sphere("coal_eye_right", (7.2, -19.3, 120.5), 3.1, BLACK)
    for name, x in (("rosy_cheek_left", -13.0), ("rosy_cheek_right", 13.0)):
        cheek = sphere(name, (x, -16.0, 115.8), 3.6, BLUSH_PINK)
        cad.transform(doc, cheek, scale=(1.0, 0.45, 0.75))
    for name, z, y in (
        ("coal_button_1", 74.0, -26.45),
        ("coal_button_2", 84.0, -26.81),
        ("coal_button_3", 94.0, -23.35),
    ):
        sphere(name, (0.0, y, z), 3.0, BLACK)

    # --- twig arms: two-segment branches with two upward fingers each -----
    left_arm = [
        cyl_between("left_main_a", (-23, 0, 89), (-43, -1, 96), 2.7, TWIG_BROWN),
        cyl_between("left_main_b", (-43, -1, 96), (-63, -2, 107), 2.7, TWIG_BROWN),
        cyl_between("left_finger_a", (-44, -1, 96.5), (-42, -1, 113), 2.1, TWIG_BROWN),
        cyl_between("left_finger_b", (-53, -1.5, 101.5), (-67, -2, 114), 2.1, TWIG_BROWN),
    ]
    union("twig_arm_left", left_arm, TWIG_BROWN)
    right_arm = [
        cyl_between("right_main_a", (23, 0, 90), (43, -1, 95), 2.7, TWIG_BROWN),
        cyl_between("right_main_b", (43, -1, 95), (63, -2, 104), 2.7, TWIG_BROWN),
        cyl_between("right_finger_a", (44, -1, 95.5), (47, -1, 112), 2.1, TWIG_BROWN),
        cyl_between("right_finger_b", (54, -1.5, 98.5), (68, -2, 111), 2.1, TWIG_BROWN),
    ]
    union("twig_arm_right", right_arm, TWIG_BROWN)

    # --- wrapped Christmas gift sitting beside the snowman ----------------
    gift = box("gift_box", (42, -27, 12), (26, 24, 24), GIFT_RED)
    cad.transform(doc, gift, rotation_deg=(0, 0, 12))
    wrap_x = box("ribbon_wrap_x", (42, -27, 12.3), (26.8, 5, 24.6), GOLD)
    cad.transform(doc, wrap_x, rotation_deg=(0, 0, 12))
    wrap_y = box("ribbon_wrap_y", (42, -27, 12.3), (5, 24.8, 24.6), GOLD)
    cad.transform(doc, wrap_y, rotation_deg=(0, 0, 12))
    bow_l = sphere("bow_loop_left", (37.6, -27.5, 26.7), 4.2, GOLD)
    cad.transform(doc, bow_l, scale=(1.15, 0.55, 0.55), rotation_deg=(0, 28, 12))
    bow_r = sphere("bow_loop_right", (46.4, -27.5, 26.7), 4.2, GOLD)
    cad.transform(doc, bow_r, scale=(1.15, 0.55, 0.55), rotation_deg=(0, -28, 12))
    knot = sphere("bow_knot", (42, -27.5, 25.7), 2.4, GOLD)
    union("gift_ribbon", [wrap_x, wrap_y, bow_l, bow_r, knot], GOLD)

    # --- verify, render, export ------------------------------------------
    scene = cad.get_scene(doc)
    solids = [e for e in scene["entities"] if e.get("sketch") is None]
    solid_ids = [e["id"] for e in solids]
    report = cad.validate(
        doc, min_wall_mm=1.5, overhang_angle_deg=45, layer_height_mm=0.2,
        min_feature_mm=2.0, bridge_angle_deg=45,
    )
    print(
        f"solids: {len(solids)}  tris: {sum(s['tris'] for s in report['solids'])}  "
        f"validate: ok={report['ok']} printable={report['printable']}"
    )
    for solid in report["solids"]:
        print(
            f"  {solid['name']:<18} ok={solid['ok']} watertight={solid['watertight']} "
            f"shells={solid['print']['shells'].__len__()} "
            f"vol={solid['volume']:.0f} mm3 min_feature={solid['print']['min_feature']:.2f} mm"
        )
    assert report["ok"], "every piece must be a watertight, non-self-intersecting solid"

    props = cad.mass_properties(doc, entities=solid_ids, material="pla")
    bbox = props["assembly"]["bbox"]
    size = [bbox["max"][i] - bbox["min"][i] for i in range(3)]
    print(
        f"PLA mass: {props['assembly']['mass_g']:.1f} g  "
        f"assembled bbox: {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} mm"
    )

    views = {
        "hero": dict(
            width=1000, height=1000, eye=(170.0, -370.0, 175.0),
            target=(12.0, 0.0, 82.0), up=(0.0, 0.0, 1.0), fov_deg=34.0,
        ),
        "front": dict(
            width=900, height=900, eye=(0.0, -420.0, 100.0),
            target=(10.0, 0.0, 84.0), up=(0.0, 0.0, 1.0), fov_deg=34.0,
        ),
    }
    for label, view in views.items():
        path = os.path.join(OUT, f"snowman_{label}.png")
        result = cad.render_offscreen(doc, background=(0.95, 0.96, 0.98, 1.0), path=path, **view)
        assert base64.b64decode(result["png_base64"])[:8] == b"\x89PNG\r\n\x1a\n"
        print(f"render {label:<5} -> {path} ({os.path.getsize(path)} bytes)")

    mf = os.path.join(OUT, "snowman.3mf")
    result = cad.export_3mf(doc, mf, entities=solid_ids)
    print(f"3mf -> {mf} ({result['objects']} objects, {result['bytes']} bytes)")

    with open(__file__, encoding="utf-8") as fh:
        source = {"language": "python", "text": fh.read()}
    wcad = os.path.join(OUT, "snowman.wcad")
    result = cad.save_document(doc, wcad, source=source)
    print(f"wcad -> {wcad} ({result['bytes']} bytes)")

    # One-material STL: reopen the saved snapshot in a scratch document, fuse
    # every piece into one mesh, and export only the fused body.
    tmp = cad.open_document(wcad, name="snowman_stl_scratch")["doc"]
    fused = cad.fuse_mesh(tmp, solid_ids, name="snowman_fused", color=SNOW)["entity"]
    fused_report = cad.validate(
        tmp, entities=[fused], min_wall_mm=1.5, overhang_angle_deg=45,
        layer_height_mm=0.2, min_feature_mm=2.0, bridge_angle_deg=45,
    )
    shell_rows = fused_report["solids"][0]["print"]["shells"]
    print(
        f"fused STL mesh: ok={fused_report['ok']} shells={len(shell_rows)} "
        f"(outer={sum(1 for s in shell_rows if s['outer'])}, "
        f"cavities={sum(1 for s in shell_rows if s['cavity'])})"
    )
    stl = os.path.join(OUT, "snowman.stl")
    result = cad.export_stl(tmp, stl, entities=[fused])
    print(f"stl -> {stl} ({result['tris']} tris, {result['bytes']} bytes)")
    cad.close_document(tmp)


if __name__ == "__main__":
    main()
