"""A one-piece, 3D-printable racing bottle cage.

The cage is a 280 degree C-frame: a bottom cradle, a top ring, a broad back
spine with the two M5 mounting bosses, and two front fingers left and right of
the 80 degree front gap.  The big diamond windows keep the bottle visible and
the frame light; the front gap and the diamond through the back spine let you
see straight through the part.  It is a top-load cage: the bottle drops through
the top ring and sits on the drained cradle.

The frame is built the print-friendly way: one tube shell, then the gap and
the windows are *cut* out of it.  Removing material avoids the coincident
surfaces that make a manifold union of separate rails non-manifold, and it
leaves broad, smoothly blended front fingers and back spine.

Everything is parametric.  ``bottle_d`` and ``clearance`` set the bore,
``wall``/``height``/``wrap_deg`` the frame, and ``mount_pitch`` the standard
64 mm boss spacing.  Print upright in PETG: 2.0 mm walls, 0.2 mm layers, five
perimeters, no supports.

Usage: .venv/bin/python examples/bottle_cage.py
Writes examples/bottle_cage/{bottle_cage.stl, bottle_cage.3mf,
bottle_cage.wcad, iso.png, front.png, side.png, top.png, detail.png,
fit.png}.
"""

import base64
import os
import sys

sys.path.insert(0, "python")  # noqa: E402

from wright import Wright  # noqa: E402

OUT = os.path.join("examples", "bottle_cage")

# Racing blue.  The renderer's key light lifts it toward cobalt.
BLUE = (0.10, 0.36, 0.88, 1.0)

# Print settings used by the preflight report.
MIN_WALL = 1.2
LAYER = 0.2


def _annulus(cad, doc, name, r_in, r_out, z0, height):
    """A full circular tube: outer circle with a nested inner hole."""
    sk = cad.add_sketch(doc, name, plane="xy", offset=z0)["entity"]
    cad.add_sketch_circle(doc, sk, (0, 0), r_out)
    cad.add_sketch_circle(doc, sk, (0, 0), r_in)
    solid = cad.extrude(doc, sk, height, name=name)["entity"]
    return sk, solid


def _wedge(cad, doc, name, center, half, radius, z0, height):
    """A triangular prism subtending ``2*half`` degrees, from the origin.

    Used as the sector cutter for the front loading gap.  All coordinates are
    expressions, so the gap follows the knobs.
    """
    sk = cad.add_sketch(doc, name, plane="xy", offset=z0)["entity"]
    a0 = f"({center}) - ({half})"
    a1 = f"({center}) + ({half})"
    x0, y0 = f"({radius})*cos({a0})", f"({radius})*sin({a0})"
    x1, y1 = f"({radius})*cos({a1})", f"({radius})*sin({a1})"
    cad.add_sketch_line(doc, sk, (0, 0), (x0, y0))
    cad.add_sketch_line(doc, sk, (x0, y0), (x1, y1))
    cad.add_sketch_line(doc, sk, (x1, y1), (0, 0))
    solid = cad.extrude(doc, sk, height, name=name)["entity"]
    return sk, solid


def _diamond(cad, doc, name, plane, offset, points, height):
    """A closed diamond cutter on a datum plane, extruded along its normal."""
    sk = cad.add_sketch(doc, name, plane=plane, offset=offset)["entity"]
    for i in range(len(points)):
        cad.add_sketch_line(doc, sk, points[i], points[(i + 1) % len(points)])
    return sk, cad.extrude(doc, sk, height, name=name)["entity"]


def main() -> None:
    os.makedirs(OUT, exist_ok=True)
    stl = os.path.abspath(os.path.join(OUT, "bottle_cage.stl"))
    mf = os.path.abspath(os.path.join(OUT, "bottle_cage.3mf"))
    doc_path = os.path.abspath(os.path.join(OUT, "bottle_cage.wcad"))

    cad = Wright.open()
    doc = cad.document("bottle_cage", reset=True)

    # --- knobs -------------------------------------------------------------
    for name, value, desc, unit in [
        ("bottle_d", 74.0, "bottle body diameter", "mm"),
        ("clearance", 0.30, "radial clearance around the bottle", "mm"),
        ("wall", 2.00, "wall thickness", "mm"),
        ("height", 145.0, "overall cage height", "mm"),
        ("wrap_deg", 280.0, "ring wrap around the bottle", "deg"),
        ("ring_h", 15.0, "height of the bottom and top rings", "mm"),
        ("mount_pitch", 64.0, "M5 boss spacing", "mm"),
        ("mount_hole", 5.5, "mounting bolt clearance diameter", "mm"),
        ("base_t", 1.8, "cradle floor thickness", "mm"),
    ]:
        cad.set_parameter(doc, name, value, desc, unit=unit)

    for name, expr, desc, unit in [
        ("r_in", "bottle_d/2 + clearance", "bore radius", "mm"),
        ("r_out", "r_in + wall", "outer radius", "mm"),
        ("gap_half", "(360 - wrap_deg)/2", "half the front loading gap", "deg"),
        ("z_lo", "height/2 - mount_pitch/2", "lower mount height", "mm"),
        ("z_hi", "height/2 + mount_pitch/2", "upper mount height", "mm"),
        ("win_z0", "ring_h + 2", "bottom of the side windows", "mm"),
        ("win_z1", "height - ring_h - 2", "top of the side windows", "mm"),
        ("win_front", "0.53*r_out", "front edge of the side windows", "mm"),
        ("win_back", "-0.90*r_out", "back edge of the side windows", "mm"),
        ("win_x", "0.25*r_in", "cutter start, inside the bore", "mm"),
    ]:
        cad.set_parameter(doc, name, expr, desc, derived=True, unit=unit)

    pad_depth = "8"
    pad_width = "18"
    pad_h = "16"
    pad_outer = "-(r_out + 6)"          # flat face the bolt head lands on
    pad_center = f"({pad_outer}) + ({pad_depth})/2"

    # --- one tube, then cut the gap and the two side windows ---------------
    # Building the frame as a single shell and *removing* material (rather
    # than unioning overlapping rails) avoids the coincident-surface seams
    # that make a manifold union non-manifold.  Each side window is a diamond
    # prism cut across one wall only, so the back spine and front finger grow
    # naturally out of the remaining shell.
    _, tube = _annulus(cad, doc, "cage_shell", "r_in", "r_out", 0, "height")
    _, gap = _wedge(
        cad, doc, "loading_gap", "90", "gap_half", "r_out + 15", -2, "height + 4"
    )
    _, win_r = _diamond(
        cad, doc, "side_window", "yz", "win_x",
        [
            (0, "win_z0"),
            ("win_front", "height/2"),
            (0, "win_z1"),
            ("win_back", "height/2"),
        ],
        "r_out + 15 - win_x",
    )
    win_l = cad.mirror(doc, [win_r], plane="yz", name="side_window_l")["entities"][0]
    # A diamond through the back spine, between the two bolts, so the cage
    # reads as a frame from the front instead of a capped tube.
    _, back_win = _diamond(
        cad, doc, "back_window", "xz", 30,
        [
            (0, "height/2 - 21"),
            ("8", "height/2"),
            (0, "height/2 + 21"),
            ("-8", "height/2"),
        ],
        "50",
    )
    frame = cad.boolean(
        doc, "difference", [tube, gap, win_r, win_l, back_win],
        name="cage_frame", color=BLUE,
    )["entity"]
    top_edge = cad.chamfer(doc, frame, 0.6, edges={"normals": [[0, 0, 1]]})
    print(f"frame: {top_edge['edges']} top edges bevelled -> {top_edge['volume']:.0f} mm3")

    # --- cradle floor and the two flat M5 bosses ---------------------------
    # The floor overlaps the bottom ring by 1.2 mm and the bosses are buried
    # in the back wall, so both unions see volume rather than a shared face.
    floor = cad.add_cylinder(
        doc, "cradle_floor", center=(0, 0, "base_t/2"),
        radius="r_in + 1.2", height="base_t",
    )["entity"]
    pad_lo = cad.add_box(
        doc, "mount_pad_lo", center=(0, pad_center, "z_lo"),
        size=(pad_width, pad_depth, pad_h),
    )["entity"]
    pad_hi = cad.add_box(
        doc, "mount_pad_hi", center=(0, pad_center, "z_hi"),
        size=(pad_width, pad_depth, pad_h),
    )["entity"]
    # Bevel the bosses before fusing them: a jewel-like block instead of a
    # plain shelf, and no sharp corner for the first layer to curl over.
    cad.chamfer(doc, pad_lo, 1.5)
    cad.chamfer(doc, pad_hi, 1.5)
    body = cad.boolean(
        doc, "union", [frame, floor, pad_lo, pad_hi],
        name="bottle_cage", color=BLUE,
    )["entity"]

    # --- mounting holes ----------------------------------------------------
    # Enter from the bottle side: the flat-head M5 bolts seat in the bore and
    # pass through the wall and the raised pad into the frame bosses.  The
    # pad face that touches the frame only shows the exit hole.
    for z in ("z_lo", "z_hi"):
        cad.hole(
            doc, body, center=(0, "-r_in", z), normal=(0, 1, 0),
            diameter="mount_hole", depth="11",
            counterbore_diameter="10", countersink_angle_deg=90,
        )

    # --- drain holes in the cradle -----------------------------------------
    for i in range(6):
        a = i * 60
        cad.hole(
            doc, body, center=(f"24*cos({a})", f"24*sin({a})", "base_t"),
            normal=(0, 0, 1), diameter="14",
        )
    cad.hole(doc, body, center=(0, 0, "base_t"), normal=(0, 0, 1), diameter="16")

    cad.set_material(doc, body, "petg")
    cad.set_color(doc, body, BLUE)

    # Drop the construction sketches and the consumed source solids: the
    # program still replays them, but the scene and renders stay clean.
    scene = cad.get_scene(doc)
    for eid in sorted((e["id"] for e in scene["entities"] if e["id"] != body), reverse=True):
        cad.delete(doc, eid)

    # --- report ------------------------------------------------------------
    scene = cad.get_scene(doc)
    solid = next(e for e in scene["entities"] if e["id"] == body)
    mesh = solid["mesh"]
    xs = [p[0] for p in mesh["positions"]]
    ys = [p[1] for p in mesh["positions"]]
    zs = [p[2] for p in mesh["positions"]]
    print(f"bottle cage: {len(mesh['indices']) // 3} tris, "
          f"{max(xs) - min(xs):.1f} x {max(ys) - min(ys):.1f} x {max(zs) - min(zs):.1f} mm")

    mass = cad.mass_properties(doc, material="petg")
    grams = mass["assembly"].get("mass_g")
    print(f"mass (PETG): {grams:.0f} g" if grams is not None else "mass: n/a")
    print(f"volume: {mass['assembly']['volume'] / 1000.0:.1f} cm3")

    report = cad.validate(
        doc, min_wall_mm=MIN_WALL, overhang_angle_deg=45.0,
        layer_height_mm=LAYER, min_feature_mm=0.8, bridge_angle_deg=45.0,
    )
    print(f"validate: ok={report['ok']} printable={report.get('printable')}")
    for s in report["solids"]:
        pr = s.get("print", {})
        print(f"  watertight={s['watertight']} open={s['open_edges']} "
              f"nonmanifold={s['non_manifold_edges']} "
              f"self_int={s['self_intersections']} degenerate={s['degenerate_tris']} "
              f"min_wall={s.get('min_wall')}")
        print(f"  solid_ok={s['ok']} solid_printable={s['printable']} "
              f"overhang={pr.get('overhang_area', 0):.1f}mm2 "
              f"bridge={pr.get('max_bridge_span')} "
              f"min_feature={pr.get('min_feature')} "
              f"small={pr.get('small_feature')} "
              f"islands={pr.get('island_count')} "
              f"trapped={pr.get('trapped_volume', 0):.2f}mm3")
        if not s["printable"]:
            print(f"  print_block: {pr.get('printable')} first_layer={pr.get('first_layer')}")
        if s["self_intersections"]:
            print(f"  self-intersections at {s.get('self_intersection_points')}")
        if s.get("min_wall_at"):
            print(f"  min wall at {s['min_wall_at']}")
    # Multi-edge chamfers and co-planar hole entries are reported as
    # "ambiguous" by design; only a moved, missing or drifting selector is a
    # real problem.
    for ref in report.get("references", []):
        if ref.get("status") in ("moved", "missing", "drift"):
            print(f"  reference {ref.get('method')} step {ref.get('step')}: {ref.get('status')}")

    # --- renders -----------------------------------------------------------
    views = [
        ("iso", dict(width=1000, height=1000, eye=(250, 385, 322),
                     target=(0, 0, 72.5), up=(0, 0, 1), fov_deg=24,
                     ortho=True, path=os.path.join(OUT, "iso.png"))),
        ("front", dict(width=760, height=1000, eye=(0, 500, 72.5),
                       target=(0, 0, 72.5), up=(0, 0, 1), fov_deg=24,
                       ortho=True, path=os.path.join(OUT, "front.png"))),
        ("side", dict(width=760, height=1000, eye=(500, 0, 72.5),
                      target=(0, 0, 72.5), up=(0, 0, 1), fov_deg=24,
                      ortho=True, path=os.path.join(OUT, "side.png"))),
        ("top", dict(width=900, height=900, eye=(0, 0, 572.5),
                     target=(0, 0, 72.5), up=(0, 1, 0), fov_deg=16,
                     ortho=True, path=os.path.join(OUT, "top.png"))),
        ("detail", dict(width=1000, height=1000, eye=(-230, -400, 270),
                        target=(0, -18, 78), up=(0, 0, 1), fov_deg=22,
                        ortho=True, path=os.path.join(OUT, "detail.png"))),
    ]
    for label, cam in views:
        path = cam.pop("path")
        r = cad.render_offscreen(doc, background=(0.965, 0.972, 0.985, 1.0), path=path, **cam)
        png = base64.b64decode(r["png_base64"])
        assert png[:8] == bytes([0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A])
        print(f"rendered {label:6s} -> {r['path']}")

    # --- exports and the replayable snapshot ------------------------------
    exp = cad.export_stl(doc, stl)
    print(f"stl: {exp['path']} ({exp['tris']} tris, {exp['bytes']} bytes)")
    exp = cad.export_3mf(doc, mf)
    print(f"3mf: {exp['path']} ({exp['objects']} objects, {exp['tris']} tris, "
          f"{exp['bytes']} bytes)")

    with open(__file__, encoding="utf-8") as f:
        source = {"language": "python", "text": f.read()}
    saved = cad.save_document(doc, doc_path, source=source)
    print(f"saved -> {saved['path']} ({saved['bytes']} bytes, {saved['params']} params)")

    # --- fit render: a standard 750 ml bottle about to drop in -------------
    # The bottle is demo geometry only: it is rendered and then deleted, so
    # the STL/3MF/.wcad see just the printable cage.
    bottle_r = "r_in - clearance"
    bsk = cad.add_sketch(doc, "demo_bottle", plane="xz")["entity"]
    profile = [
        (0, 0), (32, 0), (bottle_r, 5), (bottle_r, 150), (35, 165),
        (28, 180), (16, 193), (16, 208), (18, 210), (18, 226), (0, 226),
    ]
    for i in range(len(profile)):
        cad.add_sketch_line(doc, bsk, profile[i], profile[(i + 1) % len(profile)])
    bottle = cad.revolve(doc, bsk, axis="y", name="demo_bottle",
                         color=(0.96, 0.97, 0.98, 1.0))["entity"]
    cap = cad.add_cylinder(doc, "demo_cap", center=(0, 0, 230),
                           radius=19, height=16, color=BLUE)["entity"]
    # Explode it 30 mm above the rim: the cage and the bottle's base are both
    # fully visible, so the fit reads at a glance.
    cad.transform(doc, bottle, translation=(0, 0, "height + 30"))
    cad.transform(doc, cap, translation=(0, 0, "height + 30"))

    fit = cad.render_offscreen(
        doc, width=850, height=1100, eye=(465, 718, 622),
        target=(0, 0, 200), up=(0, 0, 1), fov_deg=28, ortho=True,
        background=(0.965, 0.972, 0.985, 1.0),
        path=os.path.join(OUT, "fit.png"),
    )
    print(f"rendered fit    -> {fit['path']}")

    for eid in (cap, bottle, bsk):
        cad.delete(doc, eid)

    # Turn a knob and confirm the whole frame replays: one millimetre more
    # bottle moves the bore, the windows, the bosses and the floor together.
    cad.set_parameter(doc, "bottle_d", 75.0)
    mesh = cad.get_scene(doc)["entities"][0]["mesh"]
    xs = [p[0] for p in mesh["positions"]]
    print(f"bottle_d 74 -> 75: overall width now {max(xs) - min(xs):.1f} mm, "
          f"{len(mesh['indices']) // 3} tris")
    cad.set_parameter(doc, "bottle_d", 74.0)

    # Reopen the committed snapshot and re-validate it: the .wcad, not this
    # in-memory document, is what ships.
    chk = cad.open_document(doc_path, name="bottle_cage_check")["doc"]
    rep = cad.validate(chk, min_wall_mm=MIN_WALL)
    chk_scene = cad.get_scene(chk)["entities"]
    print(f"reopen: ok={rep['ok']} printable={rep.get('printable')} "
          f"solids={len(chk_scene)} tris={sum(len(e['mesh']['indices']) // 3 for e in chk_scene)}")
    cad.close_document(chk)

    cad.close()


if __name__ == "__main__":
    main()
