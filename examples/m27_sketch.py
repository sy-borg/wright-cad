"""M27 sketch vocabulary: one nameplate, every new 2D move.

The part is a small parametric nameplate built entirely from the M27 sketch
commands:

* ``add_sketch_ellipse`` — an elliptical boss, with a standalone point
  constrained coincident to its center;
* ``add_sketch_text`` — "M27" engraved into the plate;
* ``sketch_fillet`` — every corner of a rectangular pocket rounded at once;
* ``sketch_pattern`` — a linear row of through-holes from one circle;
* ``sketch_boolean`` — a keyhole formed by unioning a circle and a rectangle
  in 2D before extruding it as a pocket.

Everything is a program step, so changing ``width``, ``text_h``, ``corner`` or
any other knob re-solves the sketches and rebuilds the plate.

Writes exports/m27_sketch.png and exports/m27_sketch.wcad.

Usage: .venv/bin/python examples/m27_sketch.py [out.png]
"""

import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))

from wright import Wright  # noqa: E402

OUT = "exports"


def rect(cad, doc, sketch, x0, y0, x1, y1):
    """Four lines around an axis-aligned rectangle."""
    pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return [
        cad.add_sketch_line(doc, sketch, pts[i], pts[(i + 1) % 4])["element"]
        for i in range(4)
    ]


def main() -> None:
    out_png = sys.argv[1] if len(sys.argv) > 1 else os.path.join(OUT, "m27_sketch.png")
    os.makedirs(OUT, exist_ok=True)

    with Wright.open() as cad:
        cad.initialize()
        doc = cad.document("M27 sketch vocabulary", reset=True)

        for name, value, desc in [
            ("width", 100.0, "plate width [mm]"),
            ("depth", 70.0, "plate depth [mm]"),
            ("plate", 8.0, "plate thickness [mm]"),
            ("boss_h", 5.0, "elliptical boss height [mm]"),
            ("text_h", 12.0, "engraved cap height [mm]"),
            ("pocket_d", 4.0, "pocket depth [mm]"),
            ("corner", 4.0, "pocket corner radius [mm]"),
            ("hole_r", 2.5, "small hole radius [mm]"),
        ]:
            cad.set_parameter(doc, name, value, desc)

        # --- base plate ----------------------------------------------------
        body = cad.add_box(
            doc, name="nameplate", center=(0, 0, "plate/2"), size=("width", "depth", "plate")
        )["entity"]

        # --- elliptical boss + point constraint ----------------------------
        boss_sk = cad.add_sketch(doc, "boss sketch", plane="xy", offset="plate")["entity"]
        cad.add_sketch_ellipse(
            doc, boss_sk, center=(-28, 12), rx=16, ry=9, rotation_deg=18
        )
        point = cad.add_sketch_point(doc, boss_sk, (-28, 12), construction=True)["element"]
        solved = cad.constrain(
            doc, boss_sk,
            kind="coincident",
            refs=[{"element": 1, "point": 0}, {"element": point, "point": 0}],
        )
        print(f"point on ellipse center: solved={solved['solved']}, dof={solved['dof']}")
        boss = cad.extrude(doc, boss_sk, "boss_h", name="elliptical boss")["entity"]
        merged = cad.boolean(doc, "union", [body, boss], name="nameplate")["entity"]
        cad.delete(doc, body)
        cad.delete(doc, boss)
        body = merged

        # --- engraved text -------------------------------------------------
        text_sk = cad.add_sketch(doc, "engraving", plane="xy", offset="plate")["entity"]
        cad.add_sketch_text(
            doc, text_sk, "M27", origin=(-10, -18), height="text_h", stroke="text_h/5"
        )
        engraved = cad.emboss(doc, body, text_sk, 2.0, engrave=True)
        print(f"after engraving: {engraved['volume']:.0f} mm³")

        # --- rounded pocket from four lines and four sketch fillets --------
        pocket_sk = cad.add_sketch(doc, "pocket", plane="xy", offset="plate")["entity"]
        rect(cad, doc, pocket_sk, 8, 12, 38, 24)
        for corner in [(8, 12), (38, 12), (38, 24), (8, 24)]:
            cad.sketch_fillet(doc, pocket_sk, corner, "corner")
        pocket = cad.extrude(doc, pocket_sk, "-pocket_d", name="pocket cutter")["entity"]
        merged = cad.boolean(doc, "difference", [body, pocket], name="nameplate")["entity"]
        cad.delete(doc, body)
        cad.delete(doc, pocket)
        body = merged

        # --- linear pattern of through-holes -------------------------------
        holes_sk = cad.add_sketch(doc, "hole row", plane="xy", offset="plate")["entity"]
        cad.add_sketch_circle(doc, holes_sk, (-30, -28), "hole_r")
        cad.sketch_pattern(
            doc, holes_sk, [1], "linear", direction=(1, 0), spacing=12, count=3
        )
        holes = cad.extrude(doc, holes_sk, "-plate-2", name="hole cutter")["entity"]
        merged = cad.boolean(doc, "difference", [body, holes], name="nameplate")["entity"]
        cad.delete(doc, body)
        cad.delete(doc, holes)
        body = merged

        # --- 2D boolean: a circle + rectangle keyhole ----------------------
        round_sk = cad.add_sketch(doc, "keyhole round", plane="xy", offset="plate")["entity"]
        cad.add_sketch_circle(doc, round_sk, (30, -16), 7)
        slot_sk = cad.add_sketch(doc, "keyhole slot", plane="xy", offset="plate")["entity"]
        rect(cad, doc, slot_sk, 27, -16, 33, 0)
        keyhole_sk = cad.sketch_boolean(
            doc, "union", [round_sk, slot_sk], name="keyhole profile"
        )["sketch"]
        keyhole = cad.extrude(doc, keyhole_sk, "-pocket_d", name="keyhole cutter")["entity"]
        merged = cad.boolean(doc, "difference", [body, keyhole], name="nameplate")["entity"]
        cad.delete(doc, body)
        cad.delete(doc, keyhole)
        body = merged

        # The source sketches stay in the document (the plate is baked), but
        # deleting them keeps the rendered scene to the finished part.
        for sketch in [boss_sk, text_sk, pocket_sk, holes_sk, round_sk, slot_sk, keyhole_sk]:
            cad.delete(doc, sketch)

        # 0.3 mm: the engraved glyph joints are finer than a 1 mm wall, but
        # the plate itself is solid and the text is only 2 mm deep.
        report = cad.validate(doc, entities=[body], min_wall_mm=0.3)
        solid = report["solids"][0]
        print(
            f"nameplate: {solid['volume']:.0f} mm³, watertight={solid['watertight']}, "
            f"min wall={report['totals']['min_wall']:.2f} mm, "
            f"printable={report['printable']}"
        )

        png = cad.render_offscreen(
            doc, width=1100, height=760, ortho=True,
            background=(1.0, 1.0, 1.0, 1.0), path=out_png,
        )
        print(f"render -> {png['path']}")

        with open(__file__, encoding="utf-8") as f:
            source = {"language": "python", "text": f.read()}
        saved = cad.save_document(
            doc, os.path.join(OUT, "m27_sketch.wcad"), source=source
        )
        print(f"saved -> {saved['path']} ({saved['bytes']} bytes)")


if __name__ == "__main__":
    main()
