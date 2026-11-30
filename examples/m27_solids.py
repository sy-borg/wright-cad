"""M27 solid vocabulary: a shelf of everyday moves.

Two rows of small demos, each one a normal program step:

Row 1
* ``draft`` — a block tapered about the XY neutral plane;
* ``split`` — one bar cut in two, the halves then moved apart;
* ``rib`` — a thin web unioned into a plate from a sketch line;
* ``emboss`` — a plate with raised text;
* variable ``fillet`` (radius 2 → 6) and asymmetric ``chamfer`` (1.5 / 8).

Row 2
* ``loft`` — a square tube that tapers while keeping a bore;
* ``sweep`` with ``twist_deg`` and ``scale_end`` — a twisted, tapered blade;
* ``thicken`` — a washer from nested circles;
* ``offset_solid`` — a block grown by a true surface offset;
* partial ``fillet`` — only the bottom half of each vertical edge rounded.

Everything is recorded in the program (with parameters where it makes sense),
so ``set_parameter`` replays the whole shelf. The script renders the scene,
validates it and saves a ``.wcad`` with its own source embedded.

Writes exports/m27_solids.png and exports/m27_solids.wcad.

Usage: .venv/bin/python examples/m27_solids.py [out.png]
"""

import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))

from wright import Wright  # noqa: E402

OUT = "exports"

STEEL = (0.72, 0.75, 0.80, 1.0)
BLUE = (0.35, 0.62, 0.90, 1.0)
GREEN = (0.45, 0.78, 0.52, 1.0)
ORANGE = (0.95, 0.60, 0.30, 1.0)
PURPLE = (0.68, 0.48, 0.85, 1.0)


def rect(cad, doc, sketch, x0, y0, x1, y1):
    pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    for i in range(4):
        cad.add_sketch_line(doc, sketch, pts[i], pts[(i + 1) % 4])


def volume_of(result) -> float:
    return result.get("volume", result.get("other_volume", 0.0))


def main() -> None:
    out_png = sys.argv[1] if len(sys.argv) > 1 else os.path.join(OUT, "m27_solids.png")
    os.makedirs(OUT, exist_ok=True)

    with Wright.open() as cad:
        cad.initialize()
        doc = cad.document("M27 solid vocabulary", reset=True)

        cad.set_parameter(doc, "draft_deg", -8.0, "draft angle [deg]")
        cad.set_parameter(doc, "wall", 3.0, "gasket thickness [mm]")
        cad.set_parameter(doc, "twist", 120.0, "sweep twist [deg]")

        # --- row 1 ---------------------------------------------------------
        # A block drafted about its base.
        block = cad.add_box(
            doc, name="drafted block", center=(-110, 0, 15), size=(30, 30, 30), color=STEEL
        )["entity"]
        drafted = cad.draft(doc, block, "draft_deg", plane="xy")
        print(f"draft:        {volume_of(drafted):8.1f} mm³, {drafted['tris']} tris")

        # A bar split at its centre; the negative half moves left.
        bar = cad.add_box(
            doc, name="split bar", center=(-55, 0, 7), size=(40, 20, 14), color=BLUE
        )["entity"]
        halves = cad.split(
            doc, bar, plane={"origin": [-55, 0, 0], "normal": [1, 0, 0]},
            name="split bar", color=BLUE,
        )
        other = next(
            e for e in cad.get_scene(doc)["entities"] if e["id"] == halves["other"]
        )
        t = other["translation"]
        cad.transform(doc, halves["other"], translation=(t[0] - 22, t[1], t[2]))
        print(
            f"split:        {halves['volume']:.1f} + {halves['other_volume']:.1f} mm³ "
            f"= {halves['volume'] + halves['other_volume']:.1f}"
        )

        # A rib web standing on a plate.
        base = cad.add_box(
            doc, name="rib plate", center=(-10, 0, 3), size=(50, 30, 6), color=GREEN
        )["entity"]
        web_sk = cad.add_sketch(doc, "rib path", plane="xy", offset=6)["entity"]
        cad.add_sketch_line(doc, web_sk, (-25, 0), (5, 0))
        ribbed = cad.rib(doc, web_sk, 4, 18, entity=base, name="ribbed plate")
        cad.delete(doc, web_sk)
        print(f"rib:          {volume_of(ribbed):8.1f} mm³")

        # Raised text on a small plate.
        plate = cad.add_box(
            doc, name="text plate", center=(50, 0, 3), size=(50, 30, 6), color=ORANGE
        )["entity"]
        text_sk = cad.add_sketch(doc, "raised text", plane="xy", offset=6)["entity"]
        cad.add_sketch_text(
            doc, text_sk, "M27", origin=(-15, -6), height=10, stroke=2.4
        )
        printed = cad.emboss(doc, plate, text_sk, 2.0)
        cad.delete(doc, text_sk)
        print(f"emboss:       {volume_of(printed):8.1f} mm³")

        # Variable fillet and asymmetric chamfer on cubes.
        vf = cad.add_box(
            doc, name="variable fillet", center=(105, 0, 15), size=(30, 30, 30),
            color=PURPLE,
        )["entity"]
        # The four vertical corners taper from r=2 at the bottom to r=6 at the
        # top. Keeping the variable radius on one edge direction avoids the
        # three-cylinder miter at the cube corners.
        vf_done = cad.fillet(
            doc, vf, 2.0, radius_end=6.0, edges={"direction": [0, 0, 1]}
        )
        print(f"var fillet:   {volume_of(vf_done):8.1f} mm³, {vf_done['edges']} edges")

        ac = cad.add_box(
            doc, name="asymmetric chamfer", center=(150, 0, 12.5), size=(25, 25, 25),
            color=STEEL,
        )["entity"]
        ac_done = cad.chamfer(doc, ac, 1.5, distance2=8.0)
        print(f"asym chamfer: {volume_of(ac_done):8.1f} mm³, {ac_done['edges']} edges")

        # --- row 2 ---------------------------------------------------------
        # A square tube that tapers and keeps its bore.
        lo = cad.add_sketch(doc, "loft base", plane="xy", offset=0)["entity"]
        rect(cad, doc, lo, -15, -15, 15, 15)
        cad.add_sketch_circle(doc, lo, (0, 0), 5)
        hi = cad.add_sketch(doc, "loft top", plane="xy", offset=45)["entity"]
        rect(cad, doc, hi, -10, -10, 10, 10)
        cad.add_sketch_circle(doc, hi, (0, 0), 3)
        tube = cad.loft(doc, [lo, hi], segments=64, name="holed loft", color=BLUE)
        cad.set_color(doc, lo, BLUE)
        cad.set_color(doc, hi, BLUE)
        print(f"holed loft:   {volume_of(tube):8.1f} mm³")

        # A twisted, tapered sweep.
        blade_sk = cad.add_sketch(
            doc, "sweep profile",
            plane={"origin": [-30, 80, 0], "normal": [0, 0, 1], "x_axis": [1, 0, 0]},
        )["entity"]
        rect(cad, doc, blade_sk, -6, -6, 6, 6)
        blade = cad.sweep(
            doc, blade_sk, [(-30, 80, 0), (-30, 80, 50)],
            twist_deg="twist", scale_end=0.4, name="twisted sweep", color=GREEN,
        )
        cad.set_color(doc, blade_sk, GREEN)
        print(f"twist sweep:  {volume_of(blade):8.1f} mm³")

        # A washer from nested circles via thicken.
        washer_sk = cad.add_sketch(
            doc, "washer profile",
            plane={"origin": [20, 80, 0], "normal": [0, 0, 1], "x_axis": [1, 0, 0]},
        )["entity"]
        cad.add_sketch_circle(doc, washer_sk, (0, 0), 14)
        cad.add_sketch_circle(doc, washer_sk, (0, 0), 6)
        washer = cad.thicken(doc, washer_sk, "wall", name="thickened washer", color=ORANGE)
        cad.set_color(doc, washer_sk, ORANGE)
        print(f"thicken:      {volume_of(washer):8.1f} mm³")

        # A block grown by a surface offset.
        grown = cad.add_box(
            doc, name="offset block", center=(60, 80, 16.5), size=(25, 25, 25),
            color=PURPLE,
        )["entity"]
        grown_done = cad.offset_solid(doc, grown, 4.0)
        print(f"offset:       {volume_of(grown_done):8.1f} mm³")

        # A partial fillet: only the lower half of each vertical edge.
        partial = cad.add_box(
            doc, name="partial fillet", center=(110, 80, 12.5), size=(30, 30, 25),
            color=STEEL,
        )["entity"]
        partial_done = cad.fillet(
            doc, partial, 5.0,
            edges={"direction": [0, 0, 1]}, extent=(0.0, 0.5),
        )
        print(f"partial fillet:{volume_of(partial_done):7.1f} mm³, "
              f"{partial_done['edges']} edges")

        report = cad.validate(doc, min_wall_mm=0.3)
        print(
            f"scene: {report['totals']['solids']} solids, "
            f"{report['totals']['tris']} tris, watertight={report['ok']}, "
            f"printable={report['printable']}"
        )

        png = cad.render_offscreen(
            doc, width=1500, height=900, ortho=True,
            background=(1.0, 1.0, 1.0, 1.0), path=out_png,
        )
        print(f"render -> {png['path']}")

        with open(__file__, encoding="utf-8") as f:
            source = {"language": "python", "text": f.read()}
        saved = cad.save_document(
            doc, os.path.join(OUT, "m27_solids.wcad"), source=source
        )
        print(f"saved -> {saved['path']} ({saved['bytes']} bytes)")


if __name__ == "__main__":
    main()
