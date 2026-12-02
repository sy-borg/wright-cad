"""M29 drawing maturity: a production-style drawing set.

One parametric housing exercises every new sheet feature:

* a **section view** through the bore, with hatched cut material,
* a **detail view** enlarging a mounting hole,
* an **auxiliary view** along an inclined direction,
* **per-feature dimensions** instead of only the outer silhouette,
* automatic **hole callouts** (``Ø9 THRU``),
* **tolerances and a GD&T frame** on a note,
* a **revision table** in the title block, and
* a **two-sheet PDF** with one SVG sheet for the repo.

Usage: .venv/bin/python examples/m29_drawings.py
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))

from wright import Wright  # noqa: E402

OUT = Path("examples/m29_drawings")


def build_housing(cad: Wright) -> int:
    doc = cad.create_document("bearing housing")["doc"]

    cad.set_parameter(doc, "width", 90.0, "base width [mm]", min=50, max=160, step=5)
    cad.set_parameter(doc, "depth", 56.0, "base depth [mm]", min=30, max=120, step=4)
    cad.set_parameter(doc, "base", 8.0, "base thickness [mm]", min=4, max=20, step=1)
    cad.set_parameter(doc, "bore", 9.0, "bearing bore radius [mm]", min=4, max=20, step=0.5)

    cad.add_box(doc, "base", center=(0, 0, "base/2"), size=("width", "depth", "base"))
    cad.add_cylinder(
        doc, "boss", center=(0, 0, "base+15"), radius=14, height=30, segments=48
    )
    cad.add_cylinder(
        doc, "bore", center=(0, 0, "base+12"), radius="bore", height=40, segments=48
    )
    for x in (-30.0, 30.0):
        cad.add_cylinder(
            doc, f"mount{x:+.0f}", center=(x, 0, 4), radius=4.5, height=20, segments=32
        )

    cad.boolean(doc, "union", [1, 2], name="housing")
    cad.boolean(doc, "difference", [6, 3, 4, 5], name="housing")
    for entity in (1, 2, 3, 4, 5, 6):
        try:
            cad.delete(doc, entity)
        except Exception:
            pass
    return doc


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    source = Path(__file__).read_text(encoding="utf-8")
    saved = OUT / "m29_drawings.wcad"
    sheet = OUT / "m29_drawings.svg"
    pdf = OUT / "m29_drawings.pdf"

    with Wright.spawn() as cad:
        cad.initialize()
        doc = build_housing(cad)

        front = {"view": "front"}
        top = {"view": "top"}
        section = {
            "view": "section",
            "section": {
                "origin": [0, 0, 0],
                "normal": [0, 1, 0],
                "hatch_angle_deg": 45,
                "hatch_spacing_mm": 2.2,
            },
        }
        detail = {
            "view": "detail",
            "detail": {
                "view": "top",
                "center": [30, 0, 4],
                "radius": 8,
                "scale": 3,
            },
        }
        auxiliary = {
            "view": "auxiliary",
            "auxiliary": {"direction": [0.55, 1, 0], "up": [0, 0, 1]},
        }
        revisions = [
            {
                "rev": "A",
                "description": "Initial release",
                "date": "2026-11-04",
                "approved": "SK",
            },
            {
                "rev": "B",
                "description": "Bore tolerance and GD&T",
                "date": "2026-11-18",
                "approved": "SK",
            },
        ]
        notes = [
            {
                "text": "BORE",
                "at": [14, -34],
                "leader": [30, -18],
                "tolerance": {"upper": 0.05},
                "frame": {
                    "symbol": "position",
                    "tolerance": 0.05,
                    "datums": ["A", "B"],
                },
            },
            {"text": "BREAK SHARP EDGES 0.3", "at": [14, -46]},
        ]

        # Sheet 1: the main views, one file, all automatic dimensions/hole
        # callouts and the revision table.
        report = cad.export_drawing(
            doc,
            str(sheet.resolve()),
            format="svg",
            views=[front, top, section, detail],
            title="Bearing housing",
            annotations=notes,
            revisions=revisions,
        )
        print(
            f"sheet 1: {report['views']} views, {report['curves']} curves, "
            f"{report['bytes']} bytes -> {sheet}"
        )

        # A two-sheet PDF: the same geometry with a second sheet for the
        # auxiliary and isometric views, still one deterministic document.
        sheets = [
            {
                "title": "Bearing housing - views",
                "views": [front, top, section, detail],
            },
            {
                "title": "Bearing housing - auxiliary",
                "views": [top, auxiliary, {"view": "iso"}],
                "annotations": notes,
            },
        ]
        report = cad.export_drawing(
            doc,
            str(pdf.resolve()),
            format="pdf",
            scale=1.0,
            sheets=sheets,
            revisions=revisions,
        )
        print(
            f"PDF: {report['sheets']} sheets, {report['curves']} curves, "
            f"{report['bytes']} bytes -> {pdf}"
        )

        cad.save_document(doc, str(saved.resolve()), source={"language": "python", "text": source})
        print(f"saved {saved}")


if __name__ == "__main__":
    main()
