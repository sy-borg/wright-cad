"""One script, a family of parts: configurations, derived values and datums (M26).

Usage: .venv/bin/python examples/variants.py

A single parametric program drives three design-table rows. Parameters carry
units, ranges and a read-only derived value; a named datum plane follows the
thickness knob; switching rows moves the same entity ids and one export call
writes each variant without disturbing the active one.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))

from wright import Wright  # noqa: E402


def main() -> None:
    out = Path("exports")
    out.mkdir(exist_ok=True)

    with Wright.spawn() as cad:
        doc = cad.create_document("variant family")["doc"]

        cad.set_parameter(doc, "width", 60.0, "case width", min=20, max=200, step=5, unit="mm")
        cad.set_parameter(doc, "depth", 40.0, "case depth", min=20, max=200, step=5, unit="mm")
        cad.set_parameter(doc, "height", 8.0, "case height", min=4, max=40, step=1, unit="mm")
        cad.set_parameter(doc, "wall", 3.0, "wall thickness", min=1, max=10, step=0.5, unit="mm")
        # Read-only values: units, functions and a dependency chain.
        cad.set_parameter(doc, "volume_cm3", "width*depth*height/1000", derived=True, unit="cm^3")
        cad.set_parameter(doc, "pad", "clamp(max(2, wall*0.75), 2, 6)", derived=True, unit="mm")
        # A literal with a unit suffix converts to the engine's millimetres.
        cad.set_parameter(doc, "rim", "0.125in", unit="mm")

        case = cad.add_box(
            doc,
            name="case",
            center=(0, 0, "height/2"),
            size=("width", "depth", "height"),
        )["entity"]
        rib = cad.add_box(
            doc,
            name="rib",
            center=("width/2-4", 0, "height+1"),
            size=(8, "depth-8", 2),
        )["entity"]

        # A named datum plane sits on the top face and follows `height`.
        cad.set_datum(
            doc,
            "deck",
            "plane",
            origin=(0, 0, "height"),
            normal=(0, 0, 1),
            x_axis=(1, 0, 0),
            description="top of the case",
        )
        sketch = cad.add_sketch(doc, "badge", plane={"named": "deck"})["entity"]
        hw, hd = "width/4", "depth/4"
        pts = [
            ("-width/4", "-depth/4"),
            (hw, "-depth/4"),
            (hw, hd),
            ("-width/4", hd),
        ]
        for i in range(4):
            cad.add_sketch_line(doc, sketch, pts[i], pts[(i + 1) % 4])
        cad.extrude(doc, sketch, "pad", name="badge")

        cad.set_config(doc, "S", description="small", overrides={
            "width": 40.0, "depth": 30.0, "height": 6.0,
        })
        cad.set_config(doc, "M", description="medium (base)")
        cad.set_config(
            doc, "L", description="large, no rib",
            overrides={"width": 100.0, "depth": 60.0, "height": 12.0, "wall": 4.0},
            suppressed=[1],
        )

        def describe(label: str) -> None:
            listing = cad.get_configs(doc)
            bbox = cad.get_scene(doc)["entities"][0]["world_bbox"]
            pad = cad.get_parameters(doc)
            derived = {p["name"]: p["value"] for p in pad if p.get("derived")}
            print(
                f"{label:>8}: bbox {bbox['max'][0] - bbox['min'][0]:5.1f} x "
                f"{bbox['max'][1] - bbox['min'][1]:5.1f} x "
                f"{bbox['max'][2] - bbox['min'][2]:5.1f} mm, "
                f"volume={derived['volume_cm3']:7.2f} cm^3, "
                f"pad={derived['pad']:.2f} mm, active={listing.get('active')}"
            )

        cad.apply_config(doc, None)
        describe("base")
        cad.apply_config(doc, "S")
        describe("S")
        cad.apply_config(doc, "L")
        describe("L")

        diff = cad.diff_configs(doc, "L", a="S")
        print("S -> L parameter changes:")
        for p in diff["parameters"]:
            mark = " (derived)" if p.get("derived") else ""
            print(f"  {p['name']}: {p['a']} -> {p['b']}{mark}")
        print(f"  suppressed steps unique to L: {diff['suppressed_only_b']}")

        # Export one variant at a time: the active row is untouched.
        active_before = cad.get_configs(doc)["active"]
        for name in ("S", "M", "L"):
            path = out / f"variant_{name}.stl"
            result = cad.export_stl(doc, str(path), config=name)
            print(f"exported {name}: {result['tris']} triangles -> {path}")
        assert cad.get_configs(doc)["active"] == active_before

        # The whole family rides along in the document.
        source = Path(__file__).read_text()
        cad.save_document(
            doc,
            str(out / "variants.wcad"),
            source={"language": "python", "text": source},
        )
        print("saved exports/variants.wcad")

        # Prove the replay: reopening reconstructs the same rows and geometry.
        reopened = cad.open_document(str(out / "variants.wcad"), name="variant family (reopened)")
        listing = cad.get_configs(reopened["doc"])
        print(f"reopened with {len(listing['configs'])} configurations, active={listing['active']}")


if __name__ == "__main__":
    main()
