"""Build a small Wright CAD merchandise baseball cap.

The cap is a shelled dome crown with a flat brim, a raised ``W`` logo on the
front and ``WRIGHT`` on the visor, plus a little dome button on top. The main
proportions are knobs, so the model can be retuned without touching the
construction:

* ``crown_r``  crown radius (mm)            — the head width
* ``crown_h``  crown height (mm)            — dome squash
* ``brim_t``   brim thickness (mm)
* ``wall``     shell wall thickness (mm)

The brim outline and the lettering scale with ``crown_r``; the button and logo
placement use expressions over the knobs, so the logo origin is recomputed from
the dome ellipsoid at ``LOGO_Z`` and the letter stays on the surface when the
crown is resized. The sketch plane normal stays at the default tangent (it is
not an expression field): the raised relief is deliberately oversized so the
letter still meets the wall across the knob range. The brim text is rotated
180 deg in its plane so it reads correctly from the front, the way visor
embroidery does.

Writes ``examples/wright_cap/``: ``wright_cap.wcad`` (with this script embedded
as the recipe), ``wright_cap.3mf`` (colored, multi-object), ``wright_cap.stl``
and the ``hero.png`` / ``front.png`` / ``side.png`` renders.

Usage: .venv/bin/python examples/wright_cap.py
"""

import math
import os
import sys

sys.path.insert(0, "python")  # noqa: E402

from wright import Wright  # noqa: E402

OUT_DIR = os.path.join("examples", "wright_cap")

CROWN = (0.13, 0.32, 0.62, 1.0)   # royal blue
VISOR = (0.07, 0.17, 0.36, 1.0)   # navy
CREAM = (0.96, 0.96, 0.93, 1.0)   # logo / button

CROWN_R = 54.0
CROWN_H = 64.0
BRIM_T = 4.0
WALL = 3.0
LOGO_Z = 20.0
LOGO_SINK = 2.5   # how far the logo base sits inside the crown wall
LOGO_RAISE = 2.5  # how far the logo face stands proud of the crown


def main() -> None:
    os.makedirs(OUT_DIR, exist_ok=True)
    cad = Wright.open()
    doc = cad.document("wright_cap", reset=True)

    cad.set_parameter(doc, "crown_r", CROWN_R, min=30, max=80, step=1, unit="mm")
    cad.set_parameter(doc, "crown_h", CROWN_H, min=40, max=100, step=1, unit="mm")
    cad.set_parameter(doc, "brim_t", BRIM_T, min=2, max=8, step=0.5, unit="mm")
    cad.set_parameter(doc, "wall", WALL, min=2, max=6, step=0.5, unit="mm")

    # --- crown: squashed sphere, cut flat at the brim line, then shelled ----
    dome = cad.add_sphere(
        doc, name="dome", center=(0, 0, 0), radius="crown_r", segments=64
    )["entity"]
    cad.transform(doc, dome, scale=(1, 1, "crown_h/crown_r"))
    under = cad.add_box(
        doc, name="under_cut", center=(0, 0, -60), size=(320, 320, 120)
    )["entity"]
    crown = cad.boolean(doc, "difference", [dome, under], name="crown")["entity"]
    cad.shell(doc, crown, thickness="wall", open=[(0, 0, -1)])
    cad.delete(doc, dome)
    cad.delete(doc, under)

    # --- visor: a wide half-ellipse in plan, extruded to brim thickness -----
    # The key stations follow crown_r so a wider crown gets a wider brim.
    brim_profile = cad.add_sketch(doc, "brim_profile", plane="xy")["entity"]
    back = -12.0
    cad.add_sketch_line(
        doc, brim_profile, p1=("-(crown_r-2)", back), p2=("crown_r-2", back)
    )
    cad.add_sketch_spline(
        doc,
        brim_profile,
        points=[
            ("crown_r-2", back), ("crown_r-4", 20.0), ("crown_r-12", 50.0),
            ("crown_r-24", 75.0), (0.0, "crown_r+41"),
            ("-(crown_r-24)", 75.0), ("-(crown_r-12)", 50.0),
            ("-(crown_r-4)", 20.0), ("-(crown_r-2)", back),
        ],
    )
    brim = cad.extrude(doc, brim_profile, distance="brim_t", name="brim")["entity"]

    # --- WRIGHT on the visor (rotated 180 so it reads from the front) -------
    visor_text_sketch = cad.add_sketch(doc, "visor_text_sketch", plane="xy", offset=3)
    cad.add_sketch_text(
        doc,
        visor_text_sketch["entity"],
        "WRIGHT",
        origin=("crown_r*0.374", "crown_r+18.5"),
        height="crown_r*0.157407",
        stroke="crown_r*0.025926",
        rotation_deg=180,
    )
    visor_text = cad.extrude(
        doc, visor_text_sketch["entity"], distance=2, name="visor_text"
    )["entity"]

    # --- raised W on the front panel ---------------------------------------
    # Tangent plane on the dome at (0, y0, LOGO_Z): the ellipsoid normal is
    # (0, y0/r^2, z/h^2); start it LOGO_SINK inside the wall and extrude
    # LOGO_SINK + LOGO_RAISE, so the letter reads at a uniform relief.
    y0 = CROWN_R * math.sqrt(1.0 - (LOGO_Z / CROWN_H) ** 2)
    nx, ny, nz = 0.0, y0 / CROWN_R**2, LOGO_Z / CROWN_H**2
    n_len = math.sqrt(nx * nx + ny * ny + nz * nz)
    ny, nz = ny / n_len, nz / n_len

    logo_sketch = cad.add_sketch(
        doc,
        "logo_sketch",
        plane={
            # The origin follows the knobs; the frame is the default tangent.
            "origin": (
                0.0,
                f"crown_r*sqrt(1-pow({LOGO_Z}/crown_h,2)) - {LOGO_SINK}*{ny:.6f}",
                f"{LOGO_Z} - {LOGO_SINK}*{nz:.6f}",
            ),
            "normal": [0.0, round(ny, 6), round(nz, 6)],
            "x_axis": [-1.0, 0.0, 0.0],  # local +X = world -X: text reads front-on
        },
    )["entity"]
    cad.add_sketch_text(
        doc,
        logo_sketch,
        "W",
        origin=("crown_r*-0.10233", "crown_r*-0.148148"),
        height="crown_r*0.296296",
        stroke="crown_r*0.040741",
    )
    logo = cad.extrude(
        doc, logo_sketch, distance=LOGO_SINK + LOGO_RAISE, name="logo_w"
    )["entity"]

    # --- button -------------------------------------------------------------
    button = cad.add_sphere(
        doc, name="button", center=(0, 0, "crown_h-1.5"), radius=6, segments=48
    )["entity"]

    # --- paints -------------------------------------------------------------
    cad.set_color(doc, crown, CROWN)
    cad.set_color(doc, brim, VISOR)
    for part in (visor_text, logo, button):
        cad.set_color(doc, part, CREAM)
    for part in (crown, brim, visor_text, logo, button):
        cad.set_material(doc, part, "pla")

    report = cad.validate(doc)
    total = report["totals"]
    print(
        f"cap: {total['solids']} solids, {total['volume'] / 1000.0:.1f} cm^3, "
        f"bbox {total['bbox']}, ok={report['ok']}, printable={report['printable']}"
    )

    script = open(__file__, encoding="utf-8").read()
    cad.save_document(
        doc,
        os.path.join(OUT_DIR, "wright_cap.wcad"),
        source={"language": "python", "text": script},
    )
    cad.export_3mf(doc, os.path.join(OUT_DIR, "wright_cap.3mf"))
    cad.export_stl(doc, os.path.join(OUT_DIR, "wright_cap.stl"))
    cad.render_offscreen(
        doc,
        width=900,
        height=650,
        eye=(150, 190, 105),
        target=(0, 20, 28),
        path=os.path.join(OUT_DIR, "hero.png"),
    )
    cad.render_offscreen(
        doc,
        width=900,
        height=650,
        eye=(70, 200, 70),
        target=(0, 30, 30),
        fov_deg=30,
        path=os.path.join(OUT_DIR, "front.png"),
    )
    cad.render_offscreen(
        doc,
        width=900,
        height=600,
        eye=(260, 0, 40),
        target=(0, 5, 28),
        ortho=True,
        path=os.path.join(OUT_DIR, "side.png"),
    )
    print(f"wrote {OUT_DIR}/wright_cap.{{wcad,3mf,stl}} and hero/front/side PNGs")


if __name__ == "__main__":
    main()
