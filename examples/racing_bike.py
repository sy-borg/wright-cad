#!/usr/bin/env python3
"""A simplified, three-colour racing bike made to sit on a shelf.

The bike is a scaled side-profile truss (wheel diameter 70 mm, overall length
~184 mm) built from swept round tubes, extruded rings and a few lofted blobs.
It is split into three printable colour groups:

* RED    - frame, fork, stem and dropouts;
* BLACK  - tyres, saddle, handlebar tape and pedals;
* SILVER - rims, hubs, spokes, seatpost and drivetrain.

Every group is watertight and they fit together at the dropouts, bottom
bracket and saddle.  Print the three groups separately (they all have a
natural flat side), then glue: the frame lies flat on its side, the wheels
lie flat as discs, and the bar/saddle print flat as well.

Usage: .venv/bin/python exports/racing_bike.py
"""

import base64
import math
import os
import sys

sys.path.insert(0, "python")  # noqa: E402

from wright import Wright  # noqa: E402

OUT = os.path.join("exports", "racing_bike")
NAME = "racing_bike"

# --- palette ---------------------------------------------------------------
RED = (0.82, 0.06, 0.08, 1.0)
BLACK = (0.045, 0.045, 0.05, 1.0)
SILVER = (0.72, 0.75, 0.78, 1.0)

# --- proportions (mm) ------------------------------------------------------
WHEEL_R = 35.0        # tyre outer radius -> 70 mm wheels
TIRE_IN = 30.4        # tyre inner radius
RIM_OUT = 30.6        # rim outer radius (slight interference with the tyre)
RIM_IN = 25.0
TIRE_W = 6.0
RIM_W = 3.2
HUB_R = 3.5
HUB_W = 10.4
SPOKES = 8

REAR = (-57.0, 0.0, WHEEL_R)
FRONT = (57.0, 0.0, WHEEL_R)
BB = (-10.0, 0.0, 29.0)          # bottom bracket
SEAT = (-22.0, 0.0, 80.0)        # seat cluster
HEAD_TOP = (41.0, 0.0, 84.0)
HEAD_BOT = (46.0, 0.0, 73.0)     # fork crown, just above the tyre
BAR = (48.0, 0.0, 87.0)          # handlebar clamp
SADDLE = (-27.0, 0.0, 94.8)

MAIN_R = 2.4
STAY_R = 1.7
SEATSTAY_R = 1.5
FORK_R = 1.8


def main() -> None:
    os.makedirs(OUT, exist_ok=True)
    cad = Wright.open()
    doc = cad.document(NAME, reset=True)

    profiles: dict[float, int] = {}

    def profile(radius: float) -> int:
        """One reusable circular sweep profile, parked out of camera range."""
        key = round(radius, 3)
        if key not in profiles:
            sketch = cad.add_sketch(
                doc,
                f"profile_{key:g}",
                plane={"origin": [500.0, 0.0, 0.0], "normal": [0.0, 0.0, 1.0]},
            )["entity"]
            cad.add_sketch_circle(doc, sketch, (0.0, 0.0), radius)
            cad.set_color(doc, sketch, (0.94, 0.95, 0.96, 1.0))
            profiles[key] = sketch
        return profiles[key]

    def tube(name, p1, p2, radius, color, segments=24):
        return cad.sweep(
            doc, profile(radius), [list(p1), list(p2)],
            segments=segments, name=name, color=color,
        )["entity"]

    def poly_tube(name, points, radius, color, segments=24):
        return cad.sweep(
            doc, profile(radius), [list(p) for p in points],
            segments=segments, name=name, color=color,
        )["entity"]

    def ring(name, cx, cz, outer, inner, y0, y1, color):
        sketch = cad.add_sketch(doc, name + "_sketch", plane="xz", offset=-y1)["entity"]
        cad.add_sketch_circle(doc, sketch, (cx, cz), outer)
        cad.add_sketch_circle(doc, sketch, (cx, cz), inner)
        cad.set_color(doc, sketch, color)
        return cad.extrude(doc, sketch, y1 - y0, name=name, color=color)["entity"]

    def disc(name, cx, cz, radius, y0, y1, color):
        sketch = cad.add_sketch(doc, name + "_sketch", plane="xz", offset=-y1)["entity"]
        cad.add_sketch_circle(doc, sketch, (cx, cz), radius)
        cad.set_color(doc, sketch, color)
        return cad.extrude(doc, sketch, y1 - y0, name=name, color=color)["entity"]

    def sphere(name, center, radius, color):
        return cad.add_sphere(doc, name=name, center=list(center), radius=radius,
                              color=color)["entity"]

    def union(name, parts, color):
        merged = cad.boolean(doc, "union", parts, name=name, color=color)["entity"]
        for part in parts:
            cad.delete(doc, part)
        return merged

    # --- frame ------------------------------------------------------------
    frame_parts = [
        tube("top_tube", SEAT, HEAD_TOP, MAIN_R, RED),
        tube("down_tube", HEAD_BOT, BB, MAIN_R, RED),
        tube("seat_tube", BB, SEAT, MAIN_R, RED),
        tube("head_tube", HEAD_BOT, HEAD_TOP, 2.8, RED),
        disc("bb_shell", BB[0], BB[2], 4.0, -6.0, 6.0, RED),
        sphere("seat_cluster", SEAT, 3.0, RED),
        disc("fork_crown", HEAD_BOT[0], HEAD_BOT[2], 3.0, -4.5, 4.5, RED),
        sphere("head_top_lug", HEAD_TOP, 2.8, RED),
        sphere("head_bot_lug", HEAD_BOT, 2.9, RED),
        tube("stem", HEAD_TOP, BAR, 1.9, RED),
        sphere("bar_clamp", BAR, 2.3, RED),
    ]
    for side in (-1.0, 1.0):
        # Stays and fork blades pass outside the 6 mm tyre so the colour
        # groups do not interpenetrate.
        y = side * 4.8
        frame_parts.append(
            poly_tube(
                f"chainstay_{side:+.0f}",
                [(BB[0], side * 6.0, BB[2]), (REAR[0], y, REAR[2])],
                STAY_R, RED,
            )
        )
        frame_parts.append(
            poly_tube(
                f"seatstay_{side:+.0f}",
                [(SEAT[0], side * 2.0, SEAT[2]), (REAR[0], y, REAR[2])],
                SEATSTAY_R, RED,
            )
        )
        frame_parts.append(
            poly_tube(
                f"fork_blade_{side:+.0f}",
                [
                    (HEAD_BOT[0], side * 5.2, HEAD_BOT[2]),
                    (49.0, side * 5.2, 61.0),
                    (54.0, side * 5.2, 46.0),
                    (FRONT[0], side * 5.2, FRONT[2]),
                ],
                FORK_R, RED,
            )
        )
        frame_parts.append(sphere(f"rear_dropout_{side:+.0f}",
                                  (REAR[0], y, REAR[2]), 1.9, RED))
        frame_parts.append(sphere(f"front_dropout_{side:+.0f}",
                                  (FRONT[0], side * 5.2, FRONT[2]), 1.7, RED))
    frame = union("frame", frame_parts, RED)

    # --- wheels -----------------------------------------------------------
    tyres = []
    wheel_rims = []
    for label, axle in (("rear", REAR), ("front", FRONT)):
        x, _, z = axle
        tyre = ring(f"tyre_{label}", x, z, WHEEL_R, TIRE_IN,
                    -TIRE_W / 2, TIRE_W / 2, BLACK)
        rim = ring(f"rim_{label}", x, z, RIM_OUT, RIM_IN,
                   -RIM_W / 2, RIM_W / 2, SILVER)
        hub = disc(f"hub_{label}", x, z, HUB_R, -HUB_W / 2, HUB_W / 2, SILVER)
        wheel_parts = [rim, hub]
        for k in range(SPOKES):
            angle = math.radians(22.5 + k * 360.0 / SPOKES)
            dx, dz = math.cos(angle), math.sin(angle)
            wheel_parts.append(
                tube(
                    f"spoke_{label}_{k}",
                    (x + 2.0 * dx, 0.0, z + 2.0 * dz),
                    (x + 26.5 * dx, 0.0, z + 26.5 * dz),
                    0.9, SILVER, segments=12,
                )
            )
        wheel_rims.append(union(f"wheel_{label}", wheel_parts, SILVER))
        tyres.append(tyre)

    # --- saddle -----------------------------------------------------------
    saddle_main = sphere("saddle_main", SADDLE, 1.0, BLACK)
    cad.transform(doc, saddle_main, scale=(11.0, 4.8, 2.2))
    saddle_nose = sphere("saddle_nose", (-16.8, 0.0, 94.2), 1.0, BLACK)
    cad.transform(doc, saddle_nose, scale=(6.5, 3.2, 1.7))
    saddle = union("saddle", [saddle_main, saddle_nose], BLACK)

    # --- handlebar (drops) ------------------------------------------------
    bar_parts = [tube("bar_top", (BAR[0], -18.0, BAR[2]),
                      (BAR[0], 18.0, BAR[2]), 1.7, BLACK)]
    for side in (-1.0, 1.0):
        y = side * 18.0
        bar_parts.append(
            poly_tube(
                f"drop_{side:+.0f}",
                [
                    (48.0, y, 87.0),
                    (54.0, y, 87.6),
                    (58.0, y, 84.0),
                    (58.0, y, 77.0),
                    (54.0, y, 71.0),
                    (48.0, y, 69.4),
                ],
                1.6, BLACK,
            )
        )
        bar_parts.append(sphere(f"bar_end_{side:+.0f}", (48.0, y, 87.0), 1.7, BLACK))
    handlebar = union("handlebar", bar_parts, BLACK)

    # --- seatpost, drivetrain --------------------------------------------
    cad.sweep(doc, profile(1.4), [list(SEAT), [-25.5, 0.0, 93.0]],
              segments=20, name="seatpost", color=SILVER)

    ring("chainring", BB[0], BB[2], 10.0, 6.4, -6.8, -5.0, SILVER)
    ring("rear_cog", REAR[0], REAR[2], 4.5, 1.5, -6.8, -5.0, SILVER)
    disc("spindle", BB[0], BB[2], 1.8, -7.0, 7.0, SILVER)
    tube("chain_top", (BB[0], -5.9, BB[2] + 9.8), (REAR[0], -5.9, REAR[2] + 4.4),
         0.8, SILVER, segments=10)
    tube("chain_bottom", (BB[0], -5.9, BB[2] - 9.8), (REAR[0], -5.9, REAR[2] - 4.4),
         0.8, SILVER, segments=10)

    for side, angle in ((-1.0, -30.0), (1.0, 150.0)):
        a = math.radians(angle)
        end = (BB[0] + 12.5 * math.cos(a), side * 6.8, BB[2] + 12.5 * math.sin(a))
        tube(f"crank_{side:+.0f}", BB, end, 2.0, SILVER)
        cad.add_box(doc, name=f"pedal_{side:+.0f}",
                    center=(end[0], side * 8.5, end[2]),
                    size=(8.0, 7.0, 2.5), color=BLACK)

    # --- optional shelf plinth -------------------------------------------
    # The bike rests on this 4 mm bevelled plate, so it stands on a shelf
    # instead of falling over. It sits just below z=0; the tyres touch its
    # top face. Leave it out if you want the bare bike.
    plinth = cad.add_box(doc, name="display_plinth", center=(0.0, 0.0, -2.0),
                         size=(190.0, 56.0, 4.0), color=BLACK)["entity"]
    cad.chamfer(doc, plinth, 0.8)

    # --- report, verify, export ------------------------------------------
    scene = cad.get_scene(doc)
    solids = [e for e in scene["entities"] if e.get("sketch") is None]
    print(f"entities: {len(scene['entities'])} ({len(solids)} solids)")

    report = cad.validate(doc, min_wall_mm=1.0, min_feature_mm=1.0)
    print(f"validate: ok={report['ok']}")
    for solid in report["solids"]:
        print(
            f"  {solid['name']:<14} watertight={solid['watertight']} "
            f"volume={solid['volume']:8.0f} mm3 min_wall={solid.get('min_wall', 0):.2f}"
        )
    warnings = report.get("warnings", [])
    print(
        f"  print warnings: {len(warnings)} "
        "(assembly pose only; the three groups print as flat parts)"
    )

    solid_ids = [e["id"] for e in solids]
    props = cad.mass_properties(doc, entities=solid_ids, material="pla")
    for row in props["solids"]:
        print(f"  mass {row['name']:<14} {row.get('mass_g', 0):6.1f} g")
    print(f"  total mass {props['assembly']['mass_g']:.1f} g")

    # Camera fitted by hand to the assembled model.
    views = {
        "hero": dict(width=1100, height=850, eye=(170.0, -245.0, 130.0),
                     target=(0.0, 0.0, 48.0), up=(0.0, 0.0, 1.0), fov_deg=32.0,
                     ortho=True),
        "side": dict(width=1400, height=800, eye=(0.0, -320.0, 48.0),
                     target=(0.0, 0.0, 48.0), up=(0.0, 0.0, 1.0), fov_deg=30.0,
                     ortho=True),
        "front": dict(width=800, height=800, eye=(320.0, 0.0, 55.0),
                      target=(0.0, 0.0, 55.0), up=(0.0, 0.0, 1.0), fov_deg=30.0,
                      ortho=True),
    }
    for label, view in views.items():
        path = os.path.join(OUT, f"{label}.png")
        result = cad.render_offscreen(
            doc, background=(0.94, 0.95, 0.96, 1.0), path=path, **view
        )
        assert base64.b64decode(result["png_base64"])[:8] == b"\x89PNG\r\n\x1a\n"
        print(f"render {label:<5} -> {path} ({os.path.getsize(path)} bytes)")

    stl = os.path.abspath(os.path.join(OUT, "racing_bike.stl"))
    result = cad.export_stl(doc, stl)
    print(f"stl -> {stl} ({result['tris']} tris, {result['bytes']} bytes)")

    mf = os.path.abspath(os.path.join(OUT, "racing_bike.3mf"))
    result = cad.export_3mf(doc, mf)
    print(f"3mf -> {mf} ({result['objects']} objects, {result['bytes']} bytes)")

    # One STL per colour group, for people who print the three colours on
    # separate machines and assemble afterwards.
    by_name = {e["name"]: e["id"] for e in solids}
    groups = {
        "frame": ["frame"],
        "black": ["tyre_rear", "tyre_front", "saddle", "handlebar",
                  "pedal_-1", "pedal_+1", "display_plinth"],
        "silver": ["wheel_rear", "wheel_front", "seatpost", "chainring",
                   "rear_cog", "spindle", "chain_top", "chain_bottom",
                   "crank_-1", "crank_+1"],
    }
    for label, names in groups.items():
        path = os.path.abspath(os.path.join(OUT, f"racing_bike_{label}.stl"))
        result = cad.export_stl(doc, path, entities=[by_name[n] for n in names])
        print(f"stl {label:<6} -> {path} ({result['tris']} tris)")

    bbox = props["assembly"]["bbox"]
    size = [bbox["max"][i] - bbox["min"][i] for i in range(3)]
    print(f"size: {size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm")

    with open(__file__, encoding="utf-8") as fh:
        source = {"language": "python", "text": fh.read()}
    wcad = os.path.abspath(os.path.join(OUT, "racing_bike.wcad"))
    result = cad.save_document(doc, wcad, source=source)
    print(f"wcad -> {wcad} ({result['bytes']} bytes, {result['params']} params)")


if __name__ == "__main__":
    main()
