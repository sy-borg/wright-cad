"""M28 assembly maturity: a solved mechanism, a refresh and an exploded view.

This example exercises the whole M28 surface on a small machine:

* a **gear pair** (ratio mate) driven by the ``turn`` parameter,
* a **rack** whose travel is the pinion's angle times its pitch radius,
* a **cam** indexing a lift table to move a follower,
* ``get_mates``/``solve_mates`` reporting DOF and conflicts,
* a **part refresh** after the wheel's radius changes,
* per-instance **color and material**, an **exploded view**, and the
  **BOM mass-properties roll-up**.

Everything is a program step: reopen the saved assembly, change ``turn``, and
the mechanism re-poses with the same ids.

Usage: .venv/bin/python examples/m28_assembly.py
"""

import math
import os
import sys
from pathlib import Path

sys.path.insert(0, "python")  # noqa: E402

from wright import Wright  # noqa: E402

OUT = "examples/m28_assembly"
TURN = 40.0
PITCH_RADIUS = 10.0
CAM_PROFILE = [[0.0, 0.0], [90.0, 8.0], [180.0, 0.0]]


def build_wheel(cad: Wright) -> int:
    doc = cad.create_document("wheel")["doc"]
    cad.set_parameter(doc, "wheel_r", 10.0, "wheel radius [mm]", min=4.0, max=30.0)
    cad.add_cylinder(doc, "wheel", center=(0, 0, 2.5), radius="wheel_r", height=5)
    return doc


def build_rack(cad: Wright) -> int:
    doc = cad.create_document("rack")["doc"]
    cad.add_box(doc, "bar", center=(0, 0, 0), size=(40, 6, 6))
    return doc


def build_cam(cad: Wright) -> int:
    doc = cad.create_document("cam")["doc"]
    cad.add_cylinder(doc, "disc", center=(0, 0, 2), radius=8, height=4)
    return doc


def build_follower(cad: Wright) -> int:
    doc = cad.create_document("follower")["doc"]
    cad.add_cylinder(doc, "pin", center=(0, 0, 6), radius=2.5, height=12)
    return doc


def main() -> None:
    os.makedirs(OUT, exist_ok=True)
    source = Path(__file__).read_text(encoding="utf-8")

    with Wright.spawn() as cad:
        cad.initialize()
        wheel_doc = build_wheel(cad)
        rack_doc = build_rack(cad)
        cam_doc = build_cam(cad)
        follower_doc = build_follower(cad)

        asm = cad.create_document("m28 mechanism")["doc"]
        cad.set_parameter(asm, "turn", TURN, "driver angle [deg]")
        for doc, name in (
            (wheel_doc, "wheel"),
            (rack_doc, "rack"),
            (cam_doc, "cam"),
            (follower_doc, "follower"),
        ):
            cad.import_part(asm, from_doc=doc, name=name)

        # Gear pair: A is the driver, B the driven wheel. A only ever appears
        # as the fixed side, so the solver grounds it automatically.
        gear_a = cad.add_instance(
            asm, "wheel", "gear_a", color=(0.25, 0.45, 0.75, 1), material="petg"
        )["instance"]
        gear_b = cad.add_instance(
            asm, "wheel", "gear_b", translation=(20, 0, 0),
            color=(0.85, 0.45, 0.15, 1), material="pla",
        )["instance"]
        cad.add_connector(asm, gear_a, "axis", (0, 0, 0), axis=(0, 0, 1))
        cad.add_connector(asm, gear_b, "axis", (0, 0, 0), axis=(0, 0, 1))
        gear = cad.add_mate(
            asm, "gear", (gear_a, "axis"), (gear_b, "axis"), ratio=-1.0
        )
        print("gear:", {k: gear.get(k) for k in ("solved", "dof", "conflicts")})

        # Rack and pinion: travel = pitch radius * driver angle.
        rack = cad.add_instance(
            asm, "rack", "rack1", translation=(0, 24, 0), material="pla"
        )["instance"]
        cad.add_connector(asm, rack, "travel", (0, 0, 0), axis=(1, 0, 0))
        rack_mate = cad.add_mate(
            asm, "rack", (gear_a, "axis"), (rack, "travel"),
            pitch_radius=PITCH_RADIUS,
        )
        print("rack:", {k: rack_mate.get(k) for k in ("solved", "dof", "conflicts")})

        # Cam and follower: the lift table indexes the follower's travel.
        cam = cad.add_instance(asm, "cam", "cam1", translation=(50, 0, 0), material="pla")
        bob = cad.add_instance(
            asm, "follower", "follower1", translation=(50, 0, 24), material="pla"
        )["instance"]
        cad.add_connector(asm, cam["instance"], "axis", (0, 0, 0), axis=(1, 0, 0))
        cad.add_connector(asm, bob, "travel", (0, 0, 0), axis=(0, 0, 1))
        cam_mate = cad.add_mate(
            asm, "cam", (cam["instance"], "axis"), (bob, "travel"),
            profile=CAM_PROFILE,
        )
        print("cam:", {k: cam_mate.get(k) for k in ("solved", "dof", "conflicts")})

        # Drive the mechanism through the assembly knob, then re-solve.
        cad.move_instance(asm, gear_a, rotation_deg=(0, 0, "turn"))
        cad.move_instance(asm, cam["instance"], rotation_deg=("turn", 0, 0))
        solved = cad.solve_mates(asm)
        print(
            "solved:",
            {k: solved.get(k) for k in ("solved", "dof", "equations", "iterations")},
        )
        for mate in solved["mates"]:
            print(
                f"  mate {mate['index']} {mate['kind']}: "
                f"{mate['position_error_mm']:.2e} mm, "
                f"{mate['angle_error_deg']:.2e} deg"
            )

        # A bare inspection (no motion) proves the state is consistent.
        check = cad.get_mates(asm)
        print("inspection:", {k: check.get(k) for k in ("solved", "grounded", "free")})

        # Adopt a wider wheel: the part is a snapshot, so refresh it in place.
        cad.set_parameter(wheel_doc, "wheel_r", 12.0)
        refreshed = cad.refresh_part(asm, "wheel", from_doc=wheel_doc)
        print("refresh:", refreshed)

        # BOM mass properties, with the two wheel materials side by side.
        bom = cad.bill_of_materials(asm, full=True)
        for row in bom["rows"]:
            print(
                f"BOM {row['item']}: {row['quantity']} x {row['part']} "
                f"{row['volume']:.0f} mm3, {row['mass_g']:.1f} g, "
                f"materials {row['materials']}"
            )
        print(
            "assembly mass:",
            f"{bom['assembly']['mass_g']:.1f} g",
            "center of mass:",
            [round(v, 1) for v in bom["assembly"]["center_of_mass"]],
        )

        # Save the assembled state, then show an exploded view.
        saved = os.path.abspath(f"{OUT}/m28_assembly.wcad")
        cad.save_document(asm, saved, source={"language": "python", "text": source})
        svg = os.path.abspath(f"{OUT}/m28_assembly.svg")
        cad.export_drawing(asm, svg, title="M28 mechanism", balloons=True, bom=True)
        exploded = cad.explode(asm, distance=35, direction=(0, 0, 1))
        png = os.path.abspath(f"{OUT}/m28_exploded.png")
        cad.render_offscreen(asm, path=png, width=1000, height=720)
        print("exploded:", len(exploded["moves"]), "instances")

        # Reopen the saved assembly and turn the knob: replay re-poses the
        # whole mechanism deterministically.
        reopened = cad.open_document(saved, name="m28 reopened")["doc"]
        cad.set_parameter(reopened, "turn", 70.0)
        scenes = cad.get_scene(reopened, meshes=False)["entities"]
        by_name = {e["name"]: e for e in scenes}
        angle_b = by_name["gear_b.wheel"]["rotation_deg"][2]
        rack_x = by_name["rack1.bar"]["translation"][0]
        follower_z = by_name["follower1.pin"]["translation"][2]
        expected_rack = PITCH_RADIUS * math.radians(70.0)
        print("replayed gear_b angle:", f"{angle_b:.2f} deg")
        print("replayed rack travel:", f"{rack_x:.2f} mm (expected {expected_rack:.2f})")
        print("replayed follower z:", f"{follower_z:.2f} mm")
        print(f"wrote {saved}, {svg} and {png}")


if __name__ == "__main__":
    main()
