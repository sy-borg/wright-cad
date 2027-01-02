"""M30 interoperability breadth: one assembly, many downstream formats.

Builds a small two-instance assembly with a named print material and colors,
then writes glTF, GLB, OBJ (+ MTL), PLY, 3MF and STEP. The mesh viewer formats
(glTF/GLB, OBJ, PLY) are rotated to Y-up; 3MF and STEP stay canonical Z-up. The
3MF file is imported back to prove its world geometry round-trips.

Usage: .venv/bin/python examples/m30_interop.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))

from wright import Wright  # noqa: E402


def main() -> None:
    out = Path("examples/m30_interop")
    out.mkdir(parents=True, exist_ok=True)

    with Wright.spawn() as cad:
        part_doc = cad.create_document("link part")["doc"]
        box = cad.add_box(
            part_doc,
            name="body",
            center=(0, 0, 0),
            size=(20, 10, 6),
            color=(0.2, 0.4, 0.6, 1.0),
        )["entity"]
        cad.set_material(part_doc, box, "petg")

        assembly = cad.create_document("m30 assembly")["doc"]
        cad.import_part(assembly, from_doc=part_doc, name="link")
        cad.add_instance(
            assembly, "link", "left", translation=(0, 0, 0), color=(0.2, 0.4, 0.6, 1.0)
        )
        cad.add_instance(
            assembly,
            "link",
            "right",
            translation=(30, 0, 0),
            rotation_deg=(0, 0, 20),
            color=(0.8, 0.35, 0.15, 1.0),
        )

        gltf = cad.export_gltf(assembly, str(out / "assembly.gltf"))
        print(
            f"glTF: {gltf['nodes']} nodes, {gltf['meshes']} meshes, "
            f"{gltf['materials']} materials, {gltf['tris']} triangles"
        )
        glb = cad.export_glb(assembly, str(out / "assembly.glb"))
        print(f"GLB: {glb['bytes']} bytes, {glb['tris']} triangles")
        obj = cad.export_obj(assembly, str(out / "assembly.obj"))
        print(
            f"OBJ: {obj['vertices']} vertices, {obj['tris']} faces, "
            f"materials -> {Path(obj['materials_path']).name}"
        )
        ply = cad.export_ply(assembly, str(out / "assembly.ply"))
        print(f"PLY: {ply['vertices']} vertices, {ply['tris']} faces")
        mf = cad.export_3mf(assembly, str(out / "assembly.3mf"))
        print(
            f"3MF: {mf['objects']} build items, {mf['instances']} instances, "
            f"{mf['materials']} material/color bases"
        )
        step = cad.export_step(assembly, str(out / "assembly.step"))
        print(
            f"STEP: {step['products']} products, {step['instances']} occurrences, "
            f"{step['colors']} colors, {step['faces']} faceted faces"
        )
        print("axes: STL/3MF/STEP Z-up; glTF/GLB, OBJ and PLY Y-up")

        # Round-trip the instance-bearing 3MF through import_mesh.
        check = cad.create_document("roundtrip")["doc"]
        imported = cad.import_mesh(
            check, str(out / "assembly.3mf"), name="assembly"
        )
        bbox = cad.get_scene(check, meshes=False)["entities"][0]["world_bbox"]
        print(
            f"3MF re-import: {imported['triangles']} triangles, "
            f"x {bbox['min'][0]:.1f}..{bbox['max'][0]:.1f} mm"
        )

        source = Path(__file__).read_text()
        cad.save_document(
            assembly,
            str(out / "assembly.wcad"),
            source={"language": "python", "text": source},
        )
        print(f"saved {out / 'assembly.wcad'}")


if __name__ == "__main__":
    main()
