//! Wavefront OBJ export with a companion material library (`.mtl`).
//!
//! Geometry is baked into world space, one `o` object per selected solid and
//! one `usemtl` per distinct color/material. Positions and normals keep the
//! mesh's crease vertices (`f v//vn`), so hard edges stay hard in DCC tools.
//! The OBJ and MTL are deterministic text: first-use material order, sorted
//! maps, no timestamps.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::Path;

use wright_protocol::MaterialSpec;

use crate::interchange::{fmt_num, rgba_bytes, z_up_to_y_up, ExportScene};
use crate::{mat4, Error};

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Export {
    pub entities: usize,
    pub vertices: usize,
    pub tris: usize,
}

struct MaterialDef {
    name: String,
    color_f32: [f32; 4],
    material: Option<MaterialSpec>,
}

fn material_key(color: [f32; 4], material: Option<&MaterialSpec>) -> String {
    let bytes = rgba_bytes(color);
    let mut key = format!("{:02x}{:02x}{:02x}{:02x}", bytes[0], bytes[1], bytes[2], bytes[3]);
    if let Some(m) = material {
        key.push('|');
        key.push_str(&m.name);
        key.push('|');
        key.push_str(&m.density_g_cm3.to_bits().to_string());
        key.push('|');
        key.push_str(&m.cost_per_kg.to_bits().to_string());
    }
    key
}

fn sanitize_name(raw: &str) -> String {
    let mut out = String::new();
    for ch in raw.chars() {
        if ch.is_whitespace() || ch == '\n' || ch == '\r' {
            out.push('_');
        } else if !ch.is_control() {
            out.push(ch);
        }
    }
    let out = out.trim_matches('_').to_string();
    if out.is_empty() { "material".into() } else { out }
}

fn collect_materials(scene: &ExportScene<'_>) -> (Vec<MaterialDef>, BTreeMap<String, usize>) {
    let mut defs: Vec<MaterialDef> = Vec::new();
    let mut by_key: BTreeMap<String, usize> = BTreeMap::new();
    let mut used_names: BTreeMap<String, usize> = BTreeMap::new();
    for node in scene.nodes() {
        let key = material_key(node.color, node.material);
        if by_key.contains_key(&key) {
            continue;
        }
        let bytes = rgba_bytes(node.color);
        let base = match node.material {
            Some(m) => sanitize_name(&m.name),
            None => format!(
                "color_{:02x}{:02x}{:02x}{:02x}",
                bytes[0], bytes[1], bytes[2], bytes[3]
            ),
        };
        let count = used_names.entry(base.clone()).or_insert(0);
        *count += 1;
        let name = if *count == 1 {
            base
        } else {
            format!("{base}_{}", *count)
        };
        let idx = defs.len();
        defs.push(MaterialDef {
            name,
            color_f32: [
                node.color[0].clamp(0.0, 1.0),
                node.color[1].clamp(0.0, 1.0),
                node.color[2].clamp(0.0, 1.0),
                node.color[3].clamp(0.0, 1.0),
            ],
            material: node.material.cloned(),
        });
        by_key.insert(key, idx);
    }
    (defs, by_key)
}

fn obj_text(scene: &ExportScene<'_>, mtl_name: &str) -> (String, Export) {
    let (materials, by_key) = collect_materials(scene);
    let mut out = String::new();
    out.push_str("# wright OBJ export (units: mm, axes: right-handed Y-up)\n");
    writeln!(out, "mtllib {mtl_name}").unwrap();

    let mut vertex_offset: u32 = 0;
    let mut vertices = 0usize;
    let mut tris = 0usize;
    let mut entities = 0usize;
    for node in scene.nodes() {
        entities += 1;
        let key = material_key(node.color, node.material);
        let material = materials[by_key[&key]].name.as_str();
        let name = node.name.replace(['\n', '\r'], " ");
        writeln!(out, "o {}", if name.trim().is_empty() { "solid" } else { name.trim() }).unwrap();
        writeln!(out, "usemtl {material}").unwrap();

        let positions: Vec<[f32; 3]> = node
            .mesh
            .positions
            .iter()
            .map(|&p| z_up_to_y_up(mat4::transform_point(&node.world, p)))
            .collect();
        for p in &positions {
            writeln!(
                out,
                "v {} {} {}",
                fmt_num(p[0]),
                fmt_num(p[1]),
                fmt_num(p[2])
            )
            .unwrap();
        }
        let inv = mat4::inverse(&node.world);
        let normal_matrix = inv.as_ref().map(|m| transpose3(m));
        for i in 0..positions.len() {
            let n = node.mesh.normals.get(i).copied().unwrap_or([0.0, 0.0, 1.0]);
            let n = match &normal_matrix {
                Some(nm) => normalize([
                    nm[0][0] * n[0] + nm[0][1] * n[1] + nm[0][2] * n[2],
                    nm[1][0] * n[0] + nm[1][1] * n[1] + nm[1][2] * n[2],
                    nm[2][0] * n[0] + nm[2][1] * n[1] + nm[2][2] * n[2],
                ]),
                None => n,
            };
            let n = z_up_to_y_up(n);
            writeln!(
                out,
                "vn {} {} {}",
                fmt_num(n[0]),
                fmt_num(n[1]),
                fmt_num(n[2])
            )
            .unwrap();
        }
        for tri in node.mesh.indices.chunks_exact(3) {
            let a = vertex_offset + tri[0] + 1;
            let b = vertex_offset + tri[1] + 1;
            let c = vertex_offset + tri[2] + 1;
            writeln!(out, "f {a}//{a} {b}//{b} {c}//{c}").unwrap();
            tris += 1;
        }
        vertices += positions.len();
        vertex_offset = u32::try_from(vertices).unwrap_or(u32::MAX);
    }
    (out, Export { entities, vertices, tris })
}

fn mtl_text(materials: &[MaterialDef]) -> String {
    let mut out = String::new();
    out.push_str("# wright material library\n");
    for m in materials {
        writeln!(out, "newmtl {}", m.name).unwrap();
        let [r, g, b, a] = m.color_f32;
        writeln!(out, "Ka 0 0 0").unwrap();
        writeln!(
            out,
            "Kd {} {} {}",
            fmt_num(r),
            fmt_num(g),
            fmt_num(b)
        )
        .unwrap();
        writeln!(out, "Ks 0 0 0").unwrap();
        writeln!(out, "d {}", fmt_num(a)).unwrap();
        writeln!(out, "illum 1").unwrap();
        if let Some(spec) = &m.material {
            writeln!(
                out,
                "# print material {} (density {} g/cm^3, {} USD/kg)",
                spec.name, spec.density_g_cm3, spec.cost_per_kg
            )
            .unwrap();
        }
    }
    out
}

fn mtl_path_for(path: &str) -> String {
    if path.len() >= 4 && path[path.len() - 4..].eq_ignore_ascii_case(".obj") {
        format!("{}.mtl", &path[..path.len() - 4])
    } else {
        format!("{path}.mtl")
    }
}

/// Serialize the scene as `(obj text, mtl text, export stats)`.
pub fn obj_bytes(scene: &ExportScene<'_>, obj_name: &str) -> (Vec<u8>, Vec<u8>, Export) {
    let mtl_name = Path::new(obj_name)
        .file_name()
        .and_then(|n| n.to_str())
        .map(|_| {
            let p = mtl_path_for(obj_name);
            Path::new(&p)
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or("materials.mtl")
                .to_string()
        })
        .unwrap_or_else(|| "materials.mtl".to_string());
    let (materials, _) = collect_materials(scene);
    let (text, stats) = obj_text(scene, &mtl_name);
    let mtl = mtl_text(&materials);
    (text.into_bytes(), mtl.into_bytes(), stats)
}

/// Workspace-aware OBJ + MTL writer used by the engine. Returns `(resolved
/// path, resolved materials path, stats, obj bytes)`.
pub fn write_obj_in(
    workspace: &crate::Workspace,
    path: &str,
    scene: &ExportScene<'_>,
) -> Result<(String, String, Export, usize), Error> {
    let (obj, mtl, stats) = obj_bytes(scene, path);
    // Write the library first so the OBJ never points at a missing file when
    // the second write fails on a policy error.
    let mtl_path = mtl_path_for(path);
    let resolved_mtl = workspace.write_bytes(&mtl_path, &mtl)?;
    let resolved = workspace.write_bytes(path, &obj)?;
    Ok((resolved, resolved_mtl, stats, obj.len()))
}

fn transpose3(m: &wright_protocol::Mat4) -> [[f32; 3]; 3] {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

fn normalize(v: [f32; 3]) -> [f32; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len > 1e-12 {
        [v[0] / len, v[1] / len, v[2] / len]
    } else {
        [0.0, 0.0, 1.0]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo;
    use crate::interchange::{ExportGroup, ExportNode, ExportScene};
    use crate::mat4;

    fn scene() -> (MeshHolder, ExportScene<'static>) {
        let mesh = geo::box_mesh([10.0, 10.0, 10.0]);
        let mesh = Box::leak(Box::new(mesh));
        let scene = ExportScene {
            groups: vec![ExportGroup::Loose(ExportNode {
                name: "cube",
                mesh,
                local: mat4::translation([100.0, 0.0, 0.0]),
                world: mat4::translation([100.0, 0.0, 0.0]),
                color: [1.0, 0.0, 0.0, 1.0],
                material: None,
            })],
        };
        (MeshHolder, scene)
    }

    struct MeshHolder;

    #[test]
    fn obj_has_world_vertices_faces_and_mtl() {
        let (_, scene) = scene();
        let (obj, mtl, stats) = obj_bytes(&scene, "part.obj");
        let text = String::from_utf8(obj).unwrap();
        assert_eq!(stats.entities, 1);
        assert_eq!(stats.vertices, 24);
        assert_eq!(stats.tris, 12);
        assert!(text.contains("o cube"));
        assert!(text.contains("mtllib part.mtl"));
        assert!(text.contains("usemtl color_ff0000ff"));
        assert!(text.contains("v 95 "));
        assert!(text.contains("f 1//1 2//2 3//3"));
        let mtext = String::from_utf8(mtl).unwrap();
        assert!(mtext.contains("newmtl color_ff0000ff"));
        assert!(mtext.contains("Kd 1 0 0"));
    }
}
