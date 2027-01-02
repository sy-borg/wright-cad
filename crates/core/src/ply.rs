//! ASCII Stanford PLY export.
//!
//! One file carries every selected solid: world-space positions and normals,
//! the entity's RGBA as per-vertex color and triangle faces. Object names are
//! kept as `comment object ...` lines so a reader can split them if it wants.
//! ASCII keeps the file inspectable and deterministic, matching the SVG/DXF
//! text-export promise.

use std::fmt::Write as _;

use crate::interchange::{fmt_num, rgba_bytes, z_up_to_y_up, ExportScene};
use crate::{mat4, Error};

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Export {
    pub entities: usize,
    pub vertices: usize,
    pub tris: usize,
}

fn ply_text(scene: &ExportScene<'_>) -> (String, Export) {
    let mut vertex_count = 0usize;
    let mut face_count = 0usize;
    let mut entities = 0usize;
    for node in scene.nodes() {
        entities += 1;
        vertex_count += node.mesh.positions.len();
        face_count += node.mesh.indices.len() / 3;
    }

    let mut out = String::new();
    out.push_str("ply\nformat ascii 1.0\n");
    out.push_str("comment wright PLY export (units: mm, axes: right-handed Y-up)\n");
    for node in scene.nodes() {
        let name = node.name.replace(['\n', '\r'], " ");
        writeln!(out, "comment object {}", name.trim()).unwrap();
    }
    out.push_str(&format!("element vertex {vertex_count}\n"));
    out.push_str("property float x\nproperty float y\nproperty float z\n");
    out.push_str("property float nx\nproperty float ny\nproperty float nz\n");
    out.push_str("property uchar red\nproperty uchar green\nproperty uchar blue\nproperty uchar alpha\n");
    out.push_str(&format!("element face {face_count}\n"));
    out.push_str("property list uchar int vertex_indices\nend_header\n");

    let mut offset = 0usize;
    for node in scene.nodes() {
        let color = rgba_bytes(node.color);
        let inv = mat4::inverse(&node.world);
        let normal_matrix = inv.as_ref().map(transpose3);
        let count = node.mesh.positions.len();
        for i in 0..count {
            let p = z_up_to_y_up(mat4::transform_point(&node.world, node.mesh.positions[i]));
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
                "{} {} {} {} {} {} {} {} {} {}",
                fmt_num(p[0]),
                fmt_num(p[1]),
                fmt_num(p[2]),
                fmt_num(n[0]),
                fmt_num(n[1]),
                fmt_num(n[2]),
                color[0],
                color[1],
                color[2],
                color[3]
            )
            .unwrap();
        }
        for tri in node.mesh.indices.chunks_exact(3) {
            writeln!(
                out,
                "3 {} {} {}",
                offset + tri[0] as usize,
                offset + tri[1] as usize,
                offset + tri[2] as usize
            )
            .unwrap();
        }
        offset += count;
    }
    (
        out,
        Export {
            entities,
            vertices: vertex_count,
            tris: face_count,
        },
    )
}

/// Serialize the scene as ASCII PLY, returning `(bytes, stats)`.
pub fn ply_bytes(scene: &ExportScene<'_>) -> (Vec<u8>, Export) {
    let (text, stats) = ply_text(scene);
    (text.into_bytes(), stats)
}

/// Workspace-aware PLY writer used by the engine.
pub fn write_ply_in(
    workspace: &crate::Workspace,
    path: &str,
    scene: &ExportScene<'_>,
) -> Result<(String, Export, usize), Error> {
    let (bytes, stats) = ply_bytes(scene);
    let len = bytes.len();
    let resolved = workspace.write_bytes(path, &bytes)?;
    Ok((resolved, stats, len))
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

    #[test]
    fn ply_is_ascii_with_counts_and_world_coordinates() {
        let mesh = Box::leak(Box::new(geo::box_mesh([10.0, 10.0, 10.0])));
        let scene = ExportScene {
            groups: vec![ExportGroup::Loose(ExportNode {
                name: "cube",
                mesh,
                local: mat4::translation([100.0, 0.0, 0.0]),
                world: mat4::translation([100.0, 0.0, 0.0]),
                color: [0.5, 0.25, 0.0, 1.0],
                material: None,
            })],
        };
        let (bytes, stats) = ply_bytes(&scene);
        assert_eq!(stats.entities, 1);
        assert_eq!(stats.vertices, 24);
        assert_eq!(stats.tris, 12);
        let text = String::from_utf8(bytes).unwrap();
        assert!(text.starts_with("ply\nformat ascii 1.0\n"));
        assert!(text.contains("element vertex 24\n"));
        assert!(text.contains("element face 12\n"));
        assert!(text.contains("comment object cube\n"));
        assert!(text.contains("\n95 -5 -5 "));
        assert!(text.contains(" 128 64 0 255\n"));
        assert!(text.contains("\n3 0 1 2\n"));
    }
}
