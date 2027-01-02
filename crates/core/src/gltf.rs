//! glTF 2.0 and binary GLB export.
//!
//! One scene graph keeps what the other mesh formats lose: named nodes,
//! per-material colors (and print-material extras), and assembly instance
//! hierarchy (an instance node whose children are the part's solid meshes).
//! Geometry is embedded: `.gltf` uses a base64 data URI and `.glb` uses the
//! standard JSON + BIN chunks. Everything is deterministic — buffer order,
//! accessor order and JSON key order follow first use in a `BTreeMap`/`Vec`
//! and never clocks or hash iteration.

use std::collections::BTreeMap;

use serde_json::{json, Value};
use wright_protocol::{Mat4, MaterialSpec, Rgba};

use crate::interchange::{
    mesh_appearance_key, rgba_bytes, z_up_to_y_up, z_up_to_y_up_matrix, ExportGroup, ExportNode,
    ExportScene,
};
use crate::Error;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Export {
    pub nodes: usize,
    pub meshes: usize,
    pub materials: usize,
    pub tris: usize,
}

fn matrix_array(m: &Mat4) -> Value {
    // Convert the canonical Z-up model matrix into glTF's Y-up frame, then
    // emit the column-major `[col][row]` order glTF expects.
    let m = z_up_to_y_up_matrix(m);
    let mut out = Vec::with_capacity(16);
    for col in &m {
        for v in col {
            out.push(json!(v));
        }
    }
    Value::Array(out)
}

fn material_key(color: Rgba, material: Option<&MaterialSpec>) -> String {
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

struct GltfBuilder<'a> {
    title: &'a str,
    buffer: Vec<u8>,
    buffer_views: Vec<Value>,
    accessors: Vec<Value>,
    meshes: Vec<Value>,
    mesh_by_key: BTreeMap<(String, String), usize>,
    materials: Vec<Value>,
    material_by_key: BTreeMap<String, usize>,
    nodes: Vec<Value>,
    root_nodes: Vec<usize>,
    tris: usize,
}

impl<'a> GltfBuilder<'a> {
    fn new(title: &'a str) -> Self {
        Self {
            title,
            buffer: Vec::new(),
            buffer_views: Vec::new(),
            accessors: Vec::new(),
            meshes: Vec::new(),
            mesh_by_key: BTreeMap::new(),
            materials: Vec::new(),
            material_by_key: BTreeMap::new(),
            nodes: Vec::new(),
            root_nodes: Vec::new(),
            tris: 0,
        }
    }

    fn material_for(&mut self, color: Rgba, material: Option<&MaterialSpec>) -> usize {
        let key = material_key(color, material);
        if let Some(&idx) = self.material_by_key.get(&key) {
            return idx;
        }
        let idx = self.materials.len();
        let channel = |v: f32| {
            let c = v.clamp(0.0, 1.0) as f64;
            (c * 1_000_000.0).round() / 1_000_000.0
        };
        let c = [channel(color[0]), channel(color[1]), channel(color[2]), channel(color[3])];
        let mut pbr = json!({
            "baseColorFactor": c,
            "metallicFactor": 0.0,
            "roughnessFactor": 0.8,
        });
        if material.is_none() {
            // Keep the default factor list shape stable.
            pbr["baseColorFactor"] = json!(c);
        }
        let mut obj = json!({
            "name": material.map(|m| m.name.clone()).unwrap_or_else(|| format!("color_{}", idx + 1)),
            "pbrMetallicRoughness": pbr,
        });
        if color[3] < 1.0 {
            obj["alphaMode"] = json!("BLEND");
        }
        if let Some(m) = material {
            obj["extras"] = json!({
                "wright_material": m.name,
                "density_g_cm3": m.density_g_cm3,
                "cost_per_kg": m.cost_per_kg,
            });
        }
        self.materials.push(obj);
        self.material_by_key.insert(key, idx);
        idx
    }

    fn append_bytes(&mut self, data: &[u8], target: Option<u32>) -> usize {
        // Keep every view 4-byte aligned (all our data is f32/u32 anyway).
        while self.buffer.len() % 4 != 0 {
            self.buffer.push(0);
        }
        let offset = self.buffer.len();
        self.buffer.extend_from_slice(data);
        let mut view = json!({
            "buffer": 0,
            "byteOffset": offset,
            "byteLength": data.len(),
        });
        if let Some(t) = target {
            view["target"] = json!(t);
        }
        let idx = self.buffer_views.len();
        self.buffer_views.push(view);
        idx
    }

    fn mesh_for(&mut self, node: &ExportNode<'_>) -> usize {
        let material_idx = self.material_for(node.color, node.material);
        let mkey = material_key(node.color, node.material);
        let gkey = mesh_appearance_key(node.mesh, node.color, node.material);
        let key = (gkey, mkey);
        if let Some(&idx) = self.mesh_by_key.get(&key) {
            return idx;
        }

        let mesh = node.mesh;
        // glTF mandates +Y up; convert mesh-local vertices/normals from the
        // canonical Z-up frame. The node matrices are conjugated to match.
        let converted_positions: Vec<[f32; 3]> =
            mesh.positions.iter().map(|p| z_up_to_y_up(*p)).collect();
        let positions: Vec<f32> = converted_positions
            .iter()
            .flat_map(|p| p.iter().copied())
            .collect();
        let mut pmin = [f32::INFINITY; 3];
        let mut pmax = [f32::NEG_INFINITY; 3];
        for p in &converted_positions {
            for k in 0..3 {
                pmin[k] = pmin[k].min(p[k]);
                pmax[k] = pmax[k].max(p[k]);
            }
        }
        if converted_positions.is_empty() {
            pmin = [0.0; 3];
            pmax = [0.0; 3];
        }
        let normals: Vec<f32> = if mesh.normals.len() == mesh.positions.len() {
            mesh.normals
                .iter()
                .flat_map(|n| z_up_to_y_up(*n).into_iter())
                .collect()
        } else {
            // Defensive fallback for raw meshes without shading normals.
            (0..mesh.positions.len()).flat_map(|_| [0.0f32, 1.0, 0.0]).collect()
        };
        let indices: Vec<u32> = mesh.indices.clone();

        let pos_bytes: Vec<u8> = positions.iter().flat_map(|v| v.to_le_bytes()).collect();
        let pos_view = self.append_bytes(&pos_bytes, Some(34962));
        let pos_accessor = self.accessors.len();
        self.accessors.push(json!({
            "bufferView": pos_view,
            "componentType": 5126,
            "count": mesh.positions.len(),
            "type": "VEC3",
            "min": pmin.map(|v| v as f64),
            "max": pmax.map(|v| v as f64),
        }));

        let normal_bytes: Vec<u8> = normals.iter().flat_map(|v| v.to_le_bytes()).collect();
        let normal_view = self.append_bytes(&normal_bytes, Some(34962));
        let normal_accessor = self.accessors.len();
        self.accessors.push(json!({
            "bufferView": normal_view,
            "componentType": 5126,
            "count": normals.len() / 3,
            "type": "VEC3",
        }));

        let index_bytes: Vec<u8> = indices.iter().flat_map(|v| v.to_le_bytes()).collect();
        let index_view = self.append_bytes(&index_bytes, Some(34963));
        let index_accessor = self.accessors.len();
        self.accessors.push(json!({
            "bufferView": index_view,
            "componentType": 5125,
            "count": indices.len(),
            "type": "SCALAR",
        }));

        let mesh_idx = self.meshes.len();
        self.meshes.push(json!({
            "name": node.name,
            "primitives": [{
                "attributes": {
                    "POSITION": pos_accessor,
                    "NORMAL": normal_accessor,
                },
                "indices": index_accessor,
                "material": material_idx,
                "mode": 4,
            }],
        }));
        self.mesh_by_key.insert(key, mesh_idx);
        mesh_idx
    }

    fn add_loose(&mut self, node: &ExportNode<'_>) {
        let mesh = self.mesh_for(node);
        let idx = self.nodes.len();
        self.nodes.push(json!({
            "name": node.name,
            "matrix": matrix_array(&node.local),
            "mesh": mesh,
        }));
        self.root_nodes.push(idx);
        self.tris += node.mesh.indices.len() / 3;
    }

    fn add_instance(&mut self, inst: &crate::interchange::ExportInstance<'_>) {
        let parent_idx = self.nodes.len();
        self.nodes.push(Value::Null); // filled after children are appended
        let mut children = Vec::new();
        for member in &inst.members {
            let mesh = self.mesh_for(member);
            let child_idx = self.nodes.len();
            self.nodes.push(json!({
                "name": member.name,
                "matrix": matrix_array(&member.local),
                "mesh": mesh,
            }));
            children.push(child_idx);
            self.tris += member.mesh.indices.len() / 3;
        }
        self.nodes[parent_idx] = json!({
            "name": inst.name,
            "matrix": matrix_array(&inst.placement),
            "children": children,
            "extras": {"instance": inst.id, "part": inst.part},
        });
        self.root_nodes.push(parent_idx);
    }

    fn json_value(&self, binary: bool) -> Value {
        let buffer_len = self.buffer.len();
        let buffer = if binary {
            json!({ "byteLength": buffer_len })
        } else {
            json!({
                "byteLength": buffer_len,
                "uri": format!("data:application/octet-stream;base64,{}", base64(&self.buffer)),
            })
        };
        let mut root = json!({
            "asset": {
                "version": "2.0",
                "generator": "wright",
                "extras": {
                    "units": "mm",
                    "title": self.title,
                    "up_axis": "Y",
                    "source_up_axis": "Z",
                },
            },
            "scene": 0,
            "scenes": [{
                "name": if self.title.trim().is_empty() { "wright" } else { self.title },
                "nodes": self.root_nodes,
            }],
            "nodes": self.nodes,
            "meshes": self.meshes,
            "materials": self.materials,
            "accessors": self.accessors,
            "bufferViews": self.buffer_views,
            "buffers": [buffer],
        });
        // Omit empty arrays? Keeping them is valid glTF and easier to inspect.
        if self.materials.is_empty() {
            root["materials"] = json!([]);
        }
        root
    }
}

/// Serialize the scene as compact glTF JSON (`.gltf`) or binary GLB (`.glb`).
/// Returns `(bytes, export stats, is_binary)`.
pub fn gltf_bytes(scene: &ExportScene<'_>, title: &str, binary: bool) -> (Vec<u8>, Export, bool) {
    if binary {
        let (bytes, stats) = glb_bytes(scene, title);
        return (bytes, stats, true);
    }
    let mut builder = GltfBuilder::new(title);
    for group in &scene.groups {
        match group {
            ExportGroup::Loose(node) => builder.add_loose(node),
            ExportGroup::Instance(inst) => builder.add_instance(inst),
        }
    }
    let stats = Export {
        nodes: builder.nodes.len(),
        meshes: builder.meshes.len(),
        materials: builder.materials.len(),
        tris: builder.tris,
    };
    let value = builder.json_value(false);
    let mut text = serde_json::to_string_pretty(&value).expect("glTF JSON serializes");
    text.push('\n');
    (text.into_bytes(), stats, false)
}

fn glb_bytes(scene: &ExportScene<'_>, title: &str) -> (Vec<u8>, Export) {
    let mut builder = GltfBuilder::new(title);
    for group in &scene.groups {
        match group {
            ExportGroup::Loose(node) => builder.add_loose(node),
            ExportGroup::Instance(inst) => builder.add_instance(inst),
        }
    }
    let stats = Export {
        nodes: builder.nodes.len(),
        meshes: builder.meshes.len(),
        materials: builder.materials.len(),
        tris: builder.tris,
    };
    let value = builder.json_value(true);
    let mut json_chunk = serde_json::to_vec(&value).expect("glTF JSON serializes");
    while json_chunk.len() % 4 != 0 {
        json_chunk.push(b' ');
    }
    let mut bin_chunk = builder.buffer;
    while bin_chunk.len() % 4 != 0 {
        bin_chunk.push(0);
    }

    let total = 12 + 8 + json_chunk.len() + 8 + bin_chunk.len();
    let mut out = Vec::with_capacity(total);
    out.extend_from_slice(&0x4654_6C67u32.to_le_bytes()); // "glTF"
    out.extend_from_slice(&2u32.to_le_bytes());
    out.extend_from_slice(&(total as u32).to_le_bytes());
    out.extend_from_slice(&(json_chunk.len() as u32).to_le_bytes());
    out.extend_from_slice(&0x4E4F_534Au32.to_le_bytes()); // JSON
    out.extend_from_slice(&json_chunk);
    out.extend_from_slice(&(bin_chunk.len() as u32).to_le_bytes());
    out.extend_from_slice(&0x004E_4942u32.to_le_bytes()); // BIN\0
    out.extend_from_slice(&bin_chunk);
    (out, stats)
}

/// Workspace-aware glTF/GLB writer used by the engine. If `binary` is `None`,
/// a `.glb` path selects binary output and everything else JSON glTF.
pub fn write_gltf_in(
    workspace: &crate::Workspace,
    path: &str,
    scene: &ExportScene<'_>,
    title: &str,
    binary: Option<bool>,
) -> Result<(String, Export, bool, usize), Error> {
    let binary = binary.unwrap_or_else(|| path.to_ascii_lowercase().ends_with(".glb"));
    let (bytes, stats, is_binary) = gltf_bytes(scene, title, binary);
    let resolved = workspace.write_bytes(path, &bytes)?;
    Ok((resolved, stats, is_binary, bytes.len()))
}

fn base64(data: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(data.len().div_ceil(3) * 4);
    let mut i = 0;
    while i < data.len() {
        let b0 = data[i];
        let b1 = data.get(i + 1).copied().unwrap_or(0);
        let b2 = data.get(i + 2).copied().unwrap_or(0);
        let n = ((b0 as u32) << 16) | ((b1 as u32) << 8) | b2 as u32;
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        if i + 1 < data.len() {
            out.push(TABLE[((n >> 6) & 63) as usize] as char);
        } else {
            out.push('=');
        }
        if i + 2 < data.len() {
            out.push(TABLE[(n & 63) as usize] as char);
        } else {
            out.push('=');
        }
        i += 3;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo;
    use crate::interchange::{ExportNode, ExportScene};
    use crate::mat4;
    use wright_protocol::Mesh;

    fn box_scene() -> (Mesh, ExportScene<'static>) {
        let mesh = geo::box_mesh([10.0, 10.0, 10.0]);
        // Leak in tests only to satisfy the scene's borrow lifetime.
        let mesh: &'static Mesh = Box::leak(Box::new(mesh));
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
        (mesh.clone(), scene)
    }

    #[test]
    fn gltf_is_valid_json_with_embedded_buffer() {
        let (_, scene) = box_scene();
        let (bytes, stats, is_binary) = gltf_bytes(&scene, "test", false);
        assert!(!is_binary);
        assert_eq!(stats.meshes, 1);
        assert_eq!(stats.nodes, 1);
        assert_eq!(stats.tris, 12);
        let value: Value = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(value["asset"]["version"], "2.0");
        assert_eq!(value["meshes"].as_array().unwrap().len(), 1);
        assert!(value["buffers"][0]["uri"]
            .as_str()
            .unwrap()
            .starts_with("data:application/octet-stream;base64,"));
        assert_eq!(value["nodes"][0]["name"], "cube");
        assert_eq!(value["materials"][0]["pbrMetallicRoughness"]["baseColorFactor"][0], 1.0);
    }

    #[test]
    fn glb_has_magic_chunks_and_roundtrips_json() {
        let (_, scene) = box_scene();
        let (bytes, stats, is_binary) = gltf_bytes(&scene, "test", true);
        assert!(is_binary);
        assert_eq!(stats.tris, 12);
        assert_eq!(&bytes[0..4], b"glTF");
        let version = u32::from_le_bytes(bytes[4..8].try_into().unwrap());
        assert_eq!(version, 2);
        let total = u32::from_le_bytes(bytes[8..12].try_into().unwrap()) as usize;
        assert_eq!(total, bytes.len());
        let json_len = u32::from_le_bytes(bytes[12..16].try_into().unwrap()) as usize;
        assert_eq!(&bytes[16..20], b"JSON");
        let json: Value = serde_json::from_slice(&bytes[20..20 + json_len]).unwrap();
        assert_eq!(json["buffers"][0].get("uri"), None);
        assert_eq!(json["scenes"][0]["nodes"][0], 0);
    }

    #[test]
    fn identical_scenes_export_identical_bytes() {
        let (_, scene) = box_scene();
        assert_eq!(gltf_bytes(&scene, "a", false).0, gltf_bytes(&scene, "a", false).0);
        assert_eq!(gltf_bytes(&scene, "a", true).0, gltf_bytes(&scene, "a", true).0);
    }
}
