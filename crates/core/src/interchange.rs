//! Shared scene projection for the interchange exporters (glTF/GLB, OBJ,
//! PLY, enhanced 3MF and STEP).
//!
//! The engine gathers the selected solids once, in world space, and keeps
//! enough structure for formats that can express it: loose solids become
//! top-level nodes, while solids owned by an assembly instance are grouped
//! under that instance's placement. Formats that only keep triangles (STL,
//! OBJ, PLY) flatten the tree; formats with a scene graph (glTF, 3MF,
//! STEP) preserve it.

use std::collections::BTreeMap;

use wright_protocol::{DocId, EntityId, MaterialSpec, Mat4, Mesh, Rgba};

use crate::assembly::Instance;
use crate::{mat4, Document, Error, Result, Shape};

/// One solid ready to export. `local` is relative to its instance placement
/// (or the world placement for a loose solid); `world` is always the full
/// world transform `T * Rz * Ry * Rx * S`.
pub struct ExportNode<'a> {
    pub name: &'a str,
    pub mesh: &'a Mesh,
    pub local: Mat4,
    pub world: Mat4,
    pub color: Rgba,
    pub material: Option<&'a MaterialSpec>,
}

/// One placed assembly instance and the selected members belonging to it.
pub struct ExportInstance<'a> {
    pub id: u64,
    pub name: &'a str,
    pub part: &'a str,
    pub placement: Mat4,
    pub members: Vec<ExportNode<'a>>,
}

/// A top-level export group, in deterministic entity order of first use.
pub enum ExportGroup<'a> {
    Loose(ExportNode<'a>),
    Instance(ExportInstance<'a>),
}

/// The selected solids of one document, grouped for structure-aware output.
pub struct ExportScene<'a> {
    pub groups: Vec<ExportGroup<'a>>,
}

impl<'a> ExportScene<'a> {
    /// All solids flattened in deterministic order.
    pub fn nodes(&self) -> Vec<&ExportNode<'a>> {
        let mut out = Vec::new();
        for group in &self.groups {
            match group {
                ExportGroup::Loose(node) => out.push(node),
                ExportGroup::Instance(inst) => out.extend(inst.members.iter()),
            }
        }
        out
    }

    /// Number of source solid entities selected.
    pub fn entity_count(&self) -> usize {
        self.nodes().len()
    }

    /// Triangles in the placed scene (instances expand as placed members).
    pub fn triangle_count(&self) -> usize {
        self.nodes()
            .iter()
            .map(|n| n.mesh.indices.len() / 3)
            .sum()
    }

    /// Number of placed assembly instances that have selected members.
    pub fn instance_count(&self) -> usize {
        self.groups
            .iter()
            .filter(|g| matches!(g, ExportGroup::Instance(_)))
            .count()
    }
}

/// Collect selected solids into an [`ExportScene`].
///
/// `entities` of `None` means every visible solid: hidden consumed boolean
/// sources, excluded pattern sources and construction sketches are skipped.
/// Explicit ids are validated and sketches are skipped, matching the STL /
/// 3MF / STEP export contract.
pub fn collect_scene<'a>(
    d: &'a Document,
    doc: DocId,
    entities: Option<&[EntityId]>,
) -> Result<ExportScene<'a>> {
    let ids: Vec<EntityId> = match entities {
        Some(ids) => ids.to_vec(),
        None => {
            let hidden = d.hidden_entities();
            d.entities()
                .keys()
                .filter(|id| !hidden.contains(id))
                .copied()
                .collect()
        },
    };

    let mut groups: Vec<ExportGroup<'a>> = Vec::new();
    let mut instance_group: BTreeMap<u64, usize> = BTreeMap::new();
    let mut count = 0usize;
    for id in ids {
        let e = d
            .entities()
            .get(&id)
            .ok_or(Error::UnknownEntity { doc, entity: id })?;
        if matches!(e.shape, Shape::Sketch { .. }) {
            continue;
        }
        let world = e.transform();
        crate::meshutil::validate_export_mesh(
            &e.mesh,
            &world,
            &format!("entity '{}'", e.name.trim()),
        )?;
        let color = e.color;
        let material = d.materials().get(&id);

        if let Shape::PartMember { instance, part } = &e.shape {
            if let Some(inst) = d.instances().get(instance) {
                let placement = instance_matrix(inst);
                let local = inst
                    .members
                    .iter()
                    .find(|m| m.entity == id)
                    .map(|m| {
                        mat4::compose(m.local_translation, m.local_rotation_deg, m.local_scale)
                    })
                    .or_else(|| {
                        let inv = mat4::inverse(&placement)?;
                        Some(mat4::mul(&inv, &world))
                    })
                    .unwrap_or_else(mat4::identity);
                let group = match instance_group.get(instance) {
                    Some(&idx) => idx,
                    None => {
                        let idx = groups.len();
                        groups.push(ExportGroup::Instance(ExportInstance {
                            id: *instance,
                            name: inst.name.as_str(),
                            part: part.as_str(),
                            placement,
                            members: Vec::new(),
                        }));
                        instance_group.insert(*instance, idx);
                        idx
                    },
                };
                if let ExportGroup::Instance(inst_group) = &mut groups[group] {
                    inst_group.members.push(ExportNode {
                        name: e.name.as_str(),
                        mesh: &e.mesh,
                        local,
                        world,
                        color,
                        material,
                    });
                }
                count += 1;
                continue;
            }
        }

        groups.push(ExportGroup::Loose(ExportNode {
            name: e.name.as_str(),
            mesh: &e.mesh,
            local: world,
            world,
            color,
            material,
        }));
        count += 1;
    }

    if count == 0 {
        return Err(Error::Invalid(
            "nothing to export: no solid entities (hint: sketches are not meshes — extrude them \
             into solids first)"
                .into(),
        ));
    }
    Ok(ExportScene { groups })
}

/// Full placement matrix of an assembly instance.
pub fn instance_matrix(inst: &Instance) -> Mat4 {
    mat4::compose(inst.translation, inst.rotation_deg, [inst.scale, inst.scale, inst.scale])
}

/// Convert one point/vector from wright's canonical Z-up frame to the Y-up
/// frame used by glTF, OBJ and PLY viewers. This is the -90° rotation about X:
/// `(x, y, z) -> (x, z, -y)`, preserving handedness.
pub fn z_up_to_y_up(p: [f32; 3]) -> [f32; 3] {
    [p[0], p[2], -p[1]]
}

/// Conjugate an affine model matrix into the Y-up frame: `C * M * C^-1`.
pub fn z_up_to_y_up_matrix(m: &Mat4) -> Mat4 {
    // C maps (x, y, z) -> (x, z, -y); column-major.
    const C: Mat4 = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, -1.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    // C^-1 maps (x, y, z) -> (x, -z, y); column-major.
    const C_INV: Mat4 = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    mat4::mul(&C, &mat4::mul(m, &C_INV))
}

/// Quantized RGBA key used for material libraries, styles and deduplication.
pub fn rgba_bytes(c: Rgba) -> [u8; 4] {
    fn ch(v: f32) -> u8 {
        (v.clamp(0.0, 1.0) * 255.0).round() as u8
    }
    [ch(c[0]), ch(c[1]), ch(c[2]), ch(c[3])]
}

/// Deterministic content key for a mesh plus its appearance. Used by
/// structure-aware formats to reuse one mesh definition across placements.
pub fn mesh_appearance_key(mesh: &Mesh, color: Rgba, material: Option<&MaterialSpec>) -> String {
    let mut h = crate::hash::Fnv::new();
    h.u64(mesh.positions.len() as u64);
    for p in &mesh.positions {
        h.vec3f(*p);
    }
    h.u64(mesh.normals.len() as u64);
    for n in &mesh.normals {
        h.vec3f(*n);
    }
    h.u64(mesh.indices.len() as u64);
    for &i in &mesh.indices {
        h.u32(i);
    }
    let c = rgba_bytes(color);
    h.bytes(&c);
    if let Some(m) = material {
        h.str(&m.name);
        h.f64(m.density_g_cm3);
        h.f64(m.cost_per_kg);
    } else {
        h.str("");
    }
    h.finish()
}

/// Clamp a display RGBA to the 0..1 range for format writers.
pub fn rgb_f32(c: Rgba) -> [f32; 3] {
    [
        c[0].clamp(0.0, 1.0),
        c[1].clamp(0.0, 1.0),
        c[2].clamp(0.0, 1.0),
    ]
}

/// Format an `f32` for text formats without negative zero. Non-finite values
/// are rejected earlier by `validate_export_mesh`.
pub fn fmt_num(v: f32) -> String {
    debug_assert!(v.is_finite(), "interchange export received a non-finite coordinate");
    if v == 0.0 {
        "0".into()
    } else {
        format!("{v}")
    }
}
