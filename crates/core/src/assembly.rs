//! Assemblies: reusable parts, placed instances, connectors and mates.
//!
//! A **part** is a complete `.wcad`-shaped document embedded in the assembly
//! program by [`wright_protocol::Command::AddPart`]. `add_instance` replays that part privately
//! (with optional per-instance parameter overrides) and turns every printable
//! solid into an ordinary entity of the assembly. Nothing references the
//! source file or document afterwards, which keeps the same self-contained
//! promise as `import_mesh`: save the assembly, delete the parts, reopen it —
//! the geometry still replays.
//!
//! An **instance** keeps its placement (translation, extrinsic XYZ rotation,
//! uniform scale) and the part-local placement of each member. Moving the
//! instance rewrites the members' transforms; their meshes stay local, so
//! fillets and booleans keep working on them like any other solid.
//!
//! **Mates** have two modes. [`mate`] is one rigid motion of instance `b`
//! that puts its connector point (and axis) on instance `a`'s. That is enough
//! for the common assembly joints — a screw into a hole, a plate on a spacer —
//! and it is deterministic and replayable. The system solver in
//! `assembly_solve` (`add_mate`/`solve_mates`) registers constraints
//! and fits the whole set at once, reporting degrees of freedom and conflicts;
//! it is the mode to use when one body carries several constraints or when a
//! gear/rack/cam relation couples two bodies.

use std::collections::{BTreeMap, BTreeSet};

use wright_protocol::{
    AssemblyMassProperties, Bbox, BomRow, BooleanOp, CommandResult, DocId, DocumentSnapshot,
    EntityId, IdChange, InterferenceHit, InstanceMove, MateKind, MateRef, MaterialSpec, Mesh, Rgba,
    Scalar, SolidMassProperties, Vec3, DOCUMENT_FORMAT, DOCUMENT_VERSION,
};

use crate::mat4;
use crate::meshutil::{bbox_of, bbox_overlaps};
use crate::vecmath::{cross, try_normalize};
use crate::{measure, print, rebuild, Document, Entity, Error, Result, Shape};

/// A registered part: its embedded document plus precomputed facts used in
/// results and BOM rows.
#[derive(Debug, Clone)]
pub struct Part {
    pub name: String,
    /// The part document. Its program still addresses doc 1; it is replayed
    /// privately and never inserted into the engine's document list.
    pub snapshot: DocumentSnapshot,
    pub description: String,
    pub solids: usize,
    pub parameters: usize,
}

/// One part-local member placement, kept so an instance can move without
/// rebuilding the part.
#[derive(Debug, Clone, Copy)]
pub struct Member {
    pub entity: EntityId,
    pub source: EntityId,
    pub local_translation: Vec3,
    pub local_rotation_deg: Vec3,
    pub local_scale: Vec3,
}

/// A named point (and optional axis) in instance-local coordinates.
#[derive(Debug, Clone, Copy)]
pub struct Connector {
    pub point: Vec3,
    pub axis: Option<Vec3>,
}

/// One placed part.
#[derive(Debug, Clone)]
pub struct Instance {
    pub id: u64,
    pub name: String,
    pub part: String,
    pub translation: Vec3,
    pub rotation_deg: Vec3,
    pub scale: f64,
    /// Resolved per-instance parameter overrides.
    pub parameters: BTreeMap<String, f64>,
    pub members: Vec<Member>,
    pub connectors: BTreeMap<String, Connector>,
    /// Display color override for every member (M28).
    pub color: Option<Rgba>,
    /// Print material override for every member (M28).
    pub material: Option<MaterialSpec>,
    /// Explicit grounding choice for the system mate solver; `None` means the
    /// default rule (fixed-side instances are grounded).
    pub ground_override: Option<bool>,
}

impl Instance {
    /// World-space position of an instance-local point.
    pub fn point(&self, p: Vec3) -> Vec3 {
        let r = mat4::rotation_xyz_deg(self.rotation_deg);
        let q = mat4::transform_direction(
            &r,
            [p[0] * self.scale, p[1] * self.scale, p[2] * self.scale],
        );
        [
            self.translation[0] + q[0],
            self.translation[1] + q[1],
            self.translation[2] + q[2],
        ]
    }

    /// World-space direction of an instance-local axis.
    pub fn axis(&self, a: Vec3) -> Vec3 {
        let r = mat4::rotation_xyz_deg(self.rotation_deg);
        mat4::transform_direction(&r, a)
    }

    /// Look up a named connector, reporting the defined names on failure.
    pub fn connector(&self, name: &str) -> Result<&Connector> {
        self.connectors.get(name).ok_or_else(|| {
            let valid: Vec<&str> = self.connectors.keys().map(String::as_str).collect();
            Error::Invalid(format!(
                "instance '{}' has no connector '{name}' (defined: {})",
                self.name,
                if valid.is_empty() { "none".to_string() } else { valid.join(", ") }
            ))
        })
    }

    /// World-space connector point and axis.
    pub fn connector_world(&self, name: &str) -> Result<(Vec3, Option<Vec3>)> {
        let c = self.connector(name)?;
        Ok((self.point(c.point), c.axis.map(|a| self.axis(a))))
    }
}

/// Validate the two sides of a mate before resolving instances/connectors.
pub(crate) fn validate_mate_sides(a: &MateRef, b: &MateRef) -> Result<()> {
    if a.datum.is_none() && a.instance == b.instance {
        return Err(Error::Invalid(
            "a mate needs two different instances (hint: two connectors on the same \
             instance are a sketch-level relation, not a mate; give `a` a datum for a \
             grounded side)"
                .into(),
        ));
    }
    if b.datum.is_some() {
        return Err(Error::Invalid(
            "a named datum can only be the fixed side of a mate (`a`); `b` is the instance that \
             moves"
                .into(),
        ));
    }
    Ok(())
}

/// Validate a part snapshot and compute the facts shown in results.
pub fn register_part(
    d: &mut Document,
    doc: DocId,
    name: &str,
    snapshot: DocumentSnapshot,
) -> Result<CommandResult> {
    let name = name.trim();
    if name.is_empty() {
        return Err(Error::Invalid(
            "part name must not be empty (hint: name it after the file or document)".into(),
        ));
    }
    if d.parts().contains_key(name) {
        return Err(Error::Invalid(format!(
            "part '{name}' is already defined (hint: part names are unique in a document; \
             use a different name, or delete the existing instances first)"
        )));
    }
    let part = prepare_part_snapshot(name, snapshot)?;
    d.parts_mut().insert(name.to_string(), part);
    Ok(CommandResult::PartDefined {
        doc,
        name: name.to_string(),
        solids: d.parts()[name].solids,
        parameters: d.parts()[name].parameters,
    })
}

/// Validate a part snapshot and build its definition without mutating the
/// document. Shared by registration, refresh and direct replacement so all
/// three reject the same malformed inputs with the same diagnostics.
pub(crate) fn prepare_part_snapshot(name: &str, snapshot: DocumentSnapshot) -> Result<Part> {
    if snapshot.format != DOCUMENT_FORMAT {
        return Err(Error::Invalid(format!(
            "part '{name}' is not a wright document (format: '{}')",
            snapshot.format
        )));
    }
    if snapshot.version > DOCUMENT_VERSION {
        return Err(Error::Invalid(format!(
            "part '{name}' is version {} but this build reads up to {DOCUMENT_VERSION} \
             (hint: upgrade the server)",
            snapshot.version
        )));
    }
    part_definition(name, snapshot)
}

pub(crate) fn unknown_part_error(d: &Document, name: &str) -> Error {
    let valid: Vec<&str> = d.parts().keys().map(String::as_str).collect();
    Error::Invalid(format!(
        "no part '{name}' to refresh (defined: {})",
        if valid.is_empty() { "none".to_string() } else { valid.join(", ") }
    ))
}

/// Replay a part snapshot once and build its definition.
///
/// A broken part file should fail at import (or refresh), not at the first
/// instance. The private document id is 1, which is what the snapshot's
/// commands were normalized to.
fn part_definition(name: &str, snapshot: DocumentSnapshot) -> Result<Part> {
    let private = Document::from_snapshot(snapshot.clone(), 1, snapshot.name.clone())?;
    let solids = private
        .entities()
        .values()
        .filter(|e| !matches!(e.shape, Shape::Sketch { .. }))
        .count();
    if solids == 0 {
        return Err(Error::Invalid(format!(
            "part '{name}' contains no printable solids (hint: sketches are display-only; \
             extrude/revolve the part before importing it)"
        )));
    }
    Ok(Part {
        name: name.to_string(),
        description: snapshot.name.clone(),
        solids,
        parameters: snapshot.parameters.len(),
        snapshot,
    })
}

/// Logical identity of one printable source solid inside a part: its name
/// plus its occurrence among solids with that name. Numeric source entity ids
/// move when a source edit inserts or removes a feature, so they are not
/// identities; the name stays attached to the feature the user modeled.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
struct MemberIdentity {
    name: String,
    occurrence: usize,
}

fn member_identities(base: &Document) -> BTreeMap<EntityId, MemberIdentity> {
    let mut counts: BTreeMap<String, usize> = BTreeMap::new();
    let mut out = BTreeMap::new();
    for (id, entity) in base.entities() {
        if matches!(entity.shape, Shape::Sketch { .. }) {
            continue;
        }
        let slot = counts.entry(entity.name.clone()).or_insert(0);
        let identity = MemberIdentity {
            name: entity.name.clone(),
            occurrence: *slot,
        };
        *slot += 1;
        out.insert(*id, identity);
    }
    out
}

/// Map old source solid ids to new source solid ids by logical identity.
fn source_member_mapping(old: &Document, new: &Document) -> BTreeMap<EntityId, EntityId> {
    let old_ids = member_identities(old);
    let new_by_identity: BTreeMap<MemberIdentity, EntityId> = member_identities(new)
        .into_iter()
        .map(|(id, identity)| (identity, id))
        .collect();
    old_ids
        .into_iter()
        .filter_map(|(old_source, identity)| {
            new_by_identity
                .get(&identity)
                .map(|new_source| (old_source, *new_source))
        })
        .collect()
}

/// Source-id mapping report for replacing `old` with `new`: every matched
/// old source id in `source_map` and only the moved ones in
/// `source_renumbered`.
pub(crate) fn part_source_mapping(
    old: &Part,
    new: &Part,
) -> Result<(Vec<IdChange>, Vec<IdChange>)> {
    let empty = BTreeMap::new();
    let old_base = build_part(old, &empty)?;
    let new_base = build_part(new, &empty)?;
    let mapping = source_member_mapping(&old_base, &new_base);
    let mut source_map = Vec::new();
    let mut source_renumbered = Vec::new();
    for (from, to) in mapping {
        let name = old_base
            .entities()
            .get(&from)
            .map(|e| e.name.clone())
            .unwrap_or_default();
        let change = IdChange { from, to, name };
        if from != to {
            source_renumbered.push(change.clone());
        }
        source_map.push(change);
    }
    Ok((source_map, source_renumbered))
}

/// Replay a part with overrides into a private document.
fn build_part(part: &Part, overrides: &BTreeMap<String, f64>) -> Result<Document> {
    let mut snapshot = part.snapshot.clone();
    for (name, value) in overrides {
        match snapshot.parameters.get_mut(name) {
            Some(p) => p.value = *value,
            None => {
                let valid: Vec<&str> = snapshot.parameters.keys().map(String::as_str).collect();
                return Err(Error::Invalid(format!(
                    "part '{}' has no parameter '{name}' (valid: {})",
                    part.name,
                    if valid.is_empty() {
                        "none".to_string()
                    } else {
                        valid.join(", ")
                    }
                )));
            }
        }
    }
    Document::from_snapshot(snapshot, 1, part.description.clone())
}

/// Combine an instance placement with a member's part-local placement.
fn combine(instance: &Instance, member: &Member) -> (Vec3, Vec3, Vec3) {
    let r_inst = mat4::rotation_xyz_deg(instance.rotation_deg);
    let scaled = [
        member.local_translation[0] * instance.scale,
        member.local_translation[1] * instance.scale,
        member.local_translation[2] * instance.scale,
    ];
    let rotated = mat4::transform_direction(&r_inst, scaled);
    let translation = [
        instance.translation[0] + rotated[0],
        instance.translation[1] + rotated[1],
        instance.translation[2] + rotated[2],
    ];
    let rotation = mat4::mul(&r_inst, &mat4::rotation_xyz_deg(member.local_rotation_deg));
    let rotation_deg = mat4::euler_xyz_deg(&rotation);
    let scale = [
        member.local_scale[0] * instance.scale,
        member.local_scale[1] * instance.scale,
        member.local_scale[2] * instance.scale,
    ];
    (translation, rotation_deg, scale)
}

/// Place a part in the assembly. Returns the new instance id and member ids.
#[allow(clippy::too_many_arguments)]
pub fn add_instance(
    d: &mut Document,
    doc: DocId,
    part_name: &str,
    name: &str,
    translation: Option<&wright_protocol::SVec3>,
    rotation_deg: Option<&wright_protocol::SVec3>,
    scale: Option<&Scalar>,
    parameters: Option<&BTreeMap<String, Scalar>>,
    color: Option<Rgba>,
    material: Option<&str>,
) -> Result<CommandResult> {
    let name = name.trim();
    if name.is_empty() {
        return Err(Error::Invalid(
            "instance name must not be empty (hint: use a name like 'bolt_1')".into(),
        ));
    }
    if d.instances().values().any(|i| i.name == name) {
        return Err(Error::Invalid(format!(
            "instance '{name}' already exists (hint: instance names are unique in a \
             document; add_instance returns the numeric id mates use)"
        )));
    }
    let part = d.parts().get(part_name).cloned().ok_or_else(|| {
        let valid: Vec<&str> = d.parts().keys().map(String::as_str).collect();
        Error::Invalid(format!(
            "unknown part '{part_name}' (hint: import it first; defined parts: {})",
            if valid.is_empty() {
                "none".to_string()
            } else {
                valid.join(", ")
            }
        ))
    })?;
    let translation = match translation {
        Some(v) => d.resolve3(v)?,
        None => [0.0; 3],
    };
    let rotation_deg = match rotation_deg {
        Some(v) => d.resolve3(v)?,
        None => [0.0; 3],
    };
    let scale = match scale {
        Some(v) => d.resolve(v)?,
        None => 1.0,
    };
    if !scale.is_finite() || scale <= 0.0 {
        return Err(Error::Invalid("instance scale must be > 0".into()));
    }
    let mut overrides = BTreeMap::new();
    for (k, v) in parameters.into_iter().flatten() {
        overrides.insert(k.clone(), d.resolve(v)?);
    }

    let private = build_part(&part, &overrides)?;
    let material = match material {
        Some(name) => Some(print::resolve_material(name, None, None)?),
        None => None,
    };
    let instance_id = d.next_instance();
    let mut instance = Instance {
        id: instance_id,
        name: name.to_string(),
        part: part.name.clone(),
        translation,
        rotation_deg,
        scale,
        parameters: overrides.clone(),
        members: Vec::new(),
        connectors: BTreeMap::new(),
        color,
        material: material.clone(),
        ground_override: None,
    };

    let solids: Vec<(
        EntityId,
        Vec3,
        Vec3,
        Vec3,
        String,
        wright_protocol::Rgba,
        Mesh,
        Option<wright_protocol::MaterialSpec>,
    )> = private
        .entities()
        .values()
        .filter(|e| !matches!(e.shape, Shape::Sketch { .. }))
        .map(|e| {
            (
                e.id,
                e.translation,
                e.rotation_deg,
                e.scale,
                e.name.clone(),
                e.color,
                e.mesh.clone(),
                private.materials().get(&e.id).cloned(),
            )
        })
        .collect();

    let mut entities = Vec::with_capacity(solids.len());
    for (source, lt, lr, ls, member_name, part_color, mesh, part_material) in solids {
        let member = Member {
            entity: 0, // filled below
            source,
            local_translation: lt,
            local_rotation_deg: lr,
            local_scale: ls,
        };
        let id = d.next_entity();
        let key = rebuild::part_member_key(&part.name, &part.snapshot, source, &overrides);
        let (t, r, s) = combine(&instance, &member);
        let entity = crate::Entity {
            id,
            name: format!("{}.{}", instance.name, member_name),
            shape: Shape::PartMember {
                instance: instance.id,
                part: part.name.clone(),
            },
            mesh,
            translation: t,
            rotation_deg: r,
            scale: s,
            color: color.unwrap_or(part_color),
            geom_key: key,
        };
        d.entities_mut().insert(id, entity);
        if let Some(spec) = material.clone().or(part_material) {
            d.materials_mut().insert(id, spec);
        }
        instance.members.push(Member {
            entity: id,
            ..member
        });
        entities.push(id);
    }

    d.instances_mut().insert(instance.id, instance);
    Ok(CommandResult::InstanceCreated {
        doc,
        instance: instance_id,
        name: name.to_string(),
        part: part.name,
        entities,
    })
}

/// Rewrite one instance's member transforms from its placement.
pub fn place_instance(d: &mut Document, instance_id: u64) -> Result<()> {
    let instance = d.instance(instance_id)?.clone();
    for member in &instance.members {
        let (t, r, s) = combine(&instance, member);
        if let Some(e) = d.entities_mut().get_mut(&member.entity) {
            e.translation = t;
            e.rotation_deg = r;
            e.scale = s;
        }
    }
    Ok(())
}

pub fn add_connector(
    d: &mut Document,
    doc: DocId,
    instance: u64,
    name: &str,
    point: &wright_protocol::SVec3,
    axis: Option<&[f64; 3]>,
) -> Result<CommandResult> {
    if name.trim().is_empty() {
        return Err(Error::Invalid("connector name must not be empty".into()));
    }
    let point = d.resolve3(point)?;
    let axis = match axis {
        Some(a) => {
            let len = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
            if !len.is_finite() || len < 1e-12 {
                return Err(Error::Invalid(
                    "connector axis must be a non-zero vector".into(),
                ));
            }
            Some([a[0] / len, a[1] / len, a[2] / len])
        }
        None => None,
    };
    let inst = d.instance_mut(instance)?;
    if inst.connectors.contains_key(name) {
        return Err(Error::Invalid(format!(
            "instance '{}' already has a connector called '{name}'",
            inst.name
        )));
    }
    inst.connectors
        .insert(name.to_string(), Connector { point, axis });
    Ok(CommandResult::ConnectorAdded {
        doc,
        instance,
        name: name.to_string(),
    })
}

pub fn move_instance(
    d: &mut Document,
    doc: DocId,
    instance: u64,
    translation: Option<&wright_protocol::SVec3>,
    rotation_deg: Option<&wright_protocol::SVec3>,
    scale: Option<&Scalar>,
) -> Result<CommandResult> {
    let translation = translation.map(|v| d.resolve3(v)).transpose()?;
    let rotation_deg = rotation_deg.map(|v| d.resolve3(v)).transpose()?;
    let scale = scale.map(|v| d.resolve(v)).transpose()?;
    if let Some(s) = scale {
        if !s.is_finite() || s <= 0.0 {
            return Err(Error::Invalid("instance scale must be > 0".into()));
        }
    }
    {
        let inst = d.instance_mut(instance)?;
        if let Some(t) = translation {
            inst.translation = t;
        }
        if let Some(r) = rotation_deg {
            inst.rotation_deg = r;
        }
        if let Some(s) = scale {
            inst.scale = s;
        }
    }
    place_instance(d, instance)?;
    Ok(CommandResult::InstanceMoved { doc, instance })
}

/// Re-apply an instance's color/material overrides to its member entities,
/// falling back to the part's own values. `base` is the privately replayed
/// part document.
fn apply_instance_appearance(d: &mut Document, inst: &Instance, base: &Document) {
    for member in &inst.members {
        let base_color = base
            .entities()
            .get(&member.source)
            .map(|e| e.color)
            .unwrap_or(crate::DEFAULT_SOLID_COLOR);
        let base_material = base.materials().get(&member.source).cloned();
        if let Some(e) = d.entities_mut().get_mut(&member.entity) {
            e.color = inst.color.unwrap_or(base_color);
        }
        match inst.material.clone().or(base_material) {
            Some(spec) => {
                d.materials_mut().insert(member.entity, spec);
            },
            None => {
                d.materials_mut().remove(&member.entity);
            },
        }
    }
}

/// Set or clear one instance's display color and material (M28).
pub fn set_instance_appearance(
    d: &mut Document,
    doc: DocId,
    instance: u64,
    color: Option<Rgba>,
    material: Option<&str>,
    density_g_cm3: Option<f64>,
    cost_per_kg: Option<f64>,
    clear: bool,
) -> Result<CommandResult> {
    if !clear && color.is_none() && material.is_none() {
        return Err(Error::Invalid(
            "set_instance_appearance needs `color` or `material` (or clear:true)".into(),
        ));
    }
    let resolved = match material {
        Some(name) => Some(print::resolve_material(name, density_g_cm3, cost_per_kg)?),
        None => None,
    };
    let part = {
        let inst = d.instance(instance)?;
        d.parts().get(&inst.part).cloned().ok_or_else(|| {
            Error::Invalid(format!(
                "instance '{}' belongs to part '{}', which is no longer defined",
                inst.name, inst.part
            ))
        })?
    };
    let mut inst = d.instance(instance)?.clone();
    let base = build_part(&part, &inst.parameters)?;
    let entities: Vec<EntityId> = inst.members.iter().map(|m| m.entity).collect();
    if clear {
        inst.color = None;
        inst.material = None;
    } else {
        if let Some(c) = color {
            inst.color = Some(c);
        }
        if resolved.is_some() {
            inst.material = resolved.clone();
        }
    }
    apply_instance_appearance(d, &inst, &base);
    let name = inst.name.clone();
    let out_color = inst.color;
    let out_material = inst.material.clone();
    d.instances_mut().insert(instance, inst);
    Ok(CommandResult::InstanceAppearanceSet {
        doc,
        instance,
        name,
        color: out_color,
        material: out_material,
        entities,
    })
}

/// Pin or release an instance for the system mate solver (M28).
pub fn ground_instance(
    d: &mut Document,
    doc: DocId,
    instance: u64,
    grounded: bool,
) -> Result<CommandResult> {
    let inst = d.instance_mut(instance)?;
    inst.ground_override = Some(grounded);
    Ok(CommandResult::InstanceGrounded {
        doc,
        instance,
        name: inst.name.clone(),
        grounded,
    })
}

/// Apply an exploded-view layout: order the selected instances along
/// `direction`, then space them `distance` mm apart, centered on the group.
pub fn explode(
    d: &mut Document,
    doc: DocId,
    distance: Option<&Scalar>,
    direction: Option<&[f64; 3]>,
    instances: Option<&[u64]>,
) -> Result<CommandResult> {
    let distance = match distance {
        Some(v) => d.resolve(v)?,
        None => 25.0,
    };
    if !distance.is_finite() || distance < 0.0 {
        return Err(Error::Invalid("explode distance must be finite and >= 0".into()));
    }
    let direction = match direction {
        Some(v) => try_normalize(*v, 1e-12).ok_or_else(|| {
            Error::Invalid("explode direction must be a non-zero vector".into())
        })?,
        None => [0.0, 0.0, 1.0],
    };
    let ids: Vec<u64> = match instances {
        Some(ids) => {
            for id in ids {
                d.instance(*id)?;
            }
            ids.to_vec()
        },
        None => d.instances().keys().copied().collect(),
    };
    // Deduplicate while keeping the id order deterministic; the layout order
    // is decided by the projection below.
    let ids: Vec<u64> = ids.into_iter().collect::<BTreeSet<_>>().into_iter().collect();
    if ids.is_empty() {
        return Err(Error::Invalid(
            "explode has no instances to lay out (hint: add_instance first)".into(),
        ));
    }

    // Order by the visual center of each instance's members along `direction`,
    // then place those centers evenly around the group's current center.
    let mut ordered: Vec<(u64, f64, Vec3, Vec3)> = Vec::with_capacity(ids.len());
    for id in &ids {
        let inst = d.instances().get(id).expect("validated instance exists");
        let mut lo = [f64::MAX; 3];
        let mut hi = [f64::MIN; 3];
        let mut any = false;
        for member in &inst.members {
            if let Some(e) = d.entities().get(&member.entity) {
                let b = crate::world_bbox(&e.mesh, &e.transform());
                for k in 0..3 {
                    lo[k] = lo[k].min(b.min[k]);
                    hi[k] = hi[k].max(b.max[k]);
                }
                any = true;
            }
        }
        let center = if any {
            [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, (lo[2] + hi[2]) * 0.5]
        } else {
            inst.translation
        };
        let projection = center[0] * direction[0]
            + center[1] * direction[1]
            + center[2] * direction[2];
        ordered.push((*id, projection, inst.translation, center));
    }
    ordered.sort_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.0.cmp(&b.0)));

    let n = ordered.len() as f64;
    let mut group_center = [0.0; 3];
    for (_, _, _, center) in &ordered {
        for k in 0..3 {
            group_center[k] += center[k] / n;
        }
    }
    let mut moves = Vec::with_capacity(ordered.len());
    for (index, (id, _, from, center)) in ordered.iter().enumerate() {
        let offset = (index as f64 - (n - 1.0) * 0.5) * distance;
        let target = [
            group_center[0] + direction[0] * offset,
            group_center[1] + direction[1] * offset,
            group_center[2] + direction[2] * offset,
        ];
        let to = [
            from[0] + target[0] - center[0],
            from[1] + target[1] - center[1],
            from[2] + target[2] - center[2],
        ];
        if let Some(inst) = d.instances_mut().get_mut(id) {
            inst.translation = to;
            moves.push(InstanceMove {
                instance: *id,
                name: inst.name.clone(),
                from: *from,
                to,
                from_rotation_deg: inst.rotation_deg,
                to_rotation_deg: inst.rotation_deg,
            });
        }
        place_instance(d, *id)?;
    }

    let mut lo = [f64::MAX; 3];
    let mut hi = [f64::MIN; 3];
    let mut any = false;
    for id in &ids {
        if let Some(inst) = d.instances().get(id) {
            for member in &inst.members {
                if let Some(e) = d.entities().get(&member.entity) {
                    let b = crate::world_bbox(&e.mesh, &e.transform());
                    for k in 0..3 {
                        lo[k] = lo[k].min(b.min[k]);
                        hi[k] = hi[k].max(b.max[k]);
                    }
                    any = true;
                }
            }
        }
    }
    Ok(CommandResult::Exploded {
        doc,
        direction,
        distance,
        moves,
        bbox: any.then_some(Bbox { min: lo, max: hi }),
    })
}

/// Re-sync an embedded part from a newer snapshot, rebuilding every instance
/// in place. Member entity ids are reused by logical source identity (the
/// source member's name and occurrence), not by numeric source id, so a
/// structural source edit cannot silently transfer an assembly entity or a
/// downstream reference to a different solid.
///
/// Member-local appearance/placement edits already on the entity are kept;
/// member-local *geometry* edits (fillet/chamfer/etc.) are rejected with a
/// diagnostic instead of being silently discarded. `refresh_part` positions
/// the refresh before member-local program steps, so those steps replay on
/// top of the refreshed member.
pub fn replace_part(
    d: &mut Document,
    doc: DocId,
    name: &str,
    snapshot: DocumentSnapshot,
) -> Result<CommandResult> {
    let old_part = d
        .parts()
        .get(name)
        .cloned()
        .ok_or_else(|| unknown_part_error(d, name))?;
    let part = prepare_part_snapshot(name, snapshot)?;

    // Report the logical source-id remapping for the part definition itself
    // (this is independent of any one instance's parameter overrides for the
    // ordinary case; instance parameters are matched below per instance).
    let (source_map, source_renumbered) = part_source_mapping(&old_part, &part)?;

    d.parts_mut().insert(name.to_string(), part.clone());

    let instance_ids: Vec<u64> = d
        .instances()
        .values()
        .filter(|i| i.part == name)
        .map(|i| i.id)
        .collect();
    let mut added = Vec::new();
    let mut removed = Vec::new();
    let mut members_total = 0usize;
    for instance_id in &instance_ids {
        let mut inst = d.instances().get(instance_id).cloned().expect("instance exists");
        let old_base = build_part(&old_part, &inst.parameters)?;
        let old_identities = member_identities(&old_base);
        let base = build_part(&part, &inst.parameters)?;
        let new_identities = member_identities(&base);
        let new_members: Vec<(
            EntityId,
            MemberIdentity,
            Vec3,
            Vec3,
            Vec3,
            String,
            Rgba,
            Mesh,
            Option<MaterialSpec>,
        )> = base
            .entities()
            .values()
            .filter(|e| !matches!(e.shape, Shape::Sketch { .. }))
            .map(|e| {
                (
                    e.id,
                    new_identities
                        .get(&e.id)
                        .cloned()
                        .expect("every solid has an identity"),
                    e.translation,
                    e.rotation_deg,
                    e.scale,
                    e.name.clone(),
                    e.color,
                    e.mesh.clone(),
                    base.materials().get(&e.id).cloned(),
                )
            })
            .collect();

        // Reuse entity ids by logical source identity; unmatched old members
        // are removed and unmatched new source solids are added.
        let mut pool: BTreeMap<MemberIdentity, Member> = BTreeMap::new();
        for member in &inst.members {
            if let Some(identity) = old_identities.get(&member.source) {
                pool.insert(identity.clone(), *member);
            }
        }
        let mut members = Vec::with_capacity(new_members.len());
        for (
            source,
            identity,
            lt,
            lr,
            ls,
            member_name,
            part_color,
            mesh,
            part_material,
        ) in new_members
        {
            let old_source_entity = old_base
                .entities()
                .iter()
                .find(|(_, e)| !matches!(e.shape, Shape::Sketch { .. }) && {
                    old_identities.get(&e.id) == Some(&identity)
                })
                .map(|(_, e)| e);
            let mut preserved_placement = None;
            let mut preserved_color = None;
            let mut preserved_material = None;
            let member = match pool.remove(&identity) {
                Some(existing) => {
                    let old_placement = combine(&inst, &existing);
                    if let Some(current) = d.entities().get(&existing.entity).cloned() {
                        let old_key = rebuild::part_member_key(
                            &old_part.name,
                            &old_part.snapshot,
                            existing.source,
                            &inst.parameters,
                        );
                        if current.geom_key != old_key {
                            return Err(Error::Invalid(format!(
                                "member entity {} ('{}') has local geometry edits that \
                                 replace_part would discard (hint: use refresh_part, which \
                                 re-inserts the refresh before member-local steps, or remove \
                                 the edit before calling replace_part)",
                                current.id, current.name
                            )));
                        }
                        if current.translation != old_placement.0
                            || current.rotation_deg != old_placement.1
                            || current.scale != old_placement.2
                        {
                            preserved_placement =
                                Some((current.translation, current.rotation_deg, current.scale));
                        }
                        let expected_color = inst.color.unwrap_or(
                            old_source_entity
                                .map(|e| e.color)
                                .unwrap_or(crate::DEFAULT_SOLID_COLOR),
                        );
                        if current.color != expected_color {
                            preserved_color = Some(current.color);
                        }
                        let expected_material = inst.material.clone().or_else(|| {
                            old_base.materials().get(&existing.source).cloned()
                        });
                        let current_material = d.materials().get(&existing.entity).cloned();
                        if current_material != expected_material {
                            preserved_material = Some(current_material);
                        }
                    }
                    Member {
                        source,
                        local_translation: lt,
                        local_rotation_deg: lr,
                        local_scale: ls,
                        entity: existing.entity,
                    }
                },
                None => {
                    let id = d.next_entity();
                    added.push(id);
                    Member {
                        entity: id,
                        source,
                        local_translation: lt,
                        local_rotation_deg: lr,
                        local_scale: ls,
                    }
                },
            };
            let (t, r, s) = preserved_placement.unwrap_or_else(|| combine(&inst, &member));
            let key = rebuild::part_member_key(&part.name, &part.snapshot, source, &inst.parameters);
            let entity = crate::Entity {
                id: member.entity,
                name: format!("{}.{}", inst.name, member_name),
                shape: Shape::PartMember {
                    instance: inst.id,
                    part: part.name.clone(),
                },
                mesh,
                translation: t,
                rotation_deg: r,
                scale: s,
                color: preserved_color.unwrap_or(inst.color.unwrap_or(part_color)),
                geom_key: key,
            };
            d.entities_mut().insert(member.entity, entity);
            let material = preserved_material
                .unwrap_or_else(|| inst.material.clone().or(part_material));
            match material {
                Some(spec) => {
                    d.materials_mut().insert(member.entity, spec);
                },
                None => {
                    d.materials_mut().remove(&member.entity);
                },
            }
            members.push(member);
        }
        for member in pool.values() {
            d.entities_mut().remove(&member.entity);
            d.materials_mut().remove(&member.entity);
            removed.push(member.entity);
        }
        inst.members = members;
        members_total += inst.members.len();
        d.instances_mut().insert(*instance_id, inst);
    }

    Ok(CommandResult::PartRefreshed {
        doc,
        name: name.to_string(),
        instances: instance_ids.len(),
        members: members_total,
        added,
        removed,
        // Surviving members keep their assembly entity id by logical identity.
        renumbered: Vec::new(),
        source_renumbered,
        source_map,
    })
}

pub fn mate(
    d: &mut Document,
    doc: DocId,
    kind: MateKind,
    a: &MateRef,
    b: &MateRef,
    offset: Option<&Scalar>,
) -> Result<CommandResult> {
    if kind.is_drive() {
        return Err(Error::Invalid(format!(
            "`mate` applies one rigid motion; {kind} is a motion relation — use `add_mate` and \
             `solve_mates` for the system solver"
        )));
    }
    validate_mate_sides(a, b)?;
    let offset = match offset {
        Some(v) => d.resolve(v)?,
        None => 0.0,
    };
    if !offset.is_finite() {
        return Err(Error::Invalid("mate offset must be finite".into()));
    }

    let inst_a = match &a.datum {
        Some(_) => None,
        None => Some(d.instance(a.instance)?.clone()),
    };
    let mut inst_b = d.instance(b.instance)?.clone();
    let (pa, aa) = match (&a.datum, &inst_a) {
        (Some(name), _) => d.resolve_datum_reference(name)?,
        (None, Some(inst)) => inst.connector_world(&a.connector)?,
        (None, None) => unreachable!("instance a is resolved when no datum is set"),
    };
    let (pb, ab) = inst_b.connector_world(&b.connector)?;
    let b_local = inst_b.connector(&b.connector)?.point;
    let a_label = match (&a.datum, &inst_a) {
        (Some(name), _) => name.clone(),
        (None, Some(inst)) => format!("{}.{}", inst.name, a.connector),
        (None, None) => unreachable!(),
    };
    let b_label = format!("{}.{}", inst_b.name, b.connector);

    let (target_point, target_axis) = match kind {
        MateKind::Coincident => {
            let axis = match (aa, ab) {
                (Some(axis_a), Some(_)) => Some([-axis_a[0], -axis_a[1], -axis_a[2]]),
                _ => None,
            };
            (pa, axis)
        }
        MateKind::Distance => {
            let axis_a = aa.ok_or_else(|| {
                Error::Invalid(format!(
                    "distance mate needs an axis on '{}'",
                    a_label
                ))
            })?;
            let target = [
                pa[0] + axis_a[0] * offset,
                pa[1] + axis_a[1] * offset,
                pa[2] + axis_a[2] * offset,
            ];
            (target, Some([-axis_a[0], -axis_a[1], -axis_a[2]]))
        }
        MateKind::Parallel => {
            let axis_a = aa.ok_or_else(|| {
                Error::Invalid(format!(
                    "parallel mate needs an axis on '{}'",
                    a_label
                ))
            })?;
            (pb, Some(axis_a))
        }
        MateKind::Angle => {
            let axis_a = aa.ok_or_else(|| {
                Error::Invalid(format!(
                    "angle mate needs an axis on '{}'",
                    a_label
                ))
            })?;
            // A stable perpendicular reference: Z for horizontal axes, X for
            // vertical ones. Offset 0 is parallel, 180 anti-parallel.
            let helper = if axis_a[2].abs() < 0.9 {
                [0.0, 0.0, 1.0]
            } else {
                [1.0, 0.0, 0.0]
            };
            let mut ref_axis = cross(axis_a, helper);
            if try_normalize(ref_axis, 1e-12).is_none() {
                ref_axis = cross(axis_a, [1.0, 0.0, 0.0]);
            }
            let rot = mat4::rotation_axis_angle(ref_axis, offset);
            let target = mat4::transform_direction(&rot, axis_a);
            (pa, Some(target))
        }
        MateKind::Gear | MateKind::Rack | MateKind::Cam => {
            unreachable!("drive mates are rejected at the top of `mate`")
        }
    };

    // New rotation: align B's connector axis with the target (if any).
    let new_rotation = match (ab, target_axis) {
        (Some(current), Some(target)) => {
            let delta = mat4::rotation_between(current, target)
                .ok_or_else(|| Error::Invalid("cannot align degenerate connector axes".into()))?;
            mat4::mul(&delta, &mat4::rotation_xyz_deg(inst_b.rotation_deg))
        }
        _ => mat4::rotation_xyz_deg(inst_b.rotation_deg),
    };
    let r_new = mat4::euler_xyz_deg(&new_rotation);
    let s = inst_b.scale;
    let rotated = mat4::transform_direction(
        &mat4::rotation_xyz_deg(r_new),
        [b_local[0] * s, b_local[1] * s, b_local[2] * s],
    );
    let t_new = [
        target_point[0] - rotated[0],
        target_point[1] - rotated[1],
        target_point[2] - rotated[2],
    ];

    inst_b.translation = t_new;
    inst_b.rotation_deg = r_new;
    d.instances_mut().insert(inst_b.id, inst_b.clone());
    place_instance(d, inst_b.id)?;
    let mut values = Vec::new();
    for v in [pa, pb] {
        values.extend_from_slice(&v);
    }
    for axis in [aa, ab] {
        values.extend_from_slice(&axis.unwrap_or([0.0; 3]));
    }
    values.push(offset);
    let domain = format!("wright/mate/1|{}|{}", a_label, b_label);
    let reference = crate::refs::fixed_report(
        &domain,
        &values,
        format!("mate {} between {} and {}", kind, a_label, b_label),
    );
    d.record_reference(&reference);
    Ok(CommandResult::MateSolved {
        doc,
        kind,
        a_instance: a.instance,
        b_instance: b.instance,
        a_datum: a.datum.clone(),
        reference: Some(reference),
    })
}

fn bom_solid(
    d: &Document,
    id: EntityId,
    e: &Entity,
) -> (SolidMassProperties, Option<f64>, f64, Option<String>) {
    let world = crate::transform_mesh(&e.mesh, &e.transform());
    let props = measure::mesh_mass_properties(&world);
    let assigned = d.materials().get(&id);
    let mass = assigned
        .as_ref()
        .map(|material| props.volume / 1000.0 * material.density_g_cm3);
    let cost = match (assigned, mass) {
        (Some(material), Some(mass)) => mass / 1000.0 * material.cost_per_kg,
        _ => 0.0,
    };
    let solid = SolidMassProperties {
        entity: id,
        name: e.name.clone(),
        kind: e.shape.kind().to_string(),
        volume: props.volume,
        surface_area: props.surface_area,
        centroid: props.centroid,
        bbox: props.bbox,
        tris: props.tris,
        material: assigned.map(|m| m.name.clone()),
        density_g_cm3: assigned.map(|m| m.density_g_cm3),
        mass_g: mass,
        inertia: assigned
            .map(|m| measure::scale_tensor(props.inertia_unit, m.density_g_cm3 / 1000.0)),
    };
    (solid, mass, cost, assigned.map(|m| m.name.clone()))
}

pub fn bill_of_materials(d: &Document) -> (Vec<BomRow>, AssemblyMassProperties) {
    let mut by_part: BTreeMap<String, Vec<&Instance>> = BTreeMap::new();
    for inst in d.instances().values() {
        by_part.entry(inst.part.clone()).or_default().push(inst);
    }
    let mut rows = Vec::with_capacity(by_part.len());
    let mut all_solids = Vec::new();
    let mut member_ids: BTreeSet<EntityId> = BTreeSet::new();
    for (item, (part_name, instances)) in by_part.iter().enumerate() {
        let mut entities = 0usize;
        let mut volume = 0.0;
        let mut mass_g = 0.0;
        let mut cost = 0.0;
        let mut materials = BTreeSet::new();
        let mut solids = Vec::new();
        for inst in instances {
            for m in &inst.members {
                member_ids.insert(m.entity);
                if let Some(e) = d.entities().get(&m.entity) {
                    entities += 1;
                    let (solid, mass, solid_cost, material) = bom_solid(d, m.entity, e);
                    volume += solid.volume;
                    if let (Some(material), Some(mass)) = (material, mass) {
                        mass_g += mass;
                        cost += solid_cost;
                        materials.insert(material);
                    }
                    solids.push(solid);
                }
            }
        }
        let rolled = measure::assemble(&solids);
        all_solids.extend(solids);
        let description = d.parts().get(part_name).map(|p| p.description.clone());
        let material = if materials.len() == 1 {
            materials.iter().next().cloned()
        } else {
            None
        };
        rows.push(BomRow {
            item: item as u32 + 1,
            part: part_name.clone(),
            description,
            quantity: instances.len() as u32,
            entities,
            volume,
            surface_area: rolled.surface_area,
            centroid: rolled.centroid,
            center_of_mass: rolled.center_of_mass,
            material,
            materials: materials.into_iter().collect(),
            mass_g,
            cost,
            inertia: rolled.inertia,
            instances: instances.iter().map(|i| i.name.clone()).collect(),
        });
    }

    // Plain solids not placed through an instance still belong in the BOM:
    // each visible, unconsumed solid is a quantity-1 row named after the
    // entity. Hidden boolean operands and construction sketches are skipped.
    let hidden = d.hidden_entities();
    for (&id, e) in d.entities() {
        if hidden.contains(&id)
            || member_ids.contains(&id)
            || matches!(e.shape, Shape::Sketch { .. })
            || e.mesh.indices.is_empty()
        {
            continue;
        }
        let (solid, mass, cost, material) = bom_solid(d, id, e);
        let mut materials = BTreeSet::new();
        if let Some(name) = &material {
            materials.insert(name.clone());
        }
        let mass_g = mass.unwrap_or(0.0);
        let solids = vec![solid];
        let rolled = measure::assemble(&solids);
        let volume = solids[0].volume;
        let part = if e.name.trim().is_empty() {
            format!("solid_{id}")
        } else {
            e.name.clone()
        };
        all_solids.extend(solids);
        rows.push(BomRow {
            item: rows.len() as u32 + 1,
            part,
            description: None,
            quantity: 1,
            entities: 1,
            volume,
            surface_area: rolled.surface_area,
            centroid: rolled.centroid,
            center_of_mass: rolled.center_of_mass,
            material,
            materials: materials.into_iter().collect(),
            mass_g,
            cost,
            inertia: rolled.inertia,
            instances: Vec::new(),
        });
    }

    let assembly = measure::assemble(&all_solids);
    (rows, assembly)
}

pub fn check_interference(
    d: &Document,
    doc: DocId,
    instances: Option<&[u64]>,
    entities: Option<&[EntityId]>,
    tolerance: Option<f64>,
) -> Result<CommandResult> {
    let tolerance = tolerance.unwrap_or(1e-3);
    if !tolerance.is_finite() || tolerance < 0.0 {
        return Err(Error::Invalid("interference tolerance must be >= 0".into()));
    }

    // Candidate pairs, already restricted to solids that exist.
    let mut candidates: Vec<(Option<u64>, Option<u64>, EntityId, EntityId)> = Vec::new();
    if let Some(ids) = entities {
        for (i, &a) in ids.iter().enumerate() {
            if !d.entities().contains_key(&a) {
                return Err(Error::UnknownEntity { doc, entity: a });
            }
            for &b in ids.iter().skip(i + 1) {
                if !d.entities().contains_key(&b) {
                    return Err(Error::UnknownEntity { doc, entity: b });
                }
                candidates.push((None, None, a, b));
            }
        }
    } else {
        let chosen: Vec<&Instance> = match instances {
            Some(ids) => {
                let mut out = Vec::new();
                for id in ids {
                    out.push(d.instance(*id)?);
                }
                out
            }
            None => d.instances().values().collect(),
        };
        for (i, a) in chosen.iter().enumerate() {
            for b in chosen.iter().skip(i + 1) {
                for ma in &a.members {
                    for mb in &b.members {
                        if d.entities().contains_key(&ma.entity)
                            && d.entities().contains_key(&mb.entity)
                        {
                            candidates.push((Some(a.id), Some(b.id), ma.entity, mb.entity));
                        }
                    }
                }
            }
        }
    }

    let mut hits = Vec::new();
    let mut checked = 0usize;
    for (ia, ib, ea, eb) in candidates {
        let a = d.entities().get(&ea).expect("candidate exists");
        let b = d.entities().get(&eb).expect("candidate exists");
        if matches!(a.shape, Shape::Sketch { .. }) || matches!(b.shape, Shape::Sketch { .. }) {
            continue;
        }
        let ba = a.snapshot().world_bbox;
        let bb = b.snapshot().world_bbox;
        if !bbox_overlaps(&ba, &bb, 0.0) {
            continue;
        }
        checked += 1;
        let ma = crate::transform_mesh(&a.mesh, &a.transform());
        let mb = crate::transform_mesh(&b.mesh, &b.transform());
        let mesh = match crate::boolean::boolean(BooleanOp::Intersection, &[ma, mb]) {
            Ok(mesh) => mesh,
            Err(_) => continue, // open/non-manifold operand: no reliable overlap
        };
        let volume = crate::fillet::signed_volume(&mesh).abs();
        if volume <= tolerance {
            continue;
        }
        let a_name = d
            .instances()
            .get(&ia.unwrap_or(u64::MAX))
            .map(|i| i.name.clone())
            .unwrap_or_else(|| a.name.clone());
        let b_name = d
            .instances()
            .get(&ib.unwrap_or(u64::MAX))
            .map(|i| i.name.clone())
            .unwrap_or_else(|| b.name.clone());
        hits.push(InterferenceHit {
            a_instance: ia,
            b_instance: ib,
            a_name,
            b_name,
            a_entity: ea,
            b_entity: eb,
            volume,
            bbox: bbox_of(&mesh),
        });
    }

    Ok(CommandResult::Interference {
        doc,
        units: d.units(),
        ok: hits.is_empty(),
        checked,
        tolerance,
        hits,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    use wright_protocol::{Bbox, Command, EntitySnapshot, ProgramOp, SVec3};

    use crate::Engine;

    static NEXT_FILE: AtomicUsize = AtomicUsize::new(0);

    fn temp_file(tag: &str) -> String {
        let n = NEXT_FILE.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir()
            .join(format!("wright_m19_{tag}_{}_{n}.wcad", std::process::id()))
            .to_string_lossy()
            .into_owned()
    }

    fn num(v: f64) -> Scalar {
        Scalar::Number(v)
    }

    fn vec3(v: [f64; 3]) -> SVec3 {
        [num(v[0]), num(v[1]), num(v[2])]
    }

    fn create(e: &mut Engine, name: &str) -> DocId {
        match e
            .execute(Command::CreateDocument {
                name: name.into(),
                doc: None,
                units: None,
            })
            .unwrap()
        {
            CommandResult::DocumentCreated { doc } => doc,
            r => panic!("unexpected {r:?}"),
        }
    }

    fn box_part(e: &mut Engine, doc: DocId, center: [f64; 3], size: [f64; 3]) -> EntityId {
        match e
            .execute(Command::AddBox {
                doc,
                name: "body".into(),
                center: vec3(center),
                size: vec3(size),
                color: None,
            })
            .unwrap()
        {
            CommandResult::EntityCreated { entity, .. } => entity,
            r => panic!("unexpected {r:?}"),
        }
    }

    fn import_from(e: &mut Engine, doc: DocId, from: DocId, name: &str) -> (usize, usize) {
        match e
            .execute(Command::ImportPart {
                doc,
                name: Some(name.into()),
                path: None,
                from: Some(from),
            })
            .unwrap()
        {
            CommandResult::PartImported {
                solids, parameters, ..
            } => (solids, parameters),
            r => panic!("unexpected {r:?}"),
        }
    }

    fn add_instance(
        e: &mut Engine,
        doc: DocId,
        part: &str,
        name: &str,
        t: [f64; 3],
        params: &[(&str, f64)],
    ) -> u64 {
        match e
            .execute(Command::AddInstance {
                doc,
                part: part.into(),
                name: name.into(),
                translation: Some(vec3(t)),
                rotation_deg: None,
                scale: None,
                parameters: Some(
                    params
                        .iter()
                        .map(|(k, v)| (k.to_string(), num(*v)))
                        .collect(),
                ),
                color: None,
                material: None,
            })
            .unwrap()
        {
            CommandResult::InstanceCreated { instance, .. } => instance,
            r => panic!("unexpected {r:?}"),
        }
    }

    fn scene(e: &mut Engine, doc: DocId) -> Vec<EntitySnapshot> {
        match e.execute(Command::GetScene { doc, include_meshes: true, include_hidden: true, since: None }).unwrap() {
            CommandResult::Scene { entities, .. } => entities,
            r => panic!("unexpected {r:?}"),
        }
    }

    fn bbox_of(e: &mut Engine, doc: DocId, name: &str) -> Bbox {
        scene(e, doc)
            .into_iter()
            .find(|s| s.name == name)
            .unwrap_or_else(|| panic!("no entity named {name}"))
            .world_bbox
    }

    #[test]
    fn an_assembly_is_self_contained_after_save_and_close() {
        let mut e = Engine::new();
        let part_doc = create(&mut e, "plate part");
        box_part(&mut e, part_doc, [0.0, 0.0, 2.5], [20.0, 10.0, 5.0]);

        let asm = create(&mut e, "stack");
        assert_eq!(import_from(&mut e, asm, part_doc, "plate"), (1, 0));
        add_instance(&mut e, asm, "plate", "base", [0.0, 0.0, 0.0], &[]);

        let path = temp_file("assembly");
        e.execute(Command::SaveDocument {
            doc: asm,
            path: path.clone(),
            source: None,
        })
        .unwrap();
        // The source document and the file are no longer needed: the part
        // snapshot lives in the saved assembly program.
        e.execute(Command::CloseDocument { doc: part_doc }).unwrap();
        let reopened = match e
            .execute(Command::OpenDocument {
                path: path.clone(),
                name: None,
            })
            .unwrap()
        {
            CommandResult::DocumentOpened { doc, .. } => doc,
            r => panic!("unexpected {r:?}"),
        };
        let bbox = bbox_of(&mut e, reopened, "base.body");
        assert_eq!(bbox.min, [-10.0, -5.0, 0.0]);
        assert_eq!(bbox.max, [10.0, 5.0, 5.0]);

        let text = std::fs::read_to_string(&path).unwrap();
        assert!(
            text.contains("\"method\": \"add_part\""),
            "part step missing"
        );
        assert!(
            text.contains("\"method\": \"add_box\""),
            "embedded part program missing"
        );
        assert!(
            !text.contains(&path),
            "assembly must not reference its own path"
        );
        // The embedded part program uses doc 1; the outer program is also
        // normalized, so save -> open -> save is stable.
        let path2 = temp_file("assembly2");
        e.execute(Command::SaveDocument {
            doc: reopened,
            path: path2.clone(),
            source: None,
        })
        .unwrap();
        assert_eq!(
            std::fs::read(&path).unwrap(),
            std::fs::read(&path2).unwrap()
        );
        let _ = std::fs::remove_file(path);
        let _ = std::fs::remove_file(path2);
    }

    #[test]
    fn import_part_from_a_file_embeds_the_program() {
        let mut e = Engine::new();
        let part = create(&mut e, "file part");
        box_part(&mut e, part, [0.0, 0.0, 3.0], [8.0, 6.0, 6.0]);
        let path = temp_file("part");
        e.execute(Command::SaveDocument {
            doc: part,
            path: path.clone(),
            source: None,
        })
        .unwrap();
        e.execute(Command::CloseDocument { doc: part }).unwrap();

        let asm = create(&mut e, "from file");
        match e
            .execute(Command::ImportPart {
                doc: asm,
                name: Some("plate".into()),
                path: Some(path.clone()),
                from: None,
            })
            .unwrap()
        {
            CommandResult::PartImported {
                solids,
                parameters,
                bytes,
                ..
            } => {
                assert_eq!(solids, 1);
                assert_eq!(parameters, 0);
                assert!(bytes > 100);
            }
            r => panic!("unexpected {r:?}"),
        }
        add_instance(&mut e, asm, "plate", "one", [0.0, 0.0, 0.0], &[]);
        let b = bbox_of(&mut e, asm, "one.body");
        assert_eq!(b.min, [-4.0, -3.0, 0.0]);
        assert_eq!(b.max, [4.0, 3.0, 6.0]);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn instance_placement_combines_with_the_part_placement() {
        let mut e = Engine::new();
        let part = create(&mut e, "offset part");
        // The entity's translation (0,0,10) is part of its own placement.
        box_part(&mut e, part, [0.0, 0.0, 10.0], [10.0, 4.0, 2.0]);
        let asm = create(&mut e, "placed");
        import_from(&mut e, asm, part, "thing");
        match e
            .execute(Command::AddInstance {
                doc: asm,
                part: "thing".into(),
                name: "one".into(),
                translation: Some(vec3([100.0, 0.0, 0.0])),
                rotation_deg: Some(vec3([0.0, 0.0, 90.0])),
                scale: Some(num(2.0)),
                parameters: None,
                color: None,
                material: None,
            })
            .unwrap()
        {
            CommandResult::InstanceCreated { entities, .. } => assert_eq!(entities.len(), 1),
            r => panic!("unexpected {r:?}"),
        }
        // Rotated +90 about Z and scaled 2: the part's local (0,0,10)
        // translation stays on Z, the 10×4 footprint becomes 4×10 and doubles.
        let snap = scene(&mut e, asm)
            .into_iter()
            .find(|s| s.name == "one.body")
            .unwrap();
        assert_eq!(snap.instance, Some(1));
        assert_eq!(snap.part.as_deref(), Some("thing"));
        let b = bbox_of(&mut e, asm, "one.body");
        assert!((b.min[0] - 96.0).abs() < 1e-4 && (b.max[0] - 104.0).abs() < 1e-4);
        assert!((b.min[1] + 10.0).abs() < 1e-4 && (b.max[1] - 10.0).abs() < 1e-4);
        assert!((b.min[2] - 18.0).abs() < 1e-4 && (b.max[2] - 22.0).abs() < 1e-4);
    }

    #[test]
    fn mates_move_every_member_and_replay() {
        let mut e = Engine::new();
        let part = create(&mut e, "brick");
        box_part(&mut e, part, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
        let asm = create(&mut e, "mated");
        import_from(&mut e, asm, part, "brick");
        add_instance(&mut e, asm, "brick", "a", [0.0, 0.0, 0.0], &[]);
        e.execute(Command::AddConnector {
            doc: asm,
            instance: 1,
            name: "top".into(),
            point: vec3([0.0, 0.0, 10.0]),
            axis: Some([0.0, 0.0, 1.0]),
        })
        .unwrap();
        add_instance(&mut e, asm, "brick", "b", [50.0, 0.0, 0.0], &[]);
        e.execute(Command::AddConnector {
            doc: asm,
            instance: 2,
            name: "bottom".into(),
            point: vec3([0.0, 0.0, 0.0]),
            axis: Some([0.0, 0.0, -1.0]),
        })
        .unwrap();
        e.execute(Command::Mate {
            doc: asm,
            kind: MateKind::Coincident,
            a: MateRef {
                instance: 1,
                connector: "top".into(),
                            datum: None,
            },
            b: MateRef {
                instance: 2,
                connector: "bottom".into(),
                            datum: None,
            },
            offset: None,
        })
        .unwrap();
        let b = bbox_of(&mut e, asm, "b.body");
        assert!((b.min[2] - 10.0).abs() < 1e-4 && (b.max[2] - 20.0).abs() < 1e-4);
        assert!((b.min[0] + 5.0).abs() < 1e-4 && (b.max[0] - 5.0).abs() < 1e-4);

        // A later distance mate re-positions the same instance during a
        // full replay, and the saved file reproduces it.
        e.execute(Command::Mate {
            doc: asm,
            kind: MateKind::Distance,
            a: MateRef {
                instance: 1,
                connector: "top".into(),
                            datum: None,
            },
            b: MateRef {
                instance: 2,
                connector: "bottom".into(),
                            datum: None,
            },
            offset: Some(num(4.0)),
        })
        .unwrap();
        let b = bbox_of(&mut e, asm, "b.body");
        assert!((b.min[2] - 14.0).abs() < 1e-4 && (b.max[2] - 24.0).abs() < 1e-4);

        let path = temp_file("mated");
        e.execute(Command::SaveDocument {
            doc: asm,
            path: path.clone(),
            source: None,
        })
        .unwrap();
        let reopened = match e
            .execute(Command::OpenDocument {
                path: path.clone(),
                name: None,
            })
            .unwrap()
        {
            CommandResult::DocumentOpened { doc, .. } => doc,
            r => panic!("unexpected {r:?}"),
        };
        let b2 = bbox_of(&mut e, reopened, "b.body");
        assert!((b2.min[2] - 14.0).abs() < 1e-4 && (b2.max[2] - 24.0).abs() < 1e-4);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn mate_offset_expressions_replay_with_assembly_knobs() {
        let mut e = Engine::new();
        let part = create(&mut e, "mate part");
        box_part(&mut e, part, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
        let asm = create(&mut e, "mate knobs");
        e.execute(Command::SetParameter {
            doc: asm,
            name: "lift".into(),
            value: num(5.0),
            description: None,
                    min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap();
        import_from(&mut e, asm, part, "brick");
        add_instance(&mut e, asm, "brick", "base", [0.0, 0.0, 0.0], &[]);
        e.execute(Command::AddConnector {
            doc: asm,
            instance: 1,
            name: "top".into(),
            point: vec3([0.0, 0.0, 10.0]),
            axis: Some([0.0, 0.0, 1.0]),
        })
        .unwrap();
        add_instance(&mut e, asm, "brick", "upper", [0.0, 0.0, 100.0], &[]);
        e.execute(Command::AddConnector {
            doc: asm,
            instance: 2,
            name: "bottom".into(),
            point: vec3([0.0, 0.0, 0.0]),
            axis: Some([0.0, 0.0, -1.0]),
        })
        .unwrap();
        e.execute(Command::Mate {
            doc: asm,
            kind: MateKind::Distance,
            a: MateRef {
                instance: 1,
                connector: "top".into(),
                            datum: None,
            },
            b: MateRef {
                instance: 2,
                connector: "bottom".into(),
                            datum: None,
            },
            offset: Some(Scalar::Expression("lift".into())),
        })
        .unwrap();
        let b = bbox_of(&mut e, asm, "upper.body");
        assert!((b.min[2] - 15.0).abs() < 1e-4);
        e.execute(Command::SetParameter {
            doc: asm,
            name: "lift".into(),
            value: num(20.0),
            description: None,
                    min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap();
        let b = bbox_of(&mut e, asm, "upper.body");
        assert!((b.min[2] - 30.0).abs() < 1e-4);
    }

    #[test]
    fn angle_mate_rotates_b_about_its_connector() {
        let mut e = Engine::new();
        let part = create(&mut e, "bar");
        box_part(&mut e, part, [0.0, 0.0, 0.0], [20.0, 4.0, 10.0]);
        let asm = create(&mut e, "angled");
        import_from(&mut e, asm, part, "bar");
        add_instance(&mut e, asm, "bar", "a", [0.0, 0.0, 0.0], &[]);
        e.execute(Command::AddConnector {
            doc: asm,
            instance: 1,
            name: "up".into(),
            point: vec3([0.0, 0.0, 0.0]),
            axis: Some([0.0, 0.0, 1.0]),
        })
        .unwrap();
        add_instance(&mut e, asm, "bar", "b", [50.0, 0.0, 0.0], &[]);
        e.execute(Command::AddConnector {
            doc: asm,
            instance: 2,
            name: "up".into(),
            point: vec3([0.0, 0.0, 0.0]),
            axis: Some([0.0, 0.0, 1.0]),
        })
        .unwrap();
        e.execute(Command::Mate {
            doc: asm,
            kind: MateKind::Angle,
            a: MateRef {
                instance: 1,
                connector: "up".into(),
                            datum: None,
            },
            b: MateRef {
                instance: 2,
                connector: "up".into(),
                            datum: None,
            },
            offset: Some(num(90.0)),
        })
        .unwrap();
        let b = bbox_of(&mut e, asm, "b.body");
        // +Z rotates to +X: the 20 mm X length becomes the Z extent and the
        // 10 mm Z length becomes the X extent; the connector point moved to A.
        assert!((b.min[0] + 5.0).abs() < 1e-3 && (b.max[0] - 5.0).abs() < 1e-3);
        assert!((b.min[1] + 2.0).abs() < 1e-3 && (b.max[1] - 2.0).abs() < 1e-3);
        assert!((b.min[2] + 10.0).abs() < 1e-3 && (b.max[2] - 10.0).abs() < 1e-3);
    }

    #[test]
    fn instance_parameters_override_the_part_and_survive_replay() {
        let mut e = Engine::new();
        let part = create(&mut e, "variable plate");
        e.execute(Command::SetParameter {
            doc: part,
            name: "w".into(),
            value: num(20.0),
            description: None,
                    min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap();
        e.execute(Command::AddBox {
            doc: part,
            name: "body".into(),
            center: vec3([0.0, 0.0, 0.0]),
            size: [Scalar::Expression("w".into()), num(10.0), num(10.0)],
            color: None,
        })
        .unwrap();
        let asm = create(&mut e, "variants");
        import_from(&mut e, asm, part, "plate");
        add_instance(
            &mut e,
            asm,
            "plate",
            "wide",
            [0.0, 0.0, 0.0],
            &[("w", 50.0)],
        );
        let b = bbox_of(&mut e, asm, "wide.body");
        assert!((b.min[0] + 25.0).abs() < 1e-4 && (b.max[0] - 25.0).abs() < 1e-4);

        let path = temp_file("variant");
        e.execute(Command::SaveDocument {
            doc: asm,
            path: path.clone(),
            source: None,
        })
        .unwrap();
        let reopened = match e
            .execute(Command::OpenDocument {
                path: path.clone(),
                name: None,
            })
            .unwrap()
        {
            CommandResult::DocumentOpened { doc, .. } => doc,
            r => panic!("unexpected {r:?}"),
        };
        let b2 = bbox_of(&mut e, reopened, "wide.body");
        assert!((b2.min[0] + 25.0).abs() < 1e-4 && (b2.max[0] - 25.0).abs() < 1e-4);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn undo_and_redo_restore_parts_and_instances() {
        let mut e = Engine::new();
        let part = create(&mut e, "undo part");
        box_part(&mut e, part, [0.0, 0.0, 2.0], [4.0, 4.0, 4.0]);
        let asm = create(&mut e, "undo assembly");
        import_from(&mut e, asm, part, "cube");
        add_instance(&mut e, asm, "cube", "one", [0.0, 0.0, 0.0], &[]);
        assert_eq!(scene(&mut e, asm).len(), 1);
        e.execute(Command::Undo { doc: asm }).unwrap();
        assert!(scene(&mut e, asm).is_empty());
        match e.execute(Command::BillOfMaterials { doc: asm }).unwrap() {
            CommandResult::Bom { rows, .. } => assert!(rows.is_empty()),
            r => panic!("unexpected {r:?}"),
        }
        e.execute(Command::Redo { doc: asm }).unwrap();
        assert_eq!(scene(&mut e, asm).len(), 1);
        e.execute(Command::Undo { doc: asm }).unwrap(); // instance
        e.execute(Command::Undo { doc: asm }).unwrap(); // part definition
        assert!(scene(&mut e, asm).is_empty());
        // With the part gone, placing it is a clear error rather than a
        // half-restored instance.
        let err = e
            .execute(Command::AddInstance {
                doc: asm,
                part: "cube".into(),
                name: "two".into(),
                translation: None,
                rotation_deg: None,
                scale: None,
                parameters: None,
                color: None,
                material: None,
            })
            .unwrap_err()
            .to_string();
        assert!(err.contains("unknown part 'cube'"), "{err}");
    }

    #[test]
    fn bom_groups_instances_by_part() {
        let mut e = Engine::new();
        let part = create(&mut e, "washer");
        box_part(&mut e, part, [0.0, 0.0, 1.0], [10.0, 10.0, 2.0]);
        let asm = create(&mut e, "washers");
        import_from(&mut e, asm, part, "washer");
        add_instance(&mut e, asm, "washer", "w1", [0.0, 0.0, 0.0], &[]);
        add_instance(&mut e, asm, "washer", "w2", [20.0, 0.0, 0.0], &[]);
        match e.execute(Command::BillOfMaterials { doc: asm }).unwrap() {
            CommandResult::Bom { rows, .. } => {
                assert_eq!(rows.len(), 1);
                assert_eq!(rows[0].item, 1);
                assert_eq!(rows[0].part, "washer");
                assert_eq!(rows[0].quantity, 2);
                assert_eq!(rows[0].entities, 2);
                assert!((rows[0].volume - 400.0).abs() < 1e-6);
                assert_eq!(rows[0].instances, vec!["w1", "w2"]);
            }
            r => panic!("unexpected {r:?}"),
        }
    }

    #[test]
    fn bom_includes_plain_solids_and_skips_consumed_sources() {
        let mut e = Engine::new();
        let doc = create(&mut e, "plain parts");
        let mut ids = Vec::new();
        for (name, center) in [("base", [-40.0, 0.0, 5.0]), ("lid", [40.0, 0.0, 5.0])] {
            let id = match e
                .execute(Command::AddBox {
                    doc,
                    name: name.into(),
                    center: vec3(center),
                    size: vec3([10.0, 10.0, 10.0]),
                    color: None,
                })
                .unwrap()
            {
                CommandResult::EntityCreated { entity, .. } => entity,
                r => panic!("unexpected {r:?}"),
            };
            e.execute(Command::SetMaterial {
                doc,
                entity: id,
                material: "petg".into(),
                density_g_cm3: None,
                cost_per_kg: None,
            })
            .unwrap();
            ids.push(id);
        }
        match e.execute(Command::BillOfMaterials { doc }).unwrap() {
            CommandResult::Bom { rows, total_volume, total_mass_g, assembly, .. } => {
                assert_eq!(rows.len(), 2);
                assert_eq!(rows[0].part, "base");
                assert_eq!(rows[0].item, 1);
                assert_eq!(rows[0].quantity, 1);
                assert_eq!(rows[0].entities, 1);
                assert_eq!(rows[0].material.as_deref(), Some("petg"));
                assert!((rows[0].volume - 1000.0).abs() < 1e-6);
                assert_eq!(rows[1].part, "lid");
                assert_eq!(rows[1].item, 2);
                assert!((total_volume - 2000.0).abs() < 1e-6);
                assert!((total_mass_g - 2.54).abs() < 1e-6);
                assert_eq!(assembly.solids, 2);
            }
            r => panic!("unexpected {r:?}"),
        }

        // A boolean consumes its operands (they become hidden); the BOM must
        // report only the result, not the hidden sources.
        let fused = match e
            .execute(Command::Boolean {
                doc,
                op: BooleanOp::Union,
                entities: ids,
                name: Some("fused".into()),
                color: None,
            })
            .unwrap()
        {
            CommandResult::EntityCreated { entity, .. } => entity,
            r => panic!("unexpected {r:?}"),
        };
        assert_ne!(fused, 0);
        match e.execute(Command::BillOfMaterials { doc }).unwrap() {
            CommandResult::Bom { rows, .. } => {
                assert_eq!(rows.len(), 1);
                assert_eq!(rows[0].part, "fused");
                assert!((rows[0].volume - 2000.0).abs() < 1e-6);
            }
            r => panic!("unexpected {r:?}"),
        }
    }

    #[test]
    fn interference_reports_overlap_and_clears_separation() {
        let mut e = Engine::new();
        let doc = create(&mut e, "overlap");
        box_part(&mut e, doc, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        box_part(&mut e, doc, [5.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        match e
            .execute(Command::CheckInterference {
                doc,
                instances: None,
                entities: Some(vec![1, 2]),
                tolerance: None,
            })
            .unwrap()
        {
            CommandResult::Interference {
                ok, checked, hits, ..
            } => {
                assert!(!ok);
                assert_eq!(checked, 1);
                assert_eq!(hits.len(), 1);
                assert!((hits[0].volume - 500.0).abs() < 1e-6);
                assert_eq!(hits[0].bbox.min, [0.0, -5.0, -5.0]);
            }
            r => panic!("unexpected {r:?}"),
        }
        e.execute(Command::Transform {
            doc,
            entity: 2,
            translation: Some(vec3([50.0, 0.0, 0.0])),
            rotation_deg: None,
            scale: None,
            compose: false,
        pivot: None,
        })
        .unwrap();
        match e
            .execute(Command::CheckInterference {
                doc,
                instances: None,
                entities: Some(vec![1, 2]),
                tolerance: None,
            })
            .unwrap()
        {
            CommandResult::Interference {
                ok, checked, hits, ..
            } => {
                assert!(ok);
                assert_eq!(checked, 0, "AABB pruning should skip separated solids");
                assert!(hits.is_empty());
            }
            r => panic!("unexpected {r:?}"),
        }
    }

    #[test]
    fn default_interference_checks_instance_pairs() {
        let mut e = Engine::new();
        let part = create(&mut e, "block");
        box_part(&mut e, part, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let asm = create(&mut e, "overlapping assembly");
        import_from(&mut e, asm, part, "block");
        add_instance(&mut e, asm, "block", "left", [0.0, 0.0, 0.0], &[]);
        add_instance(&mut e, asm, "block", "right", [6.0, 0.0, 0.0], &[]);
        match e
            .execute(Command::CheckInterference {
                doc: asm,
                instances: None,
                entities: None,
                tolerance: None,
            })
            .unwrap()
        {
            CommandResult::Interference { ok, hits, .. } => {
                assert!(!ok);
                assert_eq!(hits.len(), 1);
                assert_eq!(hits[0].a_instance, Some(1));
                assert_eq!(hits[0].b_instance, Some(2));
                assert_eq!(hits[0].a_name, "left");
                assert_eq!(hits[0].b_name, "right");
                assert!((hits[0].volume - 400.0).abs() < 1e-6);
            }
            r => panic!("unexpected {r:?}"),
        }
    }

    #[test]
    fn instance_parameter_expressions_follow_assembly_knobs() {
        let mut e = Engine::new();
        let part = create(&mut e, "cube");
        box_part(&mut e, part, [0.0, 0.0, 0.0], [4.0, 4.0, 4.0]);
        let asm = create(&mut e, "driven");
        e.execute(Command::SetParameter {
            doc: asm,
            name: "gap".into(),
            value: num(10.0),
            description: None,
                    min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap();
        import_from(&mut e, asm, part, "cube");
        match e
            .execute(Command::AddInstance {
                doc: asm,
                part: "cube".into(),
                name: "c".into(),
                translation: Some([Scalar::Expression("gap*2".into()), num(0.0), num(0.0)]),
                rotation_deg: None,
                scale: None,
                parameters: None,
                color: None,
                material: None,
            })
            .unwrap()
        {
            CommandResult::InstanceCreated { .. } => {}
            r => panic!("unexpected {r:?}"),
        }
        let before = bbox_of(&mut e, asm, "c.body");
        assert!((before.min[0] - 18.0).abs() < 1e-4);
        e.execute(Command::SetParameter {
            doc: asm,
            name: "gap".into(),
            value: num(30.0),
            description: None,
                    min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap();
        let after = bbox_of(&mut e, asm, "c.body");
        assert!((after.min[0] - 58.0).abs() < 1e-4);
    }

    #[test]
    fn nested_assemblies_flatten_into_members() {
        let mut e = Engine::new();
        let part = create(&mut e, "leg");
        box_part(&mut e, part, [0.0, 0.0, 5.0], [4.0, 4.0, 10.0]);

        let sub = create(&mut e, "pair");
        import_from(&mut e, sub, part, "leg");
        add_instance(&mut e, sub, "leg", "left", [0.0, 0.0, 0.0], &[]);
        add_instance(&mut e, sub, "leg", "right", [20.0, 0.0, 0.0], &[]);

        let top = create(&mut e, "stacked");
        import_from(&mut e, top, sub, "pair");
        add_instance(&mut e, top, "pair", "top", [0.0, 0.0, 100.0], &[]);
        let snapshots = scene(&mut e, top);
        assert_eq!(snapshots.len(), 2);
        assert!(snapshots.iter().any(|s| s.name == "top.left.body"));
        assert!(snapshots.iter().any(|s| s.name == "top.right.body"));
        match e.execute(Command::BillOfMaterials { doc: top }).unwrap() {
            CommandResult::Bom { rows, .. } => {
                assert_eq!(rows.len(), 1);
                assert_eq!(rows[0].part, "pair");
                assert_eq!(rows[0].entities, 2);
            }
            r => panic!("unexpected {r:?}"),
        }
    }

    #[test]
    fn unknown_parts_and_overrides_are_rejected_with_hints() {
        let mut e = Engine::new();
        let doc = create(&mut e, "empty assembly");
        let err = e
            .execute(Command::AddInstance {
                doc,
                part: "missing".into(),
                name: "x".into(),
                translation: None,
                rotation_deg: None,
                scale: None,
                parameters: None,
                color: None,
                material: None,
            })
            .unwrap_err()
            .to_string();
        assert!(err.contains("unknown part 'missing'"), "{err}");
        let part = create(&mut e, "part");
        box_part(&mut e, part, [0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        import_from(&mut e, doc, part, "ok");
        let err = e
            .execute(Command::AddInstance {
                doc,
                part: "ok".into(),
                name: "x".into(),
                translation: None,
                rotation_deg: None,
                scale: None,
                parameters: Some([("nope".to_string(), num(1.0))].into_iter().collect()),
                color: None,
                material: None,
            })
            .unwrap_err()
            .to_string();
        assert!(err.contains("has no parameter 'nope'"), "{err}");
    }

    #[test]
    fn a_named_datum_can_be_the_fixed_side_of_a_mate() {
        let mut e = Engine::new();
        let part = create(&mut e, "brick");
        box_part(&mut e, part, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
        let asm = create(&mut e, "datum_mated");
        import_from(&mut e, asm, part, "brick");
        add_instance(&mut e, asm, "brick", "b", [50.0, 0.0, 0.0], &[]);
        e.execute(Command::AddConnector {
            doc: asm,
            instance: 1,
            name: "bottom".into(),
            point: vec3([0.0, 0.0, 0.0]),
            axis: Some([0.0, 0.0, -1.0]),
        })
        .unwrap();
        e.execute(Command::SetDatum {
            doc: asm,
            name: "socket".into(),
            description: Some("fixed socket".into()),
            datum: wright_protocol::DatumKind::Point {
                position: vec3([0.0, 0.0, 10.0]),
            },
        })
        .unwrap();
        e.execute(Command::Mate {
            doc: asm,
            kind: MateKind::Coincident,
            a: MateRef {
                instance: 0,
                connector: String::new(),
                datum: Some("socket".into()),
            },
            b: MateRef {
                instance: 1,
                connector: "bottom".into(),
                datum: None,
            },
            offset: None,
        })
        .unwrap();
        let b = bbox_of(&mut e, asm, "b.body");
        assert!((b.min[2] - 10.0).abs() < 1e-4 && (b.max[2] - 20.0).abs() < 1e-4, "{b:?}");
        assert!((b.min[0] + 5.0).abs() < 1e-4 && (b.max[0] - 5.0).abs() < 1e-4, "{b:?}");

        // The datum is not something that can move, so it cannot be `b`.
        let err = e
            .execute(Command::Mate {
                doc: asm,
                kind: MateKind::Coincident,
                a: MateRef {
                    instance: 0,
                    connector: String::new(),
                    datum: Some("socket".into()),
                },
                b: MateRef {
                    instance: 0,
                    connector: String::new(),
                    datum: Some("socket".into()),
                },
                offset: None,
            })
            .unwrap_err()
            .to_string();
        assert!(err.contains("fixed side"), "{err}");
    }

    // --- M28: system mates, refresh, exploded views, per-instance finish ---

    fn add_connector(
        e: &mut Engine,
        doc: DocId,
        instance: u64,
        name: &str,
        point: [f64; 3],
        axis: [f64; 3],
    ) {
        e.execute(Command::AddConnector {
            doc,
            instance,
            name: name.into(),
            point: vec3(point),
            axis: Some(axis),
        })
        .unwrap();
    }

    fn mate_ref(instance: u64, connector: &str) -> MateRef {
        MateRef {
            instance,
            connector: connector.into(),
            datum: None,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn add_mate(
        e: &mut Engine,
        doc: DocId,
        kind: MateKind,
        a: MateRef,
        b: MateRef,
        offset: Option<f64>,
        ratio: Option<f64>,
        pitch_radius: Option<f64>,
        profile: Option<Vec<[f64; 2]>>,
    ) -> wright_protocol::MateSystemReport {
        match e
            .execute(Command::AddMate {
                doc,
                kind,
                a,
                b,
                offset: offset.map(num),
                ratio: ratio.map(num),
                pitch_radius: pitch_radius.map(num),
                profile,
            })
            .unwrap()
        {
            CommandResult::MatesReported(report) => report,
            r => panic!("unexpected {r:?}"),
        }
    }

    fn report_of(result: CommandResult) -> wright_protocol::MateSystemReport {
        match result {
            CommandResult::MatesReported(report) => report,
            r => panic!("unexpected {r:?}"),
        }
    }

    fn two_brick_setup(
        e: &mut Engine,
        offset: [f64; 3],
    ) -> (DocId, u64, u64) {
        let part = create(e, "brick");
        box_part(e, part, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
        let asm = create(e, "system");
        import_from(e, asm, part, "brick");
        add_instance(e, asm, "brick", "a", [0.0, 0.0, 0.0], &[]);
        add_instance(e, asm, "brick", "b", offset, &[]);
        add_connector(e, asm, 1, "top", [0.0, 0.0, 10.0], [0.0, 0.0, 1.0]);
        add_connector(e, asm, 2, "bottom", [0.0, 0.0, 0.0], [0.0, 0.0, -1.0]);
        (asm, 1, 2)
    }

    #[test]
    fn system_mate_solves_and_reports_one_spinning_dof() {
        let mut e = Engine::new();
        let (asm, a, b) = two_brick_setup(&mut e, [50.0, 0.0, 0.0]);
        let report = add_mate(
            &mut e,
            asm,
            MateKind::Coincident,
            mate_ref(a, "top"),
            mate_ref(b, "bottom"),
            None,
            None,
            None,
            None,
        );
        assert!(report.solved, "{report:?}");
        assert!(report.conflicts.is_empty());
        assert_eq!(report.grounded, vec!["a"]);
        assert_eq!(report.dof, 1, "one spin around the shared axis remains");
        assert_eq!(report.mates.len(), 1);
        assert!(report.mates[0].position_error_mm < 1e-6);
        let bb = bbox_of(&mut e, asm, "b.body");
        assert!((bb.min[2] - 10.0).abs() < 1e-4 && (bb.max[2] - 20.0).abs() < 1e-4);
        assert!((bb.min[0] + 5.0).abs() < 1e-4 && (bb.max[0] - 5.0).abs() < 1e-4);

        // A cold replay reproduces the solved placement.
        let path = temp_file("system");
        e.execute(Command::SaveDocument { doc: asm, path: path.clone(), source: None }).unwrap();
        let reopened = match e
            .execute(Command::OpenDocument { path: path.clone(), name: None })
            .unwrap()
        {
            CommandResult::DocumentOpened { doc, .. } => doc,
            r => panic!("unexpected {r:?}"),
        };
        let bb2 = bbox_of(&mut e, reopened, "b.body");
        assert!((bb2.min[2] - 10.0).abs() < 1e-4);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn system_mates_report_conflicts_instead_of_silently_winning() {
        let mut e = Engine::new();
        let (asm, _a, _b) = two_brick_setup(&mut e, [50.0, 0.0, 0.0]);
        add_connector(&mut e, asm, 1, "far", [20.0, 0.0, 10.0], [0.0, 0.0, 1.0]);
        add_connector(&mut e, asm, 2, "bottom2", [0.0, 0.0, 0.0], [0.0, 0.0, -1.0]);
        add_mate(
            &mut e,
            asm,
            MateKind::Coincident,
            mate_ref(1, "top"),
            mate_ref(2, "bottom"),
            None,
            None,
            None,
            None,
        );
        let report = add_mate(
            &mut e,
            asm,
            MateKind::Coincident,
            mate_ref(1, "far"),
            mate_ref(2, "bottom2"),
            None,
            None,
            None,
            None,
        );
        assert!(!report.solved, "two different points cannot both be met");
        assert_eq!(report.conflicts.len(), 2, "{report:?}");
        assert!(report.mates.iter().all(|m| m.position_error_mm > 1e-3));

        // The same answer is available without moving anything.
        let before = scene(&mut e, asm);
        let report2 = report_of(e.execute(Command::GetMates { doc: asm }).unwrap());
        assert!(!report2.solved);
        assert!(report2.moves.is_empty());
        let after = scene(&mut e, asm);
        assert_eq!(before.len(), after.len());
        for (a, b) in before.iter().zip(&after) {
            assert_eq!(a.translation, b.translation);
        }
    }

    #[test]
    fn gear_mate_couples_rotation_to_the_driver() {
        let mut e = Engine::new();
        let (asm, a, b) = two_brick_setup(&mut e, [50.0, 0.0, 0.0]);
        // A gear's coupling angle is measured about each connector's own
        // axis, so give B a +Z axis to make the sign convention obvious.
        add_connector(&mut e, asm, b, "gear", [0.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
        let report = add_mate(
            &mut e,
            asm,
            MateKind::Gear,
            mate_ref(a, "top"),
            mate_ref(b, "gear"),
            None,
            Some(-2.0),
            None,
            None,
        );
        assert!(report.solved, "{report:?}");
        assert_eq!(report.mates[0].ratio, Some(-2.0));

        e.execute(Command::MoveInstance {
            doc: asm,
            instance: a,
            translation: None,
            rotation_deg: Some(vec3([0.0, 0.0, 30.0])),
            scale: None,
        })
        .unwrap();
        let report = report_of(e.execute(Command::SolveMates {
            doc: asm,
            max_iterations: None,
            tolerance_mm: None,
            tolerance_deg: None,
        }).unwrap());
        assert!(report.solved, "driver at 30° should turn B by -60°: {report:?}");
        let snap = scene(&mut e, asm)
            .into_iter()
            .find(|s| s.name == "b.body")
            .unwrap();
        assert!((snap.rotation_deg[2] + 60.0).abs() < 1e-3, "{:?}", snap.rotation_deg);
        // Orientation-only coupling leaves B's position alone.
        assert!((snap.translation[0] - 50.0).abs() < 1e-3);
    }

    #[test]
    fn rack_mate_turns_rotation_into_travel() {
        let mut e = Engine::new();
        let (asm, a, b) = two_brick_setup(&mut e, [30.0, 0.0, 0.0]);
        add_connector(&mut e, asm, 2, "rack", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        let report = add_mate(
            &mut e,
            asm,
            MateKind::Rack,
            mate_ref(a, "top"),
            mate_ref(b, "rack"),
            None,
            None,
            Some(10.0),
            None,
        );
        assert!(report.solved, "{report:?}");

        e.execute(Command::MoveInstance {
            doc: asm,
            instance: a,
            translation: None,
            rotation_deg: Some(vec3([0.0, 0.0, 90.0])),
            scale: None,
        })
        .unwrap();
        let report = report_of(e.execute(Command::SolveMates {
            doc: asm,
            max_iterations: None,
            tolerance_mm: None,
            tolerance_deg: None,
        }).unwrap());
        assert!(report.solved, "{report:?}");
        let expected = 10.0 * std::f64::consts::FRAC_PI_2;
        let snap = scene(&mut e, asm)
            .into_iter()
            .find(|s| s.name == "b.body")
            .unwrap();
        assert!((snap.translation[0] - (30.0 + expected)).abs() < 1e-3, "{:?}", snap.translation);
        assert!((snap.rotation_deg[2]).abs() < 1e-6, "the rack must not spin");
    }

    #[test]
    fn cam_mate_lifts_the_follower_by_the_profile() {
        let mut e = Engine::new();
        let (asm, a, b) = two_brick_setup(&mut e, [0.0, 0.0, 30.0]);
        add_connector(&mut e, asm, 1, "cam", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        add_connector(&mut e, asm, 2, "follower", [0.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
        let report = add_mate(
            &mut e,
            asm,
            MateKind::Cam,
            mate_ref(a, "cam"),
            mate_ref(b, "follower"),
            Some(2.5),
            None,
            None,
            Some(vec![[0.0, 0.0], [90.0, 5.0], [180.0, 0.0]]),
        );
        assert!(report.solved, "{report:?}");

        e.execute(Command::MoveInstance {
            doc: asm,
            instance: a,
            translation: None,
            rotation_deg: Some(vec3([90.0, 0.0, 0.0])),
            scale: None,
        })
        .unwrap();
        let report = report_of(e.execute(Command::SolveMates {
            doc: asm,
            max_iterations: None,
            tolerance_mm: None,
            tolerance_deg: None,
        }).unwrap());
        assert!(report.solved, "90° of cam should lift the follower 5 mm: {report:?}");
        let bb = bbox_of(&mut e, asm, "b.body");
        // Baseline lowest point 30, plus the 2.5 offset and 5 profile lift.
        assert!((bb.min[2] - 37.5).abs() < 1e-3, "{bb:?}");
    }

    #[test]
    fn get_mates_reports_a_broken_constraint_without_moving_anything() {
        let mut e = Engine::new();
        let (asm, a, b) = two_brick_setup(&mut e, [50.0, 0.0, 0.0]);
        add_mate(
            &mut e,
            asm,
            MateKind::Coincident,
            mate_ref(a, "top"),
            mate_ref(b, "bottom"),
            None,
            None,
            None,
            None,
        );
        e.execute(Command::MoveInstance {
            doc: asm,
            instance: b,
            translation: Some(vec3([100.0, 100.0, 100.0])),
            rotation_deg: None,
            scale: None,
        })
        .unwrap();
        let report = report_of(e.execute(Command::GetMates { doc: asm }).unwrap());
        assert!(!report.solved);
        assert!(report.moves.is_empty());
        assert!(report.mates[0].position_error_mm > 1.0);
        let bb = bbox_of(&mut e, asm, "b.body");
        assert!((bb.min[0] - 95.0).abs() < 1e-4, "get_mates must not move: {bb:?}");

        let report = report_of(e.execute(Command::SolveMates {
            doc: asm,
            max_iterations: None,
            tolerance_mm: None,
            tolerance_deg: None,
        }).unwrap());
        assert!(report.solved, "{report:?}");
        let bb = bbox_of(&mut e, asm, "b.body");
        assert!((bb.min[2] - 10.0).abs() < 1e-4, "{bb:?}");
    }

    #[test]
    fn per_instance_color_and_material_feed_the_bom_rollup() {
        let mut e = Engine::new();
        let part = create(&mut e, "washer");
        box_part(&mut e, part, [0.0, 0.0, 1.0], [10.0, 10.0, 2.0]);
        let asm = create(&mut e, "finished");
        import_from(&mut e, asm, part, "washer");
        add_instance(&mut e, asm, "washer", "w1", [0.0, 0.0, 0.0], &[]);
        add_instance(&mut e, asm, "washer", "w2", [20.0, 0.0, 0.0], &[]);
        e.execute(Command::SetInstanceAppearance {
            doc: asm,
            instance: 1,
            color: Some([1.0, 0.0, 0.0, 1.0]),
            material: Some("petg".into()),
            density_g_cm3: None,
            cost_per_kg: None,
            clear: false,
        })
        .unwrap();
        e.execute(Command::SetInstanceAppearance {
            doc: asm,
            instance: 2,
            color: Some([0.0, 0.0, 1.0, 1.0]),
            material: Some("pla".into()),
            density_g_cm3: None,
            cost_per_kg: None,
            clear: false,
        })
        .unwrap();
        let snapshots = scene(&mut e, asm);
        let w1 = snapshots.iter().find(|s| s.name == "w1.body").unwrap();
        let w2 = snapshots.iter().find(|s| s.name == "w2.body").unwrap();
        assert_eq!(w1.color, [1.0, 0.0, 0.0, 1.0]);
        assert_eq!(w2.color, [0.0, 0.0, 1.0, 1.0]);

        let (rows, assembly) = match e.execute(Command::BillOfMaterials { doc: asm }).unwrap() {
            CommandResult::Bom { rows, assembly, .. } => (rows, assembly),
            r => panic!("unexpected {r:?}"),
        };
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].materials, vec!["petg", "pla"]);
        assert_eq!(rows[0].material, None, "mixed materials have no single name");
        assert!(rows[0].mass_g > 0.0);
        assert!((rows[0].surface_area - 2.0 * 280.0).abs() < 1e-6);
        assert!(rows[0].centroid.is_some());
        assert!(rows[0].center_of_mass.is_some());
        assert!(rows[0].inertia.is_some());
        assert!(assembly.mass_g.unwrap() > 0.0);
        assert_eq!(assembly.materials, vec!["petg", "pla"]);

        // The BOM roll-up agrees with mass_properties on the same scene.
        let measured = match e
            .execute(Command::MassProperties {
                doc: asm,
                entities: None,
                material: None,
                density_g_cm3: None,
            })
            .unwrap()
        {
            CommandResult::MassPropertiesMeasured(report) => report,
            r => panic!("unexpected {r:?}"),
        };
        let bom_mass = assembly.mass_g.unwrap();
        let mp_mass = measured.assembly.mass_g.unwrap();
        assert!((bom_mass - mp_mass).abs() < 1e-6, "{bom_mass} vs {mp_mass}");
    }

    #[test]
    fn refresh_part_rebuilds_instances_and_keeps_member_ids() {
        let mut e = Engine::new();
        let part = create(&mut e, "plate");
        e.execute(Command::SetParameter {
            doc: part,
            name: "w".into(),
            value: num(10.0),
            description: None,
            min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap();
        match e
            .execute(Command::AddBox {
                doc: part,
                name: "body".into(),
                center: vec3([0.0, 0.0, 0.0]),
                size: [Scalar::Expression("w".into()), num(10.0), num(10.0)],
                color: None,
            })
            .unwrap()
        {
            CommandResult::EntityCreated { entity, .. } => assert_eq!(entity, 1),
            r => panic!("unexpected {r:?}"),
        }
        let asm = create(&mut e, "adopting");
        import_from(&mut e, asm, part, "plate");
        add_instance(&mut e, asm, "plate", "one", [0.0, 0.0, 0.0], &[]);
        let member = scene(&mut e, asm)[0].id;
        assert!((bbox_of(&mut e, asm, "one.body").max[0] - 5.0).abs() < 1e-4);

        e.execute(Command::SetParameter {
            doc: part,
            name: "w".into(),
            value: num(30.0),
            description: None,
            min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap();
        match e
            .execute(Command::RefreshPart {
                doc: asm,
                name: "plate".into(),
                path: None,
                from: Some(part),
            })
            .unwrap()
        {
            CommandResult::PartRefreshed { instances, members, added, removed, .. } => {
                assert_eq!(instances, 1);
                assert_eq!(members, 1);
                assert!(added.is_empty() && removed.is_empty());
            }
            r => panic!("unexpected {r:?}"),
        }
        assert_eq!(scene(&mut e, asm)[0].id, member, "member id survives a refresh");
        assert!((bbox_of(&mut e, asm, "one.body").max[0] - 15.0).abs() < 1e-4);

        let path = temp_file("refreshed");
        e.execute(Command::SaveDocument { doc: asm, path: path.clone(), source: None }).unwrap();
        let reopened = match e
            .execute(Command::OpenDocument { path: path.clone(), name: None })
            .unwrap()
        {
            CommandResult::DocumentOpened { doc, .. } => doc,
            r => panic!("unexpected {r:?}"),
        };
        assert!((bbox_of(&mut e, reopened, "one.body").max[0] - 15.0).abs() < 1e-4);
        let _ = std::fs::remove_file(path);
    }

    fn scene_bits(e: &Engine, doc: DocId) -> String {
        let d = e.doc_for_test(doc);
        let entities: Vec<_> = d.entities().values().map(|entity| entity.snapshot()).collect();
        serde_json::to_string(&entities).unwrap()
    }

    fn cold_replay_asm(e: &mut Engine, doc: DocId) {
        let d = e.doc_mut(doc).unwrap();
        d.cache.clear();
        d.replay().unwrap();
    }

    #[test]
    fn replacing_add_part_invalidates_downstream_member_cache() {
        let mut e = Engine::new();
        let part = create(&mut e, "changing part");
        e.execute(Command::SetParameter {
            doc: part,
            name: "w".into(),
            value: num(10.0),
            description: None,
            min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap();
        e.execute(Command::AddBox {
            doc: part,
            name: "body".into(),
            center: vec3([0.0, 0.0, 0.0]),
            size: [Scalar::Expression("w".into()), num(10.0), num(10.0)],
            color: None,
        })
        .unwrap();
        let asm = create(&mut e, "cache assembly");
        import_from(&mut e, asm, part, "block");
        add_instance(&mut e, asm, "block", "one", [0.0, 0.0, 0.0], &[]);
        let member = scene(&mut e, asm)[0].id;
        let cutter = box_part(&mut e, asm, [0.0, 0.0, 0.0], [2.0, 2.0, 2.0]);
        let fused = match e
            .execute(Command::Boolean {
                doc: asm,
                op: BooleanOp::Union,
                entities: vec![member, cutter],
                name: None,
                color: None,
            })
            .unwrap()
        {
            CommandResult::EntityCreated { entity, .. } => entity,
            r => panic!("unexpected {r:?}"),
        };
        assert!((scene(&mut e, asm).iter().find(|s| s.id == fused).unwrap().world_bbox.max[0] - 5.0).abs() < 1e-4);

        // Change the embedded part's saved knob value and replace its add_part
        // step with the new snapshot.
        e.execute(Command::SetParameter {
            doc: part,
            name: "w".into(),
            value: num(30.0),
            description: None,
            min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap();
        let snapshot = e.doc_for_test(part).snapshot(None);
        e.execute(Command::PatchProgram {
            doc: asm,
            ops: vec![ProgramOp::Replace {
                at: 0,
                command: Command::AddPart {
                    doc: asm,
                    name: "block".into(),
                    part: snapshot,
                },
            }],
            dry_run: false,
        })
        .unwrap();

        let snap_bits = scene_bits(&e, asm);
        let snapshots = scene(&mut e, asm);
        let member_box = snapshots.iter().find(|s| s.id == member).unwrap();
        let fused_box = snapshots.iter().find(|s| s.id == fused).unwrap();
        assert!((member_box.world_bbox.max[0] - 15.0).abs() < 1e-4, "{member_box:?}");
        assert!((fused_box.world_bbox.max[0] - 15.0).abs() < 1e-4, "{fused_box:?}");

        cold_replay_asm(&mut e, asm);
        assert_eq!(scene_bits(&e, asm), snap_bits, "warm replay must match cold replay");
    }

    #[test]
    fn refresh_part_preserves_member_local_edits() {
        let mut e = Engine::new();
        let part = create(&mut e, "edited part");
        box_part(&mut e, part, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let asm = create(&mut e, "edited assembly");
        import_from(&mut e, asm, part, "cube");
        add_instance(&mut e, asm, "cube", "one", [0.0, 0.0, 0.0], &[]);
        let member = scene(&mut e, asm)[0].id;

        e.execute(Command::Transform {
            doc: asm,
            entity: member,
            translation: Some(vec3([100.0, 0.0, 0.0])),
            rotation_deg: None,
            scale: None,
            compose: false,
        pivot: None,
        })
        .unwrap();
        e.execute(Command::Fillet {
            doc: asm,
            entity: member,
            radius: num(1.0),
            radius_end: None,
            extent: None,
            edges: None,
            min_angle_deg: None,
            segments: None,
            dry_run: false,
        })
        .unwrap();
        let before = scene(&mut e, asm)
            .into_iter()
            .find(|s| s.id == member)
            .unwrap();
        assert_eq!(before.translation, [100.0, 0.0, 0.0]);
        assert!(before.mesh.as_ref().unwrap().indices.len() / 3 > 12);

        e.execute(Command::RefreshPart {
            doc: asm,
            name: "cube".into(),
            path: None,
            from: Some(part),
        })
        .unwrap();
        let after = scene(&mut e, asm)
            .into_iter()
            .find(|s| s.id == member)
            .unwrap();
        assert_eq!(after.translation, [100.0, 0.0, 0.0], "transform edit survives refresh");
        assert_eq!(
            after.mesh.as_ref().unwrap().indices.len(),
            before.mesh.as_ref().unwrap().indices.len(),
            "fillet edit survives refresh"
        );
        assert_eq!(scene_bits(&e, asm), {
            let snap = scene_bits(&e, asm);
            cold_replay_asm(&mut e, asm);
            assert_eq!(scene_bits(&e, asm), snap, "refresh replay must match cold replay");
            snap
        });
    }

    #[test]
    fn refresh_part_maps_logical_members_across_source_insert() {
        let mut e = Engine::new();
        let part = create(&mut e, "two solids");
        e.execute(Command::AddBox {
            doc: part,
            name: "A".into(),
            center: vec3([-20.0, 0.0, 0.0]),
            size: vec3([10.0, 10.0, 10.0]),
            color: None,
        })
        .unwrap();
        e.execute(Command::AddBox {
            doc: part,
            name: "B".into(),
            center: vec3([20.0, 0.0, 0.0]),
            size: vec3([10.0, 10.0, 10.0]),
            color: None,
        })
        .unwrap();
        let asm = create(&mut e, "logical assembly");
        import_from(&mut e, asm, part, "pair");
        add_instance(&mut e, asm, "pair", "one", [0.0, 0.0, 0.0], &[]);
        let initial = scene(&mut e, asm);
        let a_id = initial.iter().find(|s| s.name == "one.A").unwrap().id;
        let b_id = initial.iter().find(|s| s.name == "one.B").unwrap().id;
        // An assembly step targeting B must stay attached to B after a source
        // insert renumbers the part-local source solids.
        e.execute(Command::Transform {
            doc: asm,
            entity: b_id,
            translation: Some(vec3([20.0, 0.0, 50.0])),
            rotation_deg: None,
            scale: None,
            compose: false,
        pivot: None,
        })
        .unwrap();

        e.execute(Command::PatchProgram {
            doc: part,
            ops: vec![ProgramOp::Insert {
                at: 0,
                command: Command::AddBox {
                    doc: part,
                    name: "intruder".into(),
                    center: vec3([0.0, 0.0, 0.0]),
                    size: vec3([2.0, 2.0, 2.0]),
                    color: None,
                },
            }],
            dry_run: false,
        })
        .unwrap();
        let result = e
            .execute(Command::RefreshPart {
                doc: asm,
                name: "pair".into(),
                path: None,
                from: Some(part),
            })
            .unwrap();
        match result {
            CommandResult::PartRefreshed {
                source_map,
                source_renumbered,
                added,
                ..
            } => {
                let mapped: Vec<_> = source_map.iter().map(|c| (c.from, c.to, c.name.as_str())).collect();
                assert!(mapped.contains(&(1, 2, "A")), "{mapped:?}");
                assert!(mapped.contains(&(2, 3, "B")), "{mapped:?}");
                let moved: Vec<_> = source_renumbered.iter().map(|c| (c.from, c.to)).collect();
                assert!(moved.contains(&(1, 2)) && moved.contains(&(2, 3)), "{moved:?}");
                assert_eq!(added.len(), 1);
            },
            r => panic!("unexpected {r:?}"),
        }
        let after = scene(&mut e, asm);
        let names: BTreeMap<EntityId, String> =
            after.iter().map(|s| (s.id, s.name.clone())).collect();
        assert_eq!(names.get(&a_id).map(String::as_str), Some("one.A"));
        assert_eq!(names.get(&b_id).map(String::as_str), Some("one.B"));
        assert!(after.iter().any(|s| s.name == "one.intruder"));
        let b = after.iter().find(|s| s.id == b_id).unwrap();
        assert_eq!(b.translation, [20.0, 0.0, 50.0], "downstream edit still targets B");
        let a = after.iter().find(|s| s.id == a_id).unwrap();
        assert!((a.world_bbox.max[0] + 15.0).abs() < 1e-4, "{a:?}");

        let snap = scene_bits(&e, asm);
        cold_replay_asm(&mut e, asm);
        assert_eq!(scene_bits(&e, asm), snap);
    }

    #[test]
    fn refresh_part_rejects_dropping_a_referenced_member() {
        let mut e = Engine::new();
        let part = create(&mut e, "pair remove");
        box_part(&mut e, part, [-20.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        e.execute(Command::AddBox {
            doc: part,
            name: "B".into(),
            center: vec3([20.0, 0.0, 0.0]),
            size: vec3([10.0, 10.0, 10.0]),
            color: None,
        })
        .unwrap();
        let asm = create(&mut e, "remove assembly");
        import_from(&mut e, asm, part, "pair");
        add_instance(&mut e, asm, "pair", "one", [0.0, 0.0, 0.0], &[]);
        let b_id = scene(&mut e, asm)
            .into_iter()
            .find(|s| s.name == "one.B")
            .unwrap()
            .id;
        e.execute(Command::Transform {
            doc: asm,
            entity: b_id,
            translation: Some(vec3([20.0, 0.0, 50.0])),
            rotation_deg: None,
            scale: None,
            compose: false,
        pivot: None,
        })
        .unwrap();

        // Removing B from the source makes the existing transform dangle; the
        // refresh must fail instead of silently retargeting entity B to A.
        e.execute(Command::PatchProgram {
            doc: part,
            ops: vec![ProgramOp::Remove { at: 1 }],
            dry_run: false,
        })
        .unwrap();
        let before = scene_bits(&e, asm);
        let err = e
            .execute(Command::RefreshPart {
                doc: asm,
                name: "pair".into(),
                path: None,
                from: Some(part),
            })
            .unwrap_err();
        assert!(
            err.to_string().contains("cannot refresh part 'pair'")
                && err.to_string().contains("no entity 2"),
            "{err}"
        );
        assert_eq!(scene_bits(&e, asm), before, "failed refresh must roll back");
    }

    #[test]
    fn explode_spaces_instances_and_undoes_in_one_step() {
        let mut e = Engine::new();
        let part = create(&mut e, "cube part");
        box_part(&mut e, part, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
        let asm = create(&mut e, "exploded");
        import_from(&mut e, asm, part, "cube");
        add_instance(&mut e, asm, "cube", "low", [0.0, 0.0, 0.0], &[]);
        add_instance(&mut e, asm, "cube", "mid", [0.0, 0.0, 10.0], &[]);
        add_instance(&mut e, asm, "cube", "high", [0.0, 0.0, 20.0], &[]);
        match e
            .execute(Command::Explode {
                doc: asm,
                distance: Some(num(30.0)),
                direction: Some([0.0, 0.0, 1.0]),
                instances: None,
            })
            .unwrap()
        {
            CommandResult::Exploded { moves, distance, .. } => {
                assert_eq!(distance, 30.0);
                assert_eq!(moves.len(), 3);
            }
            r => panic!("unexpected {r:?}"),
        }
        // Centers are now 30 mm apart around the original group center.
        let snapshots = scene(&mut e, asm);
        let mut centers: Vec<f64> = snapshots
            .iter()
            .map(|s| (s.world_bbox.min[2] + s.world_bbox.max[2]) * 0.5)
            .collect();
        centers.sort_by(f64::total_cmp);
        assert!((centers[0] + 15.0).abs() < 1e-6, "{centers:?}");
        assert!((centers[1] - 15.0).abs() < 1e-6, "{centers:?}");
        assert!((centers[2] - 45.0).abs() < 1e-6, "{centers:?}");

        e.execute(Command::Undo { doc: asm }).unwrap();
        let bb = bbox_of(&mut e, asm, "low.body");
        assert!((bb.min[2]).abs() < 1e-6, "undo restores the assembled view");
    }

    #[test]
    fn system_mate_offsets_replay_with_assembly_knobs() {
        let mut e = Engine::new();
        let (asm, a, b) = two_brick_setup(&mut e, [50.0, 0.0, 0.0]);
        e.execute(Command::SetParameter {
            doc: asm,
            name: "lift".into(),
            value: num(4.0),
            description: None,
            min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap();
        match e
            .execute(Command::AddMate {
                doc: asm,
                kind: MateKind::Distance,
                a: mate_ref(a, "top"),
                b: mate_ref(b, "bottom"),
                offset: Some(Scalar::Expression("lift".into())),
                ratio: None,
                pitch_radius: None,
                profile: None,
            })
            .unwrap()
        {
            CommandResult::MatesReported(report) => assert!(report.solved, "{report:?}"),
            r => panic!("unexpected {r:?}"),
        }
        assert!((bbox_of(&mut e, asm, "b.body").min[2] - 14.0).abs() < 1e-4);
        e.execute(Command::SetParameter {
            doc: asm,
            name: "lift".into(),
            value: num(20.0),
            description: None,
            min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap();
        let bb = bbox_of(&mut e, asm, "b.body");
        assert!((bb.min[2] - 30.0).abs() < 1e-4, "{bb:?}");
    }

    #[test]
    fn a_system_mate_can_use_a_datum_as_the_fixed_side() {
        let mut e = Engine::new();
        let part = create(&mut e, "screw");
        box_part(&mut e, part, [0.0, 0.0, 5.0], [6.0, 6.0, 10.0]);
        let asm = create(&mut e, "datum system");
        import_from(&mut e, asm, part, "screw");
        add_instance(&mut e, asm, "screw", "s1", [50.0, 0.0, 0.0], &[]);
        add_connector(&mut e, asm, 1, "tip", [0.0, 0.0, 0.0], [0.0, 0.0, -1.0]);
        e.execute(Command::SetDatum {
            doc: asm,
            name: "socket".into(),
            description: None,
            datum: wright_protocol::DatumKind::Point {
                position: vec3([0.0, 0.0, 10.0]),
            },
        })
        .unwrap();
        let datum = MateRef {
            instance: 0,
            connector: String::new(),
            datum: Some("socket".into()),
        };
        let report = add_mate(
            &mut e,
            asm,
            MateKind::Coincident,
            datum,
            mate_ref(1, "tip"),
            None,
            None,
            None,
            None,
        );
        assert!(report.solved, "{report:?}");
        // A datum-mated body must be free to move (the datum is the anchor).
        assert!(report.grounded.is_empty(), "{report:?}");
        let bb = bbox_of(&mut e, asm, "s1.body");
        assert!((bb.min[2] - 10.0).abs() < 1e-4 && (bb.max[2] - 20.0).abs() < 1e-4, "{bb:?}");
    }

    #[test]
    fn ground_instance_overrides_the_fixed_side_rule() {
        let mut e = Engine::new();
        let (asm, a, b) = two_brick_setup(&mut e, [50.0, 0.0, 0.0]);
        add_mate(
            &mut e,
            asm,
            MateKind::Coincident,
            mate_ref(a, "top"),
            mate_ref(b, "bottom"),
            None,
            None,
            None,
            None,
        );
        e.execute(Command::GroundInstance { doc: asm, instance: b, grounded: true }).unwrap();
        let report = report_of(e.execute(Command::GetMates { doc: asm }).unwrap());
        assert!(report.grounded.contains(&"a".to_string()));
        assert!(report.grounded.contains(&"b".to_string()));
        assert_eq!(report.dof, 0);
        assert!(report.instances.iter().all(|i| i.dof == 0 && i.grounded));
    }
}
