//! Document state: the parametric program, its replay, and the durable
//! snapshot format.
//!
//! A [`Document`] owns exactly what undo restores (`DocState`) plus the
//! transient state a replay needs (step index, cache, history). Everything
//! here is deterministic: replaying the same program with the same parameters
//! produces identical ids, geometry and saves.

use std::collections::{BTreeMap, BTreeSet};

use wright_protocol::{
    Bbox, BooleanOp, Command, CommandResult, ConfigInfo, DatumInfo, DocId, DocumentSnapshot,
    EntityId, EntitySnapshot, IdChange, LengthUnit, Mat4, MaterialSpec, Mesh, MeshStats, ParamInfo, ProgramOp,
    ReferenceReport, RevolveAxis, Rgba, SavedParameter, Scalar, SketchElement, SketchPlane,
    SourceDoc, SVec3,
    Vec3, DOCUMENT_FORMAT, DOCUMENT_VERSION, PROTOCOL_VERSION,
};

use crate::{assembly, check_reference, diff_documents, exec, expr, mat4, pattern, plane, rebuild,
    rebuild_dependents, refs, Error, Result, MAX_HISTORY};

/// A named parametric knob: `wall = 2.0`, optionally with a human-readable
/// description the agent can write for the user.
#[derive(Debug, Clone)]
pub struct Param {
    pub value: f64,
    pub description: Option<String>,
    pub min: Option<f64>,
    pub max: Option<f64>,
    pub step: Option<f64>,
    pub unit: Option<String>,
    /// The defining expression for a read-only derived parameter. `None` for
    /// ordinary knobs.
    pub expression: Option<String>,
}

impl Param {
    pub fn plain(value: f64, description: Option<String>) -> Self {
        Self { value, description, min: None, max: None, step: None, unit: None, expression: None }
    }

    pub fn derived(expression: String, description: Option<String>) -> Self {
        Self {
            value: 0.0,
            description,
            min: None,
            max: None,
            step: None,
            unit: None,
            expression: Some(expression),
        }
    }

    pub fn is_derived(&self) -> bool {
        self.expression.is_some()
    }
}

pub type ParamMap = BTreeMap<String, Param>;

fn unknown_instance(id: u64) -> Error {
    Error::Invalid(format!(
        "unknown instance {id} (hint: add_instance returns the id)"
    ))
}

/// A named configuration: parameter overrides resolved against the base
/// parameters, plus the program steps this variant suppresses.
#[derive(Debug, Clone, Default)]
pub(crate) struct Config {
    pub(crate) description: Option<String>,
    pub(crate) overrides: BTreeMap<String, Scalar>,
    pub(crate) suppressed: BTreeSet<usize>,
}

/// Validate a knob's optional range metadata.
pub(crate) fn validate_param_meta(
    name: &str,
    min: Option<f64>,
    max: Option<f64>,
    step: Option<f64>,
) -> Result<()> {
    for (label, value) in [("min", min), ("max", max), ("step", step)] {
        if let Some(value) = value {
            if !value.is_finite() {
                return Err(Error::Invalid(format!(
                    "parameter '{name}' {label} must be finite"
                )));
            }
        }
    }
    if let (Some(min), Some(max)) = (min, max) {
        if min > max {
            return Err(Error::Invalid(format!(
                "parameter '{name}' has min {min} > max {max}"
            )));
        }
    }
    if let Some(step) = step {
        if step <= 0.0 {
            return Err(Error::Invalid(format!(
                "parameter '{name}' step must be > 0 (got {step})"
            )));
        }
    }
    Ok(())
}

/// Reject an explicit value outside its parameter's advertised range.
pub(crate) fn check_bounds(name: &str, value: f64, p: &Param) -> Result<()> {
    if !value.is_finite() {
        return Err(Error::Invalid(format!(
            "parameter '{name}' resolved to a non-finite value"
        )));
    }
    if let Some(min) = p.min {
        if value < min {
            return Err(Error::Invalid(format!(
                "parameter '{name}' value {value} is below its minimum {min} (hint: adjust the \
                 value or raise set_parameter's min)"
            )));
        }
    }
    if let Some(max) = p.max {
        if value > max {
            return Err(Error::Invalid(format!(
                "parameter '{name}' value {value} is above its maximum {max} (hint: adjust the \
                 value or raise set_parameter's max)"
            )));
        }
    }
    Ok(())
}

/// All document state that undo restores — one atomic unit.
///
/// This is exactly what a checkpoint clones and a rollback assigns. Transient
/// fields (the replay flag, the current step, the geometry cache) live on
/// [`Document`] instead, so they can never be captured by history by accident.
#[derive(Debug, Clone, Default)]
pub(crate) struct DocState {
    /// Display length unit. Canonical geometry and the program always stay in
    /// millimeters; this only scales reports, overlays and drawing text.
    pub(crate) units: LengthUnit,
    pub(crate) next_entity: EntityId,
    pub(crate) next_instance: u64,
    pub(crate) entities: BTreeMap<EntityId, Entity>,
    /// Embedded part definitions, keyed by part name. Rebuilt by replaying
    /// `AddPart` program steps; derived from the program, never saved
    /// separately.
    pub(crate) parts: BTreeMap<String, assembly::Part>,
    /// Placed parts and their connectors. Also derived from the program.
    pub(crate) instances: BTreeMap<u64, assembly::Instance>,
    /// Registered system mates (`add_mate`), in program order. Derived from
    /// the program by replay, like instances.
    pub(crate) mates: Vec<crate::assembly_solve::MateConstraint>,
    /// Raw modeling commands in execution order — the parametric function.
    pub(crate) program: Vec<Command>,
    /// Program steps that replay skips, by index. Suppression is durable
    /// document state (saved with the program), not a program command, so it
    /// can be toggled for an A/B variant without rewriting the steps.
    pub(crate) suppressed: std::collections::BTreeSet<usize>,
    pub(crate) params: ParamMap,
    /// The authored parameter table that configurations override. `params`
    /// is always the effective table (base or base + active config).
    pub(crate) base_params: ParamMap,
    /// Suppression applied when no configuration is active.
    pub(crate) base_suppressed: std::collections::BTreeSet<usize>,
    /// Named design-table rows.
    pub(crate) configs: BTreeMap<String, Config>,
    /// The configuration currently applied, if any.
    pub(crate) active_config: Option<String>,
    /// Named world-space datums (planes, axes, points).
    pub(crate) datums: BTreeMap<String, wright_protocol::Datum>,
    /// Print materials by entity id, rebuilt by replaying `set_material`
    /// steps. Derived from the program, never saved separately.
    pub(crate) materials: BTreeMap<EntityId, MaterialSpec>,
    /// Entity ids removed implicitly by a `delete` cascade. Replaying an
    /// older saved program may contain an explicit `delete` for one of these
    /// (a mirror/pattern copy that was not cascaded transitively before);
    /// treating it as a no-op keeps those documents openable. Derived from
    /// the program, never saved.
    pub(crate) cascade_deleted: BTreeSet<EntityId>,
    /// Provenance only: the script that produced this program, if any.
    /// Saved back out with the document; never executed on open.
    pub(crate) source: Option<SourceDoc>,
    /// Id span (next_entity before, after) of each program step in the last
    /// replay. Used to remap numeric references when an edit changes how many
    /// entities a step allocates. Derived, but stored with the state it
    /// describes so undo keeps the mapping honest.
    pub(crate) step_entity_ranges: Vec<(EntityId, EntityId)>,
    pub(crate) step_instance_ranges: Vec<(u64, u64)>,
    /// Resolution result of each selector-carrying step, captured when that
    /// step ran. Derived from the program + geometry, but kept in undo
    /// snapshots so `validate` can report references without a replay.
    pub(crate) reference_bindings: BTreeMap<usize, ReferenceReport>,
}

impl DocState {
    /// Empty state for a new or cleared document. Id counters start at 1;
    /// every other field starts at its `Default`, so a new field only needs
    /// to appear here if its empty value is not the default.
    fn fresh() -> Self {
        Self { next_entity: 1, next_instance: 1, ..Self::default() }
    }
}

#[derive(Debug, Clone)]
pub struct Entity {
    pub id: EntityId,
    pub name: String,
    pub shape: Shape,
    /// Tessellated geometry in local space (baked once per program run).
    pub mesh: Mesh,
    pub translation: Vec3,
    pub rotation_deg: Vec3,
    pub scale: Vec3,
    pub color: Rgba,
    /// Content key of the local mesh. Downstream geometry folds this into its
    /// own key, which is how an incremental replay knows that a fillet on an
    /// unchanged extrude can be reused while a fillet on a changed one cannot.
    /// Derived state; not saved and not part of the scene signature.
    pub(crate) geom_key: rebuild::GeomKey,
}

#[derive(Debug, Clone)]
pub enum Shape {
    Box { size: Vec3 },
    Sphere { radius: f64, segments: u32 },
    Cylinder { radius: f64, height: f64, segments: u32 },
    /// Result of a set operation. References its operand entity ids so the
    /// program can replay it after those operands are re-created.
    Boolean { op: BooleanOp, entities: Vec<EntityId> },
    /// A 2D constraint-solved drawing. Coordinates live in sketch-local
    /// space; the entity transform places the drawing in 3D. Its `mesh`
    /// holds display ribbons only — sketches are not printable geometry.
    Sketch {
        elements: Vec<SketchElement>,
        constraints: Vec<wright_protocol::SketchConstraint>,
        next_element: u64,
        next_constraint: u64,
        solved: bool,
        residual: f64,
        dof: i64,
        over_constrained: bool,
        diagnostics: Vec<String>,
    },
    /// A solid made by extruding a sketch profile along its normal. Keeps
    /// the source sketch id so it can rebuild when the sketch changes.
    Extrude {
        sketch: EntityId,
        /// Extrusion height (mm); negative extrudes the other way.
        distance: f64,
    },
    /// A solid made by revolving a sketch profile around an in-plane axis.
    Revolve {
        sketch: EntityId,
        angle_deg: f64,
        axis: RevolveAxis,
        segments: Option<u32>,
    },
    /// A solid carried along a path (polyline or helix).
    Sweep {
        sketch: EntityId,
    },
    /// A solid lofted through several sketch profiles.
    Loft {
        sketches: Vec<EntityId>,
    },
    /// A thin solid made by thickening a sketch profile.
    Thicken {
        sketch: EntityId,
        thickness: f64,
    },
    /// A standalone screw thread (axis +Z from its origin).
    Thread,
    /// A linear/circular pattern copy or a mirrored copy of another solid.
    Copy {
        source: EntityId,
        kind: pattern::CopyKind,
        /// Created by a pattern with `exclude_original:true`: the source is
        /// kept for replay but hidden like a consumed boolean operand.
        hide_source: bool,
    },
    /// An imported or client-supplied triangle mesh. The geometry lives in
    /// `Entity::mesh`; this variant only marks it as a standalone solid.
    Mesh,
    /// One solid of a placed part. The instance owns its placement and moves
    /// every member together; the mesh is the part's local geometry so
    /// fillets and booleans still work on it.
    PartMember { instance: u64, part: String },
}

impl Shape {
    /// Stable lowercase name for reports and diffs.
    pub fn kind(&self) -> &'static str {
        match self {
            Self::Box { .. } => "box",
            Self::Sphere { .. } => "sphere",
            Self::Cylinder { .. } => "cylinder",
            Self::Boolean { .. } => "boolean",
            Self::Sketch { .. } => "sketch",
            Self::Extrude { .. } => "extrude",
            Self::Revolve { .. } => "revolve",
            Self::Sweep { .. } => "sweep",
            Self::Loft { .. } => "loft",
            Self::Thicken { .. } => "thicken",
            Self::Thread => "thread",
            Self::Copy { kind, .. } => kind.label(),
            Self::Mesh => "mesh",
            Self::PartMember { .. } => "part",
        }
    }
}

impl Entity {
    /// Column-major model matrix `T * Rz * Ry * Rx * S`.
    pub fn transform(&self) -> Mat4 {
        mat4::compose(self.translation, self.rotation_deg, self.scale)
    }

    pub fn snapshot(&self) -> EntitySnapshot {
        self.snapshot_with_hidden(false)
    }

    /// Snapshot with the derived `hidden` display flag set by the caller
    /// (which can see the sibling entities that consume this one).
    pub fn snapshot_with_hidden(&self, hidden: bool) -> EntitySnapshot {
        self.snapshot_projected(hidden, true)
    }

    /// Snapshot with the derived hidden flag and optional mesh projection.
    /// When `include_meshes` is false the entity-local mesh is summarized as
    /// `mesh_stats` instead of cloned into the snapshot.
    pub fn snapshot_projected(&self, hidden: bool, include_meshes: bool) -> EntitySnapshot {
        let transform = self.transform();
        let (mesh, mesh_stats) = if include_meshes {
            (Some(self.mesh.clone()), None)
        } else {
            (None, Some(mesh_stats(&self.mesh)))
        };
        EntitySnapshot {
            id: self.id,
            name: self.name.clone(),
            translation: self.translation,
            rotation_deg: self.rotation_deg,
            scale: self.scale,
            transform,
            world_bbox: world_bbox(&self.mesh, &transform),
            color: self.color,
            mesh,
            mesh_stats,
            instance: match &self.shape {
                Shape::PartMember { instance, .. } => Some(*instance),
                _ => None,
            },
            part: match &self.shape {
                Shape::PartMember { part, .. } => Some(part.clone()),
                _ => None,
            },
            hidden,
            sketch: match &self.shape {
                Shape::Sketch {
                    elements,
                    constraints,
                    solved,
                    residual,
                    dof,
                    over_constrained,
                    diagnostics,
                    ..
                } => Some(wright_protocol::SketchSnapshot {
                    elements: elements.clone(),
                    constraints: constraints.clone(),
                    solved: *solved,
                    residual: *residual,
                    dof: *dof,
                    over_constrained: *over_constrained,
                    diagnostics: diagnostics.clone(),
                    plane: Some(plane::frame_from_transform(&transform)),
                }),
                _ => None,
            },
        }
    }
}

/// Cheap summary of an entity-local mesh for the projected scene response.
fn mesh_stats(mesh: &Mesh) -> MeshStats {
    let local_bbox = if mesh.positions.is_empty() {
        None
    } else {
        let mut lo = [f32::MAX; 3];
        let mut hi = [f32::MIN; 3];
        for p in &mesh.positions {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
        Some(Bbox {
            min: [lo[0] as f64, lo[1] as f64, lo[2] as f64],
            max: [hi[0] as f64, hi[1] as f64, hi[2] as f64],
        })
    };
    MeshStats {
        verts: mesh.positions.len(),
        tris: mesh.indices.len() / 3,
        local_bbox,
    }
}

/// Axis-aligned bounds of a local mesh placed by `transform`, in world space.
/// This is what a client should trust for size and placement: `mesh`
/// positions are entity-local, so a rotation does not change them.
pub(crate) fn world_bbox(mesh: &Mesh, transform: &Mat4) -> Bbox {
    if mesh.positions.is_empty() {
        return Bbox { min: [0.0; 3], max: [0.0; 3] };
    }
    let mut lo = [f64::MAX; 3];
    let mut hi = [f64::MIN; 3];
    for p in &mesh.positions {
        let w = mat4::transform_point(transform, *p);
        for i in 0..3 {
            lo[i] = lo[i].min(w[i] as f64);
            hi[i] = hi[i].max(w[i] as f64);
        }
    }
    Bbox { min: lo, max: hi }
}

/// A compact per-entity fingerprint used to compute incremental scene deltas.
#[derive(Debug, Clone)]
pub(crate) struct SceneEntry {
    pub(crate) signature: String,
    pub(crate) hidden: bool,
}

/// How many recent scene revisions keep their fingerprints for `since`
/// deltas. Older baselines get a full snapshot instead.
pub(crate) const SCENE_HISTORY_LIMIT: usize = 32;

/// Fingerprint everything an `EntitySnapshot` can expose, including the
/// derived `hidden` flag and part/sketch metadata that the plain geometry
/// signature leaves out. Two equal fingerprints produce identical snapshots
/// in both mesh projections.
pub(crate) fn scene_entity_signature(entity: &Entity, hidden: bool) -> String {
    let base = crate::validate::entity_signature(entity);
    let mut h = crate::hash::Fnv::new();
    h.str("wright/scene-entity/1");
    h.str(&base);
    h.u64(u64::from(hidden));
    match &entity.shape {
        Shape::Sketch { over_constrained, diagnostics, .. } => {
            h.u64(u64::from(*over_constrained));
            h.u64(diagnostics.len() as u64);
            for diagnostic in diagnostics {
                h.str(diagnostic);
            }
        },
        Shape::PartMember { instance, part } => {
            h.u64(*instance);
            h.str(part);
        },
        _ => {},
    }
    h.finish()
}

#[derive(Debug, Clone)]
pub struct Document {
    pub id: DocId,
    pub name: String,
    /// All durable, undoable state. A checkpoint is one clone; a rollback is
    /// one assignment.
    pub(crate) state: DocState,
    /// True while `replay` is running the program. Dependent rebuilds take
    /// the cheap path then, because the program's own later commands (e.g.
    /// a fillet on an extrude) will redo the work in order.
    pub(crate) replaying: bool,
    /// Program step currently being executed, when known. Replay sets it so a
    /// geometry result can be memoized per feature; live commands use the
    /// index of the command they are about to append.
    pub(crate) step: Option<usize>,
    /// Per-feature geometry memo, keyed by content. Derived state: not saved,
    /// not part of undo snapshots, safe to clear at any time.
    pub(crate) cache: rebuild::GeometryCache,
    pub(crate) undo_stack: Vec<DocState>,
    pub(crate) redo_stack: Vec<DocState>,
    /// Runtime scene revision for `get_scene{since}` deltas. Incremented
    /// after every successful mutating command; not saved and not part of
    /// undo snapshots (a document reopened from disk starts at 0).
    pub(crate) scene_revision: u64,
    /// Entity fingerprints remembered for recent scene revisions and
    /// `include_hidden` projections, so a client can ask for changes since the
    /// scene it last saw. Derived runtime state, bounded to
    /// [`SCENE_HISTORY_LIMIT`] entries.
    pub(crate) scene_history: BTreeMap<(u64, bool), BTreeMap<EntityId, SceneEntry>>,
}

impl Document {
    pub(crate) fn new(id: DocId, name: impl Into<String>) -> Self {
        Self {
            id,
            name: name.into(),
            state: DocState::fresh(),
            replaying: false,
            step: None,
            cache: rebuild::GeometryCache::default(),
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            scene_revision: 0,
            scene_history: BTreeMap::new(),
        }
    }

    /// Current runtime scene revision.
    pub(crate) fn scene_revision(&self) -> u64 {
        self.scene_revision
    }

    /// Advance the scene revision after a successful mutating command.
    pub(crate) fn bump_scene_revision(&mut self) {
        self.scene_revision = self.scene_revision.saturating_add(1);
    }

    /// Fingerprint every entity (including hidden ones, tagged with their
    /// display state) at the current state.
    pub(crate) fn scene_fingerprints(
        &self,
        hidden: &BTreeSet<EntityId>,
    ) -> BTreeMap<EntityId, SceneEntry> {
        self.state
            .entities
            .values()
            .map(|entity| {
                let is_hidden = hidden.contains(&entity.id);
                (
                    entity.id,
                    SceneEntry {
                        signature: scene_entity_signature(entity, is_hidden),
                        hidden: is_hidden,
                    },
                )
            })
            .collect()
    }

    /// Remember the fingerprints for revision `revision` and the requested
    /// hidden projection, evicting the oldest baselines beyond the history
    /// window.
    pub(crate) fn remember_scene(
        &mut self,
        revision: u64,
        include_hidden: bool,
        entries: BTreeMap<EntityId, SceneEntry>,
    ) {
        self.scene_history.insert((revision, include_hidden), entries);
        while self.scene_history.len() > SCENE_HISTORY_LIMIT {
            let Some(oldest) = self.scene_history.keys().next().copied() else { break };
            self.scene_history.remove(&oldest);
        }
    }

    /// Display length unit for reports, overlays and drawing text.
    pub(crate) fn units(&self) -> LengthUnit {
        self.state.units
    }

    /// Reset to an empty program and scene, keeping the document id and
    /// name. Undo history is preserved: `clear_document` checkpoints first,
    /// so `undo` restores the scene it replaced.
    pub(crate) fn clear(&mut self) {
        self.state = DocState::fresh();
        self.replaying = false;
        self.step = None;
        self.cache = rebuild::GeometryCache::default();
    }

    pub(crate) fn next_entity(&mut self) -> EntityId {
        let id = self.state.next_entity;
        self.state.next_entity += 1;
        id
    }

    pub(crate) fn next_instance(&mut self) -> u64 {
        let id = self.state.next_instance;
        self.state.next_instance += 1;
        id
    }

    // Accessors for the sibling assembly/drawing modules. They keep document
    // state private to the engine while still allowing focused modules to
    // work on it.
    pub(crate) fn entities(&self) -> &BTreeMap<EntityId, Entity> {
        &self.state.entities
    }

    pub(crate) fn entities_mut(&mut self) -> &mut BTreeMap<EntityId, Entity> {
        &mut self.state.entities
    }

    /// Derived display/selection state: entities consumed as operands of an
    /// existing Boolean (including `fuse_mesh`), plus construction sketches
    /// whose built solids are all consumed. Nothing is stored or saved; the
    /// sources stay in the scene and replay normally.
    pub(crate) fn hidden_entities(&self) -> BTreeSet<EntityId> {
        let entities = &self.state.entities;
        let mut hidden = BTreeSet::new();
        for entity in entities.values() {
            match &entity.shape {
                Shape::Boolean { entities: operands, .. } => {
                    for id in operands {
                        if *id != entity.id && entities.contains_key(id) {
                            hidden.insert(*id);
                        }
                    }
                },
                Shape::Copy { source, hide_source: true, .. } if *source != entity.id => {
                    if entities.contains_key(source) {
                        hidden.insert(*source);
                    }
                },
                _ => {},
            }
        }
        // Hide a sketch only when it fed at least one solid and every such
        // solid is consumed. A sketch with a visible builder stays visible.
        let mut sketch_dependents: BTreeMap<EntityId, Vec<EntityId>> = BTreeMap::new();
        for (id, entity) in entities {
            match &entity.shape {
                Shape::Extrude { sketch, .. }
                | Shape::Thicken { sketch, .. }
                | Shape::Revolve { sketch, .. }
                | Shape::Sweep { sketch } => {
                    sketch_dependents.entry(*sketch).or_default().push(*id);
                },
                Shape::Loft { sketches } => {
                    for sketch in sketches {
                        sketch_dependents.entry(*sketch).or_default().push(*id);
                    }
                },
                _ => {},
            }
        }
        for (sketch, dependents) in sketch_dependents {
            let is_sketch = entities
                .get(&sketch)
                .is_some_and(|e| matches!(e.shape, Shape::Sketch { .. }));
            if is_sketch
                && !dependents.is_empty()
                && dependents.iter().all(|id| hidden.contains(id))
            {
                hidden.insert(sketch);
            }
        }
        hidden
    }

    pub(crate) fn parts(&self) -> &BTreeMap<String, assembly::Part> {
        &self.state.parts
    }

    pub(crate) fn parts_mut(&mut self) -> &mut BTreeMap<String, assembly::Part> {
        &mut self.state.parts
    }

    pub(crate) fn instances(&self) -> &BTreeMap<u64, assembly::Instance> {
        &self.state.instances
    }

    pub(crate) fn instances_mut(&mut self) -> &mut BTreeMap<u64, assembly::Instance> {
        &mut self.state.instances
    }

    pub(crate) fn instance(&self, id: u64) -> Result<&assembly::Instance> {
        self.state.instances.get(&id).ok_or_else(|| unknown_instance(id))
    }

    pub(crate) fn instance_mut(&mut self, id: u64) -> Result<&mut assembly::Instance> {
        self.state.instances.get_mut(&id).ok_or_else(|| unknown_instance(id))
    }

    pub(crate) fn mates(&self) -> &[crate::assembly_solve::MateConstraint] {
        &self.state.mates
    }

    pub(crate) fn mates_mut(
        &mut self,
    ) -> &mut Vec<crate::assembly_solve::MateConstraint> {
        &mut self.state.mates
    }

    pub(crate) fn materials(&self) -> &BTreeMap<EntityId, MaterialSpec> {
        &self.state.materials
    }

    pub(crate) fn materials_mut(&mut self) -> &mut BTreeMap<EntityId, MaterialSpec> {
        &mut self.state.materials
    }

    /// Capture state before a mutation; clears the redo stack (standard
    /// linear-history semantics).
    pub(crate) fn checkpoint(&mut self) {
        self.undo_stack.push(self.state.clone());
        if self.undo_stack.len() > MAX_HISTORY {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
    }

    /// Discard the last checkpoint, restoring the state it captured. Used
    /// when a mutation fails midway so the document never becomes
    /// inconsistent.
    pub(crate) fn rollback(&mut self) {
        if let Some(snap) = self.undo_stack.pop() {
            self.state = snap;
        }
        self.redo_stack.clear();
    }

    pub(crate) fn entity_mut(&mut self, id: EntityId) -> Result<&mut Entity> {
        let doc = self.id;
        self.state.entities.get_mut(&id).ok_or(Error::UnknownEntity { doc, entity: id })
    }

    pub(crate) fn resolve(&self, s: &Scalar) -> Result<f64> {
        let value = match s {
            Scalar::Number(v) => *v,
            Scalar::Expression(e) => expr::eval(e, &self.state.params).map_err(Error::Invalid)?,
        };
        if !value.is_finite() {
            return Err(Error::Invalid(
                "resolved parameter value is not finite".into(),
            ));
        }
        if !(value as f32).is_finite() {
            return Err(Error::Invalid(format!(
                "value {value} is not representable as a finite 32-bit float"
            )));
        }
        Ok(value)
    }

    pub(crate) fn resolve3(&self, v: &SVec3) -> Result<Vec3> {
        Ok([self.resolve(&v[0])?, self.resolve(&v[1])?, self.resolve(&v[2])?])
    }

    pub(crate) fn param_info(name: &str, p: &Param) -> ParamInfo {
        ParamInfo {
            name: name.to_string(),
            value: p.value,
            description: p.description.clone(),
            min: p.min,
            max: p.max,
            step: p.step,
            unit: p.unit.clone(),
            derived: p.is_derived(),
            expression: p.expression.clone(),
        }
    }

    pub(crate) fn param_infos(&self) -> Vec<ParamInfo> {
        self.state
            .params
            .iter()
            .map(|(name, p)| Document::param_info(name, p))
            .collect()
    }

    fn saved_param(p: &Param) -> SavedParameter {
        SavedParameter {
            value: p.value,
            description: p.description.clone(),
            min: p.min,
            max: p.max,
            step: p.step,
            unit: p.unit.clone(),
            expression: p.expression.clone(),
        }
    }

    fn saved_params(params: &ParamMap) -> BTreeMap<String, SavedParameter> {
        params.iter().map(|(name, p)| (name.clone(), Self::saved_param(p))).collect()
    }

    fn param_from_saved(p: &SavedParameter) -> Param {
        Param {
            value: p.value,
            description: p.description.clone(),
            min: p.min,
            max: p.max,
            step: p.step,
            unit: p.unit.clone(),
            expression: p.expression.clone(),
        }
    }

    /// Re-evaluate every derived parameter in dependency order. A cycle is
    /// reported instead of silently converging on whichever value happened to
    /// be there first.
    pub(crate) fn recompute_derived(params: &mut ParamMap) -> Result<()> {
        let derived: Vec<String> = params
            .iter()
            .filter(|(_, p)| p.is_derived())
            .map(|(name, _)| name.clone())
            .collect();
        if derived.is_empty() {
            return Ok(());
        }
        let mut deps: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        for name in &derived {
            let expression = params[name]
                .expression
                .clone()
                .expect("derived parameters always carry an expression");
            let all = expr::dependencies(&expression).map_err(Error::Invalid)?;
            deps.insert(
                name.clone(),
                all.into_iter()
                    .filter(|dep| params.get(dep).is_some_and(Param::is_derived))
                    .collect(),
            );
        }
        let mut remaining = deps;
        let mut order = Vec::with_capacity(derived.len());
        while !remaining.is_empty() {
            let ready: Vec<String> = remaining
                .iter()
                .filter(|(_, deps)| deps.is_empty())
                .map(|(name, _)| name.clone())
                .collect();
            if ready.is_empty() {
                let cycle: Vec<String> = remaining.keys().cloned().collect();
                return Err(Error::Invalid(format!(
                    "derived parameters form a cycle: {} (hint: a derived value may only \
                     reference other parameters that do not eventually reference it)",
                    cycle.join(", ")
                )));
            }
            for name in ready {
                remaining.remove(&name);
                for deps in remaining.values_mut() {
                    deps.remove(&name);
                }
                order.push(name);
            }
        }
        for name in order {
            let expression = params[&name]
                .expression
                .clone()
                .expect("derived parameters always carry an expression");
            let mut env = params.clone();
            env.remove(&name);
            let value = expr::eval(&expression, &env).map_err(Error::Invalid)?;
            let p = params.get_mut(&name).expect("derived name exists");
            check_bounds(&name, value, p)?;
            p.value = value;
        }
        Ok(())
    }

    /// Resolve a configuration (or the base when `name` is `None`) without
    /// touching the document. Overrides are evaluated in name order against
    /// the base table, so an override expression may read base parameters and
    /// any override that sorts before it.
    pub(crate) fn resolve_config(&self, name: Option<&str>) -> Result<(ParamMap, BTreeSet<usize>)> {
        let mut params = self.state.base_params.clone();
        Self::recompute_derived(&mut params)?;
        let mut suppressed = self.state.base_suppressed.clone();
        let Some(name) = name else { return Ok((params, suppressed)) };
        let config = self.state.configs.get(name).ok_or_else(|| {
            let valid: Vec<&str> = self.state.configs.keys().map(String::as_str).collect();
            Error::Invalid(format!(
                "no configuration '{name}' (defined: {}; hint: set_config adds one)",
                if valid.is_empty() { "none".to_string() } else { valid.join(", ") }
            ))
        })?;
        for (param_name, scalar) in &config.overrides {
            let Some(p) = params.get(param_name) else {
                return Err(Error::Invalid(format!(
                    "configuration '{name}' overrides unknown parameter '{param_name}' (hint: \
                     parameters must exist on the base before a variant can override them)"
                )));
            };
            if p.is_derived() {
                return Err(Error::Invalid(format!(
                    "configuration '{name}' cannot override derived parameter '{param_name}' \
                     (hint: derived values are read-only; override the parameters they read)"
                )));
            }
            let value = match scalar {
                Scalar::Number(v) => *v,
                Scalar::Expression(expression) => {
                    let deps = expr::dependencies(expression).map_err(Error::Invalid)?;
                    if deps.contains(param_name) {
                        return Err(Error::Invalid(format!(
                            "configuration '{name}' override for '{param_name}' references \
                             itself (hint: an override may read base parameters and earlier \
                             overrides, not its own value)"
                        )));
                    }
                    expr::eval(expression, &params).map_err(Error::Invalid)?
                },
            };
            check_bounds(param_name, value, p)?;
            params.get_mut(param_name).expect("checked above").value = value;
        }
        Self::recompute_derived(&mut params)?;
        for step in &config.suppressed {
            if *step >= self.state.program.len() {
                return Err(Error::Invalid(format!(
                    "configuration '{name}' suppresses program step {step}, but the program has \
                     {} steps (0..{}; hint: get_program lists the current steps)",
                    self.state.program.len(),
                    self.state.program.len()
                )));
            }
        }
        suppressed = config.suppressed.clone();
        Ok((params, suppressed))
    }

    /// Install a configuration's effective parameters and suppression without
    /// replaying. `None` means the base configuration.
    pub(crate) fn install_config_state(&mut self, name: Option<&str>) -> Result<()> {
        let (params, suppressed) = self.resolve_config(name)?;
        self.state.params = params;
        self.state.suppressed = suppressed;
        self.state.active_config = name.map(str::to_string);
        Ok(())
    }

    /// Install a configuration and replay. `None` means the base.
    pub(crate) fn apply_config_state(&mut self, name: Option<&str>) -> Result<()> {
        self.install_config_state(name)?;
        self.replay()
    }

    pub(crate) fn datum_kind_name(kind: &wright_protocol::DatumKind) -> &'static str {
        match kind {
            wright_protocol::DatumKind::Plane { .. } => "plane",
            wright_protocol::DatumKind::Axis { .. } => "axis",
            wright_protocol::DatumKind::Point { .. } => "point",
        }
    }

    /// Resolve a named datum plane into a sketch/work frame.
    pub(crate) fn resolve_datum_frame(&self, name: &str) -> Result<plane::Frame> {
        let datum = self.state.datums.get(name).ok_or_else(|| {
            let valid: Vec<&str> = self.state.datums.keys().map(String::as_str).collect();
            Error::Invalid(format!(
                "no datum '{name}' (defined: {}; hint: set_datum defines planes, axes and points)",
                if valid.is_empty() { "none".to_string() } else { valid.join(", ") }
            ))
        })?;
        match &datum.kind {
            wright_protocol::DatumKind::Plane { origin, normal, x_axis } => {
                let origin = self.resolve3(origin)?;
                let normal = self.resolve3(normal)?;
                let x_axis = x_axis.as_ref().map(|v| self.resolve3(v)).transpose()?;
                plane::custom_frame(origin, normal, x_axis)
            },
            other => Err(Error::Invalid(format!(
                "datum '{name}' is a {}, not a plane (hint: a sketch or working plane needs a \
                 plane datum)",
                Self::datum_kind_name(other)
            ))),
        }
    }

    /// Resolve a named datum as a fixed point plus optional axis/normal.
    pub(crate) fn resolve_datum_reference(&self, name: &str) -> Result<(Vec3, Option<Vec3>)> {
        let datum = self.state.datums.get(name).ok_or_else(|| {
            let valid: Vec<&str> = self.state.datums.keys().map(String::as_str).collect();
            Error::Invalid(format!(
                "no datum '{name}' (defined: {}; hint: set_datum defines planes, axes and points)",
                if valid.is_empty() { "none".to_string() } else { valid.join(", ") }
            ))
        })?;
        match &datum.kind {
            wright_protocol::DatumKind::Point { position } => {
                Ok((self.resolve3(position)?, None))
            },
            wright_protocol::DatumKind::Axis { origin, direction } => {
                let origin = self.resolve3(origin)?;
                let direction = self.resolve3(direction)?;
                let len = (direction[0] * direction[0]
                    + direction[1] * direction[1]
                    + direction[2] * direction[2])
                    .sqrt();
                if !len.is_finite() || len < 1e-12 {
                    return Err(Error::Invalid(format!(
                        "datum '{name}' has a zero axis direction"
                    )));
                }
                Ok((origin, Some([direction[0] / len, direction[1] / len, direction[2] / len])))
            },
            wright_protocol::DatumKind::Plane { .. } => {
                let frame = self.resolve_datum_frame(name)?;
                Ok((frame.origin, Some(frame.normal)))
            },
        }
    }

    pub(crate) fn config_infos(&self) -> Result<Vec<ConfigInfo>> {
        self.state
            .configs
            .iter()
            .map(|(name, config)| {
                let (params, _) = self.resolve_config(Some(name))?;
                Ok(ConfigInfo {
                    name: name.clone(),
                    description: config.description.clone(),
                    overrides: config.overrides.clone(),
                    parameters: params
                        .iter()
                        .map(|(name, p)| (name.clone(), p.value))
                        .collect(),
                    suppressed: config.suppressed.iter().copied().collect(),
                    active: self.state.active_config.as_deref() == Some(name.as_str()),
                })
            })
            .collect()
    }

    pub(crate) fn datum_infos(&self) -> Result<Vec<DatumInfo>> {
        self.state
            .datums
            .iter()
            .map(|(name, datum)| {
                let mut info = DatumInfo {
                    name: name.clone(),
                    kind: Self::datum_kind_name(&datum.kind).to_string(),
                    origin: [0.0; 3],
                    normal: None,
                    x_axis: None,
                    direction: None,
                    description: datum.description.clone(),
                };
                match &datum.kind {
                    wright_protocol::DatumKind::Plane { .. } => {
                        let frame = self.resolve_datum_frame(name)?;
                        info.origin = frame.origin;
                        info.normal = Some(frame.normal);
                        info.x_axis = Some(frame.x_axis);
                    },
                    wright_protocol::DatumKind::Axis { origin, direction } => {
                        info.origin = self.resolve3(origin)?;
                        info.direction = Some(self.resolve3(direction)?);
                    },
                    wright_protocol::DatumKind::Point { position } => {
                        info.origin = self.resolve3(position)?;
                    },
                }
                Ok(info)
            })
            .collect()
    }

    /// Re-execute the program from an empty scene. Deterministic: ids,
    /// meshes and transforms come out identical when parameters didn't
    /// change.
    ///
    /// Every command runs, but geometry-producing steps are memoized by
    /// content: a step whose inputs (including upstream geometry keys) did not
    /// move reuses its previous mesh instead of calling the kernel. That is
    /// what makes a knob change incremental while keeping this full replay as
    /// the correctness oracle.
    ///
    /// A structural change (a pattern count expression, a patch, a
    /// suppression) can move where ids are allocated. The replay remembers
    /// which step allocated which id span and rewrites later numeric
    /// references through that mapping, so features keep pointing at the same
    /// logical entity instead of at whatever now happens to own the old id.
    pub(crate) fn replay(&mut self) -> Result<()> {
        self.replay_with_report().map(|_| ())
    }

    pub(crate) fn replay_with_report(&mut self) -> Result<ReplayReport> {
        let plan = ReplayPlan {
            program: self.state.program.clone(),
            origins: (0..self.state.program.len()).map(Some).collect(),
            suppressed: (0..self.state.program.len())
                .map(|step| self.state.suppressed.contains(&step))
                .collect(),
        };
        self.replay_plan(plan)
    }

    /// Replay `plan` against the current parameters, returning what happened
    /// to entity ids. `origins` pairs each new step with the previous program
    /// step it came from (`None` for an inserted step), which is how a
    /// reordered or patched program still maps its entities by feature.
    pub(crate) fn replay_plan(&mut self, plan: ReplayPlan) -> Result<ReplayReport> {
        let previous_entity_ranges = std::mem::take(&mut self.state.step_entity_ranges);
        let previous_instance_ranges = std::mem::take(&mut self.state.step_instance_ranges);
        // A cold replay (new document, open, part snapshot) starts with no
        // previous id allocation; the program's numeric references already
        // address the ids this replay will hand out, so nothing is remapped.
        let remap_enabled = !previous_entity_ranges.is_empty();
        let old_ids: std::collections::BTreeSet<EntityId> =
            self.state.entities.keys().copied().collect();
        let old_names: BTreeMap<EntityId, String> = self
            .state.entities
            .iter()
            .map(|(id, e)| (*id, e.name.clone()))
            .collect();

        self.state.entities.clear();
        self.state.parts.clear();
        self.state.instances.clear();
        self.state.mates.clear();
        self.state.materials.clear();
        self.state.cascade_deleted.clear();
        self.state.next_entity = 1;
        self.state.next_instance = 1;
        self.replaying = true;
        self.state.reference_bindings.clear();
        self.cache.begin();

        let mut program = Vec::with_capacity(plan.program.len());
        let mut entity_ranges = vec![(0, 0); plan.program.len()];
        let mut instance_ranges = vec![(0, 0); plan.program.len()];
        let mut old_to_new: BTreeMap<EntityId, EntityId> = BTreeMap::new();
        let mut new_to_old: BTreeMap<EntityId, EntityId> = BTreeMap::new();
        let mut old_to_new_instance: BTreeMap<u64, u64> = BTreeMap::new();
        let mut result = Ok(());

        let suppressed_steps = plan.suppressed.clone();
        for (step, ((mut command, origin), suppressed)) in plan
            .program
            .into_iter()
            .zip(plan.origins)
            .zip(suppressed_steps.iter().copied())
            .enumerate()
        {
            self.step = Some(step);
            let before_entity = self.state.next_entity;
            let before_instance = self.state.next_instance;
            if suppressed {
                // Keep the step's own references current so it is usable if
                // it is switched back on; unresolved ids are left alone (the
                // entity it would point at is suppressed too).
                let _ = remap_command(
                    &mut command,
                    &old_to_new,
                    &old_to_new_instance,
                    true,
                );
            } else {
                if let Err(e) = remap_command(
                    &mut command,
                    &old_to_new,
                    &old_to_new_instance,
                    !remap_enabled,
                ) {
                    result = Err(Error::Replay { step, source: e.to_string() });
                    break;
                }
                if let Err(e) = exec(self, &command) {
                    result = Err(Error::Replay { step, source: e.to_string() });
                    break;
                }
            }
            entity_ranges[step] = (before_entity, self.state.next_entity);
            instance_ranges[step] = (before_instance, self.state.next_instance);
            program.push(command);

            if let Some(origin) = origin {
                if let Some((old_lo, old_hi)) = previous_entity_ranges.get(origin).copied() {
                    let new = entity_ranges[step];
                    for (old, new) in (old_lo..old_hi).zip(new.0..new.1) {
                        old_to_new.insert(old, new);
                        new_to_old.insert(new, old);
                    }
                }
                if let Some((old_lo, old_hi)) = previous_instance_ranges.get(origin).copied() {
                    let new = instance_ranges[step];
                    for (old, new) in (old_lo..old_hi).zip(new.0..new.1) {
                        old_to_new_instance.insert(old, new);
                    }
                }
            }
        }

        self.step = None;
        self.replaying = false;
        self.state.program = program;
        self.state.suppressed = plan
            .suppressed
            .iter()
            .enumerate()
            .filter(|(_, suppressed)| **suppressed)
            .map(|(step, _)| step)
            .collect();
        self.state.step_entity_ranges = entity_ranges;
        self.state.step_instance_ranges = instance_ranges;
        result?;

        let mut report = ReplayReport::default();
        let mut surviving = 0usize;
        for old in old_ids {
            match old_to_new.get(&old).copied() {
                Some(new) if self.state.entities.contains_key(&new) => {
                    surviving += 1;
                    report.surviving_map.insert(old, new);
                    if new != old {
                        report.renumbered.push(IdChange {
                            from: old,
                            to: new,
                            name: self
                                .state.entities
                                .get(&new)
                                .map(|e| e.name.clone())
                                .or_else(|| old_names.get(&old).cloned())
                                .unwrap_or_default(),
                        });
                    }
                },
                _ => report.removed.push(old),
            }
        }
        report.surviving = surviving;
        report.created = self
            .state.entities
            .keys()
            .copied()
            .filter(|id| !new_to_old.contains_key(id))
            .collect();
        Ok(report)
    }

    /// Remember how the current step's selector resolved. Called by every
    /// selector-carrying command, live and replay alike; `validate` and
    /// `diff_scene` read it instead of re-resolving against a later state.
    pub(crate) fn record_reference(&mut self, report: &ReferenceReport) {
        if let Some(step) = self.step {
            self.state.reference_bindings.insert(step, report.clone());
        }
    }

    /// Memoize one geometry result by content key at the current program step.
    /// `build` only runs on a miss, so a cache hit skips the kernel entirely.
    pub(crate) fn cached_geometry<F>(&mut self, key: rebuild::GeomKey, build: F) -> Result<rebuild::CachedGeometry>
    where
        F: FnOnce(&mut Self) -> Result<rebuild::CachedGeometry>,
    {
        if let Some(cached) = self.cache.get(self.step, key) {
            return Ok(cached);
        }
        let geometry = build(self)?;
        Ok(self.cache.put(self.step, key, geometry))
    }

    /// Re-derive everything that a live sketch edit affects. During a
    /// replay the later program commands do this in order, so only the
    /// extrudes/revolves need refreshing; outside one, a full replay is the
    /// only way to also re-apply fillets/chamfers that come after the
    /// solid in the program.
    pub(crate) fn after_sketch_change(&mut self, doc: DocId, sketch: EntityId) -> Result<()> {
        if self.replaying {
            rebuild_dependents(self, doc, sketch)
        } else {
            self.replay()
        }
    }

    /// The durable state: name, parameter values and the program. Derived
    /// geometry is deliberately not included — opening replays the program.
    pub(crate) fn snapshot(&self, source: Option<SourceDoc>) -> DocumentSnapshot {
        let mut program = self.state.program.clone();
        // Normalize the doc id: the file is a standalone artifact, and a
        // constant id makes save -> open -> save a byte-identical round trip.
        for cmd in &mut program {
            cmd.set_doc(1);
        }
        let has_configs = !self.state.configs.is_empty();
        DocumentSnapshot {
            format: DOCUMENT_FORMAT.to_string(),
            version: DOCUMENT_VERSION,
            protocol: PROTOCOL_VERSION,
            name: self.name.clone(),
            units: self.state.units,
            parameters: Self::saved_params(&self.state.params),
            program,
            suppressed: self.state.suppressed.iter().copied().collect(),
            configs: self
                .state
                .configs
                .iter()
                .map(|(name, config)| {
                    (
                        name.clone(),
                        wright_protocol::SavedConfig {
                            description: config.description.clone(),
                            overrides: config.overrides.clone(),
                            suppressed: config.suppressed.clone(),
                        },
                    )
                })
                .collect(),
            active_config: self.state.active_config.clone(),
            base_parameters: has_configs.then(|| Self::saved_params(&self.state.base_params)),
            // Keep base suppression even without configurations: the base
            // row is where suppression lives when no variant is active, and
            // dropping it here makes a reopened document lose suppressed
            // steps on the next parameter edit.
            base_suppressed: self.state.base_suppressed.clone(),
            datums: self.state.datums.clone(),
            source: source.or_else(|| self.state.source.clone()),
        }
    }

    /// Rebuild a document from a saved snapshot and replay its program.
    /// `id` is the id the rebuilt document will live under; program commands
    /// are rebound to it. Used by `open_document` and by `diff_scene`'s
    /// read-only baseline path (which passes a throwaway id and never inserts
    /// the document into the engine).
    pub(crate) fn from_snapshot(snapshot: DocumentSnapshot, id: DocId, name: String) -> Result<Self> {
        let mut d = Document::new(id, name);
        let DocumentSnapshot {
            units,
            parameters,
            configs,
            active_config,
            base_parameters,
            base_suppressed,
            datums,
            suppressed,
            source,
            program,
            ..
        } = snapshot;
        d.state.units = units;
        d.state.params = parameters
            .iter()
            .map(|(k, p)| (k.clone(), Document::param_from_saved(p)))
            .collect();
        d.state.base_params = base_parameters
            .unwrap_or_else(|| parameters.clone())
            .iter()
            .map(|(k, p)| (k.clone(), Document::param_from_saved(p)))
            .collect();
        d.state.configs = configs
            .into_iter()
            .map(|(name, config)| {
                (
                    name,
                    Config {
                        description: config.description,
                        overrides: config.overrides,
                        suppressed: config.suppressed,
                    },
                )
            })
            .collect();
        if let Some(active) = &active_config {
            if !d.state.configs.contains_key(active) {
                return Err(Error::Document(format!(
                    "document '{}' was saved with active configuration '{active}', but no \
                     configuration by that name is stored",
                    d.name
                )));
            }
        }
        let no_configs = d.state.configs.is_empty();
        d.state.active_config = active_config;
        // Snapshots written before base_suppressed was always serialized
        // carry an empty base set alongside the effective suppressed set
        // when no configurations exist. Recover the base set from the
        // effective one so reopening those files does not lose suppression.
        d.state.base_suppressed =
            if no_configs && base_suppressed.is_empty() && !suppressed.is_empty() {
                suppressed.clone()
            } else {
                base_suppressed
            };
        d.state.datums = datums;
        d.state.source = source;
        d.state.program = program;
        d.state.suppressed = suppressed;
        for cmd in &mut d.state.program {
            cmd.set_doc(id);
        }
        Document::recompute_derived(&mut d.state.base_params)?;
        Document::recompute_derived(&mut d.state.params)?;
        d.replay()?;
        Ok(d)
    }
}

/// One replay's program plus how its steps relate to the previous program.
#[derive(Debug, Clone)]
pub(crate) struct ReplayPlan {
    program: Vec<Command>,
    /// Previous program step each new step came from (`None` = inserted).
    origins: Vec<Option<usize>>,
    suppressed: Vec<bool>,
}

/// What a replay did to entity ids, for reporting an edit.
#[derive(Debug, Clone, Default)]
pub(crate) struct ReplayReport {
    pub(crate) surviving: usize,
    /// Every old entity that still exists, mapped to its current id
    /// (including identity mappings).
    pub(crate) surviving_map: BTreeMap<EntityId, EntityId>,
    pub(crate) renumbered: Vec<IdChange>,
    pub(crate) removed: Vec<EntityId>,
    pub(crate) created: Vec<EntityId>,
}

/// Rewrite a command's entity and instance references through a mapping.
/// Missing ids are an error for a step that will run (the program would
/// silently address the wrong entity); `tolerate_missing` leaves them alone
/// for a suppressed step, which does not execute.
fn remap_command(
    command: &mut Command,
    entities: &BTreeMap<EntityId, EntityId>,
    instances: &BTreeMap<u64, u64>,
    tolerate_missing: bool,
) -> Result<()> {
    let e = |id: &mut EntityId| -> Result<()> {
        if let Some(new) = entities.get(id) {
            *id = *new;
            Ok(())
        } else if tolerate_missing {
            Ok(())
        } else {
            Err(Error::Invalid(format!(
                "references entity {} which the edit no longer creates (hint: keep the step \
                 that makes it, or remove/replace the steps that use it)",
                id
            )))
        }
    };
    let i = |id: &mut u64| -> Result<()> {
        if let Some(new) = instances.get(id) {
            *id = *new;
            Ok(())
        } else if tolerate_missing {
            Ok(())
        } else {
            Err(Error::Invalid(format!(
                "references instance {} which the edit no longer places (hint: keep the \
                 add_instance step, or remove the steps that use it)",
                id
            )))
        }
    };
    match command {
        Command::Transform { entity, .. }
        | Command::SetColor { entity, .. }
        | Command::SetMaterial { entity, .. }
        | Command::Delete { entity, .. }
        | Command::Fillet { entity, .. }
        | Command::Chamfer { entity, .. }
        | Command::Shell { entity, .. }
        | Command::Section { entity, .. }
        | Command::Project { entity, .. }
        | Command::RepairMesh { entity, .. } => e(entity)?,
        Command::Hole { entity, face, .. } => {
            e(entity)?;
            if let Some(selector) = face {
                e(&mut selector.entity)?;
            }
        },
        Command::Boolean { entities: ids, .. }
        | Command::FuseMesh { entities: ids, .. }
        | Command::LinearPattern { entities: ids, .. }
        | Command::CircularPattern { entities: ids, .. }
        | Command::Mirror { entities: ids, .. } => {
            for id in ids {
                e(id)?;}},
        Command::AddSketch { plane: Some(SketchPlane::Face { entity, .. }), .. }
        | Command::AddSketchCurves {
            plane: Some(SketchPlane::Face { entity, .. }),
            ..
        } => e(entity)?,
        Command::AddSketchLine { sketch, .. }
        | Command::AddSketchCircle { sketch, .. }
        | Command::AddSketchArc { sketch, .. }
        | Command::AddSketchSpline { sketch, .. }
        | Command::AddSketchEllipse { sketch, .. }
        | Command::AddSketchPoint { sketch, .. }
        | Command::AddSketchText { sketch, .. }
        | Command::SketchFillet { sketch, .. }
        | Command::SketchChamfer { sketch, .. }
        | Command::SketchPattern { sketch, .. }
        | Command::TrimSketch { sketch, .. }
        | Command::ExtendSketch { sketch, .. }
        | Command::OffsetSketch { sketch, .. }
        | Command::Constrain { sketch, .. }
        | Command::RemoveConstraint { sketch, .. }
        | Command::MoveSketchPoint { sketch, .. }
        | Command::DeleteSketchElement { sketch, .. }
        | Command::Extrude { sketch, .. }
        | Command::Revolve { sketch, .. }
        | Command::Sweep { sketch, .. }
        | Command::Thicken { sketch, .. } => e(sketch)?,
        Command::Emboss { entity, sketch, .. } => {
            e(entity)?;
            e(sketch)?;},
        Command::Loft { sketches, .. } | Command::SketchBoolean { sketches, .. } => {
            for sketch in sketches {
                e(sketch)?;
            }
        },
        Command::Split { entity, .. }
        | Command::OffsetSolid { entity, .. }
        | Command::Draft { entity, .. } => e(entity)?,
        Command::Rib { sketch, entity, .. } => {
            e(sketch)?;
            if let Some(entity) = entity {
                e(entity)?;
            }
        },
        Command::AddConnector { instance, .. }
        | Command::MoveInstance { instance, .. }
        | Command::SetInstanceAppearance { instance, .. }
        | Command::GroundInstance { instance, .. } => i(instance)?,
        Command::Explode { instances, .. } => {
            if let Some(ids) = instances {
                for id in ids {
                    i(id)?;
                }
            }
        },
        Command::Mate { a, b, .. } => {
            if a.datum.is_none() {
                i(&mut a.instance)?;
            }
            i(&mut b.instance)?;
        },
        Command::AddMate { a, b, .. } => {
            if a.datum.is_none() {
                i(&mut a.instance)?;
            }
            i(&mut b.instance)?;
        },
        // `AddPart` embeds another document with its own id space; never
        // rebind it. Nothing else carries references.
        _ => {},
    }
    Ok(())
}

/// Apply `ops` to a copy of the document's program, carrying each step's
/// origin (for id remapping) and suppression flag.
fn apply_program_ops(
    d: &Document,
    ops: &[ProgramOp],
) -> Result<Vec<(Command, Option<usize>, bool)>> {
    let mut entries: Vec<(Command, Option<usize>, bool)> = d
        .state.program
        .iter()
        .cloned()
        .enumerate()
        .map(|(step, command)| (command, Some(step), d.state.suppressed.contains(&step)))
        .collect();
    for op in ops {
        match op {
            ProgramOp::Insert { at, command } => {
                if *at > entries.len() {
                    return Err(Error::Invalid(format!(
                        "insert index {at} is past the end of the program (0..={}; hint: the \
                         program has {} steps)",
                        entries.len(),
                        entries.len()
                    )));
                }
                let mut command = command.clone();
                command.set_doc(d.id);
                if !command.is_modeling() {
                    return Err(Error::Invalid(format!(
                        "patch_program can only insert modeling commands, not `{}` (hint: \
                         session commands such as save_document never belong in the program)",
                        command.tag()
                    )));
                }
                entries.insert(*at, (command, None, false));
            },
            ProgramOp::Remove { at } => {
                if *at >= entries.len() {
                    return Err(Error::Invalid(format!(
                        "remove index {at} is outside the program (0..{}; hint: get_program \
                         lists the current steps)",
                        entries.len()
                    )));
                }
                entries.remove(*at);
            },
            ProgramOp::Replace { at, command } => {
                if *at >= entries.len() {
                    return Err(Error::Invalid(format!(
                        "replace index {at} is outside the program (0..{}; hint: get_program \
                         lists the current steps)",
                        entries.len()
                    )));
                }
                let mut command = command.clone();
                command.set_doc(d.id);
                if !command.is_modeling() {
                    return Err(Error::Invalid(format!(
                        "patch_program can only replace a step with a modeling command, not \
                         `{}`",
                        command.tag()
                    )));
                }
                let origin = entries[*at].1;
                let suppressed = entries[*at].2;
                entries[*at] = (command, origin, suppressed);
            },
            ProgramOp::Reorder { from, to } => {
                if *from >= entries.len() || *to >= entries.len() {
                    return Err(Error::Invalid(format!(
                        "reorder indexes are outside the program (from {from}, to {to}, 0..{}; \
                         hint: a step can only move to an existing index)",
                        entries.len()
                    )));
                }
                let entry = entries.remove(*from);
                entries.insert(*to, entry);
            },
        }
    }
    Ok(entries)
}

/// Give a selector that first ran during a patch replay the same stored
/// expectation a live command gets, so later knob turns report `moved`
/// instead of `unbound`. Expectations only affect reporting, so this needs no
/// second replay.
fn bind_missing_expectations(d: &mut Document) {
    let bindings = d.state.reference_bindings.clone();
    for (step, report) in bindings {
        if check_reference(d, step, &d.state.program[step]).is_none() {
            continue;
        }
        let Some(expect) = refs::expect_of(&report) else { continue };
        match d.state.program.get_mut(step) {
            Some(Command::Fillet { edges: Some(filter), .. })
            | Some(Command::Chamfer { edges: Some(filter), .. }) => {
                if filter.expect.is_none() {
                    filter.expect = Some(expect);}},
            Some(Command::AddSketch {
                plane: Some(SketchPlane::Face { expect: slot, .. }),
                ..
            })
            | Some(Command::AddSketchCurves {
                plane: Some(SketchPlane::Face { expect: slot, .. }),
                ..
            }) => {
                if slot.is_none() {
                    *slot = Some(expect);
                }
            },
            _ => {},
        }
    }
}

/// The `patch_program` body: apply ops, replay, and either report (dry run)
/// or commit. Commands inside the ops address pre-edit entity ids; the replay
/// rewrites references as ids move.
pub(crate) fn patch_program(d: &mut Document, ops: &[ProgramOp], dry_run: bool) -> Result<CommandResult> {
    let entries = apply_program_ops(d, ops)?;
    let plan = ReplayPlan {
        program: entries.iter().map(|(command, _, _)| command.clone()).collect(),
        origins: entries.iter().map(|(_, origin, _)| *origin).collect(),
        suppressed: entries.iter().map(|(_, _, suppressed)| *suppressed).collect(),
    };
    if dry_run {
        let mut scratch = d.clone();
        let report = scratch.replay_plan(plan)?;
        bind_missing_expectations(&mut scratch);
        let diff = diff_documents(d.id, &scratch, d, None, "before patch".into());
        return Ok(CommandResult::ProgramPatched {
            doc: d.id,
            dry_run: true,
            steps: scratch.state.program.len(),
            suppressed: d.state.suppressed.iter().copied().collect(),
            surviving: report.surviving,
            renumbered: report.renumbered,
            removed: report.removed,
            created: report.created,
            diff: Some(diff),
        });
    }

    // Suppression sets (base and every configuration) address program steps by
    // index, so a patch must shift them with the steps they name.
    let old_to_new: BTreeMap<usize, usize> = plan
        .origins
        .iter()
        .enumerate()
        .filter_map(|(new, origin)| origin.map(|old| (old, new)))
        .collect();
    let remap = |set: &BTreeSet<usize>| -> BTreeSet<usize> {
        set.iter().filter_map(|old| old_to_new.get(old).copied()).collect()
    };
    let base_suppressed = remap(&d.state.base_suppressed);
    let config_suppressed: BTreeMap<String, BTreeSet<usize>> = d
        .state
        .configs
        .iter()
        .map(|(name, config)| (name.clone(), remap(&config.suppressed)))
        .collect();
    d.checkpoint();
    match d.replay_plan(plan) {
        Ok(report) => {
            d.state.base_suppressed = base_suppressed;
            for (name, suppressed) in config_suppressed {
                if let Some(config) = d.state.configs.get_mut(&name) {
                    config.suppressed = suppressed;
                }
            }
            bind_missing_expectations(d);
            Ok(CommandResult::ProgramPatched {
                doc: d.id,
                dry_run: false,
                steps: d.state.program.len(),
                suppressed: d.state.suppressed.iter().copied().collect(),
                surviving: report.surviving,
                renumbered: report.renumbered,
                removed: report.removed,
                created: report.created,
                diff: None,
            })
        },
        Err(e) => {
            d.rollback();
            Err(e)
        },
    }
}

/// `refresh_part` body: install a new embedded part snapshot and replay with
/// the `replace_part` step positioned immediately after the part's first
/// instance (or `add_part` when nothing is placed yet), before every
/// member-local edit. That way `transform`, `fillet`, `set_color` and other
/// later steps re-apply to the refreshed member instead of being overwritten
/// by a refresh recorded at the end of the program. Existing `replace_part`
/// steps for the same part are replaced rather than stacked.
pub(crate) fn refresh_part_program(
    d: &mut Document,
    name: &str,
    snapshot: DocumentSnapshot,
) -> Result<CommandResult> {
    if !d.state.parts.contains_key(name) {
        return Err(assembly::unknown_part_error(d, name));
    }
    let old_part = d.state.parts.get(name).cloned().expect("checked above");
    let new_part = assembly::prepare_part_snapshot(name, snapshot.clone())?;
    let (source_map, source_renumbered) =
        assembly::part_source_mapping(&old_part, &new_part)?;

    let old_members: BTreeSet<EntityId> = d
        .state
        .instances
        .values()
        .filter(|inst| inst.part == name)
        .flat_map(|inst| inst.members.iter().map(|m| m.entity))
        .collect();

    let mut entries: Vec<(Command, Option<usize>, bool)> = d
        .state
        .program
        .iter()
        .cloned()
        .enumerate()
        .map(|(step, command)| {
            (command, Some(step), d.state.suppressed.contains(&step))
        })
        .collect();
    entries.retain(|(command, _, _)| {
        !matches!(command, Command::ReplacePart { name: part, .. } if part == name)
    });
    let insert_at = entries
        .iter()
        .position(|(command, _, _)| {
            matches!(command, Command::AddInstance { part, .. } if part == name)
        })
        .map(|index| index + 1)
        .or_else(|| {
            entries
                .iter()
                .position(|(command, _, _)| {
                    matches!(command, Command::AddPart { name: part, .. } if part == name)
                })
                .map(|index| index + 1)
        })
        .unwrap_or(entries.len());
    entries.insert(
        insert_at,
        (
            Command::ReplacePart {
                doc: d.id,
                name: name.to_string(),
                part: snapshot,
            },
            None,
            false,
        ),
    );

    let old_to_new: BTreeMap<usize, usize> = entries
        .iter()
        .enumerate()
        .filter_map(|(new, (_, origin, _))| origin.map(|old| (old, new)))
        .collect();
    let remap = |set: &BTreeSet<usize>| -> BTreeSet<usize> {
        set.iter()
            .filter_map(|old| old_to_new.get(old).copied())
            .collect()
    };
    let base_suppressed = remap(&d.state.base_suppressed);
    let config_suppressed: BTreeMap<String, BTreeSet<usize>> = d
        .state
        .configs
        .iter()
        .map(|(config, value)| (config.clone(), remap(&value.suppressed)))
        .collect();

    let plan = ReplayPlan {
        program: entries.iter().map(|(command, _, _)| command.clone()).collect(),
        origins: entries.iter().map(|(_, origin, _)| *origin).collect(),
        suppressed: entries.iter().map(|(_, _, suppressed)| *suppressed).collect(),
    };
    d.checkpoint();
    match d.replay_plan(plan) {
        Ok(_report) => {
            d.state.base_suppressed = base_suppressed;
            for (config_name, suppressed) in config_suppressed {
                if let Some(config) = d.state.configs.get_mut(&config_name) {
                    config.suppressed = suppressed;
                }
            }
            bind_missing_expectations(d);
            let instances: Vec<_> = d
                .state
                .instances
                .values()
                .filter(|inst| inst.part == name)
                .collect();
            let instance_count = instances.len();
            let new_members: BTreeSet<EntityId> = instances
                .iter()
                .flat_map(|inst| inst.members.iter().map(|m| m.entity))
                .collect();
            let added: Vec<EntityId> =
                new_members.difference(&old_members).copied().collect();
            let removed: Vec<EntityId> =
                old_members.difference(&new_members).copied().collect();
            Ok(CommandResult::PartRefreshed {
                doc: d.id,
                name: name.to_string(),
                instances: instance_count,
                members: new_members.len(),
                added,
                removed,
                renumbered: Vec::new(),
                source_renumbered,
                source_map,
            })
        },
        Err(e) => {
            d.rollback();
            Err(Error::Invalid(format!(
                "cannot refresh part '{name}': {e} (hint: a member used by a later step was \
                 removed or renamed by the source patch; keep that member, or update/remove \
                 the dependent step first)"
            )))
        },
    }
}

/// Read and check a `.wcad` file without opening it into the engine.
pub(crate) fn read_snapshot(path: &str) -> Result<DocumentSnapshot> {
    let text = std::fs::read_to_string(path).map_err(|e| {
        Error::Document(format!(
            "cannot read document '{path}': {e} \
             (hint: use an absolute path the server can read)"
        ))
    })?;
    let snap: DocumentSnapshot = serde_json::from_str(&text).map_err(|e| {
        Error::Document(format!(
            "cannot parse document '{path}': {e} \
             (hint: .wcad files are JSON written by save_document)"
        ))
    })?;
    if snap.format != DOCUMENT_FORMAT {
        return Err(Error::Document(format!(
            "'{path}' is not an wright document (format: '{}'; \
             hint: the file must start with {{\"format\": \"{DOCUMENT_FORMAT}\"}})",
            snap.format
        )));
    }
    if snap.version > DOCUMENT_VERSION {
        return Err(Error::Document(format!(
            "document '{path}' is version {} but this build reads up to \
             {DOCUMENT_VERSION} (hint: upgrade the server)",
            snap.version
        )));
    }
    Ok(snap)
}
