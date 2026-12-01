//! # wright-core
//!
//! The headless engine. Owns documents and entities, executes
//! [`Command`]s, and produces [`CommandResult`]s. Knows nothing about
//! transport (that's the server) or rendering (that's the viewer).
//!
//! ## The program *is* the function
//!
//! Every modeling command is recorded in the document's `program`, with
//! numeric arguments kept in raw form (`Scalar`), including expressions.
//! Executing the program from an empty document must always reproduce the
//! live state — an invariant maintained by treating (entities, program,
//! parameters, next_entity) as one atomically-snapshotted unit. When a
//! parameter changes, the program is replayed with the new values:
//! identical entity ids, regenerated geometry. Agents author this program;
//! the user only describes intent.

pub mod boolean;
pub mod assembly;
pub mod compare;
pub mod drawing;
pub mod drawing_sheet;
pub mod dxf;
pub mod edges;
pub mod expr;
pub mod fillet;
pub mod geo;
pub mod hole;
pub mod import2d;
pub mod loft;
pub mod mat4;
pub mod measure;
pub mod mesh_import;
pub mod pattern;
pub mod pick;
pub mod plane;
pub mod primitives;
pub mod print;
mod rebuild;
pub mod refs;
pub mod render;
pub mod repair;
pub mod section;
pub mod shell;
pub mod sketch;
pub mod solid;
pub mod solid_edit;
pub mod split;
pub mod step;
pub mod stl;
pub mod svg;
pub mod sweep;
pub mod threemf;
pub mod text;
pub mod thread;
pub mod validate;

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use wright_protocol::{
    Arrangement, Bbox, BooleanOp, Command, CommandResult, CurveMode, ConfigInfo, DatumInfo, DocId,
    DocInfo,
    DocumentSnapshot, DrawingFormat, EdgeFilter, EntityChange, EntityId, EntitySnapshot,
    EntitySummary, IdChange, Mat4, MaterialSpec, Mesh, MirrorPlane,
    OrientationCandidate, OrientationReport, ParamInfo, ParameterChange, ProgramOp,
    ReferenceChange, ReferenceCheck, ReferenceImage, ReferenceReport, Rgba, RevolveAxis,
    SavedParameter, Scalar, SceneDiffReport, SketchConstraint, SketchElement, SketchPlane,
    SketchValidation, SolidValidation, SourceDoc, SVec3, ValidationTotals, Vec3, WorkPlane,
    DOCUMENT_FORMAT, DOCUMENT_VERSION, PROTOCOL_VERSION, SERVER_NAME,
};

/// Default tessellation segments for curved primitives.
const DEFAULT_SEGMENTS: u32 = 32;
/// Undo history kept per document (full snapshots). Fine for v0; switch to
/// a command-log design when documents grow large.
const MAX_HISTORY: usize = 128;

#[derive(Debug, Clone)]
pub enum Error {
    UnknownDocument(DocId),
    UnknownEntity { doc: DocId, entity: EntityId },
    Invalid(String),
    /// File-format / document I/O problems. The message is self-contained.
    Document(String),
    NothingToUndo(DocId),
    NothingToRedo(DocId),
    Replay { step: usize, source: String },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnknownDocument(d) => write!(f, "unknown document {d} (hint: ids start at 1; run create_document first, or list_documents)"),
            Self::UnknownEntity { doc, entity } => write!(f, "document {doc} has no entity {entity} (hint: get_scene lists valid entity ids)"),
            Self::Invalid(msg) => write!(f, "invalid parameters: {msg}"),
            Self::Document(msg) => write!(f, "{msg}"),
            Self::NothingToUndo(d) => write!(f, "document {d}: nothing to undo"),
            Self::NothingToRedo(d) => write!(f, "document {d}: nothing to redo"),
            Self::Replay { step, source } => write!(f, "program replay failed at step {step}: {source} (hint: undo reverts the parameter change; check that every expression only references defined parameters)"),
        }
    }
}

impl std::error::Error for Error {}

pub type Result<T> = std::result::Result<T, Error>;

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

/// A named configuration: parameter overrides resolved against the base
/// parameters, plus the program steps this variant suppresses.
#[derive(Debug, Clone, Default)]
struct Config {
    description: Option<String>,
    overrides: BTreeMap<String, Scalar>,
    suppressed: BTreeSet<usize>,
}

/// Validate a knob's optional range metadata.
fn validate_param_meta(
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
fn check_bounds(name: &str, value: f64, p: &Param) -> Result<()> {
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
struct DocState {
    next_entity: EntityId,
    next_instance: u64,
    entities: BTreeMap<EntityId, Entity>,
    /// Embedded part definitions, keyed by part name. Rebuilt by replaying
    /// `AddPart` program steps; derived from the program, never saved
    /// separately.
    parts: BTreeMap<String, assembly::Part>,
    /// Placed parts and their connectors. Also derived from the program.
    instances: BTreeMap<u64, assembly::Instance>,
    /// Raw modeling commands in execution order — the parametric function.
    program: Vec<Command>,
    /// Program steps that replay skips, by index. Suppression is durable
    /// document state (saved with the program), not a program command, so it
    /// can be toggled for an A/B variant without rewriting the steps.
    suppressed: std::collections::BTreeSet<usize>,
    params: ParamMap,
    /// The authored parameter table that configurations override. `params`
    /// is always the effective table (base or base + active config).
    base_params: ParamMap,
    /// Suppression applied when no configuration is active.
    base_suppressed: std::collections::BTreeSet<usize>,
    /// Named design-table rows.
    configs: BTreeMap<String, Config>,
    /// The configuration currently applied, if any.
    active_config: Option<String>,
    /// Named world-space datums (planes, axes, points).
    datums: BTreeMap<String, wright_protocol::Datum>,
    /// Print materials by entity id, rebuilt by replaying `set_material`
    /// steps. Derived from the program, never saved separately.
    materials: BTreeMap<EntityId, MaterialSpec>,
    /// Provenance only: the script that produced this program, if any.
    /// Saved back out with the document; never executed on open.
    source: Option<SourceDoc>,
    /// Id span (next_entity before, after) of each program step in the last
    /// replay. Used to remap numeric references when an edit changes how many
    /// entities a step allocates. Derived, but stored with the state it
    /// describes so undo keeps the mapping honest.
    step_entity_ranges: Vec<(EntityId, EntityId)>,
    step_instance_ranges: Vec<(u64, u64)>,
    /// Resolution result of each selector-carrying step, captured when that
    /// step ran. Derived from the program + geometry, but kept in undo
    /// snapshots so `validate` can report references without a replay.
    reference_bindings: BTreeMap<usize, ReferenceReport>,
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
        let transform = self.transform();
        EntitySnapshot {
            id: self.id,
            name: self.name.clone(),
            translation: self.translation,
            rotation_deg: self.rotation_deg,
            scale: self.scale,
            transform,
            world_bbox: world_bbox(&self.mesh, &transform),
            color: self.color,
            mesh: self.mesh.clone(),
            instance: match &self.shape {
                Shape::PartMember { instance, .. } => Some(*instance),
                _ => None,
            },
            part: match &self.shape {
                Shape::PartMember { part, .. } => Some(part.clone()),
                _ => None,
            },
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

/// Axis-aligned bounds of a local mesh placed by `transform`, in world space.
/// This is what a client should trust for size and placement: `mesh`
/// positions are entity-local, so a rotation does not change them.
fn world_bbox(mesh: &Mesh, transform: &Mat4) -> Bbox {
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

#[derive(Debug, Clone)]
pub struct Document {
    pub id: DocId,
    pub name: String,
    /// All durable, undoable state. A checkpoint is one clone; a rollback is
    /// one assignment.
    state: DocState,
    /// True while `replay` is running the program. Dependent rebuilds take
    /// the cheap path then, because the program's own later commands (e.g.
    /// a fillet on an extrude) will redo the work in order.
    replaying: bool,
    /// Program step currently being executed, when known. Replay sets it so a
    /// geometry result can be memoized per feature; live commands use the
    /// index of the command they are about to append.
    step: Option<usize>,
    /// Per-feature geometry memo, keyed by content. Derived state: not saved,
    /// not part of undo snapshots, safe to clear at any time.
    cache: rebuild::GeometryCache,
    undo_stack: Vec<DocState>,
    redo_stack: Vec<DocState>,
}

impl Document {
    fn new(id: DocId, name: impl Into<String>) -> Self {
        Self {
            id,
            name: name.into(),
            state: DocState::fresh(),
            replaying: false,
            step: None,
            cache: rebuild::GeometryCache::default(),
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
        }
    }

    /// Reset to an empty program and scene, keeping the document id and
    /// name. Undo history is preserved: `clear_document` checkpoints first,
    /// so `undo` restores the scene it replaced.
    fn clear(&mut self) {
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

    pub(crate) fn materials(&self) -> &BTreeMap<EntityId, MaterialSpec> {
        &self.state.materials
    }

    pub(crate) fn materials_mut(&mut self) -> &mut BTreeMap<EntityId, MaterialSpec> {
        &mut self.state.materials
    }

    /// Capture state before a mutation; clears the redo stack (standard
    /// linear-history semantics).
    fn checkpoint(&mut self) {
        self.undo_stack.push(self.state.clone());
        if self.undo_stack.len() > MAX_HISTORY {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
    }

    /// Discard the last checkpoint, restoring the state it captured. Used
    /// when a mutation fails midway so the document never becomes
    /// inconsistent.
    fn rollback(&mut self) {
        if let Some(snap) = self.undo_stack.pop() {
            self.state = snap;
        }
        self.redo_stack.clear();
    }

    fn entity_mut(&mut self, id: EntityId) -> Result<&mut Entity> {
        let doc = self.id;
        self.state.entities.get_mut(&id).ok_or(Error::UnknownEntity { doc, entity: id })
    }

    pub(crate) fn resolve(&self, s: &Scalar) -> Result<f64> {
        match s {
            Scalar::Number(v) => Ok(*v),
            Scalar::Expression(e) => expr::eval(e, &self.state.params).map_err(Error::Invalid),
        }
    }

    pub(crate) fn resolve3(&self, v: &SVec3) -> Result<Vec3> {
        Ok([self.resolve(&v[0])?, self.resolve(&v[1])?, self.resolve(&v[2])?])
    }

    fn param_info(name: &str, p: &Param) -> ParamInfo {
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

    fn param_infos(&self) -> Vec<ParamInfo> {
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
    fn recompute_derived(params: &mut ParamMap) -> Result<()> {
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
    fn resolve_config(&self, name: Option<&str>) -> Result<(ParamMap, BTreeSet<usize>)> {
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
    fn install_config_state(&mut self, name: Option<&str>) -> Result<()> {
        let (params, suppressed) = self.resolve_config(name)?;
        self.state.params = params;
        self.state.suppressed = suppressed;
        self.state.active_config = name.map(str::to_string);
        Ok(())
    }

    /// Install a configuration and replay. `None` means the base.
    fn apply_config_state(&mut self, name: Option<&str>) -> Result<()> {
        self.install_config_state(name)?;
        self.replay()
    }

    fn datum_kind_name(kind: &wright_protocol::DatumKind) -> &'static str {
        match kind {
            wright_protocol::DatumKind::Plane { .. } => "plane",
            wright_protocol::DatumKind::Axis { .. } => "axis",
            wright_protocol::DatumKind::Point { .. } => "point",
        }
    }

    /// Resolve a named datum plane into a sketch/work frame.
    fn resolve_datum_frame(&self, name: &str) -> Result<plane::Frame> {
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

    fn config_infos(&self) -> Result<Vec<ConfigInfo>> {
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

    fn datum_infos(&self) -> Result<Vec<DatumInfo>> {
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
    fn replay(&mut self) -> Result<()> {
        self.replay_with_report().map(|_| ())
    }

    fn replay_with_report(&mut self) -> Result<ReplayReport> {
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
    fn replay_plan(&mut self, plan: ReplayPlan) -> Result<ReplayReport> {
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
        self.state.materials.clear();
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
    fn cached_geometry<F>(&mut self, key: rebuild::GeomKey, build: F) -> Result<rebuild::CachedGeometry>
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
    fn after_sketch_change(&mut self, doc: DocId, sketch: EntityId) -> Result<()> {
        if self.replaying {
            rebuild_dependents(self, doc, sketch)
        } else {
            self.replay()
        }
    }

    /// The durable state: name, parameter values and the program. Derived
    /// geometry is deliberately not included — opening replays the program.
    fn snapshot(&self, source: Option<SourceDoc>) -> DocumentSnapshot {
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
            base_suppressed: if has_configs {
                self.state.base_suppressed.clone()
            } else {
                BTreeSet::new()
            },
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
        d.state.active_config = active_config;
        d.state.base_suppressed = base_suppressed;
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
struct ReplayPlan {
    program: Vec<Command>,
    /// Previous program step each new step came from (`None` = inserted).
    origins: Vec<Option<usize>>,
    suppressed: Vec<bool>,
}

/// What a replay did to entity ids, for reporting an edit.
#[derive(Debug, Clone, Default)]
struct ReplayReport {
    surviving: usize,
    /// Every old entity that still exists, mapped to its current id
    /// (including identity mappings).
    surviving_map: BTreeMap<EntityId, EntityId>,
    renumbered: Vec<IdChange>,
    removed: Vec<EntityId>,
    created: Vec<EntityId>,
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
        | Command::Hole { entity, .. }
        | Command::Section { entity, .. }
        | Command::Project { entity, .. }
        | Command::RepairMesh { entity, .. } => e(entity)?,
        Command::Boolean { entities: ids, .. }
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
        | Command::MoveInstance { instance, .. } => i(instance)?,
        Command::Mate { a, b, .. } => {
            i(&mut a.instance)?;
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
fn patch_program(d: &mut Document, ops: &[ProgramOp], dry_run: bool) -> Result<CommandResult> {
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

/// Read and check a `.wcad` file without opening it into the engine.
fn read_snapshot(path: &str) -> Result<DocumentSnapshot> {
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

/// The engine. Deterministic: identical command sequences produce
/// identical ids, meshes and results — safe to replay in tests.
#[derive(Debug, Default, Clone)]
pub struct Engine {
    docs: BTreeMap<DocId, Document>,
    next_doc: DocId,
    /// Reference-image scales bound with `set_calibration`. Session state:
    /// not part of a document program, not saved in `.wcad`, and dropped
    /// when the document closes.
    calibrations: BTreeMap<DocId, compare::Calibration>,
}

impl Engine {
    pub fn new() -> Self {
        Self { docs: BTreeMap::new(), next_doc: 1, calibrations: BTreeMap::new() }
    }

    fn doc(&self, id: DocId) -> Result<&Document> {
        self.docs.get(&id).ok_or(Error::UnknownDocument(id))
    }

    /// Test-only view of a document, for module tests that build drawing
    /// topology directly instead of going through the bus.
    #[cfg(test)]
    pub(crate) fn doc_for_test(&self, id: DocId) -> &Document {
        self.docs.get(&id).expect("test document exists")
    }

    fn doc_mut(&mut self, id: DocId) -> Result<&mut Document> {
        self.docs.get_mut(&id).ok_or(Error::UnknownDocument(id))
    }

    /// Borrow the document, or a scratch copy with `config` applied so an
    /// export can write one variant without disturbing the active one.
    fn doc_for_export(
        &self,
        doc: DocId,
        config: &Option<String>,
    ) -> Result<std::borrow::Cow<'_, Document>> {
        match config {
            None => Ok(std::borrow::Cow::Borrowed(self.doc(doc)?)),
            Some(name) => {
                let mut scratch = self.doc(doc)?.clone();
                scratch.apply_config_state(Some(name))?;
                Ok(std::borrow::Cow::Owned(scratch))
            },
        }
    }

    /// Execute one command and produce its result.
    pub fn execute(&mut self, command: Command) -> Result<CommandResult> {
        match &command {
            Command::Initialize => Ok(CommandResult::Initialized {
                protocol_version: PROTOCOL_VERSION,
                server: SERVER_NAME.to_string(),
            }),

            Command::ListDocuments => Ok(CommandResult::Documents {
                docs: self
                    .docs
                    .values()
                    .map(|d| DocInfo {
                        doc: d.id,
                        name: d.name.clone(),
                        entity_count: d.state.entities.len(),
                    })
                    .collect(),
            }),

            Command::ListMaterials => Ok(CommandResult::Materials {
                materials: print::material_presets(),
                currency: print::CURRENCY.to_string(),
            }),

            Command::CreateDocument { name, doc: wanted } => {
                let doc = match wanted {
                    Some(id) => {
                        if *id == 0 {
                            return Err(Error::Invalid(
                                "document ids start at 1 (hint: omit `doc` to allocate the next id)".into(),
                            ));
                        }
                        if self.docs.contains_key(id) {
                            return Err(Error::Invalid(format!(
                                "document {id} already exists (hint: list_documents shows allocated ids, or omit `doc` to allocate the next one)"
                            )));
                        }
                        // Keep automatic allocation clear of explicit ids.
                        self.next_doc = self.next_doc.max(*id + 1);
                        *id
                    },
                    None => {
                        let id = self.next_doc;
                        self.next_doc += 1;
                        id
                    },
                };
                self.docs.insert(doc, Document::new(doc, name.clone()));
                Ok(CommandResult::DocumentCreated { doc })
            },

            Command::CloseDocument { doc } => {
                self.docs.remove(doc).ok_or(Error::UnknownDocument(*doc))?;
                self.calibrations.remove(doc);
                Ok(CommandResult::Closed { doc: *doc })
            },

            Command::ClearDocument { doc } => {
                {
                    let d = self.doc_mut(*doc)?;
                    d.checkpoint();
                    d.clear();
                }
                self.calibrations.remove(doc);
                Ok(CommandResult::Cleared { doc: *doc })
            },

            // --- mesh import: parse now, record the baked triangles -----
            Command::ImportMesh {
                doc,
                path,
                name,
                scale,
                format,
                smooth_angle_deg,
                color,
            } => {
                // Fail on a bad document before touching the filesystem.
                self.doc(*doc)?;
                let scale = scale.unwrap_or(1.0);
                let imported = mesh_import::import_file(path, *format, scale)?;
                let entity_name = name
                    .clone()
                    .filter(|n| !n.trim().is_empty())
                    .unwrap_or(imported.name);
                let add = Command::AddMesh {
                    doc: *doc,
                    name: entity_name.clone(),
                    positions: imported.positions,
                    indices: imported.indices,
                    smooth_angle_deg: *smooth_angle_deg,
                    color: *color,
                };
                match self.execute(add)? {
                    CommandResult::EntityCreated { entity, .. } => {
                        let resolved = std::fs::canonicalize(path)
                            .map(|p| p.to_string_lossy().into_owned())
                            .unwrap_or_else(|_| path.clone());
                        Ok(CommandResult::MeshImported {
                            doc: *doc,
                            entity,
                            name: entity_name,
                            format: imported.format,
                            path: resolved,
                            bytes: imported.bytes,
                            vertices: imported.vertices,
                            triangles: imported.triangles,
                            dropped: imported.dropped,
                        })
                    },
                    other => Err(Error::Document(format!(
                        "mesh import produced an unexpected result: {other:?}"
                    ))),
                }
            },

            // --- 2D import: parse now, record the baked sketch -------------
            Command::ImportDxf { doc, path, name, plane, scale, auto_constraints } => {
                self.doc(*doc)?;
                let imported = import2d::import_dxf(path, scale.unwrap_or(1.0))?;
                finish_curve_import(
                    self,
                    *doc,
                    imported,
                    DrawingFormat::Dxf,
                    path,
                    name.clone(),
                    plane.clone(),
                    auto_constraints.unwrap_or(true),
                )
            },

            Command::ImportSvg { doc, path, name, plane, scale, auto_constraints } => {
                self.doc(*doc)?;
                let imported = import2d::import_svg(path, scale.unwrap_or(1.0))?;
                finish_curve_import(
                    self,
                    *doc,
                    imported,
                    DrawingFormat::Svg,
                    path,
                    name.clone(),
                    plane.clone(),
                    auto_constraints.unwrap_or(true),
                )
            },

            // --- parts: snapshot now, record the embedded definition --------
            Command::ImportPart { doc, name, path, from } => {
                self.doc(*doc)?;
                let snapshot = match (path, from) {
                    (Some(path), None) => read_snapshot(path)?,
                    (None, Some(source)) => {
                        let source_doc = self.doc(*source)?;
                        source_doc.snapshot(None)
                    }
                    (Some(_), Some(_)) => {
                        return Err(Error::Invalid(
                            "import_part takes either `path` or `from`, not both (hint: use \
                             `from` for an open document, `path` for a saved .wcad)"
                                .into(),
                        ))
                    }
                    (None, None) => {
                        return Err(Error::Invalid(
                            "import_part needs a source: `path` to a .wcad file or `from` an \
                             open document id"
                                .into(),
                        ))
                    }
                };
                let part_name = name
                    .clone()
                    .filter(|n| !n.trim().is_empty())
                    .unwrap_or_else(|| snapshot.name.clone());
                let bytes = serde_json::to_vec(&snapshot).map(|v| v.len()).unwrap_or(0);
                let add = Command::AddPart {
                    doc: *doc,
                    name: part_name.clone(),
                    part: snapshot,
                };
                let (solids, parameters, description) = match self.execute(add)? {
                    CommandResult::PartDefined { solids, parameters, .. } => {
                        let description = self
                            .doc(*doc)?
                            .parts()
                            .get(&part_name)
                            .map(|p| p.description.clone())
                            .unwrap_or_default();
                        (solids, parameters, description)
                    }
                    other => {
                        return Err(Error::Invalid(format!(
                            "part import produced an unexpected result: {other:?}"
                        )))
                    }
                };
                Ok(CommandResult::PartImported {
                    doc: *doc,
                    name: part_name,
                    description,
                    solids,
                    parameters,
                    bytes,
                })
            },

            // --- modeling: record into the program, then execute --------
            // The class lives on `Command`, so this group cannot drift from
            // `doc()` or from the program bookkeeping.
            _ if command.is_modeling() => {
                let doc = command.doc().expect("modeling commands always carry a doc");
                let d = self.doc_mut(doc)?;
                execute_modeling(d, &command)
            },

            // --- parameters: change value, replay the program -----------
            Command::SetParameter {
                doc,
                name,
                value,
                description,
                min,
                max,
                step,
                unit,
                derived,
            } => {
                let d = self.doc_mut(*doc)?;
                let existing = d.state.base_params.get(name).cloned();
                let active = d.state.active_config.clone();
                if active.is_some() && existing.is_none() {
                    return Err(Error::Invalid(format!(
                        "configuration '{}' cannot define a new parameter '{name}' (hint: return \
                         to the base configuration with apply_config, define the parameter, then \
                         override it in the variant)",
                        active.unwrap()
                    )));
                }
                if existing.as_ref().is_some_and(Param::is_derived) && !*derived {
                    return Err(Error::Invalid(format!(
                        "parameter '{name}' is derived and read-only (hint: pass derived:true with \
                         a new expression to change its definition, or set the parameters it \
                         reads)"
                    )));
                }
                if *derived && !matches!(value, Scalar::Expression(_)) {
                    return Err(Error::Invalid(format!(
                        "derived parameter '{name}' needs an expression (hint: \
                         set_parameter(derived:true, value:\"wall*2\")), not a plain number"
                    )));
                }
                if *derived {
                    if let Some(config) = d
                        .state
                        .configs
                        .iter()
                        .find(|(_, config)| config.overrides.contains_key(name))
                        .map(|(name, _)| name.clone())
                    {
                        return Err(Error::Invalid(format!(
                            "configuration '{config}' overrides '{name}' (hint: remove that \
                             override before making the parameter derived)"
                        )));
                    }
                }
                // A knob turn must not erase the label or the range: omitted
                // metadata keeps the existing values.
                let description = description
                    .clone()
                    .or_else(|| existing.as_ref().and_then(|p| p.description.clone()));
                let min = min.or(existing.as_ref().and_then(|p| p.min));
                let max = max.or(existing.as_ref().and_then(|p| p.max));
                let step = step.or(existing.as_ref().and_then(|p| p.step));
                let unit = unit.clone().or_else(|| existing.as_ref().and_then(|p| p.unit.clone()));
                validate_param_meta(name, min, max, step)?;
                if let Scalar::Expression(expression) = value {
                    let deps = expr::dependencies(expression).map_err(Error::Invalid)?;
                    if deps.contains(name) {
                        return Err(Error::Invalid(format!(
                            "parameter '{name}' cannot reference itself in its expression \
                             (hint: use another parameter or make it derived from a different \
                             value)"
                        )));
                    }
                }
                let plain_value = if !*derived && active.is_none() {
                    // The value may reference other parameters, but not
                    // itself. Resolve against the base table before touching
                    // any state.
                    let mut without_self = d.state.base_params.clone();
                    without_self.remove(name);
                    Some(match value {
                        Scalar::Number(v) => *v,
                        Scalar::Expression(e) => {
                            expr::eval(e, &without_self).map_err(Error::Invalid)?
                        },
                    })
                } else {
                    None
                };
                d.checkpoint();
                let mut param = existing.unwrap_or_else(|| Param::plain(0.0, None));
                param.description = description;
                param.min = min;
                param.max = max;
                param.step = step;
                param.unit = unit;
                let mut resolved = 0.0;
                if *derived {
                    let Scalar::Expression(expression) = value else { unreachable!() };
                    param.expression = Some(expression.clone());
                    // The value is filled in by recompute_derived below.
                } else if active.is_none() {
                    resolved = plain_value.expect("resolved before the checkpoint");
                    param.expression = None;
                    param.value = resolved;
                } else {
                    // A variant owns its value: keep the base value intact so
                    // returning to the base cannot inherit a variant tweak.
                    param.expression = None;
                }
                {
                    let mut base = d.state.base_params.clone();
                    base.insert(name.clone(), param);
                    if let Err(e) = Document::recompute_derived(&mut base) {
                        d.rollback();
                        return Err(e);
                    }
                    let p = base.get(name).expect("inserted above");
                    if let Err(e) = check_bounds(name, p.value, p) {
                        d.rollback();
                        return Err(e);
                    }
                    d.state.base_params = base;
                }
                if let Some(config_name) = &active {
                    if !*derived {
                        // Tweak the variant, not the base, so switching
                        // configurations cannot compound.
                        d.state
                            .configs
                            .get_mut(config_name)
                            .expect("active config exists")
                            .overrides
                            .insert(name.clone(), value.clone());
                    }
                }
                let active = d.state.active_config.clone();
                let (params, suppressed) = match d.resolve_config(active.as_deref()) {
                    Ok(v) => v,
                    Err(e) => {
                        d.rollback();
                        return Err(e);
                    },
                };
                d.state.params = params;
                d.state.suppressed = suppressed;
                match d.replay_with_report() {
                    Ok(report) => {
                        let references_drifted = reference_checks(d)
                            .iter()
                            .filter(|check| check.status == "drift")
                            .count();
                        Ok(CommandResult::ParameterSet {
                            doc: *doc,
                            name: name.clone(),
                            value: d
                                .state
                                .params
                                .get(name)
                                .map(|p| p.value)
                                .unwrap_or(resolved),
                            rebuilt: d.cache.rebuilt,
                            reused: d.cache.reused,
                            steps: d.state.program.len(),
                            references_drifted,
                            renumbered: report.renumbered,
                            created: report.created,
                            removed: report.removed,
                        })
                    },
                    Err(e) => {
                        d.rollback();
                        Err(e)
                    },
                }
            },

            Command::RemoveParameter { doc, name } => {
                let d = self.doc_mut(*doc)?;
                d.checkpoint();
                d.state.base_params.remove(name);
                for config in d.state.configs.values_mut() {
                    config.overrides.remove(name);
                }
                // A configuration expression may still read the removed
                // parameter; fail now rather than when that variant is next
                // applied.
                for config_name in d.state.configs.keys().cloned().collect::<Vec<_>>() {
                    if let Err(e) = d.resolve_config(Some(&config_name)) {
                        d.rollback();
                        return Err(Error::Invalid(format!(
                            "cannot remove parameter '{name}': configuration '{config_name}' \
                             still needs it ({e})"
                        )));
                    }
                }
                let active = d.state.active_config.clone();
                let (params, suppressed) = match d.resolve_config(active.as_deref()) {
                    Ok(v) => v,
                    Err(e) => {
                        d.rollback();
                        return Err(e);
                    },
                };
                d.state.params = params;
                d.state.suppressed = suppressed;
                match d.replay() {
                    Ok(()) => Ok(CommandResult::ParameterRemoved { doc: *doc, name: name.clone() }),
                    Err(e) => {
                        d.rollback();
                        Err(e)
                    },
                }
            },

            Command::GetParameters { doc } => {
                let d = self.doc(*doc)?;
                Ok(CommandResult::Parameters { doc: *doc, params: d.param_infos() })
            },

            Command::SetConfig { doc, name, description, overrides, suppressed } => {
                let d = self.doc_mut(*doc)?;
                if name.trim().is_empty() {
                    return Err(Error::Invalid("configuration name must not be empty".into()));
                }
                for (param_name, _) in overrides {
                    let Some(p) = d.state.base_params.get(param_name) else {
                        return Err(Error::Invalid(format!(
                            "configuration '{name}' overrides unknown parameter '{param_name}' \
                             (hint: set_parameter defines parameters on the base first)"
                        )));
                    };
                    if p.is_derived() {
                        return Err(Error::Invalid(format!(
                            "configuration '{name}' cannot override derived parameter \
                             '{param_name}' (hint: derived values are read-only; override the \
                             parameters they read)"
                        )));
                    }
                }
                for step in suppressed {
                    if *step >= d.state.program.len() {
                        return Err(Error::Invalid(format!(
                            "configuration '{name}' suppresses program step {step}, but the \
                             program has {} steps (0..{}; hint: get_program lists the current \
                             steps)",
                            d.state.program.len(),
                            d.state.program.len()
                        )));
                    }
                }
                d.checkpoint();
                let previous_description = d
                    .state
                    .configs
                    .get(name)
                    .and_then(|config| config.description.clone());
                d.state.configs.insert(
                    name.clone(),
                    Config {
                        description: description.clone().or(previous_description),
                        overrides: overrides.clone(),
                        suppressed: suppressed.clone(),
                    },
                );
                let active = d.state.active_config.clone();
                // Validate the definition immediately, even when it is not
                // the active row.
                if let Err(e) = d.resolve_config(Some(name)) {
                    d.rollback();
                    return Err(e);
                }
                if active.as_deref() == Some(name.as_str()) {
                    if let Err(e) = d.apply_config_state(Some(name)) {
                        d.rollback();
                        return Err(e);
                    }
                }
                Ok(CommandResult::ConfigSet {
                    doc: *doc,
                    name: name.clone(),
                    active: active.as_deref() == Some(name.as_str()),
                    overrides: overrides.len(),
                    suppressed: suppressed.len(),
                })
            },

            Command::RemoveConfig { doc, name } => {
                let d = self.doc_mut(*doc)?;
                if !d.state.configs.contains_key(name) {
                    let valid: Vec<&str> =
                        d.state.configs.keys().map(String::as_str).collect();
                    return Err(Error::Invalid(format!(
                        "no configuration '{name}' (defined: {})",
                        if valid.is_empty() { "none".to_string() } else { valid.join(", ") }
                    )));
                }
                d.checkpoint();
                let was_active = d.state.active_config.as_deref() == Some(name.as_str());
                d.state.configs.remove(name);
                if was_active {
                    if let Err(e) = d.apply_config_state(None) {
                        d.rollback();
                        return Err(e);
                    }
                }
                Ok(CommandResult::ConfigRemoved { doc: *doc, name: name.clone() })
            },

            Command::ApplyConfig { doc, name } => {
                let d = self.doc_mut(*doc)?;
                d.checkpoint();
                match d
                    .install_config_state(name.as_deref())
                    .and_then(|()| d.replay_with_report())
                {
                    Ok(report) => Ok(CommandResult::ConfigApplied {
                        doc: *doc,
                        config: name.clone(),
                        params: d.param_infos(),
                        suppressed: d.state.suppressed.iter().copied().collect(),
                        rebuilt: d.cache.rebuilt,
                        reused: d.cache.reused,
                        steps: d.state.program.len(),
                        renumbered: report.renumbered,
                        created: report.created,
                        removed: report.removed,
                    }),
                    Err(e) => {
                        d.rollback();
                        Err(e)
                    },
                }
            },

            Command::GetConfigs { doc } => {
                let d = self.doc(*doc)?;
                Ok(CommandResult::Configs {
                    doc: *doc,
                    active: d.state.active_config.clone(),
                    configs: d.config_infos()?,
                    parameters: d
                        .state
                        .base_params
                        .iter()
                        .map(|(name, p)| Document::param_info(name, p))
                        .collect(),
                    suppressed: d.state.base_suppressed.iter().copied().collect(),
                })
            },

            Command::DiffConfigs { doc, a, b } => {
                let d = self.doc(*doc)?;
                let (params_a, suppressed_a) = d.resolve_config(a.as_deref())?;
                let (params_b, suppressed_b) = d.resolve_config(Some(b))?;
                let names: BTreeSet<&String> =
                    params_a.keys().chain(params_b.keys()).collect();
                let mut parameters = Vec::new();
                for name in names {
                    let va = params_a.get(name).map(|p| p.value);
                    let vb = params_b.get(name).map(|p| p.value);
                    if va != vb {
                        parameters.push(wright_protocol::ConfigParameterDiff {
                            name: name.clone(),
                            a: va,
                            b: vb,
                            derived: params_a
                                .get(name)
                                .or_else(|| params_b.get(name))
                                .is_some_and(Param::is_derived),
                        });
                    }
                }
                let only = |left: &BTreeSet<usize>, right: &BTreeSet<usize>| {
                    left.difference(right).copied().collect::<Vec<_>>()
                };
                Ok(CommandResult::ConfigCompared(wright_protocol::ConfigDiff {
                    a: a.clone().unwrap_or_else(|| "base".into()),
                    b: b.clone(),
                    parameters,
                    suppressed_only_a: only(&suppressed_a, &suppressed_b),
                    suppressed_only_b: only(&suppressed_b, &suppressed_a),
                }))
            },

            Command::SetDatum { doc, name, description, datum } => {
                let d = self.doc_mut(*doc)?;
                if name.trim().is_empty() {
                    return Err(Error::Invalid("datum name must not be empty".into()));
                }
                d.checkpoint();
                let kind_name = Document::datum_kind_name(datum);
                let description = description.clone().or_else(|| {
                    d.state.datums.get(name).and_then(|datum| datum.description.clone())
                });
                d.state.datums.insert(
                    name.clone(),
                    wright_protocol::Datum { kind: datum.clone(), description },
                );
                // Resolve once now so a typo in an expression or a degenerate
                // normal fails at definition time, not on the next replay.
                let checked = match datum {
                    wright_protocol::DatumKind::Plane { .. } => {
                        d.resolve_datum_frame(name).map(|_| ())
                    },
                    _ => d.resolve_datum_reference(name).map(|_| ()),
                };
                if let Err(e) = checked {
                    d.rollback();
                    return Err(e);
                }
                Ok(CommandResult::DatumSet {
                    doc: *doc,
                    name: name.clone(),
                    kind: kind_name.to_string(),
                })
            },

            Command::RemoveDatum { doc, name } => {
                let d = self.doc_mut(*doc)?;
                if !d.state.datums.contains_key(name) {
                    let valid: Vec<&str> = d.state.datums.keys().map(String::as_str).collect();
                    return Err(Error::Invalid(format!(
                        "no datum '{name}' (defined: {})",
                        if valid.is_empty() { "none".to_string() } else { valid.join(", ") }
                    )));
                }
                d.checkpoint();
                d.state.datums.remove(name);
                Ok(CommandResult::DatumRemoved { doc: *doc, name: name.clone() })
            },

            Command::GetDatums { doc } => {
                let d = self.doc(*doc)?;
                Ok(CommandResult::Datums { doc: *doc, datums: d.datum_infos()? })
            },

            Command::Undo { doc } => {
                let d = self.doc_mut(*doc)?;
                let snap = d.undo_stack.pop().ok_or(Error::NothingToUndo(*doc))?;
                d.redo_stack.push(std::mem::replace(&mut d.state, snap));
                Ok(CommandResult::Undone { doc: *doc })
            },

            Command::Redo { doc } => {
                let d = self.doc_mut(*doc)?;
                let snap = d.redo_stack.pop().ok_or(Error::NothingToRedo(*doc))?;
                d.undo_stack.push(std::mem::replace(&mut d.state, snap));
                Ok(CommandResult::Redone { doc: *doc })
            },

            Command::GetScene { doc } => {
                let d = self.doc(*doc)?;
                Ok(CommandResult::Scene {
                    doc: *doc,
                    entities: d.state.entities.values().map(|e| e.snapshot()).collect(),
                })
            },

            Command::BillOfMaterials { doc } => {
                let d = self.doc(*doc)?;
                let rows = assembly::bill_of_materials(d);
                let total_mass_g = rows.iter().map(|r| r.mass_g).sum();
                let total_cost = rows.iter().map(|r| r.cost).sum();
                Ok(CommandResult::Bom {
                    doc: *doc,
                    rows,
                    total_mass_g,
                    total_cost,
                    currency: print::CURRENCY.to_string(),
                })
            },

            Command::CheckInterference { doc, instances, entities, tolerance } => {
                let d = self.doc(*doc)?;
                assembly::check_interference(
                    d,
                    *doc,
                    instances.as_deref(),
                    entities.as_deref(),
                    *tolerance,
                )
            },

            Command::ExportDrawing {
                doc,
                path,
                format,
                views,
                scale,
                hidden_lines,
                dimensions,
                balloons,
                bom,
                title,
                annotations,
                config,
            } => {
                let d = self.doc_for_export(*doc, config)?;
                drawing_sheet::export(
                    &d,
                    *doc,
                    path,
                    *format,
                    drawing_sheet::SheetOptions {
                        title: title.as_deref(),
                        views: views.as_deref(),
                        scale: *scale,
                        hidden_lines: *hidden_lines,
                        dimensions: *dimensions,
                        balloons: *balloons,
                        bom: *bom,
                        annotations: annotations.as_deref().unwrap_or(&[]),
                    },
                )
            },

            Command::Pick { doc, ray, tolerance } => {
                let d = self.doc(*doc)?;
                let hit = pick::pick(&d.state.entities, ray, *tolerance)?;
                Ok(CommandResult::Picked { doc: *doc, hit })
            },

            Command::Faces { doc, entity } => {
                let d = self.doc(*doc)?;
                let e = d.state.entities.get(entity).ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                ensure_solid(e, "faces")?;
                let world = transform_mesh(&e.mesh, &e.transform());
                let topology = refs::topology(&world, *entity, 30.0)?;
                Ok(CommandResult::FacesResolved {
                    doc: *doc,
                    entity: *entity,
                    name: e.name.clone(),
                    faces: refs::face_groups(&topology),
                })
            },

            Command::Edges { doc, entity, min_angle_deg } => {
                let d = self.doc(*doc)?;
                let e = d.state.entities.get(entity).ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                ensure_solid(e, "edges")?;
                let min_angle = min_angle_deg.unwrap_or(30.0);
                if !(min_angle > 0.0 && min_angle < 180.0) {
                    return Err(Error::Invalid(
                        "min_angle_deg must be in (0, 180) (hint: omit it for 30°)"
                            .into(),
                    ));
                }
                let world = transform_mesh(&e.mesh, &e.transform());
                let topology = refs::topology(&world, *entity, min_angle)?;
                Ok(CommandResult::EdgesResolved {
                    doc: *doc,
                    entity: *entity,
                    name: e.name.clone(),
                    min_angle_deg: min_angle,
                    edges: refs::edge_groups(&topology),
                })
            },

            Command::Primitives { doc, entity } => {
                let d = self.doc(*doc)?;
                let e = d
                    .state.entities
                    .get(entity)
                    .ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                ensure_solid(e, "primitives")?;
                let world = transform_mesh(&e.mesh, &e.transform());
                let report = primitives::primitives(&world, *entity)?;
                Ok(CommandResult::Primitives {
                    doc: *doc,
                    entity: *entity,
                    name: e.name.clone(),
                    planar_faces: report.planar_faces,
                    cylinders: report.cylinders,
                    holes: report.holes,
                })
            },

            Command::Validate {
                doc,
                entities,
                min_wall_mm,
                overhang_angle_deg,
                layer_height_mm,
                min_feature_mm,
                bridge_angle_deg,
            } => {
                if let Some(threshold) = min_wall_mm {
                    if !threshold.is_finite() || *threshold <= 0.0 {
                        return Err(Error::Invalid(
                            "min_wall_mm must be a finite value > 0 (hint: omit it to report the \
                             estimate without a pass/fail threshold)"
                                .into(),
                        ));
                    }
                }
                let settings = print::Settings {
                    overhang_angle_deg: validate_print_angle(
                        "overhang_angle_deg",
                        *overhang_angle_deg,
                        print::DEFAULT_OVERHANG_DEG,
                    )?,
                    bridge_angle_deg: validate_print_angle(
                        "bridge_angle_deg",
                        *bridge_angle_deg,
                        print::DEFAULT_BRIDGE_DEG,
                    )?,
                    layer_height_mm: validate_positive(
                        "layer_height_mm",
                        *layer_height_mm,
                        print::DEFAULT_LAYER_MM,
                    )?,
                    min_feature_mm: *min_feature_mm,
                };
                if let Some(t) = min_feature_mm {
                    if !t.is_finite() || *t <= 0.0 {
                        return Err(Error::Invalid(
                            "min_feature_mm must be a finite value > 0 (hint: omit it to report \
                             the estimate without a pass/fail threshold)"
                                .into(),
                        ));
                    }
                }
                let print_requested = overhang_angle_deg.is_some()
                    || layer_height_mm.is_some()
                    || min_feature_mm.is_some()
                    || bridge_angle_deg.is_some();
                let d = self.doc(*doc)?;
                let ids: Vec<EntityId> = match entities {
                    Some(ids) => ids.clone(),
                    None => d.state.entities.keys().copied().collect(),
                };
                let mut solids = Vec::new();
                let mut sketches = Vec::new();
                let mut warnings = Vec::new();
                for id in ids {
                    let e = d.state.entities.get(&id).ok_or(Error::UnknownEntity { doc: *doc, entity: id })?;
                    if matches!(e.shape, Shape::Sketch { .. }) {
                        let report = sketch_validation(e);
                        if !report.solved {
                            warnings.push(format!(
                                "sketch {} '{}': solver reports residual {:.3e} (hint: inspect \
                                 its constraints with get_scene)",
                                report.entity, report.name, report.residual
                            ));
                        }
                        if report.profile_error.is_some() {
                            warnings.push(format!(
                                "sketch {} '{}': {}",
                                report.entity,
                                report.name,
                                report.profile_error.as_deref().unwrap_or_default()
                            ));
                        }
                        sketches.push(report);
                    } else {
                        let report = solid_validation(e, *min_wall_mm, &settings);
                        if !report.watertight {
                            warnings.push(format!(
                                "solid {} '{}' is not watertight ({} open, {} non-manifold \
                                 edge(s); hint: a closed solid has exactly two triangles per edge)",
                                report.entity,
                                report.name,
                                report.open_edges,
                                report.non_manifold_edges
                            ));
                        }
                        if report.self_intersections > 0 {
                            warnings.push(format!(
                                "solid {} '{}' self-intersects in {} triangle pair(s) (hint: the \
                                 surfaces cross; boolean the overlapping pieces instead of \
                                 leaving them in one mesh)",
                                report.entity, report.name, report.self_intersections
                            ));
                        }
                        if report.volume <= 0.0 {
                            warnings.push(format!(
                                "solid {} '{}' has non-positive signed volume ({:.3} mm^3; hint: \
                                 the winding is inward)",
                                report.entity, report.name, report.volume
                            ));
                        }
                        if report.thin {
                            warnings.push(format!(
                                "solid {} '{}' is thinner than {} mm (estimated wall {:.3} mm \
                                 near {})",
                                report.entity,
                                report.name,
                                min_wall_mm.unwrap_or(0.0),
                                report.min_wall.unwrap_or(0.0),
                                report
                                    .min_wall_at
                                    .map(|p| format!("({:.2}, {:.2}, {:.2})", p[0], p[1], p[2]))
                                    .unwrap_or_else(|| "an unsampled location".into())
                            ));
                        } else if min_wall_mm.is_some() && report.min_wall.is_none() && report.watertight {
                            warnings.push(format!(
                                "solid {} '{}': no wall estimate (the sampled inward rays found \
                                 no opposite surface; hint: the mesh may be too coarse or \
                                 disconnected)",
                                report.entity, report.name
                            ));
                        }
                        if print_requested {
                            let p = &report.print;
                            if p.overhang_area > 0.0 {
                                warnings.push(format!(
                                    "solid {} '{}': {:.2} mm^2 of overhang at {} deg ({:.1}% of \
                                     the surface; hint: reorient with suggest_orientation or add \
                                     supports)",
                                    report.entity,
                                    report.name,
                                    p.overhang_area,
                                    fmt_num(p.overhang_angle_deg),
                                    p.overhang_fraction * 100.0
                                ));
                            }
                            if let Some(span) = p.max_bridge_span {
                                warnings.push(format!(
                                    "solid {} '{}': bridge span {:.2} mm across {:.2} mm^2 of \
                                     ceiling (hint: keep it below the printer's bridging limit or \
                                     add supports)",
                                    report.entity, report.name, span, p.bridge_area
                                ));
                            }
                            if p.first_layer.below_bed {
                                warnings.push(format!(
                                    "solid {} '{}': lowest point is {:.2} mm below the bed (hint: \
                                     translate it up, or arrange it on the bed)",
                                    report.entity,
                                    report.name,
                                    -p.first_layer.z_min
                                ));
                            } else if p.first_layer.floating {
                                warnings.push(format!(
                                    "solid {} '{}': floats {:.2} mm above the bed with no first-layer \
                                     contact (hint: supports, or arrange it on the bed)",
                                    report.entity, report.name, p.first_layer.z_min
                                ));
                            } else if p.first_layer.contact_area <= 0.0 {
                                warnings.push(format!(
                                    "solid {} '{}': no downward first-layer area; it meets the bed \
                                     only at an edge or point",
                                    report.entity, report.name
                                ));
                            }
                            if p.island_count > 0 {
                                warnings.push(format!(
                                    "solid {} '{}': {} extra shell(s), {} floating island(s) \
                                     (hint: boolean the pieces together, or orient so each island \
                                     is supported)",
                                    report.entity,
                                    report.name,
                                    p.island_count,
                                    p.floating_island_count
                                ));
                            }
                            if p.trapped_volume > 0.0 {
                                let hole = p
                                    .cavities
                                    .iter()
                                    .filter_map(|c| c.drain_hole_mm)
                                    .fold(0.0_f64, f64::max);
                                warnings.push(format!(
                                    "solid {} '{}': {:.2} mm^3 trapped in a closed cavity (hint: \
                                     add a drainage hole, about {:.1} mm diameter, to the cavity \
                                     wall)",
                                    report.entity, report.name, p.trapped_volume, hole
                                ));
                            }
                            if p.cupped_volume > 0.0 {
                                warnings.push(format!(
                                    "solid {} '{}': {:.2} mm^3 sits in {} cup(s) (hint: for resin, \
                                     add drainage or reorient; FDM can print cups)",
                                    report.entity,
                                    report.name,
                                    p.cupped_volume,
                                    p.cups.len()
                                ));
                            }
                            if p.small_feature {
                                warnings.push(format!(
                                    "solid {} '{}' has a feature thinner than {} mm (estimated \
                                     {:.3} mm; hint: thicken it or lower min_feature_mm)",
                                    report.entity,
                                    report.name,
                                    fmt_num(min_feature_mm.unwrap_or(0.0)),
                                    p.min_feature.unwrap_or(0.0)
                                ));
                            }
                        }
                        solids.push(report);
                    }
                }

                let totals = validation_totals(&solids, &sketches);
                let references = reference_checks(d);
                for check in &references {
                    if let Some(message) = &check.message {
                        warnings.push(format!("reference {}: {message}", check.status));
                    }
                }
                let ok = solids.iter().all(|s| s.ok) && sketches.iter().all(|s| s.ok);
                let printable = solids.iter().all(|s| s.printable);
                Ok(CommandResult::Validated {
                    doc: *doc,
                    ok,
                    printable,
                    solids,
                    sketches,
                    totals,
                    warnings,
                    references,
                })
            },

            Command::SuggestOrientation {
                doc,
                entities,
                overhang_angle_deg,
                layer_height_mm,
                bed_width_mm,
                bed_height_mm,
                limit,
            } => {
                let settings = print::Settings {
                    overhang_angle_deg: validate_print_angle(
                        "overhang_angle_deg",
                        *overhang_angle_deg,
                        print::DEFAULT_OVERHANG_DEG,
                    )?,
                    layer_height_mm: validate_positive(
                        "layer_height_mm",
                        *layer_height_mm,
                        print::DEFAULT_LAYER_MM,
                    )?,
                    ..print::Settings::default()
                };
                let bed = [
                    validate_positive(
                        "bed_width_mm",
                        *bed_width_mm,
                        print::DEFAULT_BED_MM[0],
                    )?,
                    validate_positive(
                        "bed_height_mm",
                        *bed_height_mm,
                        print::DEFAULT_BED_MM[1],
                    )?,
                ];
                let limit = limit.unwrap_or(8);
                if limit == 0 {
                    return Err(Error::Invalid(
                        "limit must be at least 1 (hint: 8 shows the useful alternatives)"
                            .into(),
                    ));
                }
                let limit = limit.min(32);
                let d = self.doc(*doc)?;
                let ids = selected_solids(d, *doc, entities.as_deref())?;
                let mut reports = Vec::with_capacity(ids.len());
                let mut warnings = Vec::new();
                for id in ids {
                    let e = d
                        .state.entities
                        .get(&id)
                        .ok_or(Error::UnknownEntity { doc: *doc, entity: id })?;
                    if matches!(e.shape, Shape::PartMember { .. }) {
                        warnings.push(format!(
                            "entity {id} '{}' is an instance member; transform the instance with \
                             move_instance instead of applying this orientation directly",
                            e.name
                        ));
                    }
                    reports.push(suggest_for_entity(e, &settings, bed, limit));
                }
                Ok(CommandResult::OrientationSuggested {
                    doc: *doc,
                    overhang_angle_deg: settings.overhang_angle_deg,
                    layer_height_mm: settings.layer_height_mm,
                    reports,
                    warnings,
                })
            },

            Command::Arrange {
                doc,
                entities,
                bed_width_mm,
                bed_height_mm,
                spacing_mm,
                center,
            } => {
                let bed = [
                    validate_positive(
                        "bed_width_mm",
                        *bed_width_mm,
                        print::DEFAULT_BED_MM[0],
                    )?,
                    validate_positive(
                        "bed_height_mm",
                        *bed_height_mm,
                        print::DEFAULT_BED_MM[1],
                    )?,
                ];
                let spacing = spacing_mm.unwrap_or(2.0);
                if !spacing.is_finite() || spacing < 0.0 {
                    return Err(Error::Invalid(
                        "spacing_mm must be a finite value >= 0".into(),
                    ));
                }
                let center = center.unwrap_or(true);
                let plans = {
                    let d = self.doc(*doc)?;
                    arrange_plans(
                        d,
                        *doc,
                        entities.as_deref(),
                        bed,
                        spacing,
                        center,
                    )?
                };
                if !plans.is_empty() {
                    let d = self.doc_mut(*doc)?;
                    d.checkpoint();
                    for plan in &plans {
                        append_modeling(
                            d,
                            &Command::Transform {
                                doc: *doc,
                                entity: plan.entity,
                                translation: Some([
                                    Scalar::Number(plan.translation[0]),
                                    Scalar::Number(plan.translation[1]),
                                    Scalar::Number(plan.translation[2]),
                                ]),
                                rotation_deg: None,
                                scale: None,
                            },
                        )?;
                    }
                }
                let placements: Vec<Arrangement> = plans
                    .iter()
                    .map(|p| Arrangement {
                        entity: p.entity,
                        name: p.name.clone(),
                        from: p.from,
                        to: p.to,
                        translation: p.translation,
                    })
                    .collect();
                let used_bbox = union_bbox(placements.iter().map(|p| p.to));
                let fits = used_bbox.is_none_or(|b| {
                    b.min[0] >= -1e-6
                        && b.min[1] >= -1e-6
                        && b.max[0] <= bed[0] + 1e-6
                        && b.max[1] <= bed[1] + 1e-6
                        && b.min[2] >= -1e-6
                });
                Ok(CommandResult::Arranged {
                    doc: *doc,
                    bed,
                    spacing_mm: spacing,
                    placements,
                    used_bbox,
                    fits,
                })
            },

            Command::Fit {
                doc,
                class,
                nominal_mm,
                hole_mm,
                material,
                printer_tolerance_mm,
                hole_shrink_mm,
                elephant_foot_mm,
            } => {
                let report = print::fit(
                    *class,
                    *nominal_mm,
                    *hole_mm,
                    material.as_deref(),
                    *printer_tolerance_mm,
                    *hole_shrink_mm,
                    *elephant_foot_mm,
                )?;
                Ok(CommandResult::FitComputed { doc: *doc, report })
            },

            Command::Measure { doc, a, b, plane } => {
                let d = self.doc(*doc)?;
                let frame = plane
                    .as_ref()
                    .map(|p| resolve_work_plane(d, Some(p)))
                    .transpose()?;
                measure::measure(d, *doc, a, b.as_ref(), frame.as_ref())
            },

            Command::MassProperties {
                doc,
                entities,
                material,
                density_g_cm3,
            } => {
                let d = self.doc(*doc)?;
                measure::mass_properties(
                    d,
                    *doc,
                    entities.as_deref(),
                    material.as_deref(),
                    *density_g_cm3,
                )
            },

            Command::Clearance {
                doc,
                a,
                b,
                class,
                material,
                printer_tolerance_mm,
                hole_shrink_mm,
                tolerance,
            } => {
                let d = self.doc(*doc)?;
                measure::clearance(
                    d,
                    *doc,
                    *a,
                    *b,
                    *class,
                    material.as_deref(),
                    *printer_tolerance_mm,
                    *hole_shrink_mm,
                    *tolerance,
                )
            },

            Command::DiffScene { doc, against, path } => {
                if against.is_some() == path.is_some() {
                    return Err(Error::Invalid(
                        "diff_scene needs exactly one baseline: `against` (an open document id) \
                         or `path` (a saved .wcad file)"
                            .into(),
                    ));
                }
                let d = self.doc(*doc)?;
                let loaded;
                let (baseline, against_id, against_name): (&Document, Option<DocId>, String) =
                    match (against, path) {
                        (Some(id), None) => {
                            if *id == *doc {
                                return Err(Error::Invalid(
                                    "diff_scene needs two revisions (hint: the baseline is this \
                                     same document; compare with another doc or a saved file)"
                                        .into(),
                                ));
                            }
                            let base = self.doc(*id)?;
                            (base, Some(*id), base.name.clone())
                        },
                        (None, Some(p)) => {
                            let snap = read_snapshot(p)?;
                            let stored_name = if snap.name.trim().is_empty() {
                                p.clone()
                            } else {
                                snap.name.clone()
                            };
                            loaded = Document::from_snapshot(snap, 0, stored_name).map_err(|e| {
                                Error::Document(format!(
                                    "baseline '{p}' failed to replay ({e}; hint: the file may \
                                     use features this build lacks, or reference an undefined \
                                     parameter)"
                                ))
                            })?;
                            (&loaded, None, p.clone())
                        },
                        _ => unreachable!("validated exactly one baseline above"),
                    };

                Ok(CommandResult::SceneDiff(diff_documents(*doc, d, baseline, against_id, against_name)))
            },

            Command::ExportStl { doc, path, entities, config } => {
                let d = self.doc_for_export(*doc, config)?;
                let ids: Vec<EntityId> = match entities {
                    Some(ids) => ids.clone(),
                    None => d.state.entities.keys().copied().collect(),
                };
                // Sketches are drawings, not printable geometry — skip them.
                let entries = ids
                    .iter()
                    .filter(|&&id| {
                        d.state.entities.get(&id).map_or(false, |e| !matches!(e.shape, Shape::Sketch { .. }))
                    })
                    .map(|&id| {
                        let e = d.state.entities.get(&id).ok_or(Error::UnknownEntity { doc: *doc, entity: id })?;
                        Ok((e.mesh.clone(), e.transform()))
                    })
                    .collect::<Result<Vec<_>>>()?;
                if entries.is_empty() {
                    return Err(Error::Invalid(
                        "nothing to export: no solid entities (hint: sketches are not meshes — extrude them into solids first)".into(),
                    ));
                }
                let (resolved, tris) = stl::write_stl(path, &entries)?;
                Ok(CommandResult::StlExported {
                    doc: *doc,
                    path: resolved,
                    tris,
                    bytes: 84 + tris * 50,
                })
            },

            Command::Export3mf { doc, path, entities, config } => {
                let d = self.doc_for_export(*doc, config)?;
                let ids: Vec<EntityId> = match entities {
                    Some(ids) => ids.clone(),
                    None => d.state.entities.keys().copied().collect(),
                };
                let mut parts = Vec::new();
                for id in ids {
                    let e = d
                        .state.entities
                        .get(&id)
                        .ok_or(Error::UnknownEntity { doc: *doc, entity: id })?;
                    // Sketches are display-only, and empty solids would become
                    // invalid 3MF objects — neither belongs in the build.
                    if matches!(e.shape, Shape::Sketch { .. }) || e.mesh.indices.is_empty() {
                        continue;
                    }
                    parts.push(threemf::Part {
                        name: &e.name,
                        mesh: &e.mesh,
                        transform: e.transform(),
                        color: e.color,
                    });
                }
                if parts.is_empty() {
                    return Err(Error::Invalid(
                        "nothing to export: no solid entities (hint: sketches are not meshes — extrude them into solids first)".into(),
                    ));
                }
                let (resolved, objects, tris, bytes) = threemf::write_3mf(path, &parts, &d.name)?;
                Ok(CommandResult::ThreeMfExported {
                    doc: *doc,
                    path: resolved,
                    objects,
                    tris,
                    bytes,
                })
            },

            Command::ExportDxf { doc, path, entities, curves } => {
                let d = self.doc(*doc)?;
                let (drawing, sources) = collect_drawing(*doc, d, entities.as_deref(), *curves)?;
                let (resolved, bytes) = dxf::write_dxf(path, &drawing)?;
                Ok(CommandResult::DxfExported {
                    doc: *doc,
                    path: resolved,
                    entities: sources,
                    curves: drawing.curves.len(),
                    bytes,
                })
            },

            Command::ExportSvg { doc, path, entities, curves } => {
                let d = self.doc(*doc)?;
                let (drawing, sources) = collect_drawing(*doc, d, entities.as_deref(), *curves)?;
                let (resolved, bytes) = svg::write_svg(path, &drawing)?;
                Ok(CommandResult::SvgExported {
                    doc: *doc,
                    path: resolved,
                    entities: sources,
                    curves: drawing.curves.len(),
                    bytes,
                })
            },

            Command::ExportStep { doc, path, entities, config } => {
                let d = self.doc_for_export(*doc, config)?;
                let ids: Vec<EntityId> = match entities {
                    Some(ids) => ids.clone(),
                    None => d.state.entities.keys().copied().collect(),
                };
                let mut parts = Vec::new();
                for id in ids {
                    let e = d
                        .state.entities
                        .get(&id)
                        .ok_or(Error::UnknownEntity { doc: *doc, entity: id })?;
                    // Sketches are display-only; empty solids would produce
                    // an empty shell.
                    if matches!(e.shape, Shape::Sketch { .. }) || e.mesh.indices.is_empty() {
                        continue;
                    }
                    parts.push(step::Part {
                        name: &e.name,
                        mesh: &e.mesh,
                        transform: e.transform(),
                    });
                }
                if parts.is_empty() {
                    return Err(Error::Invalid(
                        "nothing to export: no solid entities (hint: sketches are not meshes — extrude them into solids first)".into(),
                    ));
                }
                let sources = parts.len();
                let (resolved, export) = step::write_step(path, &parts, &d.name)?;
                Ok(CommandResult::StepExported {
                    doc: *doc,
                    path: resolved,
                    entities: sources,
                    solids: export.solids,
                    surfaces: export.surfaces,
                    faces: export.faces,
                    bytes: export.bytes,
                })
            },

            Command::SaveDocument { doc, path, source } => {
                let d = self.doc_mut(*doc)?;
                // Remember the recipe so `get_program` reflects what a
                // reopen would recover. This is metadata, not model state.
                if let Some(source) = source {
                    d.state.source = Some(source.clone());
                }
                let snapshot = d.snapshot(None);
                // Pretty + sorted keys + trailing newline: stable bytes, so
                // two saves of the same model produce identical files.
                let json = serde_json::to_string_pretty(&snapshot).map_err(|e| {
                    Error::Document(format!("cannot serialize document {doc}: {e}"))
                })?;
                let json = format!("{json}\n");
                std::fs::write(path, json.as_bytes()).map_err(|e| {
                    Error::Document(format!(
                        "cannot write document to '{path}': {e} \
                         (hint: use an absolute path the server can write)"
                    ))
                })?;
                let resolved = std::fs::canonicalize(path)
                    .map(|p| p.to_string_lossy().into_owned())
                    .unwrap_or_else(|_| path.clone());
                Ok(CommandResult::DocumentSaved {
                    doc: *doc,
                    path: resolved,
                    bytes: json.len(),
                    commands: snapshot.program.len(),
                    params: snapshot.parameters.len(),
                })
            },

            Command::OpenDocument { path, name } => {
                let snap = read_snapshot(path)?;
                let doc = self.next_doc;
                let stored_name = if snap.name.trim().is_empty() {
                    std::path::Path::new(path)
                        .file_stem()
                        .map(|s| s.to_string_lossy().into_owned())
                        .unwrap_or_else(|| "document".into())
                } else {
                    snap.name.clone()
                };
                // Rebuild geometry from the program. If it fails, nothing is
                // inserted, so the engine never holds a half-open document.
                let d = Document::from_snapshot(snap, doc, name.clone().unwrap_or(stored_name))
                    .map_err(|e| {
                        Error::Document(format!(
                            "document '{path}' failed to replay ({e}; hint: the file may use \
                             features this build lacks, or reference an undefined parameter)"
                        ))
                    })?;

                let result = CommandResult::DocumentOpened {
                    doc,
                    name: d.name.clone(),
                    commands: d.state.program.len(),
                    params: d.state.params.len(),
                    entities: d.state.entities.len(),
                };
                self.next_doc += 1;
                self.docs.insert(doc, d);
                Ok(result)
            },

            Command::GetProgram { doc } => {
                let d = self.doc(*doc)?;
                Ok(CommandResult::Program {
                    doc: *doc,
                    name: d.name.clone(),
                    params: d.param_infos(),
                    program: d.state.program.clone(),
                    suppressed: d.state.suppressed.iter().copied().collect(),
                    source: d.state.source.clone(),
                    base_params: d
                        .state
                        .base_params
                        .iter()
                        .map(|(name, p)| Document::param_info(name, p))
                        .collect(),
                    configs: d.config_infos()?,
                    active_config: d.state.active_config.clone(),
                    datums: d.datum_infos()?,
                })
            },

            Command::Batch { commands, atomic } => {
                let backup = if *atomic { Some(self.clone()) } else { None };
                let mut results = Vec::with_capacity(commands.len());
                for (index, nested) in commands.iter().enumerate() {
                    match self.execute(nested.clone()) {
                        Ok(result) => results.push(result),
                        Err(e) => {
                            if let Some(backup) = backup {
                                *self = backup;
                            }
                            let label = format!("`{}`", nested.tag());
                            return Err(Error::Invalid(format!(
                                "batch stopped at {label} (index {index}): {e}{}",
                                if *atomic {
                                    " (hint: atomic:true rolled every document change in this batch back)"
                                } else {
                                    " (hint: use atomic:true to roll the whole batch back on failure)"
                                }
                            )));
                        },
                    }
                }
                Ok(CommandResult::BatchExecuted {
                    commands: commands.len(),
                    atomic: *atomic,
                    results,
                })
            },

            Command::PatchProgram { doc, ops, dry_run } => {
                let d = self.doc_mut(*doc)?;
                patch_program(d, ops, *dry_run)
            },

            Command::Suppress { doc, steps, suppress } => {
                let d = self.doc_mut(*doc)?;
                if steps.is_empty() {
                    return Err(Error::Invalid(
                        "suppress needs at least one step (hint: get_program lists the 0-based \
                         indexes; suppress:false turns a step back on)"
                            .into(),
                    ));
                }
                for step in steps {
                    if *step >= d.state.program.len() {
                        return Err(Error::Invalid(format!(
                            "program step {step} does not exist (0..{}; hint: get_program lists \
                             the current steps)",
                            d.state.program.len()
                        )));
                    }
                }
                d.checkpoint();
                let original_ids: Vec<EntityId> = d.state.entities.keys().copied().collect();
                let mut current: BTreeMap<EntityId, EntityId> =
                    original_ids.iter().map(|id| (*id, *id)).collect();
                let mut order: Vec<usize> = steps.iter().copied().collect();
                order.sort_unstable();
                order.dedup();
                // Suppress dependents before their sources; restore sources
                // before dependents. One replay per step keeps every
                // intermediate state valid, so an A/B chain can be toggled as
                // one command.
                if *suppress {
                    order.reverse();
                }
                for step in order {
                    if *suppress {
                        d.state.suppressed.insert(step);
                    } else {
                        d.state.suppressed.remove(&step);
                    }
                    match d.replay_with_report() {
                        Ok(report) => {
                            let mut next = BTreeMap::new();
                            for (original, now) in current {
                                if let Some(new) = report.surviving_map.get(&now) {
                                    next.insert(original, *new);
                                }
                            }
                            current = next;
                        },
                        Err(e) => {
                            d.rollback();
                            let hint = if *suppress {
                                "a later step still uses the suppressed feature; suppress that \
                                 step too, or delete it"
                            } else {
                                "a step that creates this entity is still suppressed; restore \
                                 it too"
                            };
                            return Err(Error::Invalid(format!(
                                "cannot {} steps {steps:?}: {e} (hint: {hint})",
                                if *suppress { "suppress" } else { "restore" }
                            )));
                        },
                    }
                }
                let final_ids: std::collections::BTreeSet<EntityId> =
                    d.state.entities.keys().copied().collect();
                let mapped: std::collections::BTreeSet<EntityId> =
                    current.values().copied().collect();
                let mut renumbered = Vec::new();
                for (from, to) in &current {
                    if from != to {
                        renumbered.push(IdChange {
                            from: *from,
                            to: *to,
                            name: d.state.entities.get(to).map(|e| e.name.clone()).unwrap_or_default(),
                        });
                    }
                }
                let removed: Vec<EntityId> = original_ids
                    .iter()
                    .copied()
                    .filter(|id| !current.contains_key(id))
                    .collect();
                let created: Vec<EntityId> =
                    final_ids.iter().copied().filter(|id| !mapped.contains(id)).collect();
                // Suppression belongs to the active configuration when one is
                // applied, so switching variants cannot leak an A/B toggle.
                if let Some(active) = d.state.active_config.clone() {
                    d.state
                        .configs
                        .get_mut(&active)
                        .expect("active config exists")
                        .suppressed = d.state.suppressed.clone();
                } else {
                    d.state.base_suppressed = d.state.suppressed.clone();
                }
                Ok(CommandResult::SuppressionChanged {
                    doc: *doc,
                    suppressed: d.state.suppressed.iter().copied().collect(),
                    steps: d.state.program.len(),
                    removed,
                    renumbered,
                    created,
                })
            },

            Command::RenderOffscreen { doc, width, height, eye, target, up, fov_deg, ortho, background, path } => {
                let d = self.doc(*doc)?;
                let (w, h) = (
                    width.unwrap_or(800).clamp(16, 4096),
                    height.unwrap_or(600).clamp(16, 4096),
                );
                let bg = background.unwrap_or([0.92, 0.93, 0.96, 1.0]);

                let items: Vec<render::RenderItem<'_>> = d
                    .state.entities
                    .values()
                    .map(|e| render::RenderItem { mesh: &e.mesh, model: e.transform(), color: e.color })
                    .collect();

                // Camera: explicit eye wins; otherwise auto-frame the
                // scene. Explicit eye without target aims at the scene
                // center — the least-surprising default for agents.
                let (center, _) = render::scene_bounds(&items);
                let camera = match eye {
                    Some(eye) => render::Camera {
                        eye: *eye,
                        target: target.map_or(center, |t| t),
                        up: up.map_or([0.0, 0.0, 1.0], |u| u),
                        fov_y_deg: fov_deg.unwrap_or(40.0).clamp(5.0, 150.0),
                        ortho: ortho.unwrap_or(false),
                    },
                    None => {
                        let mut cam = render::Camera::auto(&items, w, h);
                        if let Some(t) = target {
                            cam.target = *t;
                        }
                        if let Some(u) = up {
                            cam.up = *u;
                        }
                        if let Some(f) = fov_deg {
                            cam.fov_y_deg = f.clamp(5.0, 150.0);
                        }
                        if let Some(o) = ortho {
                            cam.ortho = *o;
                        }
                        cam
                    },
                };

                let (png, width, height) = render::render_png(&items, camera, w, h, bg)?;
                let resolved = match path {
                    Some(p) => {
                        std::fs::write(&p, &png).map_err(|e| {
                            Error::Invalid(format!("cannot write PNG to '{p}': {e} (hint: use an absolute path the server can write)"))
                        })?;
                        Some(
                            std::fs::canonicalize(&p)
                                .map(|q| q.to_string_lossy().into_owned())
                                .unwrap_or(p.clone()),
                        )
                    },
                    None => None,
                };
                Ok(CommandResult::Rendered {
                    doc: *doc,
                    width,
                    height,
                    png_base64: render::base64_encode(&png),
                    path: resolved,
                })
            },

            Command::SetCalibration {
                doc,
                reference,
                a,
                b,
                length_mm,
                pixels,
                mm_per_px,
                clear,
            } => {
                self.doc(*doc)?;
                if *clear {
                    self.calibrations.remove(doc);
                    return Ok(CommandResult::Calibrated {
                        doc: *doc,
                        cleared: true,
                        reference: None,
                        mm_per_px: None,
                        pixels_per_mm: None,
                        source: None,
                        image: None,
                    });
                }
                let (scale, source) =
                    compare::compute_calibration(*a, *b, *length_mm, *pixels, *mm_per_px)?;
                let reference = reference.as_deref().map(compare::canonical_path);
                let image = match reference.as_deref() {
                    Some(path) => {
                        let (w, h) = compare::image_dimensions(path)?;
                        Some(ReferenceImage {
                            width: w,
                            height: h,
                            width_mm: w as f64 * scale,
                            height_mm: h as f64 * scale,
                        })
                    },
                    None => None,
                };
                self.calibrations.insert(
                    *doc,
                    compare::Calibration {
                        mm_per_px: scale,
                        reference: reference.clone(),
                        source: source.to_string(),
                    },
                );
                Ok(CommandResult::Calibrated {
                    doc: *doc,
                    cleared: false,
                    reference,
                    mm_per_px: Some(scale),
                    pixels_per_mm: Some(1.0 / scale),
                    source: Some(source.to_string()),
                    image,
                })
            },

            Command::CompareRender {
                doc,
                reference,
                view,
                views,
                size,
                regions,
                tolerance,
                min_iou,
                volumetric,
            } => {
                let d = self.doc(*doc)?;
                let items: Vec<render::RenderItem<'_>> = d
                    .state.entities
                    .values()
                    .map(|e| render::RenderItem {
                        mesh: &e.mesh,
                        model: e.transform(),
                        color: e.color,
                    })
                    .collect();
                let options = compare::CompareOptions {
                    reference: reference.clone(),
                    view: view.clone(),
                    views: views.clone(),
                    size: *size,
                    regions: *regions,
                    tolerance: *tolerance,
                    min_iou: *min_iou,
                    volumetric: *volumetric,
                };
                let report =
                    compare::compare(&items, &options, self.calibrations.get(doc))?;
                Ok(CommandResult::RenderCompared {
                    doc: *doc,
                    views: report.views,
                    iou: report.iou,
                    min_iou: report.min_iou,
                    worst_view: report.worst_view,
                    aspect_delta: report.aspect_delta,
                    passed: report.passed,
                    threshold: report.threshold,
                    needs_calibration: report.needs_calibration,
                    message: report.message,
                    volumes: report.volumes,
                })
            },
            // Every non-modeling variant has an explicit arm above and the
            // guard covers the modeling group, so this is unreachable; it
            // only satisfies the compiler's guard analysis.
            _ => unreachable!("unclassified command: {}", command.tag()),
        }
    }
}

/// Replace an entity's local mesh with a world-space result, mapping through
/// the inverse placement and re-deriving crease normals.
fn adopt_world_mesh(
    d: &mut Document,
    doc: DocId,
    entity: EntityId,
    world: &Mesh,
    key: rebuild::GeomKey,
) -> Result<(f64, usize)> {
    let transform = d
        .state
        .entities
        .get(&entity)
        .ok_or(Error::UnknownEntity { doc, entity })?
        .transform();
    let inv = mat4::inverse(&transform)
        .ok_or_else(|| Error::Invalid(format!("entity {entity} has a singular transform")))?;
    let positions: Vec<[f32; 3]> =
        world.positions.iter().map(|&p| mat4::transform_point(&inv, p)).collect();
    let mesh = boolean::crease_mesh(&positions, &world.indices);
    let volume = fillet::signed_volume(world);
    let tris = mesh.indices.len() / 3;
    let e = d.entity_mut(entity)?;
    e.mesh = mesh;
    e.geom_key = key;
    Ok((volume, tris))
}

/// Checkpoint, append a modeling command to the program, run it, and roll
/// back the whole step if it fails.
fn execute_modeling(d: &mut Document, command: &Command) -> Result<CommandResult> {
    d.checkpoint();
    append_modeling(d, command)
}

/// Append and run one modeling command against the current checkpoint.
/// The caller owns the checkpoint so several steps can undo as one action.
fn append_modeling(d: &mut Document, command: &Command) -> Result<CommandResult> {
    let step = d.state.program.len();
    d.state.program.push(command.clone());
    d.state.suppressed.remove(&step);
    d.state.step_entity_ranges.resize(step + 1, (0, 0));
    d.state.step_instance_ranges.resize(step + 1, (0, 0));
    let before_entity = d.state.next_entity;
    let before_instance = d.state.next_instance;
    d.step = Some(step);
    let result = exec(d, command);
    d.step = None;
    d.state.step_entity_ranges[step] = (before_entity, d.state.next_entity);
    d.state.step_instance_ranges[step] = (before_instance, d.state.next_instance);
    match result {
        Ok(result) => Ok(result),
        Err(e) => {
            d.rollback();
            Err(e)
        },
    }
}

/// One solid's trust report (see [`Command::Validate`]).
fn solid_validation(
    entity: &Entity,
    min_wall_mm: Option<f64>,
    settings: &print::Settings,
) -> SolidValidation {
    let world = transform_mesh(&entity.mesh, &entity.transform());
    let check = validate::check_solid(&world);
    let thin = min_wall_mm.is_some_and(|t| check.min_wall.is_some_and(|w| w < t));
    let ok = check.watertight
        && check.non_manifold_edges == 0
        && check.self_intersections == 0
        && check.volume > 0.0
        && !thin;
    let print = print::with_feature_at(
        print::analyze(&world, check.min_wall, settings),
        check.min_wall_at,
    );
    let printable = ok && print.printable;
    SolidValidation {
        entity: entity.id,
        name: entity.name.clone(),
        kind: entity.shape.kind().to_string(),
        ok,
        watertight: check.watertight,
        open_edges: check.open_edges,
        non_manifold_edges: check.non_manifold_edges,
        degenerate_tris: check.degenerate_tris,
        self_intersections: check.self_intersections,
        self_intersection_points: check.self_intersection_points,
        volume: check.volume,
        tris: check.tris,
        bbox: check.bbox,
        min_wall: check.min_wall,
        min_wall_at: check.min_wall_at,
        thin,
        printable,
        print,
        signature: validate::entity_signature(entity),
    }
}

fn validate_print_angle(name: &str, value: Option<f64>, default: f64) -> Result<f64> {
    let v = value.unwrap_or(default);
    if !v.is_finite() || !(0.0..=90.0).contains(&v) {
        return Err(Error::Invalid(format!(
            "{name} must be between 0 and 90 degrees (hint: 45 is the usual FDM overhang limit)"
        )));
    }
    Ok(v)
}

fn validate_positive(name: &str, value: Option<f64>, default: f64) -> Result<f64> {
    let v = value.unwrap_or(default);
    if !v.is_finite() || v <= 0.0 {
        return Err(Error::Invalid(format!(
            "{name} must be a finite value > 0 (hint: layer_height_mm is 0.2 for a typical FDM \
             printer)"
        )));
    }
    Ok(v)
}

fn fmt_num(v: f64) -> String {
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// One solid selected for orientation or bed layout.
fn selected_solids(
    d: &Document,
    doc: DocId,
    entities: Option<&[EntityId]>,
) -> Result<Vec<EntityId>> {
    let ids: Vec<EntityId> = match entities {
        Some(ids) => ids.to_vec(),
        None => d
            .state.entities
            .iter()
            .filter(|(_, e)| !matches!(e.shape, Shape::Sketch { .. }))
            .map(|(id, _)| *id)
            .collect(),
    };
    for id in &ids {
        let e = d
            .state.entities
            .get(id)
            .ok_or(Error::UnknownEntity { doc, entity: *id })?;
        if matches!(e.shape, Shape::Sketch { .. }) {
            return Err(Error::Invalid(format!(
                "entity {id} ('{}') is a sketch, not a printable solid (hint: extrude or revolve \
                 it first)",
                e.name
            )));
        }
    }
    Ok(ids)
}

/// Score the six machine axes plus every planar face as a candidate down
/// direction. Returning absolute rotation/translation lets the caller apply
/// the result with one `transform` command.
fn suggest_for_entity(
    e: &Entity,
    settings: &print::Settings,
    bed: [f64; 2],
    limit: usize,
) -> OrientationReport {
    let world = transform_mesh(&e.mesh, &e.transform());
    let mut directions: Vec<(Vec3, String)> = Vec::new();
    for (d, label) in [
        ([0.0, 0.0, -1.0], "machine -Z"),
        ([0.0, 0.0, 1.0], "machine +Z"),
        ([1.0, 0.0, 0.0], "machine +X"),
        ([-1.0, 0.0, 0.0], "machine -X"),
        ([0.0, 1.0, 0.0], "machine +Y"),
        ([0.0, -1.0, 0.0], "machine -Y"),
    ] {
        push_direction(&mut directions, d, label);
    }
    if let Ok(topology) = refs::topology(&world, e.id, 30.0) {
        let mut faces: Vec<_> = topology.faces.iter().collect();
        faces.sort_by(|a, b| {
            b.area
                .total_cmp(&a.area)
                .then_with(|| a.id.cmp(&b.id))
        });
        for face in faces {
            push_direction(
                &mut directions,
                face.normal,
                format!("face #{}", face.id).as_str(),
            );
        }
    }

    let current = mat4::rotation_xyz_deg(e.rotation_deg);
    let mut candidates = Vec::new();
    for (down, label) in directions {
        let Some(align) = mat4::rotation_between(down, [0.0, 0.0, -1.0]) else {
            continue;
        };
        let rotation = mat4::mul(&align, &current);
        let rotation_deg = mat4::euler_xyz_deg(&rotation);
        let oriented = transform_mesh(
            &e.mesh,
            &mat4::compose([0.0; 3], rotation_deg, e.scale),
        );
        let bbox = world_bbox(&oriented, &mat4::identity());
        let width = (bbox.max[0] - bbox.min[0]).max(0.0);
        let depth = (bbox.max[1] - bbox.min[1]).max(0.0);
        let height = (bbox.max[2] - bbox.min[2]).max(0.0);
        let translation = [
            bed[0] / 2.0 - (bbox.min[0] + bbox.max[0]) / 2.0,
            bed[1] / 2.0 - (bbox.min[1] + bbox.max[1]) / 2.0,
            -bbox.min[2],
        ];
        // Analyze with the lowest point on the bed so "contact" is real.
        let placed = transform_mesh(&oriented, &mat4::translation([0.0, 0.0, -bbox.min[2]]));
        let report = print::analyze(&placed, None, settings);
        let footprint = width * depth;
        let stable = report.first_layer.contact_area > (footprint * 0.01).max(1e-3);
        let fits_bed = width <= bed[0] + 1e-6 && depth <= bed[1] + 1e-6;
        let score = report.overhang_fraction * 100.0
            + height
            + footprint / 1000.0
            + if stable { 0.0 } else { 100.0 }
            + if fits_bed { 0.0 } else { 100.0 };
        candidates.push(OrientationCandidate {
            rank: 0,
            label,
            rotation_deg,
            translation,
            score,
            stable,
            height,
            footprint,
            contact_area: report.first_layer.contact_area,
            overhang_area: report.overhang_area,
            overhang_fraction: report.overhang_fraction,
            max_bridge_span: report.max_bridge_span,
            fits_bed,
        });
    }
    candidates.sort_by(|a, b| {
        a.score
            .total_cmp(&b.score)
            .then_with(|| a.height.total_cmp(&b.height))
            .then_with(|| a.label.cmp(&b.label))
    });
    candidates.truncate(limit);
    for (i, c) in candidates.iter_mut().enumerate() {
        c.rank = i + 1;
    }
    let best = candidates.first().cloned();
    OrientationReport {
        entity: e.id,
        name: e.name.clone(),
        best,
        candidates,
    }
}

fn push_direction(directions: &mut Vec<(Vec3, String)>, normal: Vec3, label: &str) {
    let n = edges::normalize(normal);
    if edges::dot(n, n) < 0.5 {
        return;
    }
    if directions
        .iter()
        .any(|(existing, _)| edges::dot(edges::normalize(*existing), n) > 0.9995)
    {
        return;
    }
    directions.push((normal, label.to_string()));
}

struct PlannedMove {
    entity: EntityId,
    name: String,
    from: Bbox,
    to: Bbox,
    translation: Vec3,
}

/// Pack selected solids into rows on the bed. Placement only translates;
/// rotation stays the caller's choice (use `suggest_orientation` first).
fn arrange_plans(
    d: &Document,
    doc: DocId,
    entities: Option<&[EntityId]>,
    bed: [f64; 2],
    spacing: f64,
    center: bool,
) -> Result<Vec<PlannedMove>> {
    let ids = selected_solids(d, doc, entities)?;
    let mut items: Vec<(EntityId, String, Bbox)> = Vec::with_capacity(ids.len());
    for id in ids {
        let e = d
            .state.entities
            .get(&id)
            .ok_or(Error::UnknownEntity { doc, entity: id })?;
        items.push((
            id,
            e.name.clone(),
            world_bbox(&e.mesh, &e.transform()),
        ));
    }
    // Larger footprints first reads as a shelf packer and is deterministic.
    items.sort_by(|a, b| {
        let aw = a.2.max[0] - a.2.min[0];
        let bw = b.2.max[0] - b.2.min[0];
        bw.total_cmp(&aw)
            .then_with(|| {
                let ad = a.2.max[1] - a.2.min[1];
                let bd = b.2.max[1] - b.2.min[1];
                bd.total_cmp(&ad)
            })
            .then_with(|| a.0.cmp(&b.0))
    });

    let mut x = 0.0;
    let mut y = 0.0;
    let mut row_depth = 0.0;
    let mut plans = Vec::with_capacity(items.len());
    for (id, name, from) in items {
        let w = (from.max[0] - from.min[0]).max(0.0);
        let depth = (from.max[1] - from.min[1]).max(0.0);
        if x > 0.0 && x + w > bed[0] + 1e-9 {
            x = 0.0;
            y += row_depth + spacing;
            row_depth = 0.0;
        }
        let translation = [x - from.min[0], y - from.min[1], -from.min[2]];
        let to = translate_bbox(from, translation);
        x += w + spacing;
        row_depth = row_depth.max(depth);
        plans.push(PlannedMove {
            entity: id,
            name,
            from,
            to,
            translation,
        });
    }
    if center {
        if let Some(used) = union_bbox(plans.iter().map(|p| p.to)) {
            let dx = (bed[0] - (used.max[0] - used.min[0])) / 2.0 - used.min[0];
            let dy = (bed[1] - (used.max[1] - used.min[1])) / 2.0 - used.min[1];
            for plan in &mut plans {
                plan.translation[0] += dx;
                plan.translation[1] += dy;
                plan.to = translate_bbox(plan.to, [dx, dy, 0.0]);
            }
        }
    }
    Ok(plans)
}

fn translate_bbox(b: Bbox, by: Vec3) -> Bbox {
    Bbox {
        min: [b.min[0] + by[0], b.min[1] + by[1], b.min[2] + by[2]],
        max: [b.max[0] + by[0], b.max[1] + by[1], b.max[2] + by[2]],
    }
}

fn union_bbox(items: impl Iterator<Item = Bbox>) -> Option<Bbox> {
    let mut out: Option<Bbox> = None;
    for b in items {
        out = Some(match out {
            None => b,
            Some(u) => Bbox {
                min: [u.min[0].min(b.min[0]), u.min[1].min(b.min[1]), u.min[2].min(b.min[2])],
                max: [u.max[0].max(b.max[0]), u.max[1].max(b.max[1]), u.max[2].max(b.max[2])],
            },
        });
    }
    out
}

/// One sketch's trust report: solver status and whether it can be extruded.
fn sketch_validation(entity: &Entity) -> SketchValidation {
    let Shape::Sketch {
        elements,
        constraints,
        solved,
        residual,
        dof,
        over_constrained,
        diagnostics,
        ..
    } = &entity.shape
    else {
        unreachable!("sketch_validation is only called for sketches")
    };
    let (closed_profile, loops, profile_error) = if elements.is_empty() {
        (false, 0, None)
    } else {
        match sketch::profile_loops(elements) {
            Ok(loops) => (true, loops.len(), None),
            Err(err) => (false, 0, Some(err)),
        }
    };
    SketchValidation {
        entity: entity.id,
        name: entity.name.clone(),
        ok: *solved && (elements.is_empty() || closed_profile),
        solved: *solved,
        residual: *residual,
        dof: *dof,
        elements: elements.len(),
        constraints: constraints.len(),
        over_constrained: *over_constrained,
        diagnostics: diagnostics.clone(),
        closed_profile,
        loops,
        profile_error,
        signature: validate::entity_signature(entity),
    }
}

/// Report every selector-carrying step in the program (M20). The binding was
/// captured when that step ran; this only classifies it against the stored
/// expectation, so it is read-only and never writes expectations back.
fn reference_checks(d: &Document) -> Vec<ReferenceCheck> {
    let mut out = Vec::new();
    for (step, command) in d.state.program.iter().enumerate() {
        if let Some(check) = check_reference(d, step, command) {
            out.push(check);
        }
    }
    out
}

fn check_reference(d: &Document, step: usize, command: &Command) -> Option<ReferenceCheck> {
    if d.state.suppressed.contains(&step) {
        return None;
    }
    let (entity, method, expect, bindable) = match command {
        Command::Fillet { entity, edges: Some(filter), .. } => {
            (*entity, "fillet", filter.expect.clone(), true)},
        Command::Chamfer { entity, edges: Some(filter), .. } => {
            (*entity, "chamfer", filter.expect.clone(), true)},
        Command::AddSketch {
            plane: Some(SketchPlane::Face { entity, expect, .. }),
            ..
        } => (*entity, "add_sketch", expect.clone(), true),
        Command::AddSketchCurves {
            plane: Some(SketchPlane::Face { entity, expect, .. }),
            ..
        } => (*entity, "add_sketch_curves", expect.clone(), true),
        Command::Hole { entity, .. } => (*entity, "hole", None, false),
        Command::Mirror { .. } => (0, "mirror", None, false),
        Command::Mate { .. } => (0, "mate", None, false),
        _ => return None,
    };
    // The binding was captured when the step actually ran, so a later
    // fillet/boolean that reshapes the same entity cannot make an earlier
    // selector look drifted.
    let report = d.state.reference_bindings.get(&step)?.clone();
    let entity = if method == "mirror" || method == "mate" { None } else { Some(entity) };
    let status = if report.matched == 0 {
        "missing"
    } else if report.drift.is_some() {
        "drift"
    } else if bindable && expect.is_none() {
        "unbound"
    } else if report.moved {
        "moved"
    } else if report.ambiguous {
        "ambiguous"
    } else {
        "ok"
    };
    let message = match status {
        "drift" => report.drift.as_ref().map(|d| {
            format!(
                "{method} at step {step} now binds to '{}' instead of '{}'",
                d.actual_descriptor, d.expected_descriptor
            )
        }),
        "missing" => Some(format!(
            "{method} at step {step} no longer matches any geometry (hint: re-author the selector \
             from `faces`/`edges`)"
        )),
        "moved" => Some(format!(
            "{method} at step {step} still binds to the same feature, but its geometry changed"
        )),
        "ambiguous" => Some(format!(
            "{method} at step {step} matches {} groups; the first is '{}'",
            report.matched,
            report
                .descriptors
                .first()
                .cloned()
                .unwrap_or_else(|| "unknown".into())
        )),
        _ => None,
    };
    Some(ReferenceCheck {
        step,
        method: method.into(),
        entity,
        status: status.into(),
        matched: report.matched,
        ambiguous: report.ambiguous,
        fingerprint: report.fingerprint.clone(),
        expected: expect.as_ref().map(|e| e.fingerprint.clone()),
        expected_descriptor: expect.as_ref().map(|e| e.descriptor.clone()),
        actual_descriptor: report.descriptors.first().cloned(),
        message,
    })
}

/// Roll per-entity reports up into document totals.
fn validation_totals(solids: &[SolidValidation], sketches: &[SketchValidation]) -> ValidationTotals {
    let mut totals = ValidationTotals {
        solids: solids.len(),
        sketches: sketches.len(),
        tris: 0,
        volume: 0.0,
        open_edges: 0,
        non_manifold_edges: 0,
        self_intersections: 0,
        degenerate_tris: 0,
        min_wall: None,
        bbox: None,
    };
    for s in solids {
        totals.tris += s.tris;
        totals.volume += s.volume;
        totals.open_edges += s.open_edges;
        totals.non_manifold_edges += s.non_manifold_edges;
        totals.self_intersections += s.self_intersections;
        totals.degenerate_tris += s.degenerate_tris;
        if let Some(wall) = s.min_wall {
            totals.min_wall = Some(totals.min_wall.map_or(wall, |m: f64| m.min(wall)));
        }
        totals.bbox = Some(match totals.bbox {
            None => s.bbox,
            Some(b) => Bbox {
                min: [b.min[0].min(s.bbox.min[0]), b.min[1].min(s.bbox.min[1]), b.min[2].min(s.bbox.min[2])],
                max: [b.max[0].max(s.bbox.max[0]), b.max[1].max(s.bbox.max[1]), b.max[2].max(s.bbox.max[2])],
            },
        });
    }
    totals
}

/// Compact entity description for a scene diff.
fn entity_summary(entity: &Entity) -> EntitySummary {
    let is_sketch = matches!(entity.shape, Shape::Sketch { .. });
    let transform = entity.transform();
    EntitySummary {
        entity: entity.id,
        name: entity.name.clone(),
        kind: entity.shape.kind().to_string(),
        signature: validate::entity_signature(entity),
        volume: if is_sketch {
            None
        } else {
            Some(fillet::signed_volume(&transform_mesh(&entity.mesh, &transform)))
        },
        tris: if is_sketch { None } else { Some(entity.mesh.indices.len() / 3) },
        world_bbox: world_bbox(&entity.mesh, &transform),
    }
}

/// Build the full revision comparison (the `diff_scene` command body).
fn diff_documents(
    doc: DocId,
    current: &Document,
    baseline: &Document,
    against: Option<DocId>,
    against_name: String,
) -> SceneDiffReport {
    use std::collections::BTreeSet;

    let current_signature = validate::scene_signature(&current.state.entities);
    let baseline_signature = validate::scene_signature(&baseline.state.entities);

    let mut added = Vec::new();
    let mut removed = Vec::new();
    let mut modified = Vec::new();
    let mut unchanged = 0usize;

    for (id, e) in &current.state.entities {
        let Some(b) = baseline.state.entities.get(id) else {
            added.push(entity_summary(e));
            continue;
        };
        let from_sig = validate::entity_signature(b);
        let to_sig = validate::entity_signature(e);
        if from_sig == to_sig {
            unchanged += 1;
            continue;
        }
        let mut changed = Vec::new();
        if b.name != e.name {
            changed.push("name".to_string());
        }
        if b.color != e.color {
            changed.push("color".to_string());
        }
        if b.shape.kind() != e.shape.kind() {
            changed.push("kind".to_string());
        }
        if b.translation != e.translation {
            changed.push("translation".to_string());
        }
        if b.rotation_deg != e.rotation_deg {
            changed.push("rotation_deg".to_string());
        }
        if b.scale != e.scale {
            changed.push("scale".to_string());
        }
        if !mesh_eq(&b.mesh, &e.mesh) {
            changed.push("mesh".to_string());
        }
        if !sketch_eq(&b.shape, &e.shape) {
            changed.push("sketch".to_string());
        }
        modified.push(EntityChange {
            entity: *id,
            changed,
            from: EntitySummary {
                entity: b.id,
                name: b.name.clone(),
                kind: b.shape.kind().to_string(),
                signature: from_sig,
                volume: if matches!(b.shape, Shape::Sketch { .. }) {
                    None
                } else {
                    Some(fillet::signed_volume(&transform_mesh(&b.mesh, &b.transform())))
                },
                tris: if matches!(b.shape, Shape::Sketch { .. }) {
                    None
                } else {
                    Some(b.mesh.indices.len() / 3)
                },
                world_bbox: world_bbox(&b.mesh, &b.transform()),
            },
            to: entity_summary(e),
        });
    }
    for (id, b) in &baseline.state.entities {
        if !current.state.entities.contains_key(id) {
            removed.push(entity_summary(b));
        }
    }

    let names: BTreeSet<&String> = current.state.params.keys().chain(baseline.state.params.keys()).collect();
    let mut parameters = Vec::new();
    for name in names {
        let from = baseline.state.params.get(name).map(|p| p.value);
        let to = current.state.params.get(name).map(|p| p.value);
        if from != to {
            parameters.push(ParameterChange { name: name.clone(), from, to });
        }
    }

    let commands_from = baseline.state.program.len();
    let commands_to = current.state.program.len();
    let program_changed = canonical_program(&baseline.state.program) != canonical_program(&current.state.program);
    let references = reference_changes(current, baseline);
    let changed = !added.is_empty()
        || !removed.is_empty()
        || !modified.is_empty()
        || !parameters.is_empty()
        || program_changed
        || !references.is_empty();

    SceneDiffReport {
        doc,
        against,
        against_name,
        changed,
        scene_signature: current_signature,
        against_signature: baseline_signature,
        added,
        removed,
        modified,
        unchanged,
        parameters,
        program_changed,
        commands_from,
        commands_to,
        references,
    }
}

/// Selectors whose binding moved between two revisions. Steps are matched by
/// index and method; a reordered program simply stops comparing there.
fn reference_changes(current: &Document, baseline: &Document) -> Vec<ReferenceChange> {
    let mut out = Vec::new();
    for (step, command) in current.state.program.iter().enumerate() {
        let Some(before_command) = baseline.state.program.get(step) else { continue };
        if method_name(command) != method_name(before_command) {
            continue;
        }
        let Some(now) = check_reference(current, step, command) else { continue };
        let Some(before) = check_reference(baseline, step, before_command) else { continue };
        if now.fingerprint == before.fingerprint && now.matched == before.matched {
            continue;
        }
        out.push(ReferenceChange {
            step,
            method: now.method.clone(),
            entity: now.entity,
            from_fingerprint: before.fingerprint,
            to_fingerprint: now.fingerprint,
            from_descriptor: before.actual_descriptor,
            to_descriptor: now.actual_descriptor,
            matched_from: before.matched,
            matched_to: now.matched,
        });
    }
    out
}

/// Method name of a modeling command, used to pair selectors across
/// revisions.
fn method_name(command: &Command) -> &'static str {
    match command {
        Command::Fillet { .. } => "fillet",
        Command::Chamfer { .. } => "chamfer",
        Command::AddSketch { .. } => "add_sketch",
        Command::AddSketchCurves { .. } => "add_sketch_curves",
        Command::Hole { .. } => "hole",
        Command::Mirror { .. } => "mirror",
        Command::Mate { .. } => "mate",
        _ => "",}}

/// Mesh equality for diffing: positions and indices, bit for bit. Normals
/// are derived from those and are intentionally ignored.
fn mesh_eq(a: &Mesh, b: &Mesh) -> bool {
    a.indices == b.indices
        && a.positions.len() == b.positions.len()
        && a.positions.iter().zip(&b.positions).all(|(p, q)| {
            p[0].to_bits() == q[0].to_bits()
                && p[1].to_bits() == q[1].to_bits()
                && p[2].to_bits() == q[2].to_bits()
        })
}

/// Whether the non-placement content of two shapes differs. Solids are
/// covered by the mesh comparison; this catches sketch elements, constraints
/// and solver status.
fn sketch_eq(a: &Shape, b: &Shape) -> bool {
    match (a, b) {
        (
            Shape::Sketch { elements: ea, constraints: ca, solved: sa, residual: ra, dof: da, .. },
            Shape::Sketch { elements: eb, constraints: cb, solved: sb, residual: rb, dof: db, .. },
        ) => {
            ea == eb
                && ca == cb
                && sa == sb
                && ra.to_bits() == rb.to_bits()
                && da == db
        },
        (Shape::Sketch { .. }, _) | (_, Shape::Sketch { .. }) => false,
        _ => true,
    }
}

/// Serialize a program with doc ids normalized, for an order-sensitive but
/// id-independent comparison.
fn canonical_program(program: &[Command]) -> String {
    let mut normalized = program.to_vec();
    for cmd in &mut normalized {
        cmd.set_doc(1);
    }
    serde_json::to_string(&normalized).unwrap_or_default()
}

/// Execute one *modeling* command against a document. Used by the live
/// path and by replay — never checkpoints on its own.
fn exec(d: &mut Document, command: &Command) -> Result<CommandResult> {
    match command {
        Command::AddBox { doc, name, center, size, color } => {
            let center = d.resolve3(center)?;
            let size = d.resolve3(size)?;
            if size.iter().any(|&s| s <= 0.0) {
                return Err(Error::Invalid("box size components must be > 0".into()));
            }
            add_entity(d, *doc, name.clone(), Shape::Box { size }, center, [0.0; 3], [1.0; 3], *color)
        },

        Command::AddSphere { doc, name, center, radius, segments, color } => {
            let center = d.resolve3(center)?;
            let radius = d.resolve(radius)?;
            if radius <= 0.0 {
                return Err(Error::Invalid("sphere radius must be > 0".into()));
            }
            let segments = segments.unwrap_or(DEFAULT_SEGMENTS).max(3);
            add_entity(
                d,
                *doc,
                name.clone(),
                Shape::Sphere { radius, segments },
                center,
                [0.0; 3],
                [1.0; 3],
                *color,
            )
        },

        Command::AddCylinder { doc, name, center, radius, height, segments, color } => {
            let center = d.resolve3(center)?;
            let radius = d.resolve(radius)?;
            let height = d.resolve(height)?;
            if radius <= 0.0 || height <= 0.0 {
                return Err(Error::Invalid("cylinder radius and height must be > 0".into()));
            }
            let segments = segments.unwrap_or(DEFAULT_SEGMENTS).max(3);
            add_entity(
                d,
                *doc,
                name.clone(),
                Shape::Cylinder { radius, height, segments },
                center,
                [0.0; 3],
                [1.0; 3],
                *color,
            )
        },

        Command::AddMesh { doc, name, positions, indices, smooth_angle_deg, color } => {
            let angle = smooth_angle_deg.unwrap_or(mesh_import::DEFAULT_SMOOTH_ANGLE_DEG);
            let key = rebuild::add_mesh_key(positions, indices, angle);
            let cached = d.cached_geometry(key, |_| {
                let (mesh, _cleaned) = mesh_import::build(positions, indices, angle)?;
                // Follow the engine convention: bake the mesh around its
                // origin and let the translation restore its world position.
                let (mesh, center) = recenter(&mesh);
                Ok(rebuild::CachedGeometry {
                    mesh,
                    center: Some(center),
                    ..Default::default()
                })
            })?;
            let id = d.next_entity();
            let entity = Entity {
                id,
                name: name.clone(),
                shape: Shape::Mesh,
                mesh: cached.mesh,
                translation: cached.center.unwrap_or([0.0; 3]),
                rotation_deg: [0.0; 3],
                scale: [1.0; 3],
                color: color.unwrap_or([0.7, 0.72, 0.75, 1.0]),
                geom_key: key,
            };
            let mesh = entity.mesh.clone();
            d.state.entities.insert(id, entity);
            Ok(CommandResult::EntityCreated { doc: *doc, entity: id, mesh, reference: None })
        },

        Command::Transform { doc, entity, translation, rotation_deg, scale } => {
            let translation = translation.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let rotation_deg = rotation_deg.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let scale = scale.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let e = d.entity_mut(*entity)?;
            if let Some(t) = translation {
                e.translation = t;
            }
            if let Some(r) = rotation_deg {
                e.rotation_deg = r;
            }
            if let Some(s) = scale {
                e.scale = s;
            }
            let is_sketch = matches!(e.shape, Shape::Sketch { .. });
            if is_sketch {
                // Solids built from the sketch follow its placement.
                d.after_sketch_change(*doc, *entity)?;
            }
            Ok(CommandResult::Transformed { doc: *doc, entity: *entity })
        },

        Command::SetColor { doc, entity, color } => {
            d.entity_mut(*entity)?.color = *color;
            Ok(CommandResult::Transformed { doc: *doc, entity: *entity })
        },

        Command::SetMaterial {
            doc,
            entity,
            material,
            density_g_cm3,
            cost_per_kg,
        } => {
            let spec = print::resolve_material(material, *density_g_cm3, *cost_per_kg)?;
            {
                let e = d
                    .state.entities
                    .get(entity)
                    .ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                ensure_solid(e, "set_material")?;
            }
            d.state.materials.insert(*entity, spec.clone());
            Ok(CommandResult::MaterialSet {
                doc: *doc,
                entity: *entity,
                material: spec,
            })
        },

        Command::Boolean { doc, op, entities, name, color } => {
            if entities.len() < 2 {
                return Err(Error::Invalid(format!(
                    "boolean {} needs at least 2 entity ids (got {}; hint: create the operand solids first, then reference their ids)",
                    op.as_str(),
                    entities.len()
                )));
            }
            // The operands' content keys plus their placements determine the
            // result; record them before touching the kernel so a cache hit can
            // skip the world-space transforms and the boolean entirely.
            let inputs: Vec<(rebuild::GeomKey, Vec3, Vec3, Vec3)> = entities
                .iter()
                .map(|&eid| {
                    let e = d
                        .state.entities
                        .get(&eid)
                        .ok_or(Error::UnknownEntity { doc: *doc, entity: eid })?;
                    Ok((e.geom_key, e.translation, e.rotation_deg, e.scale))
                })
                .collect::<Result<Vec<_>>>()?;
            let key = rebuild::boolean_key(*op, &inputs);

            // Gather operands in *world space*: local mesh through the
            // entity's model matrix. Color and name inherit from the
            // first operand unless overridden.
            let source_color = entities
                .iter()
                .find_map(|eid| d.state.entities.get(eid).map(|e| e.color));
            let cached = d.cached_geometry(key, |d| {
                let mut world: Vec<Mesh> = Vec::with_capacity(entities.len());
                for &eid in entities {
                    let e = d
                        .state.entities
                        .get(&eid)
                        .ok_or(Error::UnknownEntity { doc: *doc, entity: eid })?;
                    world.push(transform_mesh(&e.mesh, &e.transform()));
                }
                let result = boolean::boolean(*op, &world)?;
                // Bake the result centered on its bounding-box center so the
                // entity follows the usual "geometry local, transform places"
                // convention.
                let (mesh, center) = recenter(&result);
                Ok(rebuild::CachedGeometry {
                    mesh,
                    volume: None,
                    edges: None,
                    center: Some(center),
                })
            })?;

            let center = cached.center.unwrap_or([0.0; 3]);
            let id = d.next_entity();
            let entity = Entity {
                id,
                name: name.clone().unwrap_or_else(|| op.as_str().to_string()),
                shape: Shape::Boolean { op: *op, entities: entities.clone() },
                mesh: cached.mesh,
                translation: center,
                rotation_deg: [0.0; 3],
                scale: [1.0; 3],
                color: color.unwrap_or(source_color.unwrap_or([0.7, 0.72, 0.75, 1.0])),
                geom_key: key,
            };
            let mesh = entity.mesh.clone();
            d.state.entities.insert(id, entity);
            Ok(CommandResult::EntityCreated { doc: *doc, entity: id, mesh, reference: None })
        },

        Command::Fillet { doc, entity, radius, radius_end, extent, edges, min_angle_deg } => {
            let radius = d.resolve(radius)?;
            let radius_end = match radius_end {
                Some(v) => d.resolve(v)?,
                None => radius,
            };
            reshape(
                d,
                *doc,
                *entity,
                fillet::Kind::Fillet { radius, radius_end },
                edges.as_ref(),
                *min_angle_deg,
                *extent,
            )
        },

        Command::Chamfer { doc, entity, distance, distance2, edges, min_angle_deg } => {
            let distance = d.resolve(distance)?;
            let d2 = match distance2 {
                Some(v) => d.resolve(v)?,
                None => distance,
            };
            reshape(
                d,
                *doc,
                *entity,
                fillet::Kind::Chamfer { d1: distance, d2 },
                edges.as_ref(),
                *min_angle_deg,
                None,
            )
        },

        Command::Split { doc, entity, plane, name, color } => {
            let frame = resolve_work_plane(d, Some(plane))?;
            let (world, input_key) = {
                let e = d.state.entities.get(entity).ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                if matches!(e.shape, Shape::Sketch { .. }) {
                    return Err(Error::Invalid(format!(
                        "entity {entity} is a sketch; split applies to printable solids"
                    )));
                }
                (transform_mesh(&e.mesh, &e.transform()), e.geom_key)
            };
            let (plus, minus) = crate::split::split(&world, frame.origin, frame.normal)?;
            if plus.positions.is_empty() || minus.positions.is_empty() {
                return Err(Error::Invalid(
                    "the split plane does not cut the solid (hint: pass a plane that crosses it)"
                        .into(),
                ));
            }
            let key = rebuild::edit_key(input_key, "split", &[frame.origin[0], frame.origin[1], frame.origin[2], frame.normal[0], frame.normal[1], frame.normal[2]]);
            let (volume, _) = adopt_world_mesh(d, *doc, *entity, &plus, key)?;
            let other_volume = fillet::signed_volume(&minus);
            let (mesh, center) = recenter(&minus);
            let new_name = name
                .clone()
                .unwrap_or_else(|| {
                    d.state.entities.get(entity).map(|e| format!("{}-", e.name)).unwrap_or_else(|| "split".into())
                });
            let id = d.next_entity();
            d.state.entities.insert(
                id,
                Entity {
                    id,
                    name: new_name,
                    shape: Shape::Mesh,
                    mesh,
                    translation: center,
                    rotation_deg: [0.0; 3],
                    scale: [1.0; 3],
                    color: color.unwrap_or_else(|| {
                        d.state.entities.get(entity).map(|e| e.color).unwrap_or([0.72, 0.74, 0.78, 1.0])
                    }),
                    geom_key: key,
                },
            );
            Ok(CommandResult::SolidSplit {
                doc: *doc,
                entity: *entity,
                other: id,
                volume,
                other_volume,
            })
        },

        Command::OffsetSolid { doc, entity, distance } => {
            let distance = d.resolve(distance)?;
            let (world, input_key) = {
                let e = d.state.entities.get(entity).ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                if matches!(e.shape, Shape::Sketch { .. }) {
                    return Err(Error::Invalid(format!(
                        "entity {entity} is a sketch; offset_solid applies to solids"
                    )));
                }
                (transform_mesh(&e.mesh, &e.transform()), e.geom_key)
            };
            let result = crate::solid_edit::offset(&world, distance)?;
            let key = rebuild::edit_key(input_key, "offset", &[distance]);
            let (volume, tris) = adopt_world_mesh(d, *doc, *entity, &result, key)?;
            Ok(CommandResult::SolidModified {
                doc: *doc,
                entity: *entity,
                operation: "offset".into(),
                volume,
                tris,
                mesh: d.state.entities[entity].mesh.clone(),
            })
        },

        Command::Draft { doc, entity, angle_deg, plane } => {
            let angle = d.resolve(angle_deg)?;
            let frame = resolve_work_plane(d, plane.as_ref())?;
            let (world, input_key) = {
                let e = d.state.entities.get(entity).ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                if matches!(e.shape, Shape::Sketch { .. }) {
                    return Err(Error::Invalid(format!(
                        "entity {entity} is a sketch; draft applies to solids"
                    )));
                }
                (transform_mesh(&e.mesh, &e.transform()), e.geom_key)
            };
            let result = crate::solid_edit::draft(&world, angle, frame.origin, frame.normal)?;
            let key = rebuild::edit_key(
                input_key,
                "draft",
                &[angle, frame.origin[0], frame.origin[1], frame.origin[2], frame.normal[0], frame.normal[1], frame.normal[2]],
            );
            let (volume, tris) = adopt_world_mesh(d, *doc, *entity, &result, key)?;
            Ok(CommandResult::SolidModified {
                doc: *doc,
                entity: *entity,
                operation: "draft".into(),
                volume,
                tris,
                mesh: d.state.entities[entity].mesh.clone(),
            })
        },

        Command::Thicken { doc, sketch, thickness, name, color } => {
            let thickness = d.resolve(thickness)?;
            if thickness.abs() < 1e-9 {
                return Err(Error::Invalid("thicken thickness must be non-zero".into()));
            }
            let (loops, (translation, rotation_deg, scale)) = sketch_profile(d, *doc, *sketch)?;
            let key = rebuild::extrude_key(&loops, thickness);
            let cached = d.cached_geometry(key, |_| {
                let (mesh, volume) = solid::extrude(&loops, thickness)?;
                Ok(rebuild::CachedGeometry {
                    mesh,
                    volume: Some(volume),
                    edges: None,
                    center: None,
                })
            })?;
            let volume = cached.volume.unwrap_or(0.0);
            let tris = cached.mesh.indices.len() / 3;
            let id = d.next_entity();
            d.state.entities.insert(
                id,
                Entity {
                    id,
                    name: name.clone().unwrap_or_else(|| "thicken".into()),
                    shape: Shape::Thicken { sketch: *sketch, thickness },
                    mesh: cached.mesh,
                    translation,
                    rotation_deg,
                    scale,
                    color: color.unwrap_or([0.72, 0.74, 0.78, 1.0]),
                    geom_key: key,
                },
            );
            Ok(CommandResult::SolidBuilt { doc: *doc, entity: id, kind: "thicken".into(), volume, tris })
        },

        Command::Rib { doc, sketch, thickness, distance, entity, name, color } => {
            let thickness = d.resolve(thickness)?;
            let distance = d.resolve(distance)?;
            if thickness <= 0.0 || distance.abs() < 1e-9 {
                return Err(Error::Invalid(
                    "rib needs a positive thickness and a non-zero distance".into(),
                ));
            }
            let (elements, (translation, rotation_deg, scale)) = {
                let e = d.state.entities.get(sketch).ok_or(Error::UnknownEntity { doc: *doc, entity: *sketch })?;
                match &e.shape {
                    Shape::Sketch { elements, .. } => (
                        elements.clone(),
                        (e.translation, e.rotation_deg, e.scale),
                    ),
                    _ => return Err(Error::Invalid(format!(
                        "entity {sketch} is not a sketch (hint: rib takes a sketch)"
                    ))),
                }
            };
            let loops = sketch::rib_loops(&elements, thickness).map_err(Error::Invalid)?;
            if loops.is_empty() {
                return Err(Error::Invalid(
                    "rib sketch has no printable lines or curves to thicken".into(),
                ));
            }
            let (scaled, _) = solid::extrude(&loops, distance)?;
            let mut world = Mesh::default();
            let m = mat4::compose(translation, rotation_deg, scale);
            world.positions = scaled.positions.iter().map(|&p| mat4::transform_point(&m, p)).collect();
            world.normals = scaled
                .normals
                .iter()
                .map(|&n| {
                    let v = mat4::transform_direction(&m, [n[0] as f64, n[1] as f64, n[2] as f64]);
                    [v[0] as f32, v[1] as f32, v[2] as f32]
                })
                .collect();
            world.indices = scaled.indices.clone();
            let key = rebuild::edit_key(rebuild::sketch_key(&elements), "rib", &[thickness, distance]);
            if let Some(target) = entity {
                let (target_world, target_key) = {
                    let e = d.state.entities.get(target).ok_or(Error::UnknownEntity { doc: *doc, entity: *target })?;
                    (transform_mesh(&e.mesh, &e.transform()), e.geom_key)
                };
                let merged = boolean::boolean(BooleanOp::Union, &[target_world, world])?;
                let new_key = rebuild::edit_key(target_key, "rib-union", &[thickness, distance]);
                let (volume, tris) = adopt_world_mesh(d, *doc, *target, &merged, new_key)?;
                return Ok(CommandResult::SolidModified {
                    doc: *doc,
                    entity: *target,
                    operation: "rib".into(),
                    volume,
                    tris,
                    mesh: d.state.entities[target].mesh.clone(),
                });
            }
            let (mesh, center) = recenter(&world);
            let volume = fillet::signed_volume(&world);
            let tris = mesh.indices.len() / 3;
            let id = d.next_entity();
            d.state.entities.insert(
                id,
                Entity {
                    id,
                    name: name.clone().unwrap_or_else(|| "rib".into()),
                    shape: Shape::Mesh,
                    mesh,
                    translation: center,
                    rotation_deg: [0.0; 3],
                    scale: [1.0; 3],
                    color: color.unwrap_or([0.72, 0.74, 0.78, 1.0]),
                    geom_key: key,
                },
            );
            Ok(CommandResult::SolidBuilt { doc: *doc, entity: id, kind: "rib".into(), volume, tris })
        },

        Command::Emboss { doc, entity, sketch, height, engrave } => {
            let height = d.resolve(height)?;
            if height <= 0.0 {
                return Err(Error::Invalid("emboss height must be positive".into()));
            }
            let (loops, (st, sr, ss)) = sketch_profile(d, *doc, *sketch)?;
            let (cutter, _) = solid::extrude(&loops, if *engrave { -height } else { height })?;
            let m = mat4::compose(st, sr, ss);
            let mut world = Mesh::default();
            world.positions = cutter.positions.iter().map(|&p| mat4::transform_point(&m, p)).collect();
            world.normals = cutter.normals.iter().map(|&n| {
                    let v = mat4::transform_direction(&m, [n[0] as f64, n[1] as f64, n[2] as f64]);
                    [v[0] as f32, v[1] as f32, v[2] as f32]
                }).collect();
            world.indices = cutter.indices.clone();
            let (body, input_key) = {
                let e = d.state.entities.get(entity).ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                if matches!(e.shape, Shape::Sketch { .. }) {
                    return Err(Error::Invalid(format!(
                        "entity {entity} is a sketch; emboss needs a solid target"
                    )));
                }
                (transform_mesh(&e.mesh, &e.transform()), e.geom_key)
            };
            let op = if *engrave { BooleanOp::Difference } else { BooleanOp::Union };
            let result = boolean::boolean(op, &[body, world])?;
            let key = rebuild::edit_key(input_key, if *engrave { "engrave" } else { "emboss" }, &[height]);
            let (volume, tris) = adopt_world_mesh(d, *doc, *entity, &result, key)?;
            Ok(CommandResult::SolidModified {
                doc: *doc,
                entity: *entity,
                operation: if *engrave { "engrave".into() } else { "emboss".into() },
                volume,
                tris,
                mesh: d.state.entities[entity].mesh.clone(),
            })
        },

        // --- sketches -------------------------------------------------------

        Command::AddSketch { doc, name, plane } => {
            let (translation, rotation_deg, reference) = match plane {
                Some(plane) => resolve_sketch_plane(d, *doc, plane)?,
                None => ([0.0; 3], [0.0; 3], None),
            };
            if let Some(report) = &reference {
                d.record_reference(report);
            }
            let id = d.next_entity();
            let shape = Shape::Sketch {
                elements: Vec::new(),
                constraints: Vec::new(),
                next_element: 1,
                next_constraint: 1,
                solved: true,
                residual: 0.0,
                dof: 0,
                over_constrained: false,
                diagnostics: Vec::new(),
            };
            let entity = Entity {
                id,
                name: name.clone(),
                shape,
                mesh: sketch::display_mesh(&[]),
                translation,
                rotation_deg,
                scale: [1.0; 3],
                color: [0.15, 0.55, 0.85, 1.0],
                geom_key: rebuild::sketch_key(&[]),
            };
            let mesh = entity.mesh.clone();
            d.state.entities.insert(id, entity);
            if let Some(report) = &reference {
                bind_face_expect(d, report);
            }
            Ok(CommandResult::EntityCreated { doc: *doc, entity: id, mesh, reference })
        },

        Command::AddSketchLine { doc, sketch, p1, p2, construction } => {
            let id = {
                let (p1, p2) = ([d.resolve(&p1[0])?, d.resolve(&p1[1])?], [d.resolve(&p2[0])?, d.resolve(&p2[1])?]);
                let (elements, _, next_element, ..) = sketch_parts(d, *sketch)?;
                let id = *next_element;
                *next_element += 1;
                elements.push(SketchElement::Line { id, p1, p2, construction: *construction });
                id
            };
            refresh_sketch(d, *doc, *sketch)?;
            Ok(sketch_result(SketchOutcome::Element(*doc, *sketch, id)))
        },

        Command::AddSketchCircle { doc, sketch, center, radius, construction } => {
            let id = {
                let (center, radius) = ([d.resolve(&center[0])?, d.resolve(&center[1])?], d.resolve(radius)?);
                if !radius.is_finite() || radius <= 0.0 {
                    return Err(Error::Invalid(format!("circle radius must be positive (got {radius})")));
                }
                let (elements, _, next_element, ..) = sketch_parts(d, *sketch)?;
                let id = *next_element;
                *next_element += 1;
                elements.push(SketchElement::Circle { id, center, radius, construction: *construction });
                id
            };
            refresh_sketch(d, *doc, *sketch)?;
            Ok(sketch_result(SketchOutcome::Element(*doc, *sketch, id)))
        },

        Command::AddSketchArc { doc, sketch, center, radius, start_deg, end_deg, construction } => {
            let id = {
                let center = [d.resolve(&center[0])?, d.resolve(&center[1])?];
                let radius = d.resolve(radius)?;
                let start_deg = d.resolve(start_deg)?;
                let end_deg = d.resolve(end_deg)?;
                if !radius.is_finite() || radius <= 0.0 {
                    return Err(Error::Invalid(format!("arc radius must be positive (got {radius})")));
                }
                if !start_deg.is_finite() || !end_deg.is_finite() {
                    return Err(Error::Invalid("arc angles must be finite degrees".into()));
                }
                if ((end_deg - start_deg) % 360.0).abs() < 1e-9 {
                    return Err(Error::Invalid(
                        "arc start and end angles are the same; use add_sketch_circle for a full circle".into(),
                    ));
                }
                let (elements, _, next_element, ..) = sketch_parts(d, *sketch)?;
                let id = *next_element;
                *next_element += 1;
                elements.push(SketchElement::Arc {
                    id,
                    center,
                    radius,
                    start_deg,
                    end_deg,
                    construction: *construction,
                });
                id
            };
            refresh_sketch(d, *doc, *sketch)?;
            Ok(sketch_result(SketchOutcome::Element(*doc, *sketch, id)))
        },

        Command::AddSketchSpline { doc, sketch, points, closed, construction } => {
            let id = {
                let mut resolved = Vec::with_capacity(points.len());
                for p in points {
                    resolved.push([d.resolve(&p[0])?, d.resolve(&p[1])?]);
                }
                if resolved.len() < 2 {
                    return Err(Error::Invalid(
                        "a spline needs at least 2 points (3 when closed)".into(),
                    ));
                }
                if *closed && resolved.len() < 3 {
                    return Err(Error::Invalid(
                        "a closed spline needs at least 3 points".into(),
                    ));
                }
                let (elements, _, next_element, ..) = sketch_parts(d, *sketch)?;
                let id = *next_element;
                *next_element += 1;
                elements.push(SketchElement::Spline {
                    id,
                    points: resolved,
                    closed: *closed,
                    construction: *construction,
                });
                id
            };
            refresh_sketch(d, *doc, *sketch)?;
            Ok(sketch_result(SketchOutcome::Element(*doc, *sketch, id)))
        },

        Command::AddSketchEllipse {
            doc,
            sketch,
            center,
            rx,
            ry,
            rotation_deg,
            start_deg,
            end_deg,
            construction,
        } => {
            let id = {
                let center = [d.resolve(&center[0])?, d.resolve(&center[1])?];
                let rx = d.resolve(rx)?;
                let ry = d.resolve(ry)?;
                let rotation_deg = match rotation_deg {
                    Some(v) => d.resolve(v)?,
                    None => 0.0,
                };
                let start_deg = match start_deg {
                    Some(v) => Some(d.resolve(v)?),
                    None => None,
                };
                let end_deg = match end_deg {
                    Some(v) => Some(d.resolve(v)?),
                    None => None,
                };
                if start_deg.is_some() != end_deg.is_some() {
                    return Err(Error::Invalid(
                        "ellipse arc needs both start_deg and end_deg (or neither for a full ellipse)"
                            .into(),
                    ));
                }
                if !(rx.is_finite() && ry.is_finite()) || rx.abs() <= 0.0 || ry.abs() <= 0.0 {
                    return Err(Error::Invalid(
                        "ellipse radii must be finite and non-zero (rx > 0, ry > 0)".into(),
                    ));
                }
                let (elements, _, next_element, ..) = sketch_parts(d, *sketch)?;
                let id = *next_element;
                *next_element += 1;
                elements.push(SketchElement::Ellipse {
                    id,
                    center,
                    rx,
                    ry,
                    rotation_deg,
                    start_deg,
                    end_deg,
                    construction: *construction,
                });
                id
            };
            refresh_sketch(d, *doc, *sketch)?;
            Ok(sketch_result(SketchOutcome::Element(*doc, *sketch, id)))
        },

        Command::AddSketchPoint { doc, sketch, point, construction } => {
            let id = {
                let point = [d.resolve(&point[0])?, d.resolve(&point[1])?];
                let (elements, _, next_element, ..) = sketch_parts(d, *sketch)?;
                let id = *next_element;
                *next_element += 1;
                elements.push(SketchElement::Point { id, point, construction: *construction });
                id
            };
            refresh_sketch(d, *doc, *sketch)?;
            Ok(sketch_result(SketchOutcome::Element(*doc, *sketch, id)))
        },

        Command::AddSketchText {
            doc,
            sketch,
            text,
            origin,
            height,
            stroke,
            rotation_deg,
            construction,
        } => {
            let origin = [d.resolve(&origin[0])?, d.resolve(&origin[1])?];
            let height = d.resolve(height)?;
            let stroke = match stroke {
                Some(v) => d.resolve(v)?,
                None => height / 8.0,
            };
            let rotation_deg = match rotation_deg {
                Some(v) => d.resolve(v)?,
                None => 0.0,
            };
            let created = {
                let (elements, _, next_element, ..) = sketch_parts(d, *sketch)?;
                let shapes = crate::text::text_loops(text, height, stroke, origin, rotation_deg)
                    .map_err(Error::Invalid)?;
                let mut created = Vec::new();
                for loop_points in shapes {
                    for i in 0..loop_points.len() {
                        let id = *next_element;
                        *next_element += 1;
                        elements.push(SketchElement::Line {
                            id,
                            p1: loop_points[i],
                            p2: loop_points[(i + 1) % loop_points.len()],
                            construction: *construction,
                        });
                        created.push(id);
                    }
                }
                created
            };
            refresh_sketch(d, *doc, *sketch)?;
            Ok(CommandResult::SketchEdited {
                doc: *doc,
                sketch: *sketch,
                created,
                removed: Vec::new(),
                modified: Vec::new(),
                solved: true,
                residual: 0.0,
                dof: 0,
                diagnostics: Vec::new(),
            })
        },

        Command::SketchFillet { doc, sketch, at, radius } => {
            let at = [d.resolve(&at[0])?, d.resolve(&at[1])?];
            let radius = d.resolve(radius)?;
            let (edit, lines) = {
                let (elements, constraints, next_element, ..) = sketch_parts(d, *sketch)?;
                let (edit, lines) = sketch::fillet_corner(elements, next_element, at, radius)
                    .map_err(Error::Invalid)?;
                // A coincident (or other) constraint that pinned the old
                // corner would immediately undo the trim.
                constraints.retain(|c| {
                    !c.refs.iter().any(|r| {
                        lines.iter().any(|(id, p)| r.element == *id && r.point == Some(*p))
                    })
                });
                (edit, lines)
            };
            let _ = lines;
            refresh_sketch(d, *doc, *sketch)?;
            Ok(edited_result(d, *doc, *sketch, edit))
        },

        Command::SketchChamfer { doc, sketch, at, distance } => {
            let at = [d.resolve(&at[0])?, d.resolve(&at[1])?];
            let distance = d.resolve(distance)?;
            let edit = {
                let (elements, constraints, next_element, ..) = sketch_parts(d, *sketch)?;
                let (edit, lines) = sketch::chamfer_corner(elements, next_element, at, distance)
                    .map_err(Error::Invalid)?;
                constraints.retain(|c| {
                    !c.refs.iter().any(|r| {
                        lines.iter().any(|(id, p)| r.element == *id && r.point == Some(*p))
                    })
                });
                edit
            };
            refresh_sketch(d, *doc, *sketch)?;
            Ok(edited_result(d, *doc, *sketch, edit))
        },

        Command::SketchPattern { doc, sketch, elements: selected, kind } => {
            let (count, spacing, circular) = match kind {
                wright_protocol::SketchPatternKind::Linear { direction, spacing, count } => {
                    let dir = [d.resolve(&direction[0])?, d.resolve(&direction[1])?];
                    if (dir[0] * dir[0] + dir[1] * dir[1]).sqrt() <= 1e-12 {
                        return Err(Error::Invalid(
                            "sketch pattern direction must be non-zero".into(),
                        ));
                    }
                    let len = (dir[0] * dir[0] + dir[1] * dir[1]).sqrt();
                    let spacing = d.resolve(spacing)?;
                    let count = validate_count(d.resolve(count)?)?;
                    (
                        count,
                        [dir[0] / len * spacing, dir[1] / len * spacing],
                        None,
                    )
                },
                wright_protocol::SketchPatternKind::Circular { center, angle_deg, count } => {
                    let center = match center {
                        Some(c) => [d.resolve(&c[0])?, d.resolve(&c[1])?],
                        None => [0.0, 0.0],
                    };
                    let angle = d.resolve(angle_deg)?;
                    let count = validate_count(d.resolve(count)?)?;
                    (count, [0.0, 0.0], Some((center, angle)))
                },
            };
            if selected.is_empty() {
                return Err(Error::Invalid(
                    "sketch pattern needs at least one element id (hint: get_scene lists them)"
                        .into(),
                ));
            }
            let (created, modified) = {
                let (elements, constraints, next_element, next_constraint, ..) =
                    sketch_parts(d, *sketch)?;
                for id in selected {
                    if !elements.iter().any(|e| sketch::element_id(e) == *id) {
                        return Err(Error::Invalid(format!(
                            "sketch {sketch} has no element {id}"
                        )));
                    }
                }
                let source: Vec<SketchElement> = elements
                    .iter()
                    .filter(|e| selected.contains(&sketch::element_id(e)))
                    .cloned()
                    .collect();
                let mut created = Vec::new();
                let mut remaps: Vec<(u64, u64)> = Vec::new();
                for copy in 1..count {
                    let frac = copy as f64 / count as f64;
                    let (dx, dy, rot) = match circular {
                        Some((center, angle)) => {
                            let a = angle * frac;
                            let (s, c) = a.to_radians().sin_cos();
                            // Rotate about `center`.
                            let dx = center[0] - (center[0] * c - center[1] * s);
                            let dy = center[1] - (center[0] * s + center[1] * c);
                            (dx, dy, a)
                        },
                        None => (spacing[0] * copy as f64, spacing[1] * copy as f64, 0.0),
                    };
                    for src in &source {
                        let old = sketch::element_id(src);
                        let id = *next_element;
                        *next_element += 1;
                        elements.push(sketch::transform_element(src, id, dx, dy, rot));
                        remaps.push((old, id));
                        created.push(id);
                    }
                }
                // Copy constraints whose refs are all within the selection.
                let source_constraints: Vec<_> = constraints
                    .iter()
                    .filter(|c| {
                        c.refs.iter().all(|r| selected.contains(&r.element))
                            && !c.refs.is_empty()
                    })
                    .cloned()
                    .collect();
                for copy in 1..count {
                    for c in &source_constraints {
                        let mut nc = c.clone();
                        nc.id = *next_constraint;
                        *next_constraint += 1;
                        let base = (copy as usize - 1) * source.len();
                        for r in &mut nc.refs {
                            if let Some(pos) = source.iter().position(|e| sketch::element_id(e) == r.element) {
                                nc_ref_remap(&mut r.element, &remaps[base + pos]);
                            }
                        }
                        constraints.push(nc);
                    }
                }
                (created, Vec::new())
            };
            refresh_sketch(d, *doc, *sketch)?;
            Ok(CommandResult::SketchEdited {
                doc: *doc,
                sketch: *sketch,
                created,
                removed: Vec::new(),
                modified,
                solved: true,
                residual: 0.0,
                dof: 0,
                diagnostics: Vec::new(),
            })
        },

        Command::SketchBoolean { doc, op, sketches, name } => {
            if sketches.len() < 2 {
                return Err(Error::Invalid(
                    "sketch_boolean needs at least 2 sketches (hint: sketches=[a, b])".into(),
                ));
            }
            let mut operands = Vec::with_capacity(sketches.len());
            let mut first_placement: Option<(Vec3, Vec3, Vec3)> = None;
            for &sketch in sketches {
                let (loops, placement) = sketch_profile(d, *doc, sketch)?;
                if let Some(first) = first_placement {
                    let a = mat4::compose(first.0, first.1, first.2);
                    let b = mat4::compose(placement.0, placement.1, placement.2);
                    let same = (0..4).all(|c| (0..4).all(|r| (a[c][r] - b[c][r]).abs() < 1e-4));
                    if !same {
                        return Err(Error::Invalid(format!(
                            "sketch_boolean operands must share one plane; sketch {sketch} is on a \
                             different plane"
                        )));
                    }
                } else {
                    first_placement = Some(placement);
                }
                let polys = solid::normalize(&loops)?;
                operands.push(
                    polys.iter().map(|p| p.iter().map(|q| [q.x, q.y]).collect()).collect(),
                );
            }
            let loops = sketch::boolean_loops(*op, &operands).map_err(Error::Invalid)?;
            let (translation, rotation_deg, scale) =
                first_placement.unwrap_or(([0.0; 3], [0.0; 3], [1.0; 3]));
            let id = d.next_entity();
            let mut new_elements = Vec::new();
            let mut next = 1u64;
            for lp in &loops {
                for i in 0..lp.len() {
                    new_elements.push(SketchElement::Line {
                        id: next,
                        p1: lp[i],
                        p2: lp[(i + 1) % lp.len()],
                        construction: false,
                    });
                    next += 1;
                }
            }
            let entity = Entity {
                id,
                name: name.clone().unwrap_or_else(|| "sketch_boolean".into()),
                shape: Shape::Sketch {
                    elements: new_elements.clone(),
                    constraints: Vec::new(),
                    next_element: next,
                    next_constraint: 1,
                    solved: true,
                    residual: 0.0,
                    dof: 0,
                    over_constrained: false,
                    diagnostics: Vec::new(),
                },
                mesh: sketch::display_mesh(&new_elements),
                translation,
                rotation_deg,
                scale,
                color: [0.15, 0.55, 0.85, 1.0],
                geom_key: rebuild::sketch_key(&new_elements),
            };
            d.state.entities.insert(id, entity);
            Ok(CommandResult::SketchBuilt {
                doc: *doc,
                sketch: id,
                name: name.clone().unwrap_or_else(|| "sketch_boolean".into()),
                elements: new_elements.len(),
                constraints: 0,
                closed_loops: loops.len(),
                solved: true,
                residual: 0.0,
                dof: 0,
                reference: None,
            })
        },

        Command::AddSketchCurves { doc, name, plane, elements, constraints } => {
            let (translation, rotation_deg, reference) = match plane {
                Some(plane) => resolve_sketch_plane(d, *doc, plane)?,
                None => ([0.0; 3], [0.0; 3], None),
            };
            if let Some(report) = &reference {
                d.record_reference(report);
            }
            let id = new_sketch_entity(d, name.clone(), translation, rotation_deg);
            let (report, closed_loops) =
                fill_sketch(d, *doc, id, elements.clone(), constraints.clone())?;
            if let Some(report) = &reference {
                bind_face_expect(d, report);
            }
            Ok(CommandResult::SketchBuilt {
                doc: *doc,
                sketch: id,
                name: name.clone(),
                elements: elements.len(),
                constraints: constraints.len(),
                closed_loops,
                solved: report.solved,
                residual: report.residual,
                dof: report.dof,
                reference,
            })
        },

        Command::Section { doc, entity, name, plane } => {
            let (entity_name, world) = {
                let e = d
                    .state.entities
                    .get(entity)
                    .ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                ensure_solid(e, "section")?;
                (e.name.clone(), transform_mesh(&e.mesh, &e.transform()))
            };
            let frame = resolve_work_plane(d, plane.as_ref())?;
            let curves = section::section_curves(&world, &frame)?;
            if curves.is_empty() {
                return Err(Error::Invalid(format!(
                    "section plane misses entity {entity} ('{entity_name}') (hint: the plane does \
                     not cross any triangle; use an offset that passes through the solid)"
                )));
            }
            let (translation, rotation_deg) = plane::placement(&frame);
            let sketch_name = name
                .clone()
                .filter(|n| !n.trim().is_empty())
                .unwrap_or_else(|| format!("{entity_name} section"));
            let id = new_sketch_entity(d, sketch_name.clone(), translation, rotation_deg);
            let elements = import2d::to_elements(&curves);
            let (report, closed_loops) = fill_sketch(d, *doc, id, elements.clone(), Vec::new())?;
            Ok(CommandResult::SketchBuilt {
                doc: *doc,
                sketch: id,
                name: sketch_name,
                elements: elements.len(),
                constraints: 0,
                closed_loops,
                solved: report.solved,
                residual: report.residual,
                dof: report.dof,
                reference: None,
            })
        },

        Command::Project { doc, entity, name, plane, min_angle_deg } => {
            let (entity_name, world) = {
                let e = d
                    .state.entities
                    .get(entity)
                    .ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                ensure_solid(e, "project")?;
                (e.name.clone(), transform_mesh(&e.mesh, &e.transform()))
            };
            let min_angle = min_angle_deg.unwrap_or(30.0);
            if !(min_angle > 0.0 && min_angle < 180.0) {
                return Err(Error::Invalid(
                    "min_angle_deg must be in (0, 180) (hint: omit it for 30°)".into(),
                ));
            }
            let frame = resolve_work_plane(d, plane.as_ref())?;
            let curves = section::project_curves(&world, &frame, min_angle)?;
            if curves.is_empty() {
                return Err(Error::Invalid(format!(
                    "project found no visible edges on entity {entity} ('{entity_name}') (hint: \
                     check the projection plane normal and the mesh's winding)"
                )));
            }
            let (translation, rotation_deg) = plane::placement(&frame);
            let sketch_name = name
                .clone()
                .filter(|n| !n.trim().is_empty())
                .unwrap_or_else(|| format!("{entity_name} projection"));
            let id = new_sketch_entity(d, sketch_name.clone(), translation, rotation_deg);
            let elements = import2d::to_elements(&curves);
            let (report, closed_loops) = fill_sketch(d, *doc, id, elements.clone(), Vec::new())?;
            Ok(CommandResult::SketchBuilt {
                doc: *doc,
                sketch: id,
                name: sketch_name,
                elements: elements.len(),
                constraints: 0,
                closed_loops,
                solved: report.solved,
                residual: report.residual,
                dof: report.dof,
                reference: None,
            })
        },

        Command::Constrain { doc, sketch, kind, refs, value } => {
            let cid = {
                let resolved = match value {
                    Some(v) => Some(d.resolve(&v)?),
                    None => None,
                };
                let (elements, constraints, _, next_constraint, ..) = sketch_parts(d, *sketch)?;
                sketch::validate(*kind, elements, refs, resolved).map_err(Error::Invalid)?;
                let cid = *next_constraint;
                *next_constraint += 1;
                constraints.push(wright_protocol::SketchConstraint {
                    id: cid,
                    kind: *kind,
                    refs: refs.clone(),
                    value: resolved,
                });
                cid
            };
            let report = refresh_sketch(d, *doc, *sketch)?;
            Ok(sketch_result(SketchOutcome::Constraint(*doc, *sketch, cid, report)))
        },

        Command::RemoveConstraint { doc, sketch, constraint } => {
            {
                let (_, constraints, ..) = sketch_parts(d, *sketch)?;
                let before = constraints.len();
                constraints.retain(|c| c.id != *constraint);
                if constraints.len() == before {
                    return Err(Error::Invalid(format!(
                        "sketch {sketch} has no constraint {constraint} (hint: get_scene lists constraint ids)"
                    )));
                }
            }
            refresh_sketch(d, *doc, *sketch)?;
            Ok(CommandResult::ConstraintRemoved { doc: *doc, sketch: *sketch, constraint: *constraint })
        },

        Command::MoveSketchPoint { doc, sketch, element, point, to } => {
            {
                let (elements, ..) = sketch_parts(d, *sketch)?;
                let target = elements.iter_mut().find(|e| sketch::element_id(e) == *element);
                let angle = |center: [f64; 2]| (to[1] - center[1]).atan2(to[0] - center[0]).to_degrees();
                match (target, point) {
                    (Some(SketchElement::Line { p1, .. }), 0) => *p1 = *to,
                    (Some(SketchElement::Line { p2, .. }), 1) => *p2 = *to,
                    (Some(SketchElement::Circle { center, .. }), 0) => *center = *to,
                    (Some(SketchElement::Arc { center, .. }), 0) => *center = *to,
                    // Dragging an arc endpoint changes its angle; the radius
                    // is driven by radius/diameter constraints instead.
                    (Some(SketchElement::Arc { center, start_deg, .. }), 1) => *start_deg = angle(*center),
                    (Some(SketchElement::Arc { center, end_deg, .. }), 2) => *end_deg = angle(*center),
                    (Some(SketchElement::Ellipse { center, .. }), 0) => *center = *to,
                    (Some(SketchElement::Point { point: p, .. }), 0) => *p = *to,
                    (Some(SketchElement::Spline { points, .. }), p) => {
                        if let Some(q) = points.get_mut(*p as usize) {
                            *q = *to;
                        } else {
                            return Err(Error::Invalid(format!(
                                "spline {element} has no point {p} (hint: point is the control-point index)"
                            )));
                        }
                    },
                    _ => {
                        return Err(Error::Invalid(format!(
                            "element {element} has no point {point} (hint: line 0=start,1=end; \
                             arc 0=center,1=start,2=end; circle 0=center; spline i=point i)"
                        )));
                    },
                }
            }
            refresh_sketch(d, *doc, *sketch)?;
            Ok(CommandResult::SketchPointMoved { doc: *doc, sketch: *sketch, element: *element })
        },

        Command::DeleteSketchElement { doc, sketch, element } => {
            {
                let (elements, constraints, ..) = sketch_parts(d, *sketch)?;
                let before = elements.len();
                elements.retain(|e| sketch::element_id(e) != *element);
                if elements.len() == before {
                    return Err(Error::UnknownEntity { doc: *doc, entity: *element });
                }
                // Cascade: constraints referencing the deleted element go too.
                constraints.retain(|c| c.refs.iter().all(|r| r.element != *element));
            }
            refresh_sketch(d, *doc, *sketch)?;
            Ok(CommandResult::SketchElementDeleted { doc: *doc, sketch: *sketch, element: *element })
        },

        Command::TrimSketch { doc, sketch, element, at } => {
            let edit = {
                let (elements, constraints, next_element, ..) = sketch_parts(d, *sketch)?;
                sketch::trim(elements, constraints, next_element, *element, *at)
                    .map_err(Error::Invalid)?
            };
            let report = refresh_sketch(d, *doc, *sketch)?;
            Ok(CommandResult::SketchEdited {
                doc: *doc,
                sketch: *sketch,
                created: edit.created,
                removed: edit.removed,
                modified: edit.modified,
                solved: report.solved,
                residual: report.residual,
                dof: report.dof,
                diagnostics: report.diagnostics,
            })
        },

        Command::ExtendSketch { doc, sketch, element, point } => {
            let edit = {
                let (elements, ..) = sketch_parts(d, *sketch)?;
                sketch::extend(elements, *element, *point).map_err(Error::Invalid)?
            };
            let report = refresh_sketch(d, *doc, *sketch)?;
            Ok(CommandResult::SketchEdited {
                doc: *doc,
                sketch: *sketch,
                created: edit.created,
                removed: edit.removed,
                modified: edit.modified,
                solved: report.solved,
                residual: report.residual,
                dof: report.dof,
                diagnostics: report.diagnostics,
            })
        },

        Command::OffsetSketch { doc, sketch, elements, distance, construction } => {
            let distance = d.resolve(distance)?;
            let edit = {
                let (elements_store, _, next_element, ..) = sketch_parts(d, *sketch)?;
                sketch::offset(elements_store, next_element, elements.as_deref(), distance, *construction)
                    .map_err(Error::Invalid)?
            };
            let report = refresh_sketch(d, *doc, *sketch)?;
            Ok(CommandResult::SketchEdited {
                doc: *doc,
                sketch: *sketch,
                created: edit.created,
                removed: edit.removed,
                modified: edit.modified,
                solved: report.solved,
                residual: report.residual,
                dof: report.dof,
                diagnostics: report.diagnostics,
            })
        },

        // --- sketch → solid -------------------------------------------------

        Command::Extrude { doc, sketch, distance, name, color } => {
            let distance = d.resolve(distance)?;
            if distance.abs() < 1e-9 {
                return Err(Error::Invalid(
                    "extrude distance must be non-zero (hint: a negative distance extrudes the other way)"
                        .into(),
                ));
            }
            let (loops, (translation, rotation_deg, scale)) = sketch_profile(d, *doc, *sketch)?;
            let key = rebuild::extrude_key(&loops, distance);
            let cached = d.cached_geometry(key, |_| {
                let (mesh, volume) = solid::extrude(&loops, distance)?;
                Ok(rebuild::CachedGeometry {
                    mesh,
                    volume: Some(volume),
                    edges: None,
                    center: None,
                })
            })?;
            let volume = cached.volume.unwrap_or(0.0);
            let tris = cached.mesh.indices.len() / 3;
            let id = d.next_entity();
            d.state.entities.insert(
                id,
                Entity {
                    id,
                    name: name.clone().unwrap_or_else(|| "extrude".into()),
                    shape: Shape::Extrude { sketch: *sketch, distance },
                    mesh: cached.mesh,
                    translation,
                    rotation_deg,
                    scale,
                    color: color.unwrap_or([0.72, 0.74, 0.78, 1.0]),
                    geom_key: key,
                },
            );
            Ok(CommandResult::SolidCreated { doc: *doc, entity: id, sketch: *sketch, volume, tris })
        },

        Command::Revolve { doc, sketch, angle_deg, axis, segments, name, color } => {
            let angle = match angle_deg {
                Some(v) => d.resolve(v)?,
                None => 360.0,
            };
            if !(angle.is_finite()) || angle <= 0.0 {
                return Err(Error::Invalid(format!(
                    "revolve angle must be a positive number of degrees (got {angle})"
                )));
            }
            let axis = axis.unwrap_or(RevolveAxis::X);
            let segments = segments.map(|n| n.clamp(3, 512));
            let (loops, (translation, rotation_deg, scale)) = sketch_profile(d, *doc, *sketch)?;
            let key = rebuild::revolve_key(&loops, angle, axis, segments);
            let cached = d.cached_geometry(key, |_| {
                let (mesh, volume) = solid::revolve(&loops, angle, axis, segments)?;
                Ok(rebuild::CachedGeometry {
                    mesh,
                    volume: Some(volume),
                    edges: None,
                    center: None,
                })
            })?;
            let volume = cached.volume.unwrap_or(0.0);
            let tris = cached.mesh.indices.len() / 3;
            let id = d.next_entity();
            d.state.entities.insert(
                id,
                Entity {
                    id,
                    name: name.clone().unwrap_or_else(|| "revolve".into()),
                    shape: Shape::Revolve { sketch: *sketch, angle_deg: angle, axis, segments },
                    mesh: cached.mesh,
                    translation,
                    rotation_deg,
                    scale,
                    color: color.unwrap_or([0.72, 0.74, 0.78, 1.0]),
                    geom_key: key,
                },
            );
            Ok(CommandResult::SolidCreated { doc: *doc, entity: id, sketch: *sketch, volume, tris })
        },

        // --- shape leverage ------------------------------------------------

        Command::LinearPattern { doc, entities, direction, spacing, count, name, color } => {
            let direction = d.resolve3(direction)?;
            let spacing = d.resolve(spacing)?;
            let count = validate_count(d.resolve(count)?)?;
            if direction.iter().all(|v| v.abs() < 1e-12) {
                return Err(Error::Invalid(
                    "linear_pattern direction must be a non-zero vector (e.g. [1,0,0])".into(),
                ));
            }
            if !spacing.is_finite() {
                return Err(Error::Invalid("linear_pattern spacing must be finite".into()));
            }
            let dir = normalize3(direction);
            let mut created = Vec::new();
            for &source in entities {
                let e = d.state.entities.get(&source).ok_or(Error::UnknownEntity { doc: *doc, entity: source })?;
                ensure_solid(e, "linear_pattern")?;
                for i in 1..count {
                    let kind = pattern::CopyKind::Linear { direction: dir, spacing, index: i };
                    let id = create_copy(d, *doc, source, kind, name.clone(), *color)?;
                    created.push(id);
                }
            }
            Ok(pattern_result(*doc, d, created, None))
        },

        Command::CircularPattern { doc, entities, center, axis, angle_deg, count, name, color } => {
            let center = match center {
                Some(c) => d.resolve3(c)?,
                None => [0.0; 3],
            };
            let axis = axis.map(normalize3).unwrap_or([0.0, 0.0, 1.0]);
            if axis.iter().all(|v| v.abs() < 1e-12) {
                return Err(Error::Invalid(
                    "circular_pattern axis must be a non-zero vector (e.g. [0,0,1])".into(),
                ));
            }
            let angle = match angle_deg {
                Some(v) => d.resolve(v)?,
                None => 360.0,
            };
            if !angle.is_finite() || angle == 0.0 {
                return Err(Error::Invalid(
                    "circular_pattern angle_deg must be a finite non-zero angle".into(),
                ));
            }
            let count = validate_count(d.resolve(count)?)?;
            let step = angle / count as f64;
            let mut created = Vec::new();
            for &source in entities {
                let e = d.state.entities.get(&source).ok_or(Error::UnknownEntity { doc: *doc, entity: source })?;
                ensure_solid(e, "circular_pattern")?;
                for i in 1..count {
                    let kind = pattern::CopyKind::Circular { center, axis, step_deg: step, index: i };
                    let id = create_copy(d, *doc, source, kind, name.clone(), *color)?;
                    created.push(id);
                }
            }
            Ok(pattern_result(*doc, d, created, None))
        },

        Command::Mirror { doc, entities, plane, name, color } => {
            let (origin, normal) = resolve_mirror_plane(d, plane)?;
            let mut created = Vec::new();
            for &source in entities {
                let e = d.state.entities.get(&source).ok_or(Error::UnknownEntity { doc: *doc, entity: source })?;
                ensure_solid(e, "mirror")?;
                let kind = pattern::CopyKind::Mirror { origin, normal };
                let id = create_copy(d, *doc, source, kind, name.clone(), *color)?;
                created.push(id);
            }
            let reference = refs::mirror_report(origin, normal);
            d.record_reference(&reference);
            Ok(pattern_result(*doc, d, created, Some(reference)))
        },

        Command::Shell { doc, entity, thickness, open, angle_tol_deg } => {
            let thickness = d.resolve(thickness)?;
            shell_solid(d, *doc, *entity, thickness, open, angle_tol_deg.unwrap_or(1.0))
        },

        Command::Hole {
            doc,
            entity,
            center,
            normal,
            diameter,
            depth,
            counterbore_diameter,
            counterbore_depth,
            countersink_angle_deg,
            segments,
        } => {
            let spec = hole::HoleSpec {
                center: d.resolve3(center)?,
                normal: *normal,
                diameter: d.resolve(diameter)?,
                depth: depth.as_ref().map(|v| d.resolve(v)).transpose()?,
                counterbore_diameter: counterbore_diameter
                    .as_ref()
                    .map(|v| d.resolve(v))
                    .transpose()?,
                counterbore_depth: counterbore_depth.as_ref().map(|v| d.resolve(v)).transpose()?,
                countersink_angle_deg: countersink_angle_deg
                    .as_ref()
                    .map(|v| d.resolve(v))
                    .transpose()?,
                segments: *segments,
            };
            hole_solid(d, *doc, *entity, spec)
        },

        Command::RepairMesh {
            doc,
            entity,
            fill_holes,
            fix_winding,
            remove_non_manifold,
            smooth_angle_deg,
        } => {
            let (mesh, transform) = {
                let e = d
                    .state.entities
                    .get(entity)
                    .ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                if matches!(e.shape, Shape::Sketch { .. }) {
                    return Err(Error::Invalid(format!(
                        "entity {entity} is a sketch; repair_mesh applies to triangle solids (hint: \
                         extrude the sketch first)"
                    )));
                }
                if e.mesh.indices.is_empty() {
                    return Err(Error::Invalid(format!(
                        "entity {entity} has no geometry to repair"
                    )));
                }
                (e.mesh.clone(), e.transform())
            };
            let opts = repair::Options {
                fill_holes: fill_holes.unwrap_or(true),
                fix_winding: fix_winding.unwrap_or(true),
                remove_non_manifold: remove_non_manifold.unwrap_or(true),
                smooth_angle_deg: smooth_angle_deg.unwrap_or(mesh_import::DEFAULT_SMOOTH_ANGLE_DEG),
            };
            let (fixed, report) = repair::repair(&mesh, opts)?;
            let volume = fillet::signed_volume(&transform_mesh(&fixed, &transform));
            let key = rebuild::add_mesh_key(&fixed.positions, &fixed.indices, opts.smooth_angle_deg);
            let tris = fixed.indices.len() / 3;
            {
                let e = d.entity_mut(*entity)?;
                e.mesh = fixed;
                e.geom_key = key;
            }
            Ok(CommandResult::MeshRepaired {
                doc: *doc,
                entity: *entity,
                volume,
                tris,
                mesh: d.state.entities[entity].mesh.clone(),
                report,
            })
        },

        Command::Sweep { doc, sketch, path, segments, twist_deg, scale_end, name, color } => {
            let (loops, placement) = sketch_profile(d, *doc, *sketch)?;
            let (translation, rotation_deg, scale) = placement;
            // The sketch only supplies the profile and its in-plane X; the
            // path is world-space and re-orients the profile at every station.
            let scaled: Vec<Vec<[f64; 2]>> = loops
                .iter()
                .map(|lp| lp.iter().map(|p| [p[0] * scale[0], p[1] * scale[1]]).collect())
                .collect();
            let twist = match twist_deg {
                Some(v) => d.resolve(v)?,
                None => 0.0,
            };
            let scale_end = match scale_end {
                Some(v) => d.resolve(v)?,
                None => 1.0,
            };
            let path = sweep::path_points(path, *segments, |v| d.resolve(v))?;
            let sketch_transform = mat4::compose(translation, rotation_deg, [1.0; 3]);
            let x_ref = mat4::transform_direction(&sketch_transform, [1.0, 0.0, 0.0]);
            let key = rebuild::sweep_key_tapered(&scaled, x_ref, &path, twist, scale_end);
            let cached = d.cached_geometry(key, |_| {
                let world = sweep::sweep_tapered(&scaled, x_ref, &path, twist, scale_end)?;
                let (mesh, center) = recenter(&world);
                Ok(rebuild::CachedGeometry {
                    mesh,
                    volume: Some(fillet::signed_volume(&world)),
                    edges: None,
                    center: Some(center),
                })
            })?;
            let center = cached.center.unwrap_or([0.0; 3]);
            let volume = cached.volume.unwrap_or(0.0);
            let tris = cached.mesh.indices.len() / 3;
            let id = d.next_entity();
            d.state.entities.insert(
                id,
                Entity {
                    id,
                    name: name.clone().unwrap_or_else(|| "sweep".into()),
                    shape: Shape::Sweep { sketch: *sketch },
                    mesh: cached.mesh,
                    translation: center,
                    rotation_deg: [0.0; 3],
                    scale: [1.0; 3],
                    color: color.unwrap_or([0.72, 0.74, 0.78, 1.0]),
                    geom_key: key,
                },
            );
            Ok(CommandResult::SolidBuilt {
                doc: *doc,
                entity: id,
                kind: "sweep".into(),
                volume,
                tris,
            })
        },

        Command::Loft { doc, sketches, segments, name, color } => {
            if sketches.len() < 2 {
                return Err(Error::Invalid(
                    "loft needs at least 2 sketches (hint: sketches=[a, b])".into(),
                ));
            }
            // Collect the raw loops/placement first. The single-loop path is
            // byte-for-byte the original loft (the committed differential
            // example depends on it); the multi-loop path normalizes the
            // contours so holes can be paired across profiles.
            let mut raw: Vec<(Vec<Vec<[f64; 2]>>, (Vec3, Vec3, Vec3))> = Vec::new();
            for &sketch in sketches {
                raw.push(sketch_profile(d, *doc, sketch)?);
            }
            let segments = segments.unwrap_or(64).clamp(8, 512);
            let simple = raw.iter().all(|(loops, _)| loops.len() == 1);
            let (key, cached) = if simple {
                let mut rings = Vec::with_capacity(raw.len());
                for (loops, (translation, rotation_deg, scale)) in &raw {
                    let m = mat4::compose(*translation, *rotation_deg, *scale);
                    let ring: Vec<Vec3> = loops[0]
                        .iter()
                        .map(|p| {
                            let w = mat4::transform_point(&m, [p[0] as f32, p[1] as f32, 0.0]);
                            [w[0] as f64, w[1] as f64, w[2] as f64]
                        })
                        .collect();
                    rings.push(ring);
                }
                let key = rebuild::loft_key(&rings, segments);
                let cached = d.cached_geometry(key, |_| {
                    let world = loft::loft(&rings, segments)?;
                    let (mesh, center) = recenter(&world);
                    Ok(rebuild::CachedGeometry {
                        mesh,
                        volume: Some(fillet::signed_volume(&world)),
                        edges: None,
                        center: Some(center),
                    })
                })?;
                (key, cached)
            } else {
                let mut profiles: Vec<(Vec<Vec<Vec3>>, Vec<Vec<Vec3>>)> = Vec::new();
                for (loops, (translation, rotation_deg, scale)) in &raw {
                    let polys = solid::normalize(loops)?;
                    let m = mat4::compose(*translation, *rotation_deg, *scale);
                    let mut outers: Vec<Vec<Vec3>> = Vec::new();
                    let mut holes: Vec<Vec<Vec3>> = Vec::new();
                    for poly in &polys {
                        let pts2: Vec<[f64; 2]> = poly.iter().map(|p| [p.x, p.y]).collect();
                        let ring: Vec<Vec3> = pts2
                            .iter()
                            .map(|p| {
                                let w = mat4::transform_point(&m, [p[0] as f32, p[1] as f32, 0.0]);
                                [w[0] as f64, w[1] as f64, w[2] as f64]
                            })
                            .collect();
                        if poly_signed_area(&pts2) >= 0.0 {
                            outers.push(ring);
                        } else {
                            holes.push(ring);
                        }
                    }
                    outers.sort_by(|a, b| ring_area(b).total_cmp(&ring_area(a)));
                    holes.sort_by(|a, b| ring_area(b).total_cmp(&ring_area(a)));
                    profiles.push((outers, holes));
                }
                let n_out = profiles[0].0.len();
                let n_hole = profiles[0].1.len();
                for (i, (outers, holes)) in profiles.iter().enumerate() {
                    if outers.len() != n_out || holes.len() != n_hole {
                        return Err(Error::Invalid(format!(
                            "loft profile {i} has {} outer loop(s) and {} hole(s); every profile must \
                             have the same structure as the first ({} and {})",
                            outers.len(),
                            holes.len(),
                            n_out,
                            n_hole
                        )));
                    }
                }
                if n_out == 0 {
                    return Err(Error::Invalid("loft profiles enclose no area".into()));
                }
                let mut all_rings: Vec<Vec<Vec3>> = Vec::new();
                for k in 0..n_out {
                    all_rings.extend(profiles.iter().map(|(outers, _)| outers[k].clone()));
                }
                for k in 0..n_hole {
                    all_rings.extend(profiles.iter().map(|(_, holes)| holes[k].clone()));
                }
                let key = rebuild::loft_profiles_key(&all_rings, n_out, n_hole, segments);
                let cached = d.cached_geometry(key, |_| {
                    let mut outers = Vec::new();
                    for k in 0..n_out {
                        let rings: Vec<Vec<Vec3>> =
                            profiles.iter().map(|(outers, _)| outers[k].clone()).collect();
                        outers.push(loft::loft(&rings, segments)?);
                    }
                    let mut world = if outers.len() == 1 {
                        outers.remove(0)
                    } else {
                        boolean::boolean(BooleanOp::Union, &outers)?
                    };
                    // Holes are subtracted as tubes that overshoot both caps,
                    // so the caps get real openings without a special cap
                    // mesher.
                    for k in 0..n_hole {
                        let mut rings: Vec<Vec<Vec3>> =
                            profiles.iter().map(|(_, holes)| holes[k].clone()).collect();
                        let first = loft_centroid(&rings[0]);
                        let last = loft_centroid(rings.last().unwrap());
                        let up = [
                            last[0] - first[0],
                            last[1] - first[1],
                            last[2] - first[2],
                        ];
                        let span = (up[0] * up[0] + up[1] * up[1] + up[2] * up[2]).sqrt();
                        let up = if span > 1e-9 {
                            [up[0] / span, up[1] / span, up[2] / span]
                        } else {
                            [0.0, 0.0, 1.0]
                        };
                        let margin = (span * 0.02).max(0.1);
                        for p in rings.first_mut().unwrap() {
                            for i in 0..3 {
                                p[i] -= up[i] * margin;
                            }
                        }
                        let n = rings.len();
                        for p in rings[n - 1].iter_mut() {
                            for i in 0..3 {
                                p[i] += up[i] * margin;
                            }
                        }
                        let hole = loft::loft(&rings, segments)?;
                        world = boolean::boolean(BooleanOp::Difference, &[world, hole])?;
                    }
                    let (mesh, center) = recenter(&world);
                    Ok(rebuild::CachedGeometry {
                        mesh,
                        volume: Some(fillet::signed_volume(&world)),
                        edges: None,
                        center: Some(center),
                    })
                })?;
                (key, cached)
            };
            let center = cached.center.unwrap_or([0.0; 3]);
            let volume = cached.volume.unwrap_or(0.0);
            let tris = cached.mesh.indices.len() / 3;
            let id = d.next_entity();
            d.state.entities.insert(
                id,
                Entity {
                    id,
                    name: name.clone().unwrap_or_else(|| "loft".into()),
                    shape: Shape::Loft { sketches: sketches.clone() },
                    mesh: cached.mesh,
                    translation: center,
                    rotation_deg: [0.0; 3],
                    scale: [1.0; 3],
                    color: color.unwrap_or([0.72, 0.74, 0.78, 1.0]),
                    geom_key: key,
                },
            );
            Ok(CommandResult::SolidBuilt {
                doc: *doc,
                entity: id,
                kind: "loft".into(),
                volume,
                tris,
            })
        },

        Command::Thread {
            doc,
            major_diameter,
            minor_diameter,
            pitch,
            length,
            hand,
            flank_angle_deg,
            segments_per_turn,
            origin,
            name,
            color,
        } => {
            let major = d.resolve(major_diameter)?;
            let pitch = d.resolve(pitch)?;
            let minor = match minor_diameter {
                Some(v) => d.resolve(v)?,
                None => thread::default_minor(major, pitch),
            };
            let spec = thread::ThreadSpec {
                major_diameter: major,
                minor_diameter: minor,
                pitch,
                length: d.resolve(length)?,
                hand: *hand,
                flank_angle_deg: match flank_angle_deg {
                    Some(v) => d.resolve(v)?,
                    None => 60.0,
                },
                segments_per_turn: segments_per_turn.unwrap_or(48),
                origin: match origin {
                    Some(o) => d.resolve3(o)?,
                    None => [0.0; 3],
                },
            };
            let key = rebuild::thread_key(&spec);
            let cached = d.cached_geometry(key, |_| {
                let world = thread::thread(&spec)?;
                let (mesh, center) = recenter(&world);
                Ok(rebuild::CachedGeometry {
                    mesh,
                    volume: Some(fillet::signed_volume(&world)),
                    edges: None,
                    center: Some(center),
                })
            })?;
            let center = cached.center.unwrap_or([0.0; 3]);
            let volume = cached.volume.unwrap_or(0.0);
            let tris = cached.mesh.indices.len() / 3;
            let id = d.next_entity();
            d.state.entities.insert(
                id,
                Entity {
                    id,
                    name: name.clone().unwrap_or_else(|| "thread".into()),
                    shape: Shape::Thread,
                    mesh: cached.mesh,
                    translation: center,
                    rotation_deg: [0.0; 3],
                    scale: [1.0; 3],
                    color: color.unwrap_or([0.72, 0.74, 0.78, 1.0]),
                    geom_key: key,
                },
            );
            Ok(CommandResult::SolidBuilt {
                doc: *doc,
                entity: id,
                kind: "thread".into(),
                volume,
                tris,
            })
        },

        Command::AddPart { doc, name, part } => {
            assembly::register_part(d, *doc, name, part.clone())
        },

        Command::AddInstance {
            doc,
            part,
            name,
            translation,
            rotation_deg,
            scale,
            parameters,
        } => assembly::add_instance(
            d,
            *doc,
            part,
            name,
            translation.as_ref(),
            rotation_deg.as_ref(),
            scale.as_ref(),
            parameters.as_ref(),
        ),

        Command::AddConnector { doc, instance, name, point, axis } => {
            assembly::add_connector(d, *doc, *instance, name, point, axis.as_ref())
        },

        Command::MoveInstance { doc, instance, translation, rotation_deg, scale } => {
            assembly::move_instance(
                d,
                *doc,
                *instance,
                translation.as_ref(),
                rotation_deg.as_ref(),
                scale.as_ref(),
            )
        },

        Command::Mate { doc, kind, a, b, offset } => {
            assembly::mate(d, *doc, *kind, a, b, offset.as_ref())
        },

        Command::Delete { doc, entity } => {
            if d.state.entities.remove(entity).is_none() {
                return Err(Error::UnknownEntity { doc: *doc, entity: *entity });
            }
            d.state.materials.remove(entity);
            // Deleting a sketch also removes the solids built from it, and
            // deleting a solid removes its pattern/mirror copies — otherwise
            // replay would hit a dangling reference.
            let dependents: Vec<EntityId> = d
                .state.entities
                .iter()
                .filter(|(_, e)| match &e.shape {
                    Shape::Extrude { sketch, .. }
                    | Shape::Thicken { sketch, .. }
                    | Shape::Revolve { sketch, .. }
                    | Shape::Sweep { sketch } => *sketch == *entity,
                    Shape::Loft { sketches } => sketches.contains(entity),
                    Shape::Copy { source, .. } => source == entity,
                    _ => false,
                })
                .map(|(id, _)| *id)
                .collect();
            for id in dependents {
                d.state.entities.remove(&id);
                d.state.materials.remove(&id);
            }
            Ok(CommandResult::Deleted { doc: *doc, entity: *entity })
        },

        _ => Err(Error::Invalid("not a modeling command".into())),
    }
}

/// Resolve a requested sketch plane into the entity placement that puts the
/// sketch's local XY on it. Face selection is world-space; `near` and the
/// datum offset may be expressions, so replay follows a parameter change.
fn resolve_sketch_plane(
    d: &Document,
    doc: DocId,
    plane: &SketchPlane,
) -> Result<(Vec3, Vec3, Option<ReferenceReport>)> {
    let frame = match plane {
        SketchPlane::Datum { plane, offset } => {
            let offset = match offset {
                Some(v) => d.resolve(v)?,
                None => 0.0,
            };
            (plane::datum_frame(*plane, offset)?, None)
        },
        SketchPlane::Named { name } => (d.resolve_datum_frame(name)?, None),
        SketchPlane::Custom { origin, normal, x_axis } => {
            let origin = d.resolve3(origin)?;
            (plane::custom_frame(origin, *normal, *x_axis)?, None)
        },
        SketchPlane::Face { entity, near, normal, angle_tol_deg, expect } => {
            let near = near.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let e = d
                .state.entities
                .get(entity)
                .ok_or(Error::UnknownEntity { doc, entity: *entity })?;
            if matches!(e.shape, Shape::Sketch { .. }) {
                return Err(Error::Invalid(format!(
                    "entity {entity} is a sketch, not a solid (hint: a face plane needs an \
                     existing solid; reference a box, extrude or boolean result, or use a datum \
                     plane)"
                )));
            }
            if e.mesh.indices.is_empty() {
                return Err(Error::Invalid(format!(
                    "entity {entity} has no geometry to select a face from"
                )));
            }
            let world = transform_mesh(&e.mesh, &e.transform());
            let frame = plane::face_frame(&world, near, *normal, *angle_tol_deg, *entity)?;
            let topology = refs::topology(&world, *entity, 30.0)?;
            let report =
                refs::match_faces(&topology, near, *normal, *angle_tol_deg, expect.as_ref());
            (frame, Some(report))
        },
    };
    let (frame, reference) = frame;
    let (translation, rotation) = plane::placement(&frame);
    Ok((translation, rotation, reference))
}

/// Resolve a working plane for `section`/`project`. Omitted means XY.
fn resolve_work_plane(d: &Document, plane: Option<&WorkPlane>) -> Result<plane::Frame> {
    match plane.unwrap_or(&WorkPlane::Datum { plane: wright_protocol::DatumPlane::Xy, offset: None }) {
        WorkPlane::Datum { plane, offset } => {
            let offset = match offset {
                Some(v) => d.resolve(v)?,
                None => 0.0,
            };
            plane::datum_frame(*plane, offset)
        },
        WorkPlane::Named { name } => d.resolve_datum_frame(name),
        WorkPlane::Custom { origin, normal, x_axis } => {
            plane::custom_frame(d.resolve3(origin)?, *normal, *x_axis)
        },
    }
}

/// Insert an empty sketch entity with a resolved placement.
fn new_sketch_entity(
    d: &mut Document,
    name: String,
    translation: Vec3,
    rotation_deg: Vec3,
) -> EntityId {
    let id = d.next_entity();
    let shape = Shape::Sketch {
        elements: Vec::new(),
        constraints: Vec::new(),
        next_element: 1,
        next_constraint: 1,
        solved: true,
        residual: 0.0,
        dof: 0,
        over_constrained: false,
        diagnostics: Vec::new(),
    };
    let entity = Entity {
        id,
        name,
        shape,
        mesh: sketch::display_mesh(&[]),
        translation,
        rotation_deg,
        scale: [1.0; 3],
        color: [0.15, 0.55, 0.85, 1.0],
        geom_key: rebuild::sketch_key(&[]),
    };
    d.state.entities.insert(id, entity);
    id
}

/// Load a complete element/constraint set into a sketch, solve, and report.
fn fill_sketch(
    d: &mut Document,
    doc: DocId,
    sketch: EntityId,
    elements: Vec<SketchElement>,
    constraints: Vec<SketchConstraint>,
) -> Result<(sketch::SolveReport, usize)> {
    let mut element_ids = std::collections::BTreeSet::new();
    for e in &elements {
        if !element_ids.insert(sketch::element_id(e)) {
            return Err(Error::Invalid(format!(
                "sketch element id {} appears twice (hint: element ids are unique per sketch)",
                sketch::element_id(e)
            )));
        }
    }
    let mut constraint_ids = std::collections::BTreeSet::new();
    for c in &constraints {
        if !constraint_ids.insert(c.id) {
            return Err(Error::Invalid(format!(
                "constraint id {} appears twice (hint: constraint ids are unique per sketch)",
                c.id
            )));
        }
        sketch::validate(c.kind, &elements, &c.refs, c.value).map_err(Error::Invalid)?;
    }
    let next_element = element_ids.iter().max().copied().unwrap_or(0) + 1;
    let next_constraint = constraint_ids.iter().max().copied().unwrap_or(0) + 1;
    {
        let (se, sc, ne, nc, ..) = sketch_parts(d, sketch)?;
        *se = elements.clone();
        *sc = constraints;
        *ne = next_element;
        *nc = next_constraint;
    }
    let report = refresh_sketch(d, doc, sketch)?;
    let solved = match d.state.entities.get(&sketch).map(|e| &e.shape) {
        Some(Shape::Sketch { elements, .. }) => elements.clone(),
        _ => elements,
    };
    let loops = sketch::profile_loops(&solved).map(|l| l.len()).unwrap_or(0);
    Ok((report, loops))
}

/// Finish `import_dxf`/`import_svg`: bake the parsed curves as an
/// `add_sketch_curves` program step and report the import.
#[allow(clippy::too_many_arguments)]
fn finish_curve_import(
    e: &mut Engine,
    doc: DocId,
    imported: import2d::Imported2d,
    format: DrawingFormat,
    path: &str,
    name: Option<String>,
    plane: Option<SketchPlane>,
    auto_constraints: bool,
) -> Result<CommandResult> {
    let elements = import2d::to_elements(&imported.curves);
    if elements.is_empty() {
        return Err(Error::Document(format!(
            "'{path}' parsed but contained no usable line, circle, arc or spline geometry"
        )));
    }
    let constraints = if auto_constraints {
        import2d::auto_constraints(&elements)
    } else {
        Vec::new()
    };
    let sketch_name = name
        .filter(|n| !n.trim().is_empty())
        .unwrap_or_else(|| imported.name.clone());
    let add = Command::AddSketchCurves {
        doc,
        name: sketch_name.clone(),
        plane,
        elements,
        constraints,
    };
    let result = e.execute(add)?;
    let resolved = std::fs::canonicalize(path)
        .map(|p| p.to_string_lossy().into_owned())
        .unwrap_or_else(|_| path.to_string());
    match result {
        CommandResult::SketchBuilt {
            sketch,
            elements,
            constraints,
            closed_loops,
            solved,
            ..
        } => Ok(CommandResult::CurveImported {
            doc,
            sketch,
            name: sketch_name,
            format,
            path: resolved,
            bytes: imported.bytes,
            curves: imported.curves.len(),
            elements,
            constraints,
            closed_loops,
            solved,
            warnings: imported.warnings,
        }),
        other => Err(Error::Invalid(format!(
            "2D import produced an unexpected result: {other:?}"
        ))),
    }
}

/// Build the 2D drawing for `export_dxf` / `export_svg`.
///
/// Default selection: every sketch. Explicitly selected sketches follow
/// `curves`; an extrude/revolve/sweep/loft solid exports its source sketch's
/// closed profile loops (the useful 2D footprint of the part), and anything
/// else is an actionable error — a box or an imported mesh has no 2D
/// parametric profile to hand a cutter.
fn collect_drawing(
    doc: DocId,
    d: &Document,
    entities: Option<&[EntityId]>,
    mode: CurveMode,
) -> Result<(drawing::Drawing, usize)> {
    let ids: Vec<EntityId> = match entities {
        Some(ids) => ids.to_vec(),
        None => d
            .state.entities
            .iter()
            .filter(|(_, e)| matches!(e.shape, Shape::Sketch { .. }))
            .map(|(id, _)| *id)
            .collect(),
    };

    let mut out = drawing::Drawing::new(d.name.clone());
    let mut sources = 0usize;

    for id in ids {
        let e = d.state.entities.get(&id).ok_or(Error::UnknownEntity { doc, entity: id })?;
        match &e.shape {
            Shape::Sketch { elements, .. } => {
                add_sketch_curves(&mut out, &e.name, id, elements, mode)?;
                sources += 1;
            },
            Shape::Extrude { sketch, .. }
            | Shape::Thicken { sketch, .. }
            | Shape::Revolve { sketch, .. } => {
                add_source_profiles(&mut out, doc, d, &e.name, id, &[*sketch])?;
                sources += 1;
            },
            Shape::Sweep { sketch } => {
                add_source_profiles(&mut out, doc, d, &e.name, id, &[*sketch])?;
                sources += 1;
            },
            Shape::Loft { sketches } => {
                add_source_profiles(&mut out, doc, d, &e.name, id, sketches)?;
                sources += 1;
            },
            _ => {
                return Err(Error::Invalid(format!(
                    "entity {id} ('{}', {}) has no 2D sketch profile to export (hint: 2D export \
                     covers sketches and solids built from one — extrude, revolve,                      thicken, sweep or loft; \
                     use export_stl/export_3mf for tessellated solids)",
                    e.name,
                    e.shape.kind()
                )));
            },
        }
    }

    if out.curves.is_empty() {
        return Err(Error::Invalid(match entities {
            Some(_) => {
                "nothing to export: the selected entities produced no 2D curves (hint: add a \
                 line, circle, arc or spline to the sketch first)"
                    .to_string()
            },
            None => {
                "nothing to export: the document has no sketches (hint: add_sketch first, or \
                 pass `entities` with a solid made by extrude/revolve/sweep/loft)"
                    .to_string()
            },
        }));
    }

    Ok((out, sources))
}

/// Add one sketch's raw elements and/or closed profile loops to the drawing.
fn add_sketch_curves(
    out: &mut drawing::Drawing,
    name: &str,
    id: EntityId,
    elements: &[SketchElement],
    mode: CurveMode,
) -> Result<()> {
    use drawing::{Curve, CurveKind, Role};

    let base = format!("{name}_{id}");
    if matches!(mode, CurveMode::Elements | CurveMode::Both) {
        let drawing_layer = out.layer(&base, Role::Drawing);
        let construction_layer = out.layer(&format!("{base}_construction"), Role::Construction);

        for element in elements {
            let (construction, kind) = match element {
                SketchElement::Line { p1, p2, construction, .. } => {
                    let len = ((p2[0] - p1[0]).powi(2) + (p2[1] - p1[1]).powi(2)).sqrt();
                    if len <= 1e-12 {
                        continue;
                    }
                    (*construction, CurveKind::Line { a: *p1, b: *p2 })
                },
                SketchElement::Circle { center, radius, construction, .. } => {
                    if *radius <= 0.0 {
                        continue;
                    }
                    (*construction, CurveKind::Circle { center: *center, radius: *radius })
                },
                SketchElement::Arc { center, radius, start_deg, end_deg, construction, .. } => {
                    if *radius <= 0.0 {
                        continue;
                    }
                    let sweep = sketch::arc_sweep(*start_deg, *end_deg);
                    if sweep >= 359.999 {
                        (*construction, CurveKind::Circle { center: *center, radius: *radius })
                    } else {
                        (
                            *construction,
                            CurveKind::Arc {
                                center: *center,
                                radius: *radius,
                                start_deg: *start_deg,
                                sweep_deg: sweep,
                            },
                        )
                    }
                },
                SketchElement::Spline { points, closed, construction, .. } => {
                    if points.len() < 2 {
                        continue;
                    }
                    let mut pts = sketch::spline_points(points, *closed);
                    if pts.len() < 2 {
                        continue;
                    }
                    if *closed
                        && pts.len() > 1
                        && (pts[0][0] - pts[pts.len() - 1][0]).abs() <= 1e-12
                        && (pts[0][1] - pts[pts.len() - 1][1]).abs() <= 1e-12
                    {
                        pts.pop();
                    }
                    (*construction, CurveKind::Polyline { points: pts, closed: *closed })
                },
                SketchElement::Ellipse {
                    center, rx, ry, rotation_deg, start_deg, end_deg, construction, ..
                } => {
                    if rx.abs() <= 0.0 || ry.abs() <= 0.0 {
                        continue;
                    }
                    let closed = start_deg.is_none() && end_deg.is_none();
                    let (s, e) = (start_deg.unwrap_or(0.0), end_deg.unwrap_or(360.0));
                    let sweep = sketch::arc_sweep(s, e);
                    let pts = sketch::ellipse_points(*center, *rx, *ry, *rotation_deg, s, s + sweep);
                    (*construction, CurveKind::Polyline { points: pts, closed: closed || sweep >= 359.999 })
                },
                SketchElement::Point { .. } => continue,
            };
            let layer = if construction { construction_layer } else { drawing_layer };
            out.curves.push(Curve { layer, kind });
        }
    }

    if matches!(mode, CurveMode::Profiles | CurveMode::Both) {
        let loops = sketch::profile_loops(elements).map_err(|e| {
            Error::Invalid(format!(
                "cannot export the profile of sketch {id} ('{name}'): {e}"
            ))
        })?;
        let layer = out.layer(&format!("{base}_profile"), Role::Profile);
        for points in loops {
            out.curves.push(Curve {
                layer,
                kind: CurveKind::Polyline { points, closed: true },
            });
        }
    }

    Ok(())
}

/// Export the closed profile loops of the sketches that built a solid, on a
/// layer named after the solid.
fn add_source_profiles(
    out: &mut drawing::Drawing,
    doc: DocId,
    d: &Document,
    name: &str,
    id: EntityId,
    sketches: &[EntityId],
) -> Result<()> {
    use drawing::{Curve, CurveKind, Role};

    let layer = out.layer(&format!("{name}_{id}_profile"), Role::Profile);
    for &sketch_id in sketches {
        let e = d.state.entities.get(&sketch_id).ok_or(Error::UnknownEntity { doc, entity: sketch_id })?;
        let Shape::Sketch { elements, .. } = &e.shape else {
            return Err(Error::Invalid(format!(
                "entity {id} ('{name}') references entity {sketch_id}, which is not a sketch"
            )));
        };
        let sketch_name = e.name.clone();
        let loops = sketch::profile_loops(elements).map_err(|err| {
            Error::Invalid(format!(
                "cannot export the profile of sketch {sketch_id} ('{sketch_name}') used by \
                 entity {id} ('{name}'): {err}"
            ))
        })?;
        for points in loops {
            out.curves.push(Curve {
                layer,
                kind: CurveKind::Polyline { points, closed: true },
            });
        }
    }
    Ok(())
}

/// Closed profile loops of a sketch plus its placement, for extrude/revolve.
#[allow(clippy::type_complexity)]
fn sketch_profile(
    d: &Document,
    doc: DocId,
    sketch: EntityId,
) -> Result<(Vec<Vec<[f64; 2]>>, (Vec3, Vec3, Vec3))> {
    let e = d.state.entities.get(&sketch).ok_or(Error::UnknownEntity { doc, entity: sketch })?;
    match &e.shape {
        Shape::Sketch { elements, .. } => Ok((
            sketch::profile_loops(elements).map_err(Error::Invalid)?,
            (e.translation, e.rotation_deg, e.scale),
        )),
        _ => Err(Error::Invalid(format!(
            "entity {sketch} is not a sketch (hint: create one with add_sketch, then extrude it)"
        ))),
    }
}

/// Reshape one solid in place (fillet/chamfer). The entity keeps its id,
/// name, color, transform and local frame; only the mesh changes.
///
/// The cut is computed in **world space**, so `radius` and the edge filter
/// are in the coordinates the user sees even when the entity is rotated or
/// scaled. The result is mapped back through the inverse transform, which
/// also means a scaled entity gets a fillet that scales with it.
fn reshape(
    d: &mut Document,
    doc: DocId,
    entity: EntityId,
    kind: fillet::Kind,
    edges: Option<&EdgeFilter>,
    min_angle_deg: Option<f64>,
    extent: Option<[f64; 2]>,
) -> Result<CommandResult> {
    let min_angle_deg = min_angle_deg.unwrap_or(30.0);
    let (input_key, placement, transform) = {
        let e = d.state.entities.get(&entity).ok_or(Error::UnknownEntity { doc, entity })?;
        if matches!(e.shape, Shape::Sketch { .. }) {
            return Err(Error::Invalid(format!(
                "entity {entity} is a sketch (hint: fillet/chamfer apply to printable solids; \
                 extrude the sketch into a solid first)"
            )));
        }
        (
            e.geom_key,
            (e.translation, e.rotation_deg, e.scale),
            e.transform(),
        )
    };

    let empty = EdgeFilter::default();
    let filter = edges.unwrap_or(&empty);
    let key = rebuild::reshape_key(input_key, placement, kind, filter, min_angle_deg, extent);

    // Resolve the selector against the live geometry even on a cache hit:
    // the mesh may be memoized, but the reference report and its drift check
    // are about *which* edge this command addresses.
    let reference = match edges {
        Some(_) => {
            let e = d.state.entities.get(&entity).ok_or(Error::UnknownEntity { doc, entity })?;
            let world = transform_mesh(&e.mesh, &transform);
            let topology = refs::topology(&world, entity, min_angle_deg)?;
            Some(refs::match_edges(&topology, filter))
        },
        None => None,
    };
    if let Some(report) = &reference {
        d.record_reference(report);
    }

    let cached = d.cached_geometry(key, |d| {
        let e = d.state.entities.get(&entity).ok_or(Error::UnknownEntity { doc, entity })?;
        let world = transform_mesh(&e.mesh, &transform);
        let (world, edges) = fillet::apply(&world, kind, filter, min_angle_deg, extent)?;
        let volume = fillet::signed_volume(&world);

        let inv = mat4::inverse(&transform).ok_or_else(|| {
            Error::Invalid(format!(
                "entity {entity} has a singular transform (a zero scale component); cannot map the \
                 reshaped mesh back into its local frame"
            ))
        })?;
        let positions: Vec<[f32; 3]> =
            world.positions.iter().map(|&p| mat4::transform_point(&inv, p)).collect();
        // Re-derive normals in the local frame (the world ones would be wrong
        // after a rotation) with the same crease rule the kernel used.
        let mesh = boolean::crease_mesh(&positions, &world.indices);
        Ok(rebuild::CachedGeometry {
            mesh,
            volume: Some(volume),
            edges: Some(edges),
            center: None,
        })
    })?;

    let edges = cached.edges.unwrap_or(0);
    let volume = cached.volume.unwrap_or(0.0);
    let mesh = cached.mesh;
    {
        let e = d.entity_mut(entity)?;
        e.mesh = mesh.clone();
        e.geom_key = key;
    }
    if let Some(report) = &reference {
        bind_edge_expect(d, report);
    }
    Ok(CommandResult::EntityModified { doc, entity, edges, volume, mesh, reference })
}

/// Store what an edge selector resolved to in the program step that carries
/// it, on first use. A selector that already carries an expectation is never
/// silently rebound: a replay compares against the old binding and reports
/// drift, so the agent has to re-author the reference deliberately.
fn bind_edge_expect(d: &mut Document, report: &ReferenceReport) {
    if d.replaying {
        return;
    }
    let Some(step) = d.step else { return };
    let Some(expect) = refs::expect_of(report) else { return };
    if let Some(
        Command::Fillet { edges: Some(filter), .. }
        | Command::Chamfer { edges: Some(filter), .. },
    ) = d.state.program.get_mut(step)
    {
        if filter.expect.is_none() {
            filter.expect = Some(expect);}}
}

/// Store what a face-plane selector resolved to in its `add_sketch` step.
fn bind_face_expect(d: &mut Document, report: &ReferenceReport) {
    if d.replaying {
        return;
    }
    let Some(step) = d.step else { return };
    let Some(expect) = refs::expect_of(report) else { return };
    match d.state.program.get_mut(step) {
        Some(Command::AddSketch { plane: Some(SketchPlane::Face { expect: slot, .. }), .. })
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

/// Rebuild every extrude/revolve that references `sketch`, so solids follow
/// sketch edits immediately — not only on the next full replay. The sketch's
/// placement is copied too, so moving/rotating a sketch carries its solids.
fn rebuild_dependents(d: &mut Document, doc: DocId, sketch: EntityId) -> Result<()> {
    let ids: Vec<EntityId> = d.state.entities.keys().copied().collect();
    for id in ids {
        let kind = match d.state.entities.get(&id) {
            Some(e) => match e.shape {
                Shape::Extrude { sketch: s, distance } if s == sketch => Some(ExtrudeKind::Extrude(distance)),
                Shape::Thicken { sketch: s, thickness } if s == sketch => {
                    Some(ExtrudeKind::Extrude(thickness))
                },
                Shape::Revolve { sketch: s, angle_deg, axis, segments } if s == sketch => {
                    Some(ExtrudeKind::Revolve(angle_deg, axis, segments))
                },
                _ => None,
            },
            None => None,
        };
        let Some(kind) = kind else { continue };

        let (loops, placement) = sketch_profile(d, doc, sketch)?;
        let key = match kind {
            ExtrudeKind::Extrude(distance) => rebuild::extrude_key(&loops, distance),
            ExtrudeKind::Revolve(angle, axis, segments) => {
                rebuild::revolve_key(&loops, angle, axis, segments)
            },
        };
        let (mesh, _volume) = match kind {
            ExtrudeKind::Extrude(distance) => solid::extrude(&loops, distance),
            ExtrudeKind::Revolve(angle, axis, segments) => solid::revolve(&loops, angle, axis, segments),
        }
        .map_err(|e| {
            Error::Invalid(format!(
                "cannot rebuild entity {id} from sketch {sketch}: {e} (hint: delete the solid first if you want to change the profile)"
            ))
        })?;
        let e = d.entity_mut(id)?;
        e.mesh = mesh;
        (e.translation, e.rotation_deg, e.scale) = placement;
        e.geom_key = key;
    }
    Ok(())
}

enum ExtrudeKind {
    Extrude(f64),
    Revolve(f64, RevolveAxis, Option<u32>),
}

/// Mutable access to a sketch entity's shape fields; error if not a sketch.
/// Returns `(elements, constraints, next_element, next_constraint, solved,
/// residual, dof, over_constrained, diagnostics)`.
#[allow(clippy::type_complexity)]
fn sketch_parts(
    d: &mut Document,
    sketch: EntityId,
) -> Result<(
    &mut Vec<SketchElement>,
    &mut Vec<wright_protocol::SketchConstraint>,
    &mut u64,
    &mut u64,
    &mut bool,
    &mut f64,
    &mut i64,
    &mut bool,
    &mut Vec<String>,
)> {
    let e = d.entity_mut(sketch)?;
    match &mut e.shape {
        Shape::Sketch {
            elements,
            constraints,
            next_element,
            next_constraint,
            solved,
            residual,
            dof,
            over_constrained,
            diagnostics,
        } => Ok((
            elements,
            constraints,
            next_element,
            next_constraint,
            solved,
            residual,
            dof,
            over_constrained,
            diagnostics,
        )),
        _ => Err(Error::Invalid(format!(
            "entity {sketch} is not a sketch (hint: create one with add_sketch first)"
        ))),
    }
}

/// Re-solve a sketch from its current elements/constraints and refresh the
/// display mesh + solver status. Called after every sketch mutation.
fn refresh_sketch(d: &mut Document, doc: DocId, sketch: EntityId) -> Result<sketch::SolveReport> {
    let (mut elements, constraints) = {
        let (se, sc, ..) = sketch_parts(d, sketch)?;
        (se.clone(), sc.clone())
    };
    let report = sketch::solve(&mut elements, &constraints);
    let mesh = sketch::display_mesh(&elements);
    let key = rebuild::sketch_key(&elements);
    let (se, sc, _, _, solved, residual, dof, over_constrained, diagnostics) =
        sketch_parts(d, sketch)?;
    *se = elements;
    *sc = constraints;
    *solved = report.solved;
    *residual = report.residual;
    *dof = report.dof;
    *over_constrained = report.over_constrained;
    *diagnostics = report.diagnostics.clone();
    {
        let e = d.entity_mut(sketch)?;
        e.mesh = mesh;
        e.geom_key = key;
    }
    // Solids built from this sketch must follow it immediately.
    d.after_sketch_change(doc, sketch)?;
    Ok(report)
}

/// What a sketch command produced, for building its result.
enum SketchOutcome {
    Element(DocId, EntityId, u64),
    Constraint(DocId, EntityId, u64, sketch::SolveReport),
}

fn edited_result(
    d: &Document,
    doc: DocId,
    sketch: EntityId,
    edit: sketch::SketchEdit,
) -> CommandResult {
    use crate::sketch::SketchEdit;
    let SketchEdit { created, removed, modified } = edit;
    let (solved, residual, dof, diagnostics) = match d.state.entities.get(&sketch).map(|e| &e.shape) {
        Some(Shape::Sketch { solved, residual, dof, diagnostics, .. }) => {
            (*solved, *residual, *dof, diagnostics.clone())
        },
        _ => (true, 0.0, 0, Vec::new()),
    };
    CommandResult::SketchEdited {
        doc,
        sketch,
        created,
        removed,
        modified,
        solved,
        residual,
        dof,
        diagnostics,
    }
}

fn nc_ref_remap(value: &mut u64, pair: &(u64, u64)) {
    if *value == pair.0 {
        *value = pair.1;
    }
}

fn sketch_result(outcome: SketchOutcome) -> CommandResult {
    match outcome {
        SketchOutcome::Element(doc, sketch, element) => {
            CommandResult::SketchElementCreated { doc, sketch, element }
        },
        SketchOutcome::Constraint(doc, sketch, constraint, r) => CommandResult::ConstraintCreated {
            doc,
            sketch,
            constraint,
            solved: r.solved,
            residual: r.residual,
            dof: r.dof,
            diagnostics: r.diagnostics,
            over_constrained: r.over_constrained,
        },
    }
}

/// Build a pattern/mirror result from the copies just created.
fn pattern_result(
    doc: DocId,
    d: &Document,
    created: Vec<EntityId>,
    reference: Option<ReferenceReport>,
) -> CommandResult {
    let tris = created
        .iter()
        .filter_map(|id| d.state.entities.get(id))
        .map(|e| e.mesh.indices.len() / 3)
        .sum();
    CommandResult::EntitiesCreated { doc, entities: created, tris, reference }
}

fn validate_count(count: f64) -> Result<u32> {
    if !count.is_finite() || (count - count.round()).abs() > 1e-9 {
        return Err(Error::Invalid(format!(
            "pattern count must be a whole number between 2 and 1000, and includes the \
             original (got {count})"
        )));
    }
    let count = count.round() as i64;
    if !(2..=1000).contains(&count) {
        return Err(Error::Invalid(format!(
            "pattern count must be between 2 and 1000, and includes the original (got {count})"
        )));
    }
    Ok(count as u32)
}

fn normalize3(v: Vec3) -> Vec3 {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len < 1e-12 { [0.0; 3] } else { [v[0] / len, v[1] / len, v[2] / len] }
}

fn ensure_solid(entity: &Entity, what: &str) -> Result<()> {
    if matches!(entity.shape, Shape::Sketch { .. }) {
        return Err(Error::Invalid(format!(
            "entity {} is a sketch; {what} needs a printable solid (hint: extrude the sketch \
             first)",
            entity.id
        )));
    }
    if entity.mesh.indices.is_empty() {
        return Err(Error::Invalid(format!(
            "entity {} has no geometry to {what}",
            entity.id
        )));
    }
    Ok(())
}

fn resolve_mirror_plane(d: &Document, plane: &MirrorPlane) -> Result<(Vec3, Vec3)> {
    match plane {
        MirrorPlane::Datum { plane, offset } => {
            let offset = match offset {
                Some(v) => d.resolve(v)?,
                None => 0.0,
            };
            let frame = plane::datum_frame(*plane, offset)?;
            Ok((frame.origin, frame.normal))
        },
        MirrorPlane::Named { name } => {
            let frame = d.resolve_datum_frame(name)?;
            Ok((frame.origin, frame.normal))
        },
        MirrorPlane::Custom { origin, normal } => {
            let origin = d.resolve3(origin)?;
            let frame = plane::custom_frame(origin, *normal, None)?;
            Ok((frame.origin, frame.normal))
        },
    }
}

/// Create one pattern/mirror copy and attach it to the document.
fn create_copy(
    d: &mut Document,
    doc: DocId,
    source: EntityId,
    kind: pattern::CopyKind,
    name: Option<String>,
    color: Option<Rgba>,
) -> Result<EntityId> {
    let (geometry, key, source_name, source_color) = {
        let e = d.state.entities.get(&source).ok_or(Error::UnknownEntity { doc, entity: source })?;
        let geometry = pattern::build(e, &kind)?;
        let key = rebuild::copy_key(
            e.geom_key,
            (e.translation, e.rotation_deg, e.scale),
            kind,
        );
        (geometry, key, e.name.clone(), e.color)
    };
    let label = match kind {
        pattern::CopyKind::Linear { index, .. } | pattern::CopyKind::Circular { index, .. } => index,
        pattern::CopyKind::Mirror { .. } => 0,
    };
    let name = match name {
        Some(base) if label > 0 => format!("{base} {label}"),
        Some(base) => base,
        None if label > 0 => format!("{source_name} {label}"),
        None => format!("{source_name} {}", kind.label()),
    };
    let id = d.next_entity();
    d.state.entities.insert(
        id,
        Entity {
            id,
            name,
            shape: Shape::Copy { source, kind },
            mesh: geometry.mesh,
            translation: geometry.translation,
            rotation_deg: geometry.rotation_deg,
            scale: geometry.scale,
            color: color.unwrap_or(source_color),
            geom_key: key,
        },
    );
    Ok(id)
}

/// Map a world-space result back into an entity's local frame.
fn localize_world(transform: &Mat4, world: &Mesh) -> Result<Mesh> {
    let inv = mat4::inverse(transform).ok_or_else(|| {
        Error::Invalid(
            "the entity has a singular transform (a zero scale component); cannot map the result \
             back into its local frame"
                .into(),
        )
    })?;
    let positions: Vec<[f32; 3]> = world
        .positions
        .iter()
        .map(|&p| mat4::transform_point(&inv, p))
        .collect();
    Ok(boolean::crease_mesh(&positions, &world.indices))
}

fn shell_solid(
    d: &mut Document,
    doc: DocId,
    entity: EntityId,
    thickness: f64,
    open: &[[f64; 3]],
    angle_tol_deg: f64,
) -> Result<CommandResult> {
    let (input_key, placement, transform) = editable_solid(d, doc, entity, "shell")?;
    let open: Vec<Vec3> = open.to_vec();
    let key = rebuild::shell_key(input_key, placement, thickness, &open, angle_tol_deg);
    let cached = d.cached_geometry(key, |d| {
        let e = d.state.entities.get(&entity).ok_or(Error::UnknownEntity { doc, entity })?;
        let world = transform_mesh(&e.mesh, &transform);
        let shaped = shell::shell(&world, thickness, &open, angle_tol_deg)?;
        let volume = fillet::signed_volume(&shaped);
        let mesh = localize_world(&transform, &shaped)?;
        Ok(rebuild::CachedGeometry {
            mesh,
            volume: Some(volume),
            edges: None,
            center: None,
        })
    })?;
    let volume = cached.volume.unwrap_or(0.0);
    let tris = cached.mesh.indices.len() / 3;
    let mesh = cached.mesh;
    {
        let e = d.entity_mut(entity)?;
        e.mesh = mesh.clone();
        e.geom_key = key;
    }
    Ok(CommandResult::EntityReshaped { doc, entity, volume, tris, mesh, reference: None })
}

fn hole_solid(
    d: &mut Document,
    doc: DocId,
    entity: EntityId,
    spec: hole::HoleSpec,
) -> Result<CommandResult> {
    let (input_key, placement, transform) = editable_solid(d, doc, entity, "hole")?;
    let key = rebuild::hole_key(input_key, placement, &spec);
    let reference = {
        let e = d.state.entities.get(&entity).ok_or(Error::UnknownEntity { doc, entity })?;
        let world = transform_mesh(&e.mesh, &transform);
        let topology = refs::topology(&world, entity, 30.0)?;
        Some(refs::match_entry_face(&topology, spec.center, spec.normal, None))
    };
    if let Some(report) = &reference {
        d.record_reference(report);
    }
    let cached = d.cached_geometry(key, |d| {
        let e = d.state.entities.get(&entity).ok_or(Error::UnknownEntity { doc, entity })?;
        let world = transform_mesh(&e.mesh, &transform);
        let shaped = hole::drill(&world, &spec)?;
        let volume = fillet::signed_volume(&shaped);
        let mesh = localize_world(&transform, &shaped)?;
        Ok(rebuild::CachedGeometry {
            mesh,
            volume: Some(volume),
            edges: None,
            center: None,
        })
    })?;
    let volume = cached.volume.unwrap_or(0.0);
    let tris = cached.mesh.indices.len() / 3;
    let mesh = cached.mesh;
    {
        let e = d.entity_mut(entity)?;
        e.mesh = mesh.clone();
        e.geom_key = key;
    }
    Ok(CommandResult::EntityReshaped { doc, entity, volume, tris, mesh, reference })
}

/// Shared preflight for in-place world-space features.
fn editable_solid(
    d: &Document,
    doc: DocId,
    entity: EntityId,
    what: &str,
) -> Result<(rebuild::GeomKey, (Vec3, Vec3, Vec3), Mat4)> {
    let e = d.state.entities.get(&entity).ok_or(Error::UnknownEntity { doc, entity })?;
    if matches!(e.shape, Shape::Sketch { .. }) {
        return Err(Error::Invalid(format!(
            "entity {entity} is a sketch; {what} applies to printable solids (hint: extrude the \
             sketch first)"
        )));
    }
    if e.mesh.indices.is_empty() {
        return Err(Error::Invalid(format!("entity {entity} has no geometry to {what}")));
    }
    Ok((
        e.geom_key,
        (e.translation, e.rotation_deg, e.scale),
        e.transform(),
    ))
}

/// Transform a local mesh into world space (f32 math, matching the
/// viewer's model matrix convention).
pub(crate) fn transform_mesh(mesh: &Mesh, m: &Mat4) -> Mesh {
    Mesh {
        positions: mesh.positions.iter().map(|&p| mat4::transform_point(m, p)).collect(),
        normals: mesh.normals.clone(),
        indices: mesh.indices.clone(),
    }
}

/// Compute a mesh's bounding-box center and shift positions so the box is
/// centered on the origin. Returns `(mesh, center)` where `center` is the
/// translation that undoes the shift (i.e. the original center).
fn poly_signed_area(pts: &[[f64; 2]]) -> f64 {
    let mut a = 0.0;
    for i in 0..pts.len() {
        let p = pts[i];
        let q = pts[(i + 1) % pts.len()];
        a += p[0] * q[1] - q[0] * p[1];
    }
    a * 0.5
}

fn ring_area(ring: &[Vec3]) -> f64 {
    let mut a = 0.0;
    for i in 0..ring.len() {
        let p = ring[i];
        let q = ring[(i + 1) % ring.len()];
        a += p[0] * q[1] - q[0] * p[1];
    }
    a.abs() * 0.5
}

fn loft_centroid(ring: &[Vec3]) -> Vec3 {
    let mut c = [0.0; 3];
    for p in ring {
        for i in 0..3 {
            c[i] += p[i];
        }
    }
    let n = ring.len().max(1) as f64;
    [c[0] / n, c[1] / n, c[2] / n]
}

pub(crate) fn recenter(mesh: &Mesh) -> (Mesh, Vec3) {
    let mut min = [f64::MAX; 3];
    let mut max = [f64::MIN; 3];
    for p in &mesh.positions {
        for i in 0..3 {
            let v = p[i] as f64;
            min[i] = min[i].min(v);
            max[i] = max[i].max(v);
        }
    }
    let center = if mesh.positions.is_empty() {
        [0.0; 3]
    } else {
        [(min[0] + max[0]) / 2.0, (min[1] + max[1]) / 2.0, (min[2] + max[2]) / 2.0]
    };
    let shifted = Mesh {
        positions: mesh
            .positions
            .iter()
            .map(|p| [(p[0] - center[0] as f32), (p[1] - center[1] as f32), (p[2] - center[2] as f32)])
            .collect(),
        normals: mesh.normals.clone(),
        indices: mesh.indices.clone(),
    };
    (shifted, center)
}

#[allow(clippy::too_many_arguments)]
fn add_entity(
    d: &mut Document,
    doc: DocId,
    name: String,
    shape: Shape,
    translation: Vec3,
    rotation_deg: Vec3,
    scale: Vec3,
    color: Option<Rgba>,
) -> Result<CommandResult> {
    let id = d.next_entity();
    let (mesh, geom_key) = match &shape {
        Shape::Box { size } => {
            let key = rebuild::box_key(*size);
            let size = *size;
            let mesh = d
                .cached_geometry(key, |_| {
                    Ok(rebuild::CachedGeometry::mesh(geo::box_mesh(size)))
                })?
                .mesh;
            (mesh, key)
        },
        Shape::Sphere { radius, segments } => {
            let (radius, segments) = (*radius, *segments);
            let key = rebuild::sphere_key(radius, segments);
            let mesh = d
                .cached_geometry(key, |_| {
                    Ok(rebuild::CachedGeometry::mesh(geo::sphere_mesh(radius, segments)))
                })?
                .mesh;
            (mesh, key)
        },
        Shape::Cylinder { radius, height, segments } => {
            let (radius, height, segments) = (*radius, *height, *segments);
            let key = rebuild::cylinder_key(radius, height, segments);
            let mesh = d
                .cached_geometry(key, |_| {
                    Ok(rebuild::CachedGeometry::mesh(geo::cylinder_mesh(
                        radius, height, segments,
                    )))
                })?
                .mesh;
            (mesh, key)
        },
        // Boolean entities are produced by the boolean path, which builds
        // the Entity directly — add_entity never sees this shape.
        Shape::Boolean { .. } => unreachable!("boolean shapes are not tessellated here"),
        // Sketches are created by AddSketch (with solver state), never here.
        Shape::Sketch { .. } => unreachable!("sketch shapes are not tessellated here"),
        // Solids are built by Extrude/Revolve/Sweep/Loft/Thread, which create
        // their entities directly with the kernel's mesh.
        Shape::Extrude { .. }
        | Shape::Revolve { .. }
        | Shape::Sweep { .. }
        | Shape::Loft { .. }
        | Shape::Thicken { .. }
        | Shape::Thread
        | Shape::Copy { .. }
        | Shape::Mesh
        | Shape::PartMember { .. } => {
            unreachable!("derived solid shapes are not tessellated here")
        },
    };
    let entity = Entity {
        id,
        name,
        shape,
        mesh,
        translation,
        rotation_deg,
        scale,
        color: color.unwrap_or([0.7, 0.72, 0.75, 1.0]),
        geom_key,
    };
    let mesh = entity.mesh.clone();
    d.state.entities.insert(id, entity);
    Ok(CommandResult::EntityCreated { doc, entity: id, mesh, reference: None })
}

#[cfg(test)]
mod engine_tests;
