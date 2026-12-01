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
mod document;
pub mod edges;
mod engine;
mod exec;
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

use std::fmt;

use wright_protocol::{
    Bbox, BooleanOp, Command, CommandResult, CurveMode, DocId, DrawingFormat,
    EdgeFilter, EntityChange, EntityId, EntitySummary, Mat4, Mesh, MirrorPlane,
    OrientationCandidate, OrientationReport, ParameterChange, ReferenceChange, ReferenceCheck, ReferenceReport, Rgba, RevolveAxis, SceneDiffReport, SketchConstraint,
    SketchElement, SketchPlane, SketchValidation, SolidValidation, ValidationTotals, Vec3,
    WorkPlane,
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

pub use document::{Document, Entity, Param, ParamMap, Shape};
pub(crate) use document::{
    check_bounds, patch_program, read_snapshot, validate_param_meta, world_bbox,
};

pub use engine::Engine;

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
pub(crate) use exec::exec;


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
