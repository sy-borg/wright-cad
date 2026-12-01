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
