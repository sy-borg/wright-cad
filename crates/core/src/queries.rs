//! Read-only inspection: validation, scene diffs, references, orientation and arrangement.

use crate::{
    Document, Entity, Error, Result, Shape, fillet, mat4, print, refs, sketch, transform_mesh,
    validate, world_bbox,
};
use crate::vecmath::{dot, normalize};

use wright_protocol::{
    Bbox, Command, DocId, EntityChange, EntityId, EntitySummary, Mesh, OrientationCandidate,
    OrientationPriority, OrientationReport, ParameterChange, ReferenceChange, ReferenceCheck,
    Scalar, SceneDiffReport, SketchPlane, SketchValidation, SolidValidation, ValidationTotals,
    Vec3,
};


/// One solid's trust report (see [`Command::Validate`]).
pub(crate) fn solid_validation(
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

pub(crate) fn validate_print_angle(name: &str, value: Option<f64>, default: f64) -> Result<f64> {
    let v = value.unwrap_or(default);
    if !v.is_finite() || !(0.0..=90.0).contains(&v) {
        return Err(Error::Invalid(format!(
            "{name} must be between 0 and 90 degrees (hint: 45 is the usual FDM overhang limit)"
        )));
    }
    Ok(v)
}

pub(crate) fn validate_positive(name: &str, value: Option<f64>, default: f64) -> Result<f64> {
    let v = value.unwrap_or(default);
    if !v.is_finite() || v <= 0.0 {
        return Err(Error::Invalid(format!(
            "{name} must be a finite value > 0 (hint: layer_height_mm is 0.2 for a typical FDM \
             printer)"
        )));
    }
    Ok(v)
}

pub(crate) fn fmt_num(v: f64) -> String {
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// Source descriptions for attributing a boolean result self-intersection.
/// Bounding boxes are in world space, matching the intersection points.
pub(crate) fn intersection_sources(
    d: &Document,
    entities: &[EntityId],
) -> Vec<validate::IntersectionSource> {
    let cutoff = d.step.unwrap_or(d.state.program.len());
    entities
        .iter()
        .filter_map(|&id| {
            d.state.entities.get(&id).map(|e| validate::IntersectionSource {
                id,
                name: e.name.clone(),
                kind: e.shape.kind(),
                feature: last_geometry_edit(d, id, cutoff),
                bbox: world_bbox(&e.mesh, &e.transform()),
            })
        })
        .collect()
}

/// Name the last in-place geometry feature that shaped `entity` before
/// `cutoff` (the current boolean while executing, or the whole program for a
/// later validate). Pose-only transforms are skipped because they do not
/// change the surface a boolean crossed.
fn last_geometry_edit(d: &Document, entity: EntityId, cutoff: usize) -> Option<String> {
    d.state
        .program
        .iter()
        .enumerate()
        .take(cutoff)
        .rev()
        .find_map(|(step, command)| {
            let detail = match command {
                Command::Fillet { entity: e, radius, .. } if *e == entity => {
                    format!("fillet at step {step} (radius={})", scalar_text(radius))
                }
                Command::Chamfer { entity: e, distance, .. } if *e == entity => {
                    format!("chamfer at step {step} (distance={})", scalar_text(distance))
                }
                Command::OffsetSolid { entity: e, distance, .. } if *e == entity => {
                    format!("offset_solid at step {step} (distance={})", scalar_text(distance))
                }
                Command::Shell { entity: e, thickness, .. } if *e == entity => {
                    format!("shell at step {step} (thickness={})", scalar_text(thickness))
                }
                Command::Hole { entity: e, diameter, .. } if *e == entity => {
                    format!("hole at step {step} (diameter={})", scalar_text(diameter))
                }
                Command::Draft { entity: e, angle_deg, .. } if *e == entity => {
                    format!("draft at step {step} (angle_deg={})", scalar_text(angle_deg))
                }
                Command::Emboss { entity: e, engrave, .. } if *e == entity => format!(
                    "{} at step {step}",
                    if *engrave { "engrave" } else { "emboss" }
                ),
                Command::Rib { entity: Some(e), .. } if *e == entity => {
                    format!("rib at step {step}")
                }
                Command::RepairMesh { entity: e, .. } if *e == entity => {
                    format!("repair_mesh at step {step}")
                }
                Command::Split { entity: e, .. } if *e == entity => {
                    format!("split at step {step}")
                }
                _ => return None,
            };
            Some(detail)
        })
}

fn scalar_text(value: &Scalar) -> String {
    match value {
        Scalar::Number(v) => fmt_num(*v),
        Scalar::Expression(expr) => expr.clone(),
    }
}

/// World-space source surfaces for attributing thin-wall and overhang
/// locations to the nearest leaf feature. A Boolean result descends into its
/// operands so a chain of unions still names the lip/arm/plate that actually
/// reaches the point; non-Boolean solids offer themselves.
pub(crate) fn surface_sources(d: &Document, entity: EntityId) -> Vec<validate::SurfaceSource> {
    use std::collections::BTreeSet;

    let cutoff = d.step.unwrap_or(d.state.program.len());
    let mut out = Vec::new();
    let mut visited = BTreeSet::new();
    collect_surface_sources(d, entity, cutoff, &mut visited, &mut out);
    out
}

fn collect_surface_sources(
    d: &Document,
    entity: EntityId,
    cutoff: usize,
    visited: &mut std::collections::BTreeSet<EntityId>,
    out: &mut Vec<validate::SurfaceSource>,
) {
    if !visited.insert(entity) {
        return;
    }
    let Some(e) = d.state.entities.get(&entity) else {
        return;
    };
    if let Shape::Boolean { entities, .. } = &e.shape {
        let before = out.len();
        for &child in entities {
            collect_surface_sources(d, child, cutoff, visited, out);
        }
        if out.len() > before {
            return;
        }
    }
    let transform = e.transform();
    let triangles = e
        .mesh
        .indices
        .chunks_exact(3)
        .map(|tri| {
            let mut p = [[0.0; 3]; 3];
            for (k, &idx) in tri.iter().enumerate() {
                let local = e.mesh.positions[idx as usize];
                let world = mat4::transform_point(&transform, local);
                p[k] = [world[0] as f64, world[1] as f64, world[2] as f64];
            }
            p
        })
        .collect();
    out.push(validate::SurfaceSource {
        id: entity,
        name: e.name.clone(),
        kind: e.shape.kind(),
        feature: entity_feature(d, entity, cutoff),
        triangles,
    });
}

/// Defining creation step plus the last in-place edit before `cutoff`.
/// Keeping both means a lip's profile extrude is still named after a later
/// cosmetic fillet or hole.
fn entity_feature(d: &Document, entity: EntityId, cutoff: usize) -> Option<String> {
    let creation = creation_step(d, entity, cutoff).and_then(|(step, command)| {
        describe_creation(d, step, command, entity)
    });
    let edit = last_geometry_edit(d, entity, cutoff);
    match (creation, edit) {
        (Some(c), Some(e)) => Some(format!("{c}; {e}")),
        (Some(c), None) => Some(c),
        (None, Some(e)) => Some(e),
        (None, None) => None,
    }
}

fn creation_step(d: &Document, entity: EntityId, cutoff: usize) -> Option<(usize, &Command)> {
    d.state
        .step_entity_ranges
        .iter()
        .enumerate()
        .take(cutoff)
        .find_map(|(step, &(lo, hi))| {
            if lo <= entity && entity < hi {
                d.state.program.get(step).map(|command| (step, command))
            } else {
                None
            }
        })
}

fn describe_creation(
    d: &Document,
    step: usize,
    command: &Command,
    entity: EntityId,
) -> Option<String> {
    let sketch_name = |sketch: EntityId| match d.state.entities.get(&sketch) {
        Some(e) => format!("sketch {sketch} '{}'", e.name),
        None => format!("sketch {sketch}"),
    };
    let source_name = |source: EntityId| match d.state.entities.get(&source) {
        Some(e) => format!("entity {source} '{}'", e.name),
        None => format!("entity {source}"),
    };
    Some(match command {
        Command::AddBox { .. } => format!("box at step {step}"),
        Command::AddSphere { .. } => format!("sphere at step {step}"),
        Command::AddCylinder { .. } => format!("cylinder at step {step}"),
        Command::AddMesh { .. } | Command::ImportMesh { .. } => format!("mesh at step {step}"),
        Command::Boolean { op, .. } => {
            format!("boolean {} at step {step}", op.as_str())
        }
        Command::Extrude { sketch, distance, .. } => format!(
            "extrude at step {step} (distance={}) from {}",
            scalar_text(distance),
            sketch_name(*sketch)
        ),
        Command::Revolve { sketch, .. } => {
            format!("revolve at step {step} from {}", sketch_name(*sketch))
        }
        Command::Sweep { sketch, .. } => {
            format!("sweep at step {step} from {}", sketch_name(*sketch))
        }
        Command::Loft { sketches, .. } => {
            format!("loft at step {step} from {} sketches", sketches.len())
        }
        Command::Thicken { sketch, .. } => {
            format!("thicken at step {step} from {}", sketch_name(*sketch))
        }
        Command::Thread { .. } => format!("thread at step {step}"),
        Command::Split { entity: source, .. } if *source != entity => {
            format!("split at step {step} from {}", source_name(*source))
        }
        Command::Split { .. } => format!("split at step {step}"),
        Command::FuseMesh { .. } => format!("fuse_mesh at step {step}"),
        Command::Rib { .. } => format!("rib at step {step}"),
        Command::LinearPattern { entities, .. } | Command::CircularPattern { entities, .. } => {
            let kind = if matches!(command, Command::LinearPattern { .. }) {
                "linear_pattern"
            } else {
                "circular_pattern"
            };
            let source = entities
                .first()
                .map(|&id| format!(" from {}", source_name(id)))
                .unwrap_or_default();
            format!("{kind} at step {step}{source}")
        }
        Command::Mirror { entities, .. } => {
            let source = entities
                .first()
                .map(|&id| format!(" from {}", source_name(id)))
                .unwrap_or_default();
            format!("mirror at step {step}{source}")
        }
        Command::AddSketch { .. }
        | Command::AddSketchCurves { .. }
        | Command::ImportDxf { .. }
        | Command::ImportSvg { .. } => format!("sketch at step {step}"),
        _ => return None,
    })
}

/// One solid selected for orientation or bed layout.
pub(crate) fn selected_solids(
    d: &Document,
    doc: DocId,
    entities: Option<&[EntityId]>,
) -> Result<Vec<EntityId>> {
    let ids: Vec<EntityId> = match entities {
        Some(ids) => ids.to_vec(),
        None => {
            let hidden = d.hidden_entities();
            d.state
                .entities
                .iter()
                .filter(|(id, e)| {
                    !matches!(e.shape, Shape::Sketch { .. }) && !hidden.contains(id)
                })
                .map(|(id, _)| *id)
                .collect()
        },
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

/// Lower-is-better orientation sub-scores and the weighted composite for one
/// candidate. Split out so the weighting is testable without tessellating a
/// part.
fn orientation_scores(
    priority: OrientationPriority,
    overhang_fraction: f64,
    bridge_span: f64,
    bridge_fraction: f64,
    contact_area: f64,
    footprint: f64,
    stable: bool,
    fits_bed: bool,
    height: f64,
) -> (f64, f64, f64, f64) {
    let contact_ratio = if footprint > 1e-9 {
        (contact_area / footprint).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let unstable = if stable { 0.0 } else { 100.0 };
    let printability = overhang_fraction * 100.0 + bridge_span + bridge_fraction * 50.0 + unstable;
    let stability = (1.0 - contact_ratio) * 100.0 + height * 0.25 + unstable;
    let speed = height + footprint / 1000.0;
    let (wp, ws, wv) = match priority {
        OrientationPriority::Balanced => (0.65, 0.25, 0.10),
        OrientationPriority::Printability => (0.85, 0.10, 0.05),
        OrientationPriority::Stability => (0.15, 0.80, 0.05),
        OrientationPriority::Speed => (0.10, 0.15, 0.75),
    };
    let fit_penalty = if fits_bed { 0.0 } else { 1000.0 };
    let score = wp * printability + ws * stability + wv * speed + fit_penalty;
    (score, printability, stability, speed)
}

/// Score the six machine axes plus every planar face as a candidate down
/// direction. Returning absolute rotation/translation lets the caller apply
/// the result with one `transform` command.
pub(crate) fn suggest_for_entity(
    e: &Entity,
    settings: &print::Settings,
    bed: [f64; 2],
    limit: usize,
    priority: OrientationPriority,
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
        let down_direction = normalize(down);
        let Some(align) = mat4::rotation_between(down_direction, [0.0, 0.0, -1.0]) else {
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
        let resulting_bbox = translate_bbox(bbox, translation);
        let centered_on_bed =
            ((resulting_bbox.min[0] + resulting_bbox.max[0]) / 2.0 - bed[0] / 2.0).abs() < 1e-6
                && ((resulting_bbox.min[1] + resulting_bbox.max[1]) / 2.0 - bed[1] / 2.0).abs()
                    < 1e-6;
        // Analyze with the lowest point on the bed so "contact" is real.
        let placed = transform_mesh(&oriented, &mat4::translation([0.0, 0.0, -bbox.min[2]]));
        let report = print::analyze(&placed, None, settings);
        let footprint = width * depth;
        let stable = report.first_layer.contact_area > (footprint * 0.01).max(1e-3);
        let fits_bed = width <= bed[0] + 1e-6 && depth <= bed[1] + 1e-6;
        let bridge_fraction = if report.surface_area > 1e-9 {
            report.bridge_area / report.surface_area
        } else {
            0.0
        };
        let (score, printability_score, stability_score, speed_score) = orientation_scores(
            priority,
            report.overhang_fraction,
            report.max_bridge_span.unwrap_or(0.0),
            bridge_fraction,
            report.first_layer.contact_area,
            footprint,
            stable,
            fits_bed,
            height,
        );
        candidates.push(OrientationCandidate {
            rank: 0,
            label,
            down_direction,
            rotation_deg,
            translation,
            score,
            printability_score,
            stability_score,
            speed_score,
            stable,
            height,
            footprint,
            footprint_mm: [width, depth],
            width,
            depth,
            resulting_bbox,
            z_min: resulting_bbox.min[2],
            z_max: resulting_bbox.max[2],
            centered_on_bed,
            contact_area: report.first_layer.contact_area,
            overhang_area: report.overhang_area,
            overhang_fraction: report.overhang_fraction,
            bridge_area: report.bridge_area,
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
    let apply_hint = format!(
        "replace entity {} '{}' current transform with rotation_deg and translation \
         (call transform without compose: true); candidates are absolute poses, not deltas",
        e.id, e.name
    );
    OrientationReport {
        entity: e.id,
        name: e.name.clone(),
        priority,
        apply_hint,
        best,
        candidates,
    }
}

pub(crate) fn push_direction(directions: &mut Vec<(Vec3, String)>, normal: Vec3, label: &str) {
    let n = normalize(normal);
    if dot(n, n) < 0.5 {
        return;
    }
    if directions
        .iter()
        .any(|(existing, _)| dot(normalize(*existing), n) > 0.9995)
    {
        return;
    }
    directions.push((normal, label.to_string()));
}

pub(crate) struct PlannedMove {
    pub(crate) entity: EntityId,
    pub(crate) name: String,
    pub(crate) from: Bbox,
    pub(crate) to: Bbox,
    pub(crate) translation: Vec3,
}

/// Pack selected solids into rows on the bed. Placement only translates;
/// rotation stays the caller's choice (use `suggest_orientation` first).
pub(crate) fn arrange_plans(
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

pub(crate) fn translate_bbox(b: Bbox, by: Vec3) -> Bbox {
    Bbox {
        min: [b.min[0] + by[0], b.min[1] + by[1], b.min[2] + by[2]],
        max: [b.max[0] + by[0], b.max[1] + by[1], b.max[2] + by[2]],
    }
}

pub(crate) fn union_bbox(items: impl Iterator<Item = Bbox>) -> Option<Bbox> {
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
pub(crate) fn sketch_validation(entity: &Entity) -> SketchValidation {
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
pub(crate) fn reference_checks(d: &Document) -> Vec<ReferenceCheck> {
    let mut out = Vec::new();
    for (step, command) in d.state.program.iter().enumerate() {
        if let Some(check) = check_reference(d, step, command) {
            out.push(check);
        }
    }
    out
}

pub(crate) fn check_reference(d: &Document, step: usize, command: &Command) -> Option<ReferenceCheck> {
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
pub(crate) fn validation_totals(solids: &[SolidValidation], sketches: &[SketchValidation]) -> ValidationTotals {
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
pub(crate) fn entity_summary(entity: &Entity) -> EntitySummary {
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
pub(crate) fn diff_documents(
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
        units: wright_protocol::LengthUnit::Millimeter,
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
pub(crate) fn reference_changes(current: &Document, baseline: &Document) -> Vec<ReferenceChange> {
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
pub(crate) fn method_name(command: &Command) -> &'static str {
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
pub(crate) fn mesh_eq(a: &Mesh, b: &Mesh) -> bool {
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
pub(crate) fn sketch_eq(a: &Shape, b: &Shape) -> bool {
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
pub(crate) fn canonical_program(program: &[Command]) -> String {
    let mut normalized = program.to_vec();
    for cmd in &mut normalized {
        cmd.set_doc(1);
    }
    serde_json::to_string(&normalized).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn orientation_scoring_prefers_upright_when_lying_has_a_long_bridge() {
        // AEROFLOW-style numbers: lying is shorter and has good bed contact,
        // but a 78 mm bridge and high overhang fraction; upright has a tiny
        // bridge but is taller.
        let side = orientation_scores(
            OrientationPriority::Balanced,
            0.158,
            78.0,
            0.02,
            5500.0,
            6000.0,
            true,
            true,
            76.0,
        );
        let upright = orientation_scores(
            OrientationPriority::Balanced,
            0.034,
            4.5,
            0.002,
            4000.0,
            5000.0,
            true,
            true,
            145.0,
        );
        assert!(upright.0 < side.0, "upright {:?} should beat side {:?}", upright, side);
        // The sub-scores are meaningful: side is faster, upright prints cleaner.
        assert!(side.3 < upright.3, "side {:?} should be faster than {:?}", side, upright);
        assert!(upright.1 < side.1, "upright {:?} should print cleaner than {:?}", upright, side);

        let upright_print = orientation_scores(
            OrientationPriority::Printability,
            0.034,
            4.5,
            0.002,
            4000.0,
            5000.0,
            true,
            true,
            145.0,
        );
        let side_print = orientation_scores(
            OrientationPriority::Printability,
            0.158,
            78.0,
            0.02,
            5500.0,
            6000.0,
            true,
            true,
            76.0,
        );
        assert!(upright_print.0 < side_print.0);

        let side_speed = orientation_scores(
            OrientationPriority::Speed,
            0.158,
            78.0,
            0.02,
            5500.0,
            6000.0,
            true,
            true,
            76.0,
        );
        let upright_speed = orientation_scores(
            OrientationPriority::Speed,
            0.034,
            4.5,
            0.002,
            4000.0,
            5000.0,
            true,
            true,
            145.0,
        );
        assert!(side_speed.0 < upright_speed.0);

        // A pose that does not fit the bed is always heavily penalized.
        let too_big = orientation_scores(
            OrientationPriority::Printability,
            0.0,
            0.0,
            0.0,
            100.0,
            100.0,
            true,
            false,
            10.0,
        );
        assert!(too_big.0 > 900.0, "{too_big:?}");
    }
}

