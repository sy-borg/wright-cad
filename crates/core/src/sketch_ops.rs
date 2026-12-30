//! Sketch and profile helpers shared by the modeling command families.

use crate::{
    Document, Engine, Error, Result, Shape, boolean, drawing, fillet, import2d, insert_entity,
    mat4, plane, rebuild, refs, sketch, solid, transform_mesh, validate,
};

use crate::sketch::SketchEdit;
use wright_protocol::{
    Command, CommandResult, CurveMode, DocId, DrawingFormat, EdgeFilter, EntityId, ReferenceReport,
    RevolveAxis, SketchConstraint, SketchElement, SketchPlane, Vec3, WorkPlane,
};


/// Resolve a requested sketch plane into the entity placement that puts the
/// sketch's local XY on it. Face selection is world-space; `near` and the
/// datum offset may be expressions, so replay follows a parameter change.
pub(crate) fn resolve_sketch_plane(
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
            let normal = d.resolve3(normal)?;
            let x_axis = x_axis.as_ref().map(|v| d.resolve3(v)).transpose()?;
            (plane::custom_frame(origin, normal, x_axis)?, None)
        },
        SketchPlane::Face { entity, near, normal, angle_tol_deg, expect } => {
            let near = near.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let normal = normal.as_ref().map(|v| d.resolve3(v)).transpose()?;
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
            let frame = plane::face_frame(&world, near, normal, *angle_tol_deg, *entity)?;
            let topology = refs::topology(&world, *entity, 30.0)?;
            let report =
                refs::match_faces(&topology, near, normal, *angle_tol_deg, expect.as_ref());
            (frame, Some(report))
        },
    };
    let (frame, reference) = frame;
    let (translation, rotation) = plane::placement(&frame);
    Ok((translation, rotation, reference))
}

/// Resolve a working plane for `section`/`project`. Omitted means XY.
pub(crate) fn resolve_work_plane(d: &Document, plane: Option<&WorkPlane>) -> Result<plane::Frame> {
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
            let origin = d.resolve3(origin)?;
            let normal = d.resolve3(normal)?;
            let x_axis = x_axis.as_ref().map(|v| d.resolve3(v)).transpose()?;
            plane::custom_frame(origin, normal, x_axis)
        },
    }
}

/// Insert an empty sketch entity with a resolved placement.
pub(crate) fn new_sketch_entity(
    d: &mut Document,
    name: String,
    translation: Vec3,
    rotation_deg: Vec3,
) -> EntityId {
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
    insert_entity(
        d,
        shape,
        name,
        crate::DEFAULT_SKETCH_COLOR,
        (translation, rotation_deg, [1.0; 3]),
        sketch::display_mesh(&[]),
        rebuild::sketch_key(&[]),
    )
}

/// Load a complete element/constraint set into a sketch, solve, and report.
pub(crate) fn fill_sketch(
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
pub(crate) fn finish_curve_import(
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
pub(crate) fn collect_drawing(
    doc: DocId,
    d: &Document,
    entities: Option<&[EntityId]>,
    mode: CurveMode,
) -> Result<(drawing::Drawing, usize)> {
    let ids: Vec<EntityId> = match entities {
        Some(ids) => ids.to_vec(),
        None => {
            let hidden = d.hidden_entities();
            d.state
                .entities
                .iter()
                .filter(|(id, e)| {
                    !hidden.contains(id) && matches!(e.shape, Shape::Sketch { .. })
                })
                .map(|(id, _)| *id)
                .collect()
        },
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
pub(crate) fn add_sketch_curves(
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
pub(crate) fn add_source_profiles(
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
pub(crate) fn sketch_profile(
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

/// A non-empty edge filter matching more logical groups or sharp segments
/// than this is treated as a risky broad selection: it is refused unless the
/// filter carries `allow_broad: true`. Ordinary selectors ("the four vertical
/// corners", "the top rim") stay far below these limits.
const BROAD_FILTER_GROUPS: usize = 16;
const BROAD_FILTER_ELEMENTS: usize = 256;

/// Build advisory diagnostics for a resolved edge selector, and reject a
/// dangerously broad multi-group selection before any geometry is touched.
fn broad_filter_refused(filter: &EdgeFilter, report: &ReferenceReport) -> bool {
    report.ambiguous
        && report.matched > 1
        && (report.matched > BROAD_FILTER_GROUPS || report.elements > BROAD_FILTER_ELEMENTS)
        && !filter.allow_broad
}

/// Build advisory diagnostics for a resolved edge selector, and (unless
/// `preview` is true) reject a dangerously broad multi-group selection before
/// any geometry is touched. A preview reports the refusal as a warning so the
/// caller can still see the matched groups and predicted mesh.
fn edge_filter_findings(
    kind: fillet::Kind,
    filter: &EdgeFilter,
    report: &ReferenceReport,
    preview: bool,
) -> Result<Vec<String>> {
    let mut warnings = Vec::new();
    let first = report
        .descriptors
        .first()
        .cloned()
        .unwrap_or_else(|| "no matching geometry".into());
    let expected = report.expected_matched;
    if let Some(drift) = &report.drift {
        warnings.push(format!(
            "{} edge selector drifted from its stored binding: expected {} group(s) '{}', \
             now matches {} group(s), first '{}' (hint: re-author from `edges`)",
            kind.name(),
            drift_expected_count(expected),
            drift.expected_descriptor,
            report.matched,
            drift.actual_descriptor
        ));
    } else if let Some(expected) = expected {
        if expected != report.matched {
            warnings.push(format!(
                "{} edge selector expected {expected} logical edge group(s) but matched {} \
                 (first: '{first}')",
                kind.name(),
                report.matched
            ));
        }
    }
    if report.ambiguous && report.matched > 1 {
        let too_broad = report.matched > BROAD_FILTER_GROUPS
            || report.elements > BROAD_FILTER_ELEMENTS;
        if too_broad && !filter.allow_broad {
            let message = format!(
                "{} edge filter is too broad to apply safely: it matched {} logical edge groups \
                 ({} sharp segments), above the safe limit of {} groups / {} segments (first: \
                 '{first}'; hint: narrow with a ready-made selector from `edges{{doc,entity}}` or \
                 add near/near_radius; pass edges.allow_broad=true to confirm a deliberate \
                 broad selection)",
                kind.name(),
                report.matched,
                report.elements,
                BROAD_FILTER_GROUPS,
                BROAD_FILTER_ELEMENTS
            );
            if preview {
                warnings.push(format!(
                    "preview only: the live command would refuse this selection — {message}"
                ));
                return Ok(warnings);
            }
            return Err(Error::Invalid(message));
        }
        let confirmed = if filter.allow_broad && too_broad { " (confirmed with allow_broad)" } else { "" };
        warnings.push(format!(
            "{} matched {} logical edge groups ({} sharp segments){confirmed}; the first is \
             '{first}' (hint: use a selector from `edges{{doc,entity}}` if you meant one edge)",
            kind.name(),
            report.matched,
            report.elements
        ));
    }
    Ok(warnings)
}

fn drift_expected_count(expected: Option<usize>) -> String {
    expected.map(|n| n.to_string()).unwrap_or_else(|| "?".into())
}

/// Reshape one solid in place (fillet/chamfer). The entity keeps its id,
/// name, color, transform and local frame; only the mesh changes.
///
/// The cut is computed in **world space**, so `radius` and the edge filter
/// are in the coordinates the user sees even when the entity is rotated or
/// scaled. The result is mapped back through the inverse transform, which
/// also means a scaled entity gets a fillet that scales with it.
pub(crate) fn reshape(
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
    let warnings = match &reference {
        Some(report) => edge_filter_findings(kind, filter, report, false)?,
        None => Vec::new(),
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
    Ok(CommandResult::EntityModified { doc, entity, edges, volume, mesh, reference, warnings })
}

/// Dry-run a fillet/chamfer: resolve the selector, apply the cut to a scratch
/// world-space copy and run the mesh trust checks, without touching the
/// entity, the program or reference bindings. A broad filter that a live
/// command would refuse is still evaluated; `would_apply` reports the guard.
#[allow(clippy::too_many_arguments)]
pub(crate) fn preview_reshape(
    d: &Document,
    doc: DocId,
    entity: EntityId,
    kind: fillet::Kind,
    edges: Option<&EdgeFilter>,
    min_angle_deg: Option<f64>,
    extent: Option<[f64; 2]>,
) -> Result<CommandResult> {
    let min_angle_deg = min_angle_deg.unwrap_or(30.0);
    let e = d.state.entities.get(&entity).ok_or(Error::UnknownEntity { doc, entity })?;
    if matches!(e.shape, Shape::Sketch { .. }) {
        return Err(Error::Invalid(format!(
            "entity {entity} is a sketch (hint: fillet/chamfer apply to printable solids; \
             extrude the sketch into a solid first)"
        )));
    }
    let transform = e.transform();
    let world_before = transform_mesh(&e.mesh, &transform);
    let tris_before = e.mesh.indices.len() / 3;
    let volume_before = fillet::signed_volume(&world_before);

    let empty = EdgeFilter::default();
    let filter = edges.unwrap_or(&empty);
    let topology = refs::topology(&world_before, entity, min_angle_deg)?;
    let reference = refs::match_edges(&topology, filter);
    let would_apply = !broad_filter_refused(filter, &reference);
    let mut warnings = edge_filter_findings(kind, filter, &reference, true)?;

    let (world_after, touched) = fillet::apply(&world_before, kind, filter, min_angle_deg, extent)?;
    let check = validate::check_solid(&world_after);
    let clean = check.watertight
        && check.non_manifold_edges == 0
        && check.self_intersections == 0
        && check.volume > 0.0;
    if check.self_intersections > 0 {
        let at = check
            .self_intersection_points
            .first()
            .map(|p| format!(" (first near ({:.2}, {:.2}, {:.2}))", p[0], p[1], p[2]))
            .unwrap_or_default();
        warnings.push(format!(
            "preview predicts {} self-intersection(s){at}; try a smaller size or narrow the \
             selector before applying",
            check.self_intersections
        ));
    }
    if !check.watertight || check.non_manifold_edges > 0 || check.volume <= 0.0 {
        warnings.push(format!(
            "preview predicts an invalid mesh: watertight={}, open_edges={}, \
             non_manifold_edges={}, volume={:.3}",
            check.watertight, check.open_edges, check.non_manifold_edges, check.volume
        ));
    }
    if check.degenerate_tris > 0 && clean {
        warnings.push(format!(
            "preview predicts {} degenerate triangle(s) (usually a tangent seam, tolerated by \
             validate but worth checking after apply)",
            check.degenerate_tris
        ));
    }

    Ok(CommandResult::ReshapePreview {
        doc,
        entity,
        operation: kind.name().into(),
        would_apply,
        clean,
        edges: touched,
        reference,
        tris_before,
        tris_after: check.tris,
        tri_delta: check.tris as i64 - tris_before as i64,
        volume_before,
        volume_after: check.volume,
        volume_delta: check.volume - volume_before,
        watertight: check.watertight,
        open_edges: check.open_edges,
        non_manifold_edges: check.non_manifold_edges,
        degenerate_tris: check.degenerate_tris,
        self_intersections: check.self_intersections,
        self_intersection_points: check.self_intersection_points,
        warnings,
    })
}

/// Store what an edge selector resolved to in the program step that carries
/// it, on first use. A selector that already carries an expectation is never
/// silently rebound: a replay compares against the old binding and reports
/// drift, so the agent has to re-author the reference deliberately.
pub(crate) fn bind_edge_expect(d: &mut Document, report: &ReferenceReport) {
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
pub(crate) fn bind_face_expect(d: &mut Document, report: &ReferenceReport) {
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
pub(crate) fn rebuild_dependents(d: &mut Document, doc: DocId, sketch: EntityId) -> Result<()> {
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

pub(crate) enum ExtrudeKind {
    Extrude(f64),
    Revolve(f64, RevolveAxis, Option<u32>),
}

/// Mutable access to a sketch entity's shape fields; error if not a sketch.
/// Returns `(elements, constraints, next_element, next_constraint, solved,
/// residual, dof, over_constrained, diagnostics)`.
#[allow(clippy::type_complexity)]
pub(crate) fn sketch_parts(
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
pub(crate) fn refresh_sketch(d: &mut Document, doc: DocId, sketch: EntityId) -> Result<sketch::SolveReport> {
    let (mut elements, constraints) = {
        let (se, sc, ..) = sketch_parts(d, sketch)?;
        (se.clone(), sc.clone())
    };
    let report = sketch::solve(&mut elements, &constraints);
    let mesh = sketch::display_mesh(&elements);
    crate::meshutil::validate_mesh_finite(&mesh, "sketch display geometry")?;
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
pub(crate) enum SketchOutcome {
    Element(DocId, EntityId, u64),
    Constraint(DocId, EntityId, u64, sketch::SolveReport),
}

pub(crate) fn edited_result(
    d: &Document,
    doc: DocId,
    sketch: EntityId,
    edit: sketch::SketchEdit,
) -> CommandResult {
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

pub(crate) fn nc_ref_remap(value: &mut u64, pair: &(u64, u64)) {
    if *value == pair.0 {
        *value = pair.1;
    }
}

pub(crate) fn sketch_result(outcome: SketchOutcome) -> CommandResult {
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
