//! `sketch` modeling commands.

use crate::{
    Document, Entity, Error, Result, Shape, SketchOutcome, bind_face_expect, edited_result,
    ensure_solid, fill_sketch, import2d, mat4, nc_ref_remap, new_sketch_entity, plane, rebuild,
    refresh_sketch, resolve_sketch_plane, resolve_work_plane, section, sketch, sketch_parts,
    sketch_profile, sketch_result, solid, transform_mesh, validate_count,
};

use wright_protocol::{
    Command, CommandResult, SketchElement, Vec3,
};


pub(super) fn exec(d: &mut Document, command: &Command) -> Result<CommandResult> {
    match command {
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

        _ => unreachable!("command is not handled by this exec family"),
    }
}
