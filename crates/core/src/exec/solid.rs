//! `solid` modeling commands.

use crate::{
    Document, Error, Result, Shape, adopt_world_mesh, boolean, fillet, hole, hole_solid,
    insert_cached_entity, insert_entity, intersection_sources, loft, mat4, mesh_import,
    placement_at, poly_signed_area, preview_reshape, print, rebuild, recenter, repair, reshape,
    resolve_work_plane,
    ring_area, shell_solid, sketch, sketch_profile, solid, sweep, thread, transform_mesh, validate,
    vecmath,
};

use wright_protocol::{
    BooleanOp, Command, CommandResult, EntityId, Mesh, Vec3,
};

/// Warn immediately when a boolean result (not just a later `validate`) has
/// self-intersecting surfaces or degenerate triangles. A crossing names the
/// input whose bbox contains the first crossing point and that input's last
/// in-place feature.
fn boolean_mesh_warnings(
    d: &Document,
    entities: &[EntityId],
    local_mesh: &Mesh,
    center: Vec3,
) -> Vec<String> {
    let mut warnings = Vec::new();
    let (count, local_points) = validate::self_intersection_report(local_mesh);
    if count > 0 {
        let points: Vec<Vec3> = local_points
            .iter()
            .map(|p| [p[0] + center[0], p[1] + center[1], p[2] + center[2]])
            .collect();
        let sources = intersection_sources(d, entities);
        warnings.push(format!(
            "boolean result self-intersects in {count} triangle pair(s); {} (hint: the kernel \
             emitted a crossing surface; inspect that input's last feature or test a nearby \
             chamfer/fillet size)",
            validate::describe_self_intersections(&points, &sources)
        ));
    }
    let degenerate = validate::degenerate_triangle_count(local_mesh);
    if degenerate > 0 {
        warnings.push(format!(
            "boolean result has {}",
            validate::describe_degenerate_triangles(degenerate)
        ));
    }
    warnings
}


pub(super) fn exec(d: &mut Document, command: &Command) -> Result<CommandResult> {
    match command {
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
            let placement = placement_at(center);
            let warnings = boolean_mesh_warnings(d, entities, &cached.mesh, center);
            let (id, _, _) = insert_cached_entity(
                d,
                Shape::Boolean { op: *op, entities: entities.clone() },
                name.clone().unwrap_or_else(|| op.as_str().to_string()),
                color.unwrap_or(source_color.unwrap_or(crate::DEFAULT_SOLID_COLOR)),
                placement,
                key,
                cached,
            );
            let mesh = d.state.entities[&id].mesh.clone();
            Ok(CommandResult::EntityCreated { doc: *doc, entity: id, mesh, reference: None, warnings })
        },

        Command::Fillet {
            doc,
            entity,
            radius,
            radius_end,
            extent,
            edges,
            min_angle_deg,
            segments,
            dry_run,
        } => {
            let radius = d.resolve(radius)?;
            let radius_end = match radius_end {
                Some(v) => d.resolve(v)?,
                None => radius,
            };
            if let Some(n) = segments {
                if !(1..=128).contains(n) {
                    return Err(Error::Invalid(format!(
                        "fillet segments must be between 1 and 128 facets per arc (got {n}; \
                         hint: 4-8 is a light rim, 16 is the default)"
                    )));
                }
            }
            let kind = fillet::Kind::Fillet { radius, radius_end, segments: *segments };
            if *dry_run {
                preview_reshape(d, *doc, *entity, kind, edges.as_ref(), *min_angle_deg, *extent)
            } else {
                reshape(d, *doc, *entity, kind, edges.as_ref(), *min_angle_deg, *extent)
            }
        },

        Command::Chamfer {
            doc,
            entity,
            distance,
            distance2,
            edges,
            min_angle_deg,
            dry_run,
        } => {
            let distance = d.resolve(distance)?;
            let d2 = match distance2 {
                Some(v) => d.resolve(v)?,
                None => distance,
            };
            let kind = fillet::Kind::Chamfer { d1: distance, d2 };
            if *dry_run {
                preview_reshape(d, *doc, *entity, kind, edges.as_ref(), *min_angle_deg, None)
            } else {
                reshape(d, *doc, *entity, kind, edges.as_ref(), *min_angle_deg, None)
            }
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
            let id = insert_entity(
                d,
                Shape::Mesh,
                new_name,
                color.unwrap_or_else(|| {
                    d.state.entities.get(entity).map(|e| e.color).unwrap_or(crate::DEFAULT_SOLID_COLOR)
                }),
                placement_at(center),
                mesh,
                key,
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
            let (id, volume, tris) = insert_cached_entity(
                d,
                Shape::Thicken { sketch: *sketch, thickness },
                name.clone().unwrap_or_else(|| "thicken".into()),
                color.unwrap_or(crate::DEFAULT_SOLID_COLOR),
                (translation, rotation_deg, scale),
                key,
                cached,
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
            let id = insert_entity(
                d,
                Shape::Mesh,
                name.clone().unwrap_or_else(|| "rib".into()),
                color.unwrap_or(crate::DEFAULT_SOLID_COLOR),
                placement_at(center),
                mesh,
                key,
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
            through,
            counterbore_diameter,
            countersink_diameter,
            counterbore_depth,
            countersink_angle_deg,
            segments,
            face,
        } => {
            let depth = depth.as_ref().map(|v| d.resolve(v)).transpose()?;
            if *through && depth.is_some_and(|v| v > 0.0) {
                return Err(Error::Invalid(
                    "hole through:true cannot be combined with a positive depth (hint: omit depth \
                     or use through:false)"
                        .into(),
                ));
            }
            let depth = if *through { None } else { depth };
            let counterbore_diameter = counterbore_diameter
                .as_ref()
                .map(|v| d.resolve(v))
                .transpose()?;
            let countersink_diameter = countersink_diameter
                .as_ref()
                .map(|v| d.resolve(v))
                .transpose()?;
            let counterbore_depth = counterbore_depth.as_ref().map(|v| d.resolve(v)).transpose()?;
            let countersink_angle_deg = countersink_angle_deg
                .as_ref()
                .map(|v| d.resolve(v))
                .transpose()?;
            if counterbore_diameter.is_some() && countersink_diameter.is_some() {
                return Err(Error::Invalid(
                    "give either counterbore_diameter (cylindrical seat) or countersink_diameter \
                     (conical seat), not both"
                        .into(),
                ));
            }
            let (counterbore_diameter, counterbore_depth) = if let Some(dia) = countersink_diameter
            {
                if countersink_angle_deg.is_none() {
                    return Err(Error::Invalid(
                        "countersink_diameter needs countersink_angle_deg (the included angle, \
                         e.g. 90)"
                            .into(),
                    ));
                }
                if counterbore_depth.is_some() {
                    return Err(Error::Invalid(
                        "countersink_diameter is a conical seat; use counterbore_diameter + \
                         counterbore_depth for a cylindrical recess"
                            .into(),
                    ));
                }
                (Some(dia), None)
            } else {
                (counterbore_diameter, counterbore_depth)
            };
            let spec = hole::HoleSpec {
                center: d.resolve3(center)?,
                normal: *normal,
                diameter: d.resolve(diameter)?,
                depth,
                counterbore_diameter,
                counterbore_depth,
                countersink_angle_deg,
                segments: *segments,
            };
            hole_solid(d, *doc, *entity, spec, face.as_ref())
        },

        Command::FuseMesh { doc, entities, name, color } => {
            if entities.is_empty() {
                return Err(Error::Invalid(
                    "fuse_mesh needs at least one source entity (hint: import a mesh or create a \
                     solid first)"
                        .into(),
                ));
            }
            // Operand content keys plus placement, exactly like `boolean`, but
            // with a distinct key because the robust rebuild retriangulates.
            let inputs: Vec<(rebuild::GeomKey, Vec3, Vec3, Vec3)> = entities
                .iter()
                .map(|&eid| {
                    let e = d
                        .state
                        .entities
                        .get(&eid)
                        .ok_or(Error::UnknownEntity { doc: *doc, entity: eid })?;
                    if matches!(e.shape, Shape::Sketch { .. }) {
                        return Err(Error::Invalid(format!(
                            "entity {eid} is a sketch; fuse_mesh applies to printable solids (hint:                              extrude the sketch first)"
                        )));
                    }
                    if e.mesh.indices.is_empty() {
                        return Err(Error::Invalid(format!(
                            "entity {eid} has no geometry to fuse"
                        )));
                    }
                    Ok((e.geom_key, e.translation, e.rotation_deg, e.scale))
                })
                .collect::<Result<Vec<_>>>()?;
            let key = rebuild::fuse_key(&inputs);
            let source_color = entities
                .iter()
                .find_map(|eid| d.state.entities.get(eid).map(|e| e.color));
            // Shell counts are placement-invariant, so the local meshes are
            // enough and no extra world transform is needed.
            let shells_before = entities
                .iter()
                .filter_map(|eid| d.state.entities.get(eid))
                .map(|e| print::shell_count(&e.mesh))
                .sum();

            let cached = d.cached_geometry(key, |d| {
                let mut world: Vec<Mesh> = Vec::with_capacity(entities.len());
                for &eid in entities {
                    let e = d
                        .state
                        .entities
                        .get(&eid)
                        .ok_or(Error::UnknownEntity { doc: *doc, entity: eid })?;
                    world.push(transform_mesh(&e.mesh, &e.transform()));
                }
                let result = boolean::fuse(&world)?;
                let (mesh, center) = recenter(&result);
                Ok(rebuild::CachedGeometry {
                    mesh,
                    volume: None,
                    edges: None,
                    center: Some(center),
                })
            })?;

            let placement = placement_at(cached.center.unwrap_or([0.0; 3]));
            let shells = print::shell_count(&cached.mesh);
            let volume = fillet::signed_volume(&cached.mesh);
            let fused_name = name.clone().unwrap_or_else(|| "fused".to_string());
            let (id, _, tris) = insert_cached_entity(
                d,
                Shape::Boolean { op: BooleanOp::Union, entities: entities.clone() },
                fused_name.clone(),
                color.unwrap_or(source_color.unwrap_or(crate::DEFAULT_SOLID_COLOR)),
                placement,
                key,
                cached,
            );
            let mesh = d.state.entities[&id].mesh.clone();
            Ok(CommandResult::MeshFused {
                doc: *doc,
                entity: id,
                name: fused_name,
                shells_before,
                shells,
                single_shell: shells == 1,
                volume,
                tris,
                mesh,
            })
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

        Command::Sweep {
            doc,
            sketch,
            path,
            segments,
            frame,
            frame_up,
            twist_deg,
            scale_end,
            name,
            color,
        } => {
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
            let frame = *frame;
            let frame_up = frame_up.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let path_geo = sweep::path_geometry(path, *segments, |v| d.resolve(v))?;
            let path = path_geo.points;
            let helix = path_geo.helix;
            let sketch_transform = mat4::compose(translation, rotation_deg, [1.0; 3]);
            let x_ref = mat4::transform_direction(&sketch_transform, [1.0, 0.0, 0.0]);
            let key = rebuild::sweep_key_tapered(
                &scaled, x_ref, &path, frame, frame_up, helix, twist, scale_end,
            );
            let cached = d.cached_geometry(key, |_| {
                let world = sweep::sweep_tapered_framed(
                    &scaled, x_ref, &path, frame, frame_up, helix, twist, scale_end,
                )?;
                let (mesh, center) = recenter(&world);
                Ok(rebuild::CachedGeometry {
                    mesh,
                    volume: Some(fillet::signed_volume(&world)),
                    edges: None,
                    center: Some(center),
                })
            })?;
            let placement = placement_at(cached.center.unwrap_or([0.0; 3]));
            let (id, volume, tris) = insert_cached_entity(
                d,
                Shape::Sweep { sketch: *sketch },
                name.clone().unwrap_or_else(|| "sweep".into()),
                color.unwrap_or(crate::DEFAULT_SOLID_COLOR),
                placement,
                key,
                cached,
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
                        let first = vecmath::centroid(&rings[0]);
                        let last = vecmath::centroid(rings.last().unwrap());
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
            let placement = placement_at(cached.center.unwrap_or([0.0; 3]));
            let (id, volume, tris) = insert_cached_entity(
                d,
                Shape::Loft { sketches: sketches.clone() },
                name.clone().unwrap_or_else(|| "loft".into()),
                color.unwrap_or(crate::DEFAULT_SOLID_COLOR),
                placement,
                key,
                cached,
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
            let placement = placement_at(cached.center.unwrap_or([0.0; 3]));
            let (id, volume, tris) = insert_cached_entity(
                d,
                Shape::Thread,
                name.clone().unwrap_or_else(|| "thread".into()),
                color.unwrap_or(crate::DEFAULT_SOLID_COLOR),
                placement,
                key,
                cached,
            );
            Ok(CommandResult::SolidBuilt {
                doc: *doc,
                entity: id,
                kind: "thread".into(),
                volume,
                tris,
            })
        },

        _ => unreachable!("command is not handled by this exec family"),
    }
}
