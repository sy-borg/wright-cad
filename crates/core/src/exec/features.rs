//! `features` modeling commands.

use crate::{
    Document, Error, Result, Shape, create_copy, ensure_solid, insert_cached_entity, mat4, pattern,
    pattern_result, rebuild, refs, resolve_mirror_plane, sketch_profile, solid, validate_count,
    vecmath,
};

use wright_protocol::{
    Command, CommandResult, RevolveAxis,
};


pub(super) fn exec(d: &mut Document, command: &Command) -> Result<CommandResult> {
    match command {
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
            let (id, volume, tris) = insert_cached_entity(
                d,
                Shape::Extrude { sketch: *sketch, distance },
                name.clone().unwrap_or_else(|| "extrude".into()),
                color.unwrap_or(crate::DEFAULT_SOLID_COLOR),
                (translation, rotation_deg, scale),
                key,
                cached,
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
            let (id, volume, tris) = insert_cached_entity(
                d,
                Shape::Revolve { sketch: *sketch, angle_deg: angle, axis, segments },
                name.clone().unwrap_or_else(|| "revolve".into()),
                color.unwrap_or(crate::DEFAULT_SOLID_COLOR),
                (translation, rotation_deg, scale),
                key,
                cached,
            );
            Ok(CommandResult::SolidCreated { doc: *doc, entity: id, sketch: *sketch, volume, tris })
        },

        // --- shape leverage ------------------------------------------------

        Command::LinearPattern {
            doc,
            entities,
            direction,
            spacing,
            count,
            exclude_original,
            name,
            color,
        } => {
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
            let dir = vecmath::normalize(direction);
            let indices: Vec<u32> = if *exclude_original {
                (0..count).collect()
            } else {
                (1..count).collect()
            };
            let mut created = Vec::new();
            for &source in entities {
                let e = d.state.entities.get(&source).ok_or(Error::UnknownEntity { doc: *doc, entity: source })?;
                ensure_solid(e, "linear_pattern")?;
                for &i in &indices {
                    let kind = pattern::CopyKind::Linear { direction: dir, spacing, index: i };
                    let id =
                        create_copy(d, *doc, source, kind, *exclude_original, name.clone(), *color)?;
                    created.push(id);
                }
            }
            Ok(pattern_result(*doc, d, created, None))
        },

        Command::CircularPattern {
            doc,
            entities,
            center,
            axis,
            angle_deg,
            count,
            phase_deg,
            exclude_original,
            name,
            color,
        } => {
            let center = match center {
                Some(c) => d.resolve3(c)?,
                None => [0.0; 3],
            };
            let axis = axis.map(vecmath::normalize).unwrap_or([0.0, 0.0, 1.0]);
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
            let phase = match phase_deg {
                Some(v) => d.resolve(v)?,
                None => 0.0,
            };
            if !phase.is_finite() {
                return Err(Error::Invalid(
                    "circular_pattern phase_deg must be finite".into(),
                ));
            }
            let count = validate_count(d.resolve(count)?)?;
            // Validate all sources before rotating or creating anything, so a
            // bad id cannot leave a half-applied pattern behind.
            for &source in entities {
                let e = d.state.entities.get(&source).ok_or(Error::UnknownEntity { doc: *doc, entity: source })?;
                ensure_solid(e, "circular_pattern")?;
            }
            let step = angle / count as f64;
            let indices: Vec<u32> = if *exclude_original {
                (0..count).collect()
            } else {
                (1..count).collect()
            };
            if phase != 0.0 {
                for &source in entities {
                    let e = d.entity_mut(source)?;
                    let delta = mat4::rotation_axis_angle(axis, phase);
                    let rotated = mat4::transform_direction(
                        &delta,
                        vecmath::sub(e.translation, center),
                    );
                    e.translation = vecmath::add(center, rotated);
                    let orientation = mat4::mul(
                        &delta,
                        &mat4::rotation_xyz_deg(e.rotation_deg),
                    );
                    e.rotation_deg = mat4::euler_xyz_deg(&orientation);
                }
            }
            let mut created = Vec::new();
            for &source in entities {
                for &i in &indices {
                    let kind = pattern::CopyKind::Circular { center, axis, step_deg: step, index: i };
                    let id =
                        create_copy(d, *doc, source, kind, *exclude_original, name.clone(), *color)?;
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
                let id = create_copy(d, *doc, source, kind, false, name.clone(), *color)?;
                created.push(id);
            }
            let reference = refs::mirror_report(origin, normal);
            d.record_reference(&reference);
            Ok(pattern_result(*doc, d, created, Some(reference)))
        },

        _ => unreachable!("command is not handled by this exec family"),
    }
}
