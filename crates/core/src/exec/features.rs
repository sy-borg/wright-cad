//! `features` modeling commands.

use crate::{
    Document, Entity, Error, Result, Shape, create_copy, ensure_solid, pattern, pattern_result,
    rebuild, refs, resolve_mirror_plane, sketch_profile, solid, validate_count, vecmath,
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
            let dir = vecmath::normalize(direction);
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

        _ => unreachable!("command is not handled by this exec family"),
    }
}
