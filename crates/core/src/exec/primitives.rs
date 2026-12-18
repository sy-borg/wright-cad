//! `primitives` modeling commands.

use crate::{
    DEFAULT_SEGMENTS, Document, Entity, Error, MAX_SEGMENTS, Result, Shape, add_entity,
    mesh_import, rebuild, recenter,
};

use wright_protocol::{
    Command, CommandResult,
};


fn bounded_segments(segments: Option<u32>, kind: &str) -> Result<u32> {
    let segments = segments.unwrap_or(DEFAULT_SEGMENTS);
    if segments > MAX_SEGMENTS {
        return Err(Error::Invalid(format!(
            "{kind} segments {segments} exceeds the limit of {MAX_SEGMENTS} (hint: reduce \
             segments or use a coarser mesh)"
        )));
    }
    Ok(segments.max(3))
}

pub(super) fn exec(d: &mut Document, command: &Command) -> Result<CommandResult> {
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
            let segments = bounded_segments(*segments, "sphere")?;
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
            let segments = bounded_segments(*segments, "cylinder")?;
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
            crate::meshutil::validate_placed_mesh(
                &entity.mesh,
                &entity.transform(),
                &format!("entity '{}'", entity.name.trim()),
            )?;
            let mesh = entity.mesh.clone();
            d.state.entities.insert(id, entity);
            Ok(CommandResult::EntityCreated { doc: *doc, entity: id, mesh, reference: None })
        },

        _ => unreachable!("command is not handled by this exec family"),
    }
}
