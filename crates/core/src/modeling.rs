//! Shared modeling helpers: entity creation, solid replacement and pattern/copy plumbing.

use crate::{
    Document, Entity, Error, Result, Shape, boolean, exec, fillet, geo, hole, mat4, pattern, plane,
    rebuild, refs, shell,
};

use wright_protocol::{
    Command, CommandResult, DocId, EntityId, Mat4, Mesh, MirrorPlane, ReferenceReport, Rgba, Vec3,
};


/// Replace an entity's local mesh with a world-space result, mapping through
/// the inverse placement and re-deriving crease normals.
pub(crate) fn adopt_world_mesh(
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
pub(crate) fn execute_modeling(d: &mut Document, command: &Command) -> Result<CommandResult> {
    d.checkpoint();
    append_modeling(d, command)
}

/// Append and run one modeling command against the current checkpoint.
/// The caller owns the checkpoint so several steps can undo as one action.
pub(crate) fn append_modeling(d: &mut Document, command: &Command) -> Result<CommandResult> {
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

/// Build a pattern/mirror result from the copies just created.
pub(crate) fn pattern_result(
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

pub(crate) fn validate_count(count: f64) -> Result<u32> {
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

pub(crate) fn normalize3(v: Vec3) -> Vec3 {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len < 1e-12 { [0.0; 3] } else { [v[0] / len, v[1] / len, v[2] / len] }
}

pub(crate) fn ensure_solid(entity: &Entity, what: &str) -> Result<()> {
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

pub(crate) fn resolve_mirror_plane(d: &Document, plane: &MirrorPlane) -> Result<(Vec3, Vec3)> {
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
pub(crate) fn create_copy(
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
pub(crate) fn localize_world(transform: &Mat4, world: &Mesh) -> Result<Mesh> {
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

pub(crate) fn shell_solid(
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

pub(crate) fn hole_solid(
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
pub(crate) fn editable_solid(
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
pub(crate) fn poly_signed_area(pts: &[[f64; 2]]) -> f64 {
    let mut a = 0.0;
    for i in 0..pts.len() {
        let p = pts[i];
        let q = pts[(i + 1) % pts.len()];
        a += p[0] * q[1] - q[0] * p[1];
    }
    a * 0.5
}

pub(crate) fn ring_area(ring: &[Vec3]) -> f64 {
    let mut a = 0.0;
    for i in 0..ring.len() {
        let p = ring[i];
        let q = ring[(i + 1) % ring.len()];
        a += p[0] * q[1] - q[0] * p[1];
    }
    a.abs() * 0.5
}

pub(crate) fn loft_centroid(ring: &[Vec3]) -> Vec3 {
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
pub(crate) fn add_entity(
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
