//! Shared modeling helpers: entity creation, solid replacement and pattern/copy plumbing.

use crate::{
    Document, Entity, Error, Result, Shape, boolean, exec, fillet, geo, hole, mat4, pattern, plane,
    rebuild, refs, shell,
};

use wright_protocol::{
    Command, CommandResult, DocId, EntityId, FaceSelector, Mat4, Mesh, MirrorPlane, ReferenceReport,
    Rgba, Vec3,
};

/// Entity placement tuple: translation, rotation (degrees) and scale.
pub(crate) type Placement = (Vec3, Vec3, Vec3);

/// An unrotated, unscaled placement at `translation`.
pub(crate) fn placement_at(translation: Vec3) -> Placement {
    (translation, [0.0; 3], [1.0; 3])
}

/// Insert a fully built entity and allocate its id.
pub(crate) fn insert_entity(
    d: &mut Document,
    shape: Shape,
    name: String,
    color: Rgba,
    placement: Placement,
    mesh: Mesh,
    geom_key: rebuild::GeomKey,
) -> EntityId {
    let id = d.next_entity();
    let (translation, rotation_deg, scale) = placement;
    d.state.entities.insert(
        id,
        Entity {
            id,
            name,
            shape,
            mesh,
            translation,
            rotation_deg,
            scale,
            color,
            geom_key,
        },
    );
    id
}

/// Insert an entity from a cached geometry result, returning its id along
/// with the cached volume and triangle count that commands report.
pub(crate) fn insert_cached_entity(
    d: &mut Document,
    shape: Shape,
    name: String,
    color: Rgba,
    placement: Placement,
    key: rebuild::GeomKey,
    cached: rebuild::CachedGeometry,
) -> (EntityId, f64, usize) {
    let volume = cached.volume.unwrap_or(0.0);
    let tris = cached.mesh.indices.len() / 3;
    let id = insert_entity(d, shape, name, color, placement, cached.mesh, key);
    (id, volume, tris)
}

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
    crate::meshutil::validate_mesh_finite(world, "solid geometry")?;
    let inv = mat4::inverse(&transform)
        .ok_or_else(|| Error::Invalid(format!("entity {entity} has a singular transform")))?;
    let positions: Vec<[f32; 3]> =
        world.positions.iter().map(|&p| mat4::transform_point(&inv, p)).collect();
    let mesh = boolean::crease_mesh(&positions, &world.indices);
    crate::meshutil::validate_mesh_finite(&mesh, "solid geometry")?;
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
            let normal = d.resolve3(normal)?;
            let frame = plane::custom_frame(origin, normal, None)?;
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
    hide_source: bool,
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
    let id = insert_entity(
        d,
        Shape::Copy { source, kind, hide_source },
        name,
        color.unwrap_or(source_color),
        (geometry.translation, geometry.rotation_deg, geometry.scale),
        geometry.mesh,
        key,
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
    let mesh = boolean::crease_mesh(&positions, &world.indices);
    crate::meshutil::validate_mesh_finite(&mesh, "solid geometry")?;
    Ok(mesh)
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
    Ok(CommandResult::EntityReshaped {
        doc,
        entity,
        volume,
        tris,
        mesh,
        reference: None,
        warnings: Vec::new(),
    })
}

/// Immediate counterpart of `validate`'s reference check for a hole: surface
/// an ambiguous entry-face resolution right in the command result.
fn hole_reference_warnings(report: &ReferenceReport) -> Vec<String> {
    if !(report.ambiguous && report.matched > 1) {
        return Vec::new();
    }
    let first = report
        .descriptors
        .first()
        .cloned()
        .unwrap_or_else(|| "unknown".into());
    vec![format!(
        "hole entry face is ambiguous: matched {} face group(s); the first is '{}' \
         (hint: pass an explicit `face` selector from `faces{{doc,entity}}` or move `center` \
         onto the intended patch)",
        report.matched, first
    )]
}

pub(crate) fn hole_solid(
    d: &mut Document,
    doc: DocId,
    entity: EntityId,
    spec: hole::HoleSpec,
    face: Option<&FaceSelector>,
) -> Result<CommandResult> {
    if let Some(selector) = face {
        if selector.entity != entity {
            return Err(Error::Invalid(format!(
                "hole face selector names entity {} but the hole targets entity {entity} (hint:                  pass a face selector from `faces{{doc, entity:{entity}}}` or omit `face`)",
                selector.entity
            )));
        }
    }
    let (input_key, placement, transform) = editable_solid(d, doc, entity, "hole")?;
    let key = rebuild::hole_key(input_key, placement, &spec);
    let reference = {
        let e = d.state.entities.get(&entity).ok_or(Error::UnknownEntity { doc, entity })?;
        let world = transform_mesh(&e.mesh, &transform);
        let topology = refs::topology(&world, entity, 30.0)?;
        let report =
            refs::match_entry_face_with_selector(&topology, spec.center, spec.normal, face, None);
        if face.is_some() && report.matched == 0 {
            return Err(Error::Invalid(format!(
                "hole face selector matched no planar face on entity {entity} (hint: list faces                  with `faces{{doc, entity:{entity}}}` and pass its selector, or omit `face`)"
            )));
        }
        Some(report)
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
    let warnings = reference
        .as_ref()
        .map(hole_reference_warnings)
        .unwrap_or_default();
    {
        let e = d.entity_mut(entity)?;
        e.mesh = mesh.clone();
        e.geom_key = key;
    }
    Ok(CommandResult::EntityReshaped {
        doc,
        entity,
        volume,
        tris,
        mesh,
        reference,
        warnings,
    })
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

/// Signed area of a 2D polygon loop (positive when counter-clockwise).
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

/// Compute a mesh's bounding-box center and shift positions so the box is
/// centered on the origin. Returns `(mesh, center)` where `center` is the
/// translation that undoes the shift (i.e. the original center).
pub(crate) fn recenter(mesh: &Mesh) -> (Mesh, Vec3) {
    let bbox = crate::meshutil::bbox_of(mesh);
    let center = if mesh.positions.is_empty() {
        [0.0; 3]
    } else {
        [
            (bbox.min[0] + bbox.max[0]) / 2.0,
            (bbox.min[1] + bbox.max[1]) / 2.0,
            (bbox.min[2] + bbox.max[2]) / 2.0,
        ]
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
    let transform = mat4::compose(translation, rotation_deg, scale);
    crate::meshutil::validate_export_mesh(
        &mesh,
        &transform,
        &format!("entity '{}'", name.trim()),
    )?;
    let id = insert_entity(
        d,
        shape,
        name,
        color.unwrap_or(crate::DEFAULT_SOLID_COLOR),
        (translation, rotation_deg, scale),
        mesh,
        geom_key,
    );
    let mesh = d.state.entities[&id].mesh.clone();
    Ok(CommandResult::EntityCreated { doc, entity: id, mesh, reference: None, warnings: Vec::new() })
}
