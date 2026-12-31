//! `entity` modeling commands.

use std::collections::BTreeSet;

use crate::{
    Document, Entity, Error, Result, Shape, ensure_solid, mat4, print, world_bbox,
};

use wright_protocol::{
    Command, CommandResult, EntityId, EntityPose,
};

fn entity_pose(e: &Entity) -> EntityPose {
    let transform = e.transform();
    EntityPose {
        translation: e.translation,
        rotation_deg: e.rotation_deg,
        scale: e.scale,
        transform,
        world_bbox: world_bbox(&e.mesh, &transform),
    }
}

pub(super) fn exec(d: &mut Document, command: &Command) -> Result<CommandResult> {
    match command {
        Command::Transform {
            doc,
            entity,
            translation,
            rotation_deg,
            scale,
            compose,
            pivot,
        } => {
            let translation = translation.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let rotation_deg = rotation_deg.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let scale = scale.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let pivot = pivot.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let before = {
                let e = d
                    .state
                    .entities
                    .get(entity)
                    .ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                entity_pose(e)
            };
            let orbit = |p: [f64; 3], pivot: [f64; 3], rotation: &wright_protocol::Mat4| -> [f64; 3] {
                let rel = [p[0] - pivot[0], p[1] - pivot[1], p[2] - pivot[2]];
                let m = rotation;
                [
                    pivot[0]
                        + m[0][0] as f64 * rel[0]
                        + m[1][0] as f64 * rel[1]
                        + m[2][0] as f64 * rel[2],
                    pivot[1]
                        + m[0][1] as f64 * rel[0]
                        + m[1][1] as f64 * rel[1]
                        + m[2][1] as f64 * rel[2],
                    pivot[2]
                        + m[0][2] as f64 * rel[0]
                        + m[1][2] as f64 * rel[1]
                        + m[2][2] as f64 * rel[2],
                ]
            };
            let e = d.entity_mut(*entity)?;
            if *compose {
                // Apply a delta to the current pose: translation accumulates
                // in world space, rotation pre-multiplies in world axes about
                // the entity origin (or orbits `pivot`), and scale multiplies
                // local components.
                if let Some(r) = rotation_deg {
                    let delta = mat4::rotation_xyz_deg(r);
                    if let Some(pivot) = pivot {
                        e.translation = orbit(e.translation, pivot, &delta);
                    }
                    let combined =
                        mat4::mul(&delta, &mat4::rotation_xyz_deg(e.rotation_deg));
                    e.rotation_deg = mat4::euler_xyz_deg(&combined);
                }
                if let Some(t) = translation {
                    e.translation = [
                        e.translation[0] + t[0],
                        e.translation[1] + t[1],
                        e.translation[2] + t[2],
                    ];
                }
                if let Some(s) = scale {
                    e.scale = [e.scale[0] * s[0], e.scale[1] * s[1], e.scale[2] * s[2]];
                }
            } else {
                if let Some(r) = rotation_deg {
                    if let Some(pivot) = pivot {
                        let old = mat4::rotation_xyz_deg(e.rotation_deg);
                        let new = mat4::rotation_xyz_deg(r);
                        if let Some(inv) = mat4::inverse(&old) {
                            let delta = mat4::mul(&new, &inv);
                            e.translation = orbit(e.translation, pivot, &delta);
                        }
                    }
                    e.rotation_deg = r;
                }
                if let Some(t) = translation {
                    e.translation = t;
                }
                if let Some(s) = scale {
                    e.scale = s;
                }
            }
            let is_sketch = matches!(e.shape, Shape::Sketch { .. });
            if is_sketch {
                // Solids built from the sketch follow its placement.
                d.after_sketch_change(*doc, *entity)?;
            }
            let e = d.entity_mut(*entity)?;
            crate::meshutil::validate_placed_mesh(
                &e.mesh,
                &e.transform(),
                &format!("entity '{}'", e.name.trim()),
            )?;
            let after = entity_pose(e);
            Ok(CommandResult::Transformed {
                doc: *doc,
                entity: *entity,
                before: Some(before),
                after: Some(after),
            })
        },

        Command::SetColor { doc, entity, color } => {
            d.entity_mut(*entity)?.color = *color;
            Ok(CommandResult::Transformed {
                doc: *doc,
                entity: *entity,
                before: None,
                after: None,
            })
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

        Command::Delete { doc, entity } => {
            if !d.state.entities.contains_key(entity) {
                // Older saved programs explicitly deleted a mirror/pattern
                // copy that a previous delete now removes transitively via
                // its cascade. Replaying that cleanup step is a no-op; a
                // genuinely unknown id is still an error.
                if d.state.cascade_deleted.contains(entity) {
                    return Ok(CommandResult::Deleted {
                        doc: *doc,
                        entity: *entity,
                        cascaded: Vec::new(),
                    });
                }
                return Err(Error::UnknownEntity { doc: *doc, entity: *entity });
            }
            // Deleting a sketch also removes the solids built from it, and
            // deleting a solid removes its pattern/mirror copies (and
            // anything downstream of those) — otherwise replay would hit a
            // dangling reference. Boolean results are intentionally not
            // cascaded: they keep their baked mesh and replay from operands
            // created before the delete step.
            let mut to_remove: BTreeSet<EntityId> = BTreeSet::from([*entity]);
            loop {
                let mut grew = false;
                for (id, e) in &d.state.entities {
                    if to_remove.contains(id) {
                        continue;
                    }
                    let depends = match &e.shape {
                        Shape::Extrude { sketch, .. }
                        | Shape::Thicken { sketch, .. }
                        | Shape::Revolve { sketch, .. }
                        | Shape::Sweep { sketch } => to_remove.contains(sketch),
                        Shape::Loft { sketches } => {
                            sketches.iter().any(|sketch| to_remove.contains(sketch))
                        },
                        Shape::Copy { source, .. } => to_remove.contains(source),
                        _ => false,
                    };
                    if depends {
                        to_remove.insert(*id);
                        grew = true;
                    }
                }
                if !grew {
                    break;
                }
            }
            for id in &to_remove {
                d.state.entities.remove(id);
                d.state.materials.remove(id);
            }
            let cascaded: Vec<EntityId> =
                to_remove.into_iter().filter(|id| id != entity).collect();
            d.state.cascade_deleted.extend(cascaded.iter().copied());
            Ok(CommandResult::Deleted { doc: *doc, entity: *entity, cascaded })
        },

        _ => unreachable!("command is not handled by this exec family"),
    }
}
