//! `entity` modeling commands.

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
        } => {
            let translation = translation.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let rotation_deg = rotation_deg.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let scale = scale.as_ref().map(|v| d.resolve3(v)).transpose()?;
            let before = {
                let e = d
                    .state
                    .entities
                    .get(entity)
                    .ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                entity_pose(e)
            };
            let e = d.entity_mut(*entity)?;
            if *compose {
                // Apply a delta to the current pose: translation accumulates
                // in world space, rotation pre-multiplies in world axes about
                // the entity origin, and scale multiplies local components.
                if let Some(t) = translation {
                    e.translation = [
                        e.translation[0] + t[0],
                        e.translation[1] + t[1],
                        e.translation[2] + t[2],
                    ];
                }
                if let Some(r) = rotation_deg {
                    let combined = mat4::mul(
                        &mat4::rotation_xyz_deg(r),
                        &mat4::rotation_xyz_deg(e.rotation_deg),
                    );
                    e.rotation_deg = mat4::euler_xyz_deg(&combined);
                }
                if let Some(s) = scale {
                    e.scale = [e.scale[0] * s[0], e.scale[1] * s[1], e.scale[2] * s[2]];
                }
            } else {
                if let Some(t) = translation {
                    e.translation = t;
                }
                if let Some(r) = rotation_deg {
                    e.rotation_deg = r;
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
            if d.state.entities.remove(entity).is_none() {
                return Err(Error::UnknownEntity { doc: *doc, entity: *entity });
            }
            d.state.materials.remove(entity);
            // Deleting a sketch also removes the solids built from it, and
            // deleting a solid removes its pattern/mirror copies — otherwise
            // replay would hit a dangling reference.
            let dependents: Vec<EntityId> = d
                .state.entities
                .iter()
                .filter(|(_, e)| match &e.shape {
                    Shape::Extrude { sketch, .. }
                    | Shape::Thicken { sketch, .. }
                    | Shape::Revolve { sketch, .. }
                    | Shape::Sweep { sketch } => *sketch == *entity,
                    Shape::Loft { sketches } => sketches.contains(entity),
                    Shape::Copy { source, .. } => source == entity,
                    _ => false,
                })
                .map(|(id, _)| *id)
                .collect();
            for id in dependents {
                d.state.entities.remove(&id);
                d.state.materials.remove(&id);
            }
            Ok(CommandResult::Deleted { doc: *doc, entity: *entity })
        },

        _ => unreachable!("command is not handled by this exec family"),
    }
}
