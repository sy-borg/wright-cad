//! `assembly` modeling commands.

use crate::{assembly, assembly_solve, Document, Result};

use wright_protocol::{Command, CommandResult};

pub(super) fn exec(d: &mut Document, command: &Command) -> Result<CommandResult> {
    match command {
        Command::AddPart { doc, name, part } => {
            assembly::register_part(d, *doc, name, part.clone())
        },

        Command::ReplacePart { doc, name, part } => {
            assembly::replace_part(d, *doc, name, part.clone())
        },

        Command::AddInstance {
            doc,
            part,
            name,
            translation,
            rotation_deg,
            scale,
            parameters,
            color,
            material,
        } => assembly::add_instance(
            d,
            *doc,
            part,
            name,
            translation.as_ref(),
            rotation_deg.as_ref(),
            scale.as_ref(),
            parameters.as_ref(),
            *color,
            material.as_deref(),
        ),

        Command::SetInstanceAppearance {
            doc,
            instance,
            color,
            material,
            density_g_cm3,
            cost_per_kg,
            clear,
        } => assembly::set_instance_appearance(
            d,
            *doc,
            *instance,
            *color,
            material.as_deref(),
            *density_g_cm3,
            *cost_per_kg,
            *clear,
        ),

        Command::AddConnector { doc, instance, name, point, axis } => {
            assembly::add_connector(d, *doc, *instance, name, point, axis.as_ref())
        },

        Command::MoveInstance { doc, instance, translation, rotation_deg, scale } => {
            assembly::move_instance(
                d,
                *doc,
                *instance,
                translation.as_ref(),
                rotation_deg.as_ref(),
                scale.as_ref(),
            )
        },

        Command::Explode { doc, distance, direction, instances } => {
            assembly::explode(
                d,
                *doc,
                distance.as_ref(),
                direction.as_ref(),
                instances.as_deref(),
            )
        },

        Command::GroundInstance { doc, instance, grounded } => {
            assembly::ground_instance(d, *doc, *instance, *grounded)
        },

        Command::Mate { doc, kind, a, b, offset } => {
            assembly::mate(d, *doc, *kind, a, b, offset.as_ref())
        },

        Command::AddMate {
            doc,
            kind,
            a,
            b,
            offset,
            ratio,
            pitch_radius,
            profile,
        } => assembly_solve::register(
            d,
            *doc,
            *kind,
            a,
            b,
            offset.as_ref(),
            ratio.as_ref(),
            pitch_radius.as_ref(),
            profile.as_ref(),
        ),

        Command::SolveMates { doc, max_iterations, tolerance_mm, tolerance_deg } => {
            assembly_solve::solve(
                d,
                *doc,
                *max_iterations,
                *tolerance_mm,
                *tolerance_deg,
            )
        },

        _ => unreachable!("command is not handled by this exec family"),
    }
}
