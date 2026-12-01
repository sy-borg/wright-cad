//! `assembly` modeling commands.

use crate::{
    Document, Result, assembly,
};

use wright_protocol::{
    Command, CommandResult,
};


pub(super) fn exec(d: &mut Document, command: &Command) -> Result<CommandResult> {
    match command {
        Command::AddPart { doc, name, part } => {
            assembly::register_part(d, *doc, name, part.clone())
        },

        Command::AddInstance {
            doc,
            part,
            name,
            translation,
            rotation_deg,
            scale,
            parameters,
        } => assembly::add_instance(
            d,
            *doc,
            part,
            name,
            translation.as_ref(),
            rotation_deg.as_ref(),
            scale.as_ref(),
            parameters.as_ref(),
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

        Command::Mate { doc, kind, a, b, offset } => {
            assembly::mate(d, *doc, *kind, a, b, offset.as_ref())
        },

        _ => unreachable!("command is not handled by this exec family"),
    }
}
