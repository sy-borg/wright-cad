//! Modeling command dispatch, split by family.
//!
//! [`exec`] is the only entry point: it routes a recorded command to the
//! module that owns its arm. Each family module keeps the original arms and
//! their early-error semantics; the match here is the ownership table.

use wright_protocol::{Command, CommandResult};

use crate::document::Document;
use crate::{Error, Result};

mod primitives;
mod entity;
mod solid;
mod sketch;
mod features;
mod assembly;

/// Execute one modeling command against a document. Session commands are not
/// modeling commands and are rejected here.
pub(crate) fn exec(d: &mut Document, command: &Command) -> Result<CommandResult> {
    let result = exec_family(d, command)?;
    // Every modeling path ends here: reject geometry that became non-finite
    // or unrepresentable as f32 (overflowing transforms, huge kernel output,
    // ...) before it is committed to the live scene or replay state.
    for e in d.state.entities.values() {
        crate::meshutil::validate_placed_mesh(
            &e.mesh,
            &e.transform(),
            &format!("entity '{}'", e.name.trim()),
        )?;
    }
    Ok(result)
}

fn exec_family(d: &mut Document, command: &Command) -> Result<CommandResult> {
    match command {
        Command::AddBox { .. }
        | Command::AddSphere { .. }
        | Command::AddCylinder { .. }
        | Command::AddMesh { .. } => primitives::exec(d, command),
        Command::Transform { .. }
        | Command::SetColor { .. }
        | Command::SetMaterial { .. }
        | Command::Delete { .. } => entity::exec(d, command),
        Command::Boolean { .. }
        | Command::FuseMesh { .. }
        | Command::Fillet { .. }
        | Command::Chamfer { .. }
        | Command::Split { .. }
        | Command::OffsetSolid { .. }
        | Command::Draft { .. }
        | Command::Thicken { .. }
        | Command::Rib { .. }
        | Command::Emboss { .. }
        | Command::Shell { .. }
        | Command::Hole { .. }
        | Command::RepairMesh { .. }
        | Command::Sweep { .. }
        | Command::Loft { .. }
        | Command::Thread { .. } => solid::exec(d, command),
        Command::AddSketch { .. }
        | Command::AddSketchLine { .. }
        | Command::AddSketchCircle { .. }
        | Command::AddSketchArc { .. }
        | Command::AddSketchSpline { .. }
        | Command::AddSketchEllipse { .. }
        | Command::AddSketchPoint { .. }
        | Command::AddSketchText { .. }
        | Command::SketchFillet { .. }
        | Command::SketchChamfer { .. }
        | Command::SketchPattern { .. }
        | Command::SketchBoolean { .. }
        | Command::AddSketchCurves { .. }
        | Command::Section { .. }
        | Command::Project { .. }
        | Command::Constrain { .. }
        | Command::RemoveConstraint { .. }
        | Command::MoveSketchPoint { .. }
        | Command::DeleteSketchElement { .. }
        | Command::TrimSketch { .. }
        | Command::ExtendSketch { .. }
        | Command::OffsetSketch { .. } => sketch::exec(d, command),
        Command::Extrude { .. }
        | Command::Revolve { .. }
        | Command::LinearPattern { .. }
        | Command::CircularPattern { .. }
        | Command::Mirror { .. } => features::exec(d, command),
        Command::AddPart { .. }
        | Command::ReplacePart { .. }
        | Command::AddInstance { .. }
        | Command::SetInstanceAppearance { .. }
        | Command::AddConnector { .. }
        | Command::MoveInstance { .. }
        | Command::Explode { .. }
        | Command::Mate { .. }
        | Command::AddMate { .. }
        | Command::SolveMates { .. }
        | Command::GroundInstance { .. } => assembly::exec(d, command),
        _ => Err(Error::Invalid("not a modeling command".into())),
    }
}
