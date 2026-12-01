//! # wright-core
//!
//! The headless engine. Owns documents and entities, executes
//! [`Command`]s, and produces [`CommandResult`]s. Knows nothing about
//! transport (that's the server) or rendering (that's the viewer).
//!
//! ## The program *is* the function
//!
//! Every modeling command is recorded in the document's `program`, with
//! numeric arguments kept in raw form (`Scalar`), including expressions.
//! Executing the program from an empty document must always reproduce the
//! live state — an invariant maintained by treating (entities, program,
//! parameters, next_entity) as one atomically-snapshotted unit. When a
//! parameter changes, the program is replayed with the new values:
//! identical entity ids, regenerated geometry. Agents author this program;
//! the user only describes intent.

pub mod boolean;
pub mod assembly;
pub mod compare;
pub mod drawing;
pub mod drawing_sheet;
pub mod dxf;
mod document;
pub mod edges;
mod engine;
mod exec;
mod modeling;
mod queries;
mod sketch_ops;
pub mod expr;
pub mod fillet;
pub mod geo;
pub mod hole;
pub mod import2d;
pub mod loft;
pub mod mat4;
pub mod measure;
pub mod mesh_import;
pub mod pattern;
pub mod pick;
pub mod plane;
pub mod primitives;
pub mod print;
mod rebuild;
pub mod refs;
pub mod render;
pub mod repair;
pub mod section;
pub mod shell;
pub mod sketch;
pub mod solid;
pub mod solid_edit;
pub mod split;
pub mod step;
pub mod stl;
pub mod svg;
pub mod sweep;
pub mod threemf;
pub mod text;
pub mod thread;
pub mod validate;

use std::fmt;

use wright_protocol::{
    Bbox, BooleanOp, Command, CommandResult, CurveMode, DocId, DrawingFormat,
    EdgeFilter, EntityChange, EntityId, EntitySummary, Mat4, Mesh, MirrorPlane,
    OrientationCandidate, OrientationReport, ParameterChange, ReferenceChange, ReferenceCheck, ReferenceReport, Rgba, RevolveAxis, SceneDiffReport, SketchConstraint,
    SketchElement, SketchPlane, SketchValidation, SolidValidation, ValidationTotals, Vec3,
    WorkPlane,
};

/// Default tessellation segments for curved primitives.
const DEFAULT_SEGMENTS: u32 = 32;
/// Undo history kept per document (full snapshots). Fine for v0; switch to
/// a command-log design when documents grow large.
const MAX_HISTORY: usize = 128;

#[derive(Debug, Clone)]
pub enum Error {
    UnknownDocument(DocId),
    UnknownEntity { doc: DocId, entity: EntityId },
    Invalid(String),
    /// File-format / document I/O problems. The message is self-contained.
    Document(String),
    NothingToUndo(DocId),
    NothingToRedo(DocId),
    Replay { step: usize, source: String },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnknownDocument(d) => write!(f, "unknown document {d} (hint: ids start at 1; run create_document first, or list_documents)"),
            Self::UnknownEntity { doc, entity } => write!(f, "document {doc} has no entity {entity} (hint: get_scene lists valid entity ids)"),
            Self::Invalid(msg) => write!(f, "invalid parameters: {msg}"),
            Self::Document(msg) => write!(f, "{msg}"),
            Self::NothingToUndo(d) => write!(f, "document {d}: nothing to undo"),
            Self::NothingToRedo(d) => write!(f, "document {d}: nothing to redo"),
            Self::Replay { step, source } => write!(f, "program replay failed at step {step}: {source} (hint: undo reverts the parameter change; check that every expression only references defined parameters)"),
        }
    }
}

impl std::error::Error for Error {}

pub type Result<T> = std::result::Result<T, Error>;

pub use document::{Document, Entity, Param, ParamMap, Shape};
pub(crate) use document::{
    check_bounds, patch_program, read_snapshot, validate_param_meta, world_bbox,
};

pub use engine::Engine;

pub(crate) use exec::exec;
pub(crate) use modeling::*;
pub(crate) use queries::*;
pub(crate) use sketch_ops::*;

#[cfg(test)]
mod engine_tests;
