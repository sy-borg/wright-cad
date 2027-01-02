//! # wright-core
//!
//! The headless engine. Owns documents and entities, executes
//! [`Command`](wright_protocol::Command)s, and produces
//! [`CommandResult`](wright_protocol::CommandResult)s. Knows nothing about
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
//!
//! ## Layout
//!
//! `document` owns the program, its replay and the saved snapshot;
//! `engine` is the session command surface; `exec` dispatches modeling
//! commands by family; `modeling`, `sketch_ops` and `queries` hold the
//! helpers those commands share; `assembly_solve` is the system mate solver.
//! `vecmath` and `meshutil` hold the shared vector operations and
//! welded-triangle/bounds helpers, `linalg` the dense solver plumbing shared
//! by the sketch and assembly solvers, and `hash` the FNV and sketch-content
//! serialization shared by references, signatures and geometry keys. The
//! internal modules are private and re-exported here, so [`Engine`],
//! [`Document`] and
//! [`Command`](wright_protocol::Command) keep their paths.

pub mod assembly;
pub mod boolean;
pub mod compare;
pub mod drawing;
pub mod drawing_sheet;
pub mod dxf;
pub mod edges;
pub mod expr;
pub mod fillet;
pub mod geo;
pub mod gltf;
pub mod hole;
pub mod interchange;
pub mod obj;
pub mod ply;
pub mod import2d;
pub mod loft;
pub mod mat4;
pub mod measure;
pub mod mesh_import;
pub mod meshutil;
pub mod pattern;
pub mod pdf;
pub mod pick;
pub mod plane;
pub mod primitives;
pub mod print;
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
pub mod vecmath;
pub mod workspace;

// Internal modules: documents, the session engine, and the modeling command
// families. They are re-exported below so the crate root stays the stable API.
mod display;
mod document;
mod engine;
mod exec;
mod hash;
mod linalg;
mod modeling;
mod assembly_solve;
mod queries;
mod rebuild;
mod sketch_ops;

use std::fmt;


/// Default tessellation segments for curved primitives.
const DEFAULT_SEGMENTS: u32 = 32;
/// Default display color for solids created without an explicit `color`.
pub(crate) const DEFAULT_SOLID_COLOR: wright_protocol::Rgba = [0.7, 0.72, 0.75, 1.0];
/// Default display color for sketches created without an explicit `color`.
pub(crate) const DEFAULT_SKETCH_COLOR: wright_protocol::Rgba = [0.15, 0.55, 0.85, 1.0];
/// Hard upper bound on user-requested tessellation segments. Sphere vertex
/// count grows quadratically, so this keeps both memory and work bounded.
pub(crate) const MAX_SEGMENTS: u32 = 512;
/// Undo history kept per document (full snapshots). Fine for v0; switch to
/// a command-log design when documents grow large.
const MAX_HISTORY: usize = 128;

#[derive(Debug, Clone)]
pub enum Error {
    UnknownDocument(wright_protocol::DocId),
    UnknownEntity { doc: wright_protocol::DocId, entity: wright_protocol::EntityId },
    Invalid(String),
    /// File-format / document I/O problems. The message is self-contained.
    Document(String),
    NothingToUndo(wright_protocol::DocId),
    NothingToRedo(wright_protocol::DocId),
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
pub use engine::Engine;
pub use workspace::Workspace;

pub(crate) use document::{
    check_bounds, patch_program, read_snapshot, refresh_part_program, validate_param_meta,
    world_bbox,
};
pub(crate) use exec::exec;
pub(crate) use modeling::*;
pub(crate) use queries::*;
pub(crate) use sketch_ops::*;

#[cfg(test)]
mod engine_tests;
