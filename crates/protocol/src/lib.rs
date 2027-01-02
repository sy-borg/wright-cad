//! # wright-protocol
//!
//! Wire types shared by every wright component: core, server, viewer and
//! clients (Python, Rust, anything that can speak JSON).
//!
//! ## Transport
//!
//! Line-delimited JSON-RPC 2.0 over stdio or TCP. One request per line,
//! one response per line.
//!
//! ```json
//! {"jsonrpc":"2.0","id":1,"method":"add_box","params":{"doc":1,"name":"base","center":[0,0,5],"size":[80,40,"wall*2"]}}
//! ```
//!
//! The server merges `method` into `params` and deserializes the result
//! into a [`Command`] (internally tagged on `method`). Responses carry a
//! [`CommandResult`] (externally tagged, e.g. `{"entity_created":{...}}`)
//! or an [`RpcError`].
//!
//! ## Parametric model
//!
//! Modeling commands are recorded in the document's program. Numeric
//! arguments may be [`Scalar::Expression`]s referencing named parameters
//! ("wall", "plate*0.5"). When a parameter changes, the program is
//! replayed from scratch — deterministically, with identical entity ids.
//! The program *is* the function; agents author and tune it.
//!
//! ## Conventions
//!
//! * All IDs are small deterministic integers — agents must be able to
//!   predict and reuse them.
//! * All stored lengths are millimeters, angles degrees, colors RGBA floats
//!   0..1. A document may choose a display unit (`set_units`); report results
//!   convert their length/area/volume fields to it and carry `units` (legacy
//!   `_mm` field names are stable identifiers whose values follow `units`).
//!   Scene geometry, picks and ready-made selectors stay canonical mm.
//! * Commands are reversible where it makes sense; `undo`/`redo` are
//!   per-document and restore parameters + program + geometry atomically.

use serde::{Deserialize, Serialize};

pub const PROTOCOL_VERSION: u32 = 1;
pub const SERVER_NAME: &str = "wright";

/// The engine-owned MCP manifest: initialize instructions, the tool list (with
/// a `handler` kind per tool) and the help guides. Remote adapters fetch it
/// with [`Command::McpManifest`] instead of carrying a second copy.
///
/// The file is generated from the Python adapter's text:
/// `python -m wright.mcp_manifest --write`.
pub const MCP_MANIFEST_JSON: &str = include_str!("../assets/mcp_manifest.json");

/// Parsed [`MCP_MANIFEST_JSON`], initialized once per process.
pub fn mcp_manifest() -> serde_json::Value {
    static MANIFEST: std::sync::OnceLock<serde_json::Value> = std::sync::OnceLock::new();
    MANIFEST
        .get_or_init(|| {
            serde_json::from_str(MCP_MANIFEST_JSON)
                .expect("embedded mcp_manifest.json must be valid JSON")
        })
        .clone()
}

/// Magic value in a saved document's `format` field.
pub const DOCUMENT_FORMAT: &str = "wright-document";
/// File format version written by this build. Bump when the on-disk shape
/// changes incompatibly; readers reject versions they do not know.
///
/// 2: `add_sketch` may carry a `plane` (a reader that ignores it would
/// silently place the sketch on XY, so the change is not downgrade-safe).
///
/// 3: M16 shape-leverage commands (`linear_pattern`, `circular_pattern`,
/// `mirror`, `shell`, `hole`, `sweep`, `loft`, `thread`). Older readers fail
/// to parse them, so the change is not downgrade-safe either.
///
/// 4: M19 assembly commands (`add_part`, `add_instance`, `add_connector`,
/// `mate`, `move_instance`). `add_part` embeds a complete part document in
/// the program, so an assembly is self-contained just like an imported mesh;
/// older readers cannot parse the step and would silently drop the parts.
///
/// 5: M21 program editing. Pattern `count` may be an expression (older
/// readers reject a string there), and the snapshot carries the suppressed
/// program steps. An older reader would run suppressed features, so the
/// omission is not downgrade-safe.
///
/// 6: M22 import → parametric. New program steps (`add_sketch_curves`,
/// `section`, `project`, `repair_mesh`) carry imported geometry as data, so
/// an older reader would silently drop the sketch/profile or leave a mesh
/// unrepaired.
///
/// 7: M23 printability preflight. `set_material` is a new program step; an
/// older reader would silently drop the material and the bill of materials
/// would lose its mass and cost.
///
/// 8: M27 sketch and solid vocabulary. New element kinds (ellipse, point),
/// new sketch edits (fillet, chamfer, pattern, text, 2D boolean) and new
/// solid commands (split, offset, thicken, draft, rib, emboss); fillet and
/// chamfer grew optional fields. An older reader would silently drop them.
///
/// 9: M28 assembly maturity. New program steps (`add_mate`, `solve_mates`,
/// `ground_instance`, `set_instance_appearance`, `explode`, `replace_part`)
/// and new mate kinds (gear, rack, cam). An older reader would silently drop
/// a system mate, a grounding, an exploded-view offset or a part refresh.
///
/// 10: explicit mesh fusing. `fuse_mesh` is a new program step; an older
/// reader would silently keep the original overlapping shells unrepaired.
///
/// 11: optional program fields that change geometry: hole `through` and
/// `countersink_diameter`, pattern `phase_deg`/`exclude_original`, transform
/// `pivot`, and helix `phase_deg`. An older reader would silently drop them
/// and build the wrong geometry.
///
/// 12: fillet tessellation control (`segments`). An older reader would drop
/// it and build the default-density mesh instead.
///
/// 13: sweep frame control (`frame`, `frame_up`). An older reader would drop
/// them and build a transport-frame sweep instead of the requested orientation.
pub const DOCUMENT_VERSION: u32 = 13;

pub type DocId = u64;
pub type EntityId = u64;
pub type Vec3 = [f64; 3];
pub type Rgba = [f32; 4];
/// Column-major 4x4 transform: `m[col][row]`.
pub type Mat4 = [[f32; 4]; 4];
/// A 3-vector whose components may be expressions over document parameters.
pub type SVec3 = [Scalar; 3];

/// A length unit for display output. The engine, program, parameters and
/// `.wcad` files are always canonical millimeters; this option only scales
/// reports, overlays and drawing text at the presentation boundary.
///
/// Wire strings are `"mm"`, `"cm"`, `"m"`, `"in"` and `"ft"`. Longer aliases
/// (`"inch"`, `"millimeters"`, `"metre"`, ...) are accepted on input and
/// normalized to the short form on output.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum LengthUnit {
    #[default]
    Millimeter,
    Centimeter,
    Meter,
    Inch,
    Foot,
}

impl LengthUnit {
    pub const ALL: [Self; 5] = [
        Self::Millimeter,
        Self::Centimeter,
        Self::Meter,
        Self::Inch,
        Self::Foot,
    ];

    /// Canonical wire string.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Millimeter => "mm",
            Self::Centimeter => "cm",
            Self::Meter => "m",
            Self::Inch => "in",
            Self::Foot => "ft",
        }
    }

    /// Lengths of one display unit, in canonical millimeters.
    pub const fn mm_per_unit(self) -> f64 {
        match self {
            Self::Millimeter => 1.0,
            Self::Centimeter => 10.0,
            Self::Meter => 1000.0,
            Self::Inch => 25.4,
            Self::Foot => 304.8,
        }
    }

    pub const fn is_millimeter(&self) -> bool {
        matches!(self, Self::Millimeter)
    }

    /// Convert a canonical length in mm to display units.
    pub fn from_mm(self, mm: f64) -> f64 {
        mm / self.mm_per_unit()
    }

    /// Convert a canonical area in mm² to display units².
    pub fn area_from_mm2(self, mm2: f64) -> f64 {
        let f = self.mm_per_unit();
        mm2 / (f * f)
    }

    /// Convert a canonical volume in mm³ to display units³.
    pub fn volume_from_mm3(self, mm3: f64) -> f64 {
        let f = self.mm_per_unit();
        mm3 / (f * f * f)
    }

    /// Convert a canonical second moment (g·mm²) to g·display-unit².
    pub fn inertia_from_mm2(self, value: f64) -> f64 {
        let f = self.mm_per_unit();
        value / (f * f)
    }

    /// Parse a unit, accepting the common long aliases.
    pub fn parse(input: &str) -> Result<Self, String> {
        match input.trim().to_ascii_lowercase().as_str() {
            "mm" | "millimeter" | "millimeters" | "millimetre" | "millimetres" => {
                Ok(Self::Millimeter)
            },
            "cm" | "centimeter" | "centimeters" | "centimetre" | "centimetres" => {
                Ok(Self::Centimeter)
            },
            "m" | "meter" | "meters" | "metre" | "metres" => Ok(Self::Meter),
            "in" | "inch" | "inches" | "\"" => Ok(Self::Inch),
            "ft" | "foot" | "feet" => Ok(Self::Foot),
            other => Err(format!(
                "unknown length unit '{other}' (valid: mm, cm, m, in, ft; aliases: inch, \
                 millimeters, metre, foot, ...)"
            )),
        }
    }
}

impl std::fmt::Display for LengthUnit {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

impl std::str::FromStr for LengthUnit {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::parse(s)
    }
}

impl Serialize for LengthUnit {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(self.as_str())
    }
}

impl<'de> Deserialize<'de> for LengthUnit {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let text = String::deserialize(deserializer)?;
        Self::parse(&text).map_err(serde::de::Error::custom)
    }
}

/// A numeric command argument: a plain number, or an expression string
/// referencing document parameters (`"wall*2"`, `"plate/2 + 5"`).
/// Evaluated at execution time.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Scalar {
    Number(f64),
    Expression(String),
}

/// A single request envelope.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RpcRequest {
    #[serde(default = "default_jsonrpc")]
    pub jsonrpc: String,
    pub id: u64,
    pub method: String,
    #[serde(default)]
    pub params: serde_json::Value,
}

fn default_jsonrpc() -> String {
    "2.0".to_string()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RpcError {
    pub code: i32,
    pub message: String,
}

impl RpcError {
    pub fn parse(message: impl Into<String>) -> Self {
        Self { code: -32700, message: message.into() }
    }
    pub fn method_not_found(message: impl Into<String>) -> Self {
        Self { code: -32601, message: message.into() }
    }
    pub fn invalid_params(message: impl Into<String>) -> Self {
        Self { code: -32602, message: message.into() }
    }
    pub fn internal(message: impl Into<String>) -> Self {
        Self { code: -32603, message: message.into() }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RpcResponse {
    #[serde(default = "default_jsonrpc")]
    pub jsonrpc: String,
    pub id: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub result: Option<CommandResult>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<RpcError>,
}

impl RpcResponse {
    pub fn ok(id: u64, result: CommandResult) -> Self {
        Self { jsonrpc: "2.0".into(), id, result: Some(result), error: None }
    }

    pub fn err(id: u64, error: RpcError) -> Self {
        Self { jsonrpc: "2.0".into(), id, result: None, error: Some(error) }
    }
}

/// One edit to a document's program (see [`Command::PatchProgram`]).
///
/// Steps are 0-based indexes into the current program, exactly as
/// `get_program` returns them. Ops are applied in order to a working copy, so
/// later indexes see the effect of earlier ones. Commands inserted or
/// replaced address entities by their **current** ids; the engine replays the
/// patch and rewrites every reference when id allocation shifts, so a program
/// keeps its meaning.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum ProgramOp {
    /// Insert `command` before step `at` (`at == steps` appends).
    Insert { at: usize, command: Command },
    /// Remove the step at `at`.
    Remove { at: usize },
    /// Replace the step at `at`. The step keeps its suppression flag and is
    /// treated as the same feature for id remapping, so a downstream fillet
    /// follows the replacement.
    Replace { at: usize, command: Command },
    /// Move the step at `from` so it ends up at index `to` (0-based, in the
    /// patched program). Suppression follows the step.
    Reorder { from: usize, to: usize },
}

/// Every operation the bus understands. `method` is the JSON-RPC method
/// name; all remaining variant fields live inside `params`.
///
/// Modeling commands (Add*, Transform, SetColor, Delete, Boolean,
/// AddInstance, Mate, ...) are appended to the document program and replayed
/// when parameters change. Session commands (initialize, undo/redo, get_scene,
/// export_stl, export_3mf, export_step, export_dxf, export_svg,
/// export_drawing, bill_of_materials, check_interference, ...) are not part of
/// the program.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "method", rename_all = "snake_case")]
pub enum Command {
    Initialize,
    /// Engine-owned MCP adapter metadata: initialize instructions, tool
    /// definitions with handler kinds, and the help guides. Read-only and
    /// needed by remote adapters before a document exists.
    McpManifest,
    ListDocuments,
    CreateDocument {
        name: String,
        /// Optional explicit id (≥ 1, unused). Lets a single batch create a
        /// document and populate it: `create_document{doc:10}` followed by
        /// commands addressing doc 10. Omit it to allocate the next id.
        #[serde(default)]
        doc: Option<DocId>,
        /// Optional initial display length unit (default `mm`). Geometry and
        /// the program stay canonical millimeters.
        #[serde(default)]
        units: Option<LengthUnit>,
    },
    CloseDocument { doc: DocId },
    /// Reset a document in place: clear its program, parameters and derived
    /// geometry while keeping its id and name. Scripts that attach to a
    /// shared engine use this to make a rerun idempotent without moving the
    /// document id the viewer is following.
    ClearDocument { doc: DocId },
    /// Set the document's display length unit (default `mm`). The program,
    /// parameters, geometry and `.wcad` stay in canonical millimeters;
    /// measurement/validation/BOM reports and drawing text convert for
    /// display. The setting is durable (saved with the document) and undoable.
    SetUnits {
        doc: DocId,
        #[serde(alias = "unit")]
        units: LengthUnit,
    },
    /// Read the document's display length unit.
    GetUnits { doc: DocId },

    AddBox {
        doc: DocId,
        name: String,
        /// Box center in world space.
        center: SVec3,
        size: SVec3,
        #[serde(default)]
        color: Option<Rgba>,
    },
    AddSphere {
        doc: DocId,
        name: String,
        center: SVec3,
        radius: Scalar,
        #[serde(default)]
        segments: Option<u32>,
        #[serde(default)]
        color: Option<Rgba>,
    },
    AddCylinder {
        doc: DocId,
        name: String,
        center: SVec3,
        radius: Scalar,
        /// Extruded along local +Z (Z is up, like every primitive).
        height: Scalar,
        #[serde(default)]
        segments: Option<u32>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Read a triangle mesh (STL binary or ASCII, OBJ, or 3MF) from the
    /// server's filesystem and add it as a solid entity.
    ///
    /// Coordinates are millimeters: 3MF's declared unit is converted and
    /// `scale` multiplies the result. The parsed geometry is recorded as an
    /// [`Command::AddMesh`] program step, so a `.wcad` save replays without
    /// the source file. The importer welds vertices by exact position, drops
    /// degenerate and duplicate triangles, flips a globally inward winding,
    /// and computes crease-aware shading normals. A non-watertight import is
    /// still allowed — `validate` reports it, and booleans may reject it.
    ImportMesh {
        doc: DocId,
        /// Path the *server* reads; absolute paths avoid surprises about the
        /// server's working directory.
        path: String,
        /// Entity name; defaults to the file stem.
        #[serde(default)]
        name: Option<String>,
        /// Uniform scale applied after unit conversion (default 1).
        #[serde(default)]
        scale: Option<f64>,
        /// Force a format instead of detecting it from the extension and
        /// contents.
        #[serde(default)]
        format: Option<MeshFormat>,
        /// Crease angle for shading normals in degrees (default 30).
        /// Adjacent faces meeting at a sharper angle keep a hard edge.
        #[serde(default)]
        smooth_angle_deg: Option<f64>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Add a solid from raw triangles — the program step `import_mesh`
    /// records. `positions` are millimeters in the source frame; like every
    /// other solid, the mesh is baked around its bounding-box center and the
    /// entity translation restores the world position. `indices` is flat,
    /// three per triangle. The same cleanup as import applies (welding,
    /// degenerate/duplicate removal, outward winding).
    AddMesh {
        doc: DocId,
        name: String,
        positions: Vec<[f32; 3]>,
        indices: Vec<u32>,
        /// Crease angle for shading normals in degrees (default 30).
        #[serde(default)]
        smooth_angle_deg: Option<f64>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Read a 2D DXF drawing from the server's filesystem and bring its
    /// curves in as a sketch (M22). Lines stay lines, circles and arcs stay
    /// analytic, and polylines become connected line segments; the result is
    /// recorded as an `add_sketch_curves` program step, so a `.wcad` save
    /// replays without the source file. `auto_constraints` (default true)
    /// adds coincident, horizontal/vertical and approximate-tangency
    /// constraints so the imported drawing behaves like authored geometry
    /// when a knob changes.
    ImportDxf {
        doc: DocId,
        /// Path the *server* reads; absolute paths avoid surprises.
        path: String,
        /// Sketch name; defaults to the file stem.
        #[serde(default)]
        name: Option<String>,
        /// Placement frame (default: the XY datum plane).
        #[serde(default)]
        plane: Option<SketchPlane>,
        /// Uniform scale applied to the file's coordinates (default 1).
        /// DXF `$INSUNITS` is converted to millimeters automatically.
        #[serde(default)]
        scale: Option<f64>,
        /// Add inferred constraints (default true).
        #[serde(default)]
        auto_constraints: Option<bool>,
    },

    /// Read an SVG drawing from the server's filesystem and bring its curves
    /// in as a sketch (M22). Supports `line`, `circle`, `ellipse`, `rect`,
    /// `polyline`, `polygon` and `path` (M/L/H/V/C/S/Q/T/A/Z), nested group
    /// transforms, and common `width`/`height`/`viewBox` units. SVG's Y axis
    /// points down, so geometry is flipped to the sketch's Y-up frame.
    ImportSvg {
        doc: DocId,
        /// Path the *server* reads; absolute paths avoid surprises.
        path: String,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        plane: Option<SketchPlane>,
        /// Uniform scale applied after the SVG unit conversion (default 1).
        #[serde(default)]
        scale: Option<f64>,
        #[serde(default)]
        auto_constraints: Option<bool>,
    },

    /// Create a sketch from a complete set of elements and constraints — the
    /// program step `import_dxf`/`import_svg` records. Elements must carry
    /// their own ids (1-based by convention); constraints reference them.
    /// The sketch is solved on creation like any other.
    AddSketchCurves {
        doc: DocId,
        name: String,
        #[serde(default)]
        plane: Option<SketchPlane>,
        elements: Vec<SketchElement>,
        /// Inferred or explicit constraints, referencing the element ids.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        constraints: Vec<SketchConstraint>,
    },

    /// Cut a solid or imported mesh with a plane and put the intersection
    /// curves into a new sketch (M22). Closed loops come out as connected
    /// line runs, so the sketch can be extruded straight away. A modeling
    /// command: it replays with the program, and parameter changes regenerate
    /// the section from the rebuilt solid.
    Section {
        doc: DocId,
        entity: EntityId,
        #[serde(default)]
        name: Option<String>,
        /// Cutting plane (default: the XY datum plane).
        #[serde(default)]
        plane: Option<WorkPlane>,
    },

    /// Project a solid or imported mesh onto a plane as a sketch (M22).
    /// Boundary, sharp and silhouette edges are projected, giving an outline
    /// an agent can dimension, offset or extrude. A modeling command.
    Project {
        doc: DocId,
        entity: EntityId,
        #[serde(default)]
        name: Option<String>,
        /// Projection plane (default: the XY datum plane). The plane normal
        /// is the viewing direction.
        #[serde(default)]
        plane: Option<WorkPlane>,
        /// Sharp-edge threshold in degrees (default 30).
        #[serde(default)]
        min_angle_deg: Option<f64>,
    },

    /// Enumerate the analytic primitives of a solid or imported mesh (M22):
    /// planar faces, cylindrical surfaces (axis + radius, inner or outer) and
    /// the hole candidates those inner cylinders describe. A session command:
    /// it changes no state and is not part of the program. Use it to re-author
    /// an imported part parametrically instead of only booleaning onto it.
    Primitives { doc: DocId, entity: EntityId },

    /// Repair a triangle mesh in place (M22): weld and clean, orient each
    /// connected shell consistently and outward, drop triangles that make an
    /// edge non-manifold, and fill closed boundary loops. The entity keeps
    /// its id, name, color and transform; a modeling command, so the repair
    /// replays parametrically and can make a non-watertight import safe for
    /// booleans.
    RepairMesh {
        doc: DocId,
        entity: EntityId,
        /// Fill closed boundary loops (default true).
        #[serde(default)]
        fill_holes: Option<bool>,
        /// Re-orient each connected shell consistently and outward
        /// (default true).
        #[serde(default)]
        fix_winding: Option<bool>,
        /// Drop triangles that make an edge belong to more than two
        /// triangles (default true).
        #[serde(default)]
        remove_non_manifold: Option<bool>,
        /// Crease angle for shading normals in degrees (default 30).
        #[serde(default)]
        smooth_angle_deg: Option<f64>,
    },

    /// Round the selected sharp edges of one solid. The entity keeps its
    /// id, name, color and transform; its mesh is replaced by the filleted
    /// result (in the same local frame). Convex edges are cut back to a
    /// cylindrical surface of `radius`, concave edges are filled in.
    /// Replays with the program, so a parameter change re-fillets the new
    /// geometry.
    Fillet {
        doc: DocId,
        entity: EntityId,
        /// Fillet radius (mm). May be an expression.
        radius: Scalar,
        /// Optional radius at the far end of each selected edge, making a
        /// variable (conical) fillet. Omit to use `radius` along the edge.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        radius_end: Option<Scalar>,
        /// Restrict the treatment to a fraction range `[start, end]` along
        /// each selected edge (0..1). Omit to round the whole edge.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        extent: Option<[f64; 2]>,
        /// Which sharp edges to round. Omit for every sharp edge.
        #[serde(default)]
        edges: Option<EdgeFilter>,
        /// Only edges whose adjacent faces differ by at least this much
        /// count as sharp (degrees, default 30). Tessellation seams of
        /// curved surfaces are below this, real edges above it.
        #[serde(default)]
        min_angle_deg: Option<f64>,
        /// Straight facets across each fillet arc, 1..=128. Omit for the
        /// default 16 facets per 90 degrees (minimum 6). Lower values make
        /// lighter meshes for simple rims; higher values make smoother arcs.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        segments: Option<u32>,
        /// Preview only: resolve the edge selection, run the cut on a
        /// scratch mesh and report matched groups, triangle/volume deltas
        /// and potential self-intersections without modifying the entity or
        /// recording a program step. A broad filter that a real command
        /// would refuse is still previewed and reported in `warnings`.
        #[serde(default, skip_serializing_if = "is_false")]
        dry_run: bool,
    },

    /// Bevel the selected sharp edges of one solid with a flat face: each
    /// adjacent face is set back by `distance` from the edge. Convex edges
    /// lose material, concave edges gain it. Same entity semantics as
    /// [`Command::Fillet`].
    Chamfer {
        doc: DocId,
        entity: EntityId,
        /// Setback along the first adjacent face (mm). May be an expression.
        distance: Scalar,
        /// Setback along the second face for an asymmetric bevel. Omit for
        /// the same setback on both sides.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        distance2: Option<Scalar>,
        #[serde(default)]
        edges: Option<EdgeFilter>,
        #[serde(default)]
        min_angle_deg: Option<f64>,
        /// Preview only; see [`Command::Fillet`]'s `dry_run`.
        #[serde(default, skip_serializing_if = "is_false")]
        dry_run: bool,
    },

    /// Boolean set operation over existing entities, evaluated in
    /// **world space** (each operand's transform is applied first). The
    /// result becomes a new entity, placed at the center of its bounding
    /// box with identity rotation/scale. Sources are kept for replay but
    /// derived-hidden once consumed (along with sketches that only feed
    /// consumed solids): render, validate, pick, orientation, measurement and
    /// default exports skip them unless named explicitly.
    Boolean {
        doc: DocId,
        /// `union`, `difference` or `intersection`.
        op: BooleanOp,
        /// Operand entity ids, in order. For `difference` the first id is
        /// the solid everything else is subtracted from.
        entities: Vec<EntityId>,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Rebuild one or more solids into a single printable solid, explicitly
    /// resolving overlaps, penetrations, coincident faces, self-intersections
    /// and interior walls. Unlike [`Command::Boolean`] this accepts an
    /// imported entity that contains several shells (and shells that intersect
    /// themselves); the robust kernel classifies the material by winding
    /// number, so overlapping shells fuse, inside-out shells become solid and
    /// correctly wound cavities stay empty.
    ///
    /// This is deliberately opt-in: importing a mesh never fuses it, because
    /// the operation retriangulates and can change a design that merely looks
    /// like overlapping parts. The result becomes a new entity, placed at the
    /// center of its bounding box with identity rotation/scale; sources are
    /// kept and auto-hidden, exactly like [`Command::Boolean`].
    FuseMesh {
        doc: DocId,
        /// Source entities to rebuild together, in order.
        entities: Vec<EntityId>,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Set or compose an entity's placement.
    ///
    /// By default this is an **absolute** pose update: each provided
    /// component replaces that component of the entity's placement and
    /// omitted components keep their current value. It does not accumulate
    /// with earlier `transform` steps.
    ///
    /// With `compose: true` the provided values are applied as a delta to the
    /// current pose instead: `translation` is added in world space,
    /// `rotation_deg` rotates the entity in place about its own origin using
    /// world axes (pre-multiplied), and `scale` multiplies component-wise.
    /// Omitted components are still kept.
    ///
    /// Rotation is extrinsic XYZ, applied X, then Y, then Z, around the
    /// entity's own origin. The result reports the `before` and `after` pose
    /// (translation, rotation_deg, scale, transform) and world bbox.
    Transform {
        doc: DocId,
        entity: EntityId,
        #[serde(default)]
        translation: Option<SVec3>,
        #[serde(default)]
        rotation_deg: Option<SVec3>,
        #[serde(default)]
        scale: Option<SVec3>,
        /// Apply the provided values relative to the current pose instead of
        /// replacing those components (default `false`).
        #[serde(default, skip_serializing_if = "is_false")]
        compose: bool,
        /// World-space point to orbit around when `rotation_deg` is applied
        /// (mm, may be expressions). Omit to rotate about the entity's own
        /// origin. With `compose:true` the rotation delta orbits the entity;
        /// without it, the change from the current rotation to `rotation_deg`
        /// orbits the entity. An explicit `translation` still sets/adds after
        /// the orbit.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pivot: Option<SVec3>,
    },
    SetColor { doc: DocId, entity: EntityId, color: Rgba },

    /// Assign a print material to a solid. `material` is a preset name
    /// (`pla`, `petg`, `abs`, `asa`, `tpu`, `nylon`, `resin`) or any name with
    /// explicit `density_g_cm3` and `cost_per_kg`. The bill of materials uses
    /// it to report mass and cost. Modeling command: recorded in the program
    /// and replayed.
    SetMaterial {
        doc: DocId,
        entity: EntityId,
        material: String,
        /// Override the preset density (g/cm³).
        #[serde(default)]
        density_g_cm3: Option<f64>,
        /// Override the preset price (USD per kg).
        #[serde(default)]
        cost_per_kg: Option<f64>,
    },

    Delete { doc: DocId, entity: EntityId },

    /// Define or update a parameter. The value itself may be an expression
    /// over *other* parameters (self-reference is rejected). Changing a
    /// parameter replays the document program.
    ///
    /// `min`/`max`/`step` are the knob's range and increment (mm or degrees,
    /// matching the parameter's use); an explicit value outside `min..=max`
    /// is rejected. `unit` is a free-form label (`mm`, `deg`, `count`) shown
    /// to clients. `derived: true` makes the value a **read-only** expression:
    /// it is re-evaluated whenever any parameter changes, cannot be set
    /// directly, and cannot be overridden by a configuration. Omitting
    /// `min`/`max`/`step`/`unit` keeps the existing metadata.
    SetParameter {
        doc: DocId,
        name: String,
        value: Scalar,
        #[serde(default)]
        description: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        min: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        step: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        unit: Option<String>,
        #[serde(default, skip_serializing_if = "is_false")]
        derived: bool,
    },
    RemoveParameter { doc: DocId, name: String },
    GetParameters { doc: DocId },

    /// Define or update a named **configuration** (a design-table row).
    /// Overrides are parameter values or expressions resolved against the
    /// base parameters; suppression steps are program indexes. Defining a
    /// configuration does not apply it — call `apply_config`.
    SetConfig {
        doc: DocId,
        name: String,
        #[serde(default)]
        description: Option<String>,
        /// Parameter overrides. Keys must be existing, non-derived
        /// parameters. Values may be expressions over the base parameters.
        #[serde(default)]
        overrides: std::collections::BTreeMap<String, Scalar>,
        /// Program steps this variant suppresses (0-based indexes).
        #[serde(default)]
        suppressed: std::collections::BTreeSet<usize>,
    },
    RemoveConfig { doc: DocId, name: String },
    /// Apply a configuration: resolve its overrides on top of the base
    /// parameters, install its suppression set and replay the program. Omit
    /// `name` (or pass null) to return to the base configuration.
    ApplyConfig {
        doc: DocId,
        #[serde(default)]
        name: Option<String>,
    },
    GetConfigs { doc: DocId },
    /// Compare two configurations (or a configuration against the base when
    /// `a` is omitted). Reports changed parameter values and suppression
    /// differences only.
    DiffConfigs {
        doc: DocId,
        #[serde(default)]
        a: Option<String>,
        b: String,
    },

    /// Define or update a named datum: a world-space plane, axis or point
    /// that sketches, working planes and mates can reference by name.
    /// Degrees and millimetres; vector components may be expressions.
    SetDatum {
        doc: DocId,
        name: String,
        #[serde(default)]
        description: Option<String>,
        datum: DatumKind,
    },
    RemoveDatum { doc: DocId, name: String },
    GetDatums { doc: DocId },

    Undo { doc: DocId },
    Redo { doc: DocId },

    GetScene {
        doc: DocId,
        /// Include raw triangle/display mesh arrays. Default true preserves
        /// the existing full scene. When false, `mesh` is omitted and
        /// `mesh_stats` carries the cheap summary.
        #[serde(default = "default_true")]
        include_meshes: bool,
        /// Include derived-hidden entities (consumed boolean operands and
        /// construction sketches that only feed consumed solids). Default
        /// true preserves the existing scene contents.
        #[serde(default = "default_true")]
        include_hidden: bool,
        /// Scene revision the caller already holds (from an earlier `scene`
        /// result). When present and still known to the engine, the result is
        /// an incremental delta from that revision: `entities` carries only
        /// added/changed entities, `removed` lists ids no longer in the
        /// projection, and `delta` is true. Omit it (or pass a stale
        /// revision) for a full snapshot.
        #[serde(default)]
        since: Option<u64>,
    },

    /// Read a part document and make it available to `add_instance` under
    /// `name`. Exactly one of `path` (a `.wcad` file on the server) or
    /// `from` (another open document) must be given. The part's complete
    /// program is embedded in the assembly program as an [`Command::AddPart`]
    /// step, so the assembly remains self-contained: the source file (or
    /// document) is not needed again, including after save/open. Nothing is
    /// added to the scene yet — call `add_instance` to place one.
    ImportPart {
        doc: DocId,
        /// Part name. Defaults to the document/file name.
        #[serde(default)]
        name: Option<String>,
        /// A `.wcad` file the *server* reads; absolute paths avoid surprises.
        #[serde(default)]
        path: Option<String>,
        /// Snapshot this open document as the part.
        #[serde(default)]
        from: Option<DocId>,
    },

    /// Register an embedded part definition. This is the self-contained
    /// program step `import_part` records; agents normally use
    /// `import_part`. Replaying a part document here never executes its
    /// optional authoring source.
    AddPart {
        doc: DocId,
        name: String,
        /// The part document (program + parameter values + source). It is
        /// replayed privately when an instance is placed.
        part: DocumentSnapshot,
    },

    /// Re-sync an embedded part from a newer source (M28): read a `.wcad`
    /// file or another open document and record a [`Command::ReplacePart`]
    /// step before member-local assembly steps, so later transforms, fillets
    /// and appearance edits replay on top of the refreshed member. Every
    /// existing instance of the part is rebuilt in place: member entity ids
    /// are reused by logical source-member identity (name and occurrence, not
    /// the numeric source id), member-local edits and per-instance parameter
    /// overrides are kept, and connectors stay in instance-local coordinates.
    /// The result reports the source-id mapping (`source_map`) and any
    /// surviving member entity renumbering. The assembly remains
    /// self-contained.
    RefreshPart {
        doc: DocId,
        /// The registered part to refresh.
        name: String,
        /// A `.wcad` file the *server* reads; absolute paths avoid surprises.
        #[serde(default)]
        path: Option<String>,
        /// Snapshot this open document as the new part.
        #[serde(default)]
        from: Option<DocId>,
    },

    /// Replace a part definition and rebuild its instances, matching members
    /// by logical source identity and returning the source-id mapping. Local
    /// appearance/placement edits are preserved; local geometry edits are
    /// rejected with a diagnostic rather than silently discarded. This is the
    /// low-level program step `refresh_part` records; agents normally use
    /// `refresh_part`, which also positions the step before member-local
    /// edits.
    ReplacePart {
        doc: DocId,
        name: String,
        part: DocumentSnapshot,
    },

    /// Place a part in the assembly. Every printable solid of the part
    /// becomes an ordinary entity in this document, named
    /// `"<instance>.<member>"`, with `Shape::PartMember` linking it back to
    /// the instance. Sketches are display-only and are not copied. The
    /// instance's placement is rigid (rotation + uniform scale); `parameters`
    /// override the part's saved parameter values for this instance only.
    AddInstance {
        doc: DocId,
        /// A part registered by `import_part` / `add_part`.
        part: String,
        /// Assembly-unique instance name (also the member-name prefix).
        name: String,
        /// Placement of the part origin in assembly space. May be expressions.
        #[serde(default)]
        translation: Option<SVec3>,
        /// Extrinsic XYZ rotation in degrees. May be expressions.
        #[serde(default)]
        rotation_deg: Option<SVec3>,
        /// Uniform scale (default 1). May be an expression.
        #[serde(default)]
        scale: Option<Scalar>,
        /// Per-instance part parameter overrides. Values may be expressions
        /// over the *assembly* parameters (resolved before the part replays).
        #[serde(default)]
        parameters: Option<std::collections::BTreeMap<String, Scalar>>,
        /// Display color for every member of this instance (M28). Overrides
        /// the part's own colors; `set_instance_appearance` can change it later.
        #[serde(default)]
        color: Option<Rgba>,
        /// Print material for every member of this instance (M28): a preset
        /// name (`pla`, `petg`, ...). A custom material needs
        /// `set_instance_appearance`, which can also carry density and price.
        /// Overrides the part's assignments.
        #[serde(default)]
        material: Option<String>,
    },

    /// Change one instance's display color and/or print material (M28). The
    /// override applies to every current and future member of the instance,
    /// built from the instance itself, so a `refresh_part` keeps it. Use
    /// `clear: true` to drop both overrides and fall back to the part.
    SetInstanceAppearance {
        doc: DocId,
        instance: u64,
        #[serde(default)]
        color: Option<Rgba>,
        /// Material preset or custom name (see `set_material`).
        #[serde(default)]
        material: Option<String>,
        /// Override density/price for a custom material name.
        #[serde(default)]
        density_g_cm3: Option<f64>,
        #[serde(default)]
        cost_per_kg: Option<f64>,
        /// Remove the instance's color and material overrides.
        #[serde(default)]
        clear: bool,
    },

    /// Add a named connector to an instance: a point (and optional axis) in
    /// instance-local coordinates. Mates reference connectors, so a screw's
    /// tip and a hole's mouth can be defined once and reused.
    AddConnector {
        doc: DocId,
        instance: u64,
        name: String,
        /// Connector point in instance-local coordinates. May be expressions.
        point: SVec3,
        /// Optional connector axis in instance-local coordinates (non-zero).
        /// Used by `distance`, `parallel` and `angle` mates.
        #[serde(default)]
        axis: Option<[f64; 3]>,
    },

    /// Move one instance (and every member entity) to a new placement. A
    /// modeling command, so it replays in program order.
    MoveInstance {
        doc: DocId,
        instance: u64,
        #[serde(default)]
        translation: Option<SVec3>,
        #[serde(default)]
        rotation_deg: Option<SVec3>,
        #[serde(default)]
        scale: Option<Scalar>,
    },

    /// Lay instances out for an exploded view (M28): order the selected
    /// instances by their current position along `direction`, then offset
    /// them so consecutive instances are `distance` mm apart, centered on the
    /// original group. A modeling command, so it replays after the mates and
    /// undoes in one step; suppress the step to return to the assembled view.
    Explode {
        doc: DocId,
        /// Gap between consecutive instances along `direction` (mm, default
        /// 25). May be an expression.
        #[serde(default)]
        distance: Option<Scalar>,
        /// Explode axis (default +Z). Non-zero.
        #[serde(default)]
        direction: Option<[f64; 3]>,
        /// Instances to explode. Omit for every placed instance.
        #[serde(default)]
        instances: Option<Vec<u64>>,
    },

    /// Constrain instance `b` to instance `a` through two connectors, then
    /// move `b` (and all its members) to satisfy the mate. Mates are solved
    /// sequentially in program order; each one is a rigid motion of `b`.
    ///
    /// * `coincident` — `b`'s connector point goes to `a`'s point; when both
    ///   have axes they are anti-parallel (mating faces face each other).
    /// * `distance` — like coincident, with `b`'s point offset along `a`'s
    ///   axis by `offset` mm (both connectors need an axis).
    /// * `parallel` — only rotates `b` so its axis is parallel to `a`'s,
    ///   keeping the connector point where it is.
    /// * `angle` — puts `b`'s point on `a`'s point and rotates `b`'s axis to
    ///   `offset` degrees from `a`'s axis (offset 0 = parallel, 180 =
    ///   anti-parallel). The tilt direction is derived deterministically
    ///   from `a`'s axis.
    Mate {
        doc: DocId,
        kind: MateKind,
        a: MateRef,
        b: MateRef,
        /// Distance (mm) for `distance`, degrees for `angle`.
        #[serde(default)]
        offset: Option<Scalar>,
    },

    /// Register a mate with the assembly's **system** solver (M28). Unlike
    /// [`Command::Mate`], this stores a constraint and solves the whole mate
    /// set together, so several mates on one body are consistent and the
    /// result reports remaining degrees of freedom and conflicts. Bodies that
    /// are grounded, or that appear only as the fixed side of a mate, stay
    /// put; the others move. With no datum and no explicit grounding, the
    /// lowest participating instance id is the base.
    ///
    /// Kinds:
    /// * `coincident`, `distance`, `parallel`, `angle` — as `mate`, but
    ///   `parallel` and `angle` constrain orientation only.
    /// * `gear` — the two axes stay parallel and B's rotation about its axis
    ///   is `ratio` times A's rotation (negative for an external mesh), both
    ///   measured from the pose when the mate was added.
    /// * `rack` — A's rotation drives B's translation along B's connector
    ///   axis: travel = `pitch_radius` × angle. The axes stay perpendicular.
    /// * `cam` — A's rotation drives B's translation along B's connector axis
    ///   by the `profile` lift table (degrees → mm, periodic, linear), plus
    ///   `offset`. The axes stay perpendicular.
    ///
    /// Drive angles are measured in (-180°, 180°] from the registration pose,
    /// so pose the mechanism inside that range before solving.
    AddMate {
        doc: DocId,
        kind: MateKind,
        a: MateRef,
        b: MateRef,
        /// Distance (mm), angle (degrees), or the cam's base lift (mm).
        #[serde(default)]
        offset: Option<Scalar>,
        /// Gear: B's rotation per A's rotation (default -1).
        #[serde(default)]
        ratio: Option<Scalar>,
        /// Rack: pinion pitch radius in mm (required for `rack`).
        #[serde(default)]
        pitch_radius: Option<Scalar>,
        /// Cam: `[[angle_deg, lift_mm], ...]`, at least two rows, sorted by
        /// angle; the table wraps at 360°.
        #[serde(default)]
        profile: Option<Vec<[f64; 2]>>,
    },

    /// Re-solve every system mate registered by `add_mate` and move the free
    /// instances. A modeling command: the solve replays in program order, so
    /// a parameter change reproduces it. Reports DOF, per-mate errors and
    /// conflicts (mates that cannot all be satisfied together).
    SolveMates {
        doc: DocId,
        /// Solver iteration cap (default 200).
        #[serde(default)]
        max_iterations: Option<usize>,
        /// Position tolerance in mm (default 1e-4).
        #[serde(default)]
        tolerance_mm: Option<f64>,
        /// Angular tolerance in degrees (default 1e-3).
        #[serde(default)]
        tolerance_deg: Option<f64>,
    },

    /// Inspect the system mate set without moving anything (M28): each
    /// mate's current errors, the remaining degrees of freedom, grounded and
    /// free instances, and conflicts. A session query — no state change.
    GetMates { doc: DocId },

    /// Pin an instance in place for the system mate solver, or release it.
    /// By default an instance used only as the fixed side of a mate is
    /// grounded; this command overrides that choice. A system with no datum
    /// reference still grounds its lowest participating instance id, so the
    /// set cannot float; that fallback applies after this override.
    GroundInstance {
        doc: DocId,
        instance: u64,
        /// `true` pins the instance (the default), `false` releases it.
        #[serde(default = "default_true")]
        grounded: bool,
    },

    /// Bill of materials: one row per part used in the assembly, with the
    /// instance count, entity count and total world volume. A session
    /// command — no program entry, no state change.
    BillOfMaterials { doc: DocId },

    /// Check pairs of placed instances (default) or explicitly named solids
    /// for volumetric interference. Uses AABB pruning and the boolean
    /// kernel's intersection; reports the overlapping volume in mm³. A
    /// session command — no program entry, no state change.
    CheckInterference {
        doc: DocId,
        /// Instances to check against each other. Omit for every instance.
        /// Ignored when `entities` is given.
        #[serde(default)]
        instances: Option<Vec<u64>>,
        /// Solids to check pairwise. Defaults to cross-instance member pairs;
        /// use this to check arbitrary solids in one document.
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        /// Ignore overlaps at or below this volume (mm³, default 0.001).
        #[serde(default)]
        tolerance: Option<f64>,
    },

    /// Write a multi-view engineering drawing of the document (or assembly)
    /// as SVG, DXF or PDF. Views are orthographic, isometric, section,
    /// detail or auxiliary projections with feature and silhouette edges,
    /// hidden-line removal, per-feature dimensions and hole callouts, part
    /// balloons and an optional BOM table + title block. Coordinates on the
    /// sheet are millimeters; `scale` scales the geometry but the dimension
    /// numbers stay true model lengths. A session command — no program entry,
    /// no state change.
    #[serde(rename = "export_drawing")]
    ExportDrawing {
        doc: DocId,
        path: String,
        #[serde(default)]
        format: DrawingFormat,
        /// Views and their sheet placement. Omit for front, top, right and
        /// an isometric view, auto-laid-out in third-angle style. A plain
        /// view name like `"front"` is shorthand for `{"view":"front"}`;
        /// derived views use the object form.
        #[serde(default)]
        views: Option<Vec<DrawingViewSpec>>,
        /// Drawing scale as drawn/model (default 1). Dimensions still show
        /// the real model length.
        #[serde(default)]
        scale: Option<f64>,
        /// Draw occluded edges as dashed hidden lines (default true).
        #[serde(default)]
        hidden_lines: Option<bool>,
        /// Add per-feature dimensions and hole callouts to orthographic
        /// views (default true). A view can override this.
        #[serde(default)]
        dimensions: Option<bool>,
        /// Number part instances with BOM balloons in the first orthographic
        /// view (default: true when the document has instances).
        #[serde(default)]
        balloons: Option<bool>,
        /// Draw a BOM table above the title block (default: true when the
        /// document has instances).
        #[serde(default)]
        bom: Option<bool>,
        /// Sheet title; defaults to the document name.
        #[serde(default)]
        title: Option<String>,
        /// Free annotation text placed in sheet millimeters.
        #[serde(default)]
        annotations: Option<Vec<DrawingAnnotation>>,
        /// Revision-table rows, oldest first. The last row is the current
        /// revision shown in the title block.
        #[serde(default)]
        revisions: Option<Vec<DrawingRevision>>,
        /// Build a multi-sheet set. Each entry starts a new page with its own
        /// views, title and annotations; SVG/DXF write one numbered file per
        /// sheet and PDF writes a single multi-page document. Mutually
        /// exclusive with the top-level `views`.
        #[serde(default)]
        sheets: Option<Vec<DrawingSheetSpec>>,
        /// Export a named configuration without changing the document's
        /// active configuration (default: the current state).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        config: Option<String>,
    },

    /// Cast a world-space ray at the document's solids and report what it
    /// hits, with a ready-made geometric selector for the face and (when
    /// the hit is near one) the closest sharp edge. A session command: it
    /// changes no state and is not part of the program. Sketches and hidden
    /// consumed boolean sources are skipped, so scaffolding never blocks a
    /// pick.
    Pick {
        doc: DocId,
        ray: Ray,
        /// Edge snap radius in mm. A hit within this distance of a sharp
        /// edge also reports an `edge` selector. Defaults to 1% of the
        /// picked entity's bbox diagonal (min 0.01 mm). The viewer passes
        /// its click radius in pixels converted to world units.
        #[serde(default)]
        tolerance: Option<f64>,
    },

    /// Write a binary STL of the selected entities' **world-space**
    /// geometry (default: every visible solid; hidden consumed boolean
    /// sources and construction sketches are skipped). A session command,
    /// not part of the program — exporting changes no state.
    ExportStl {
        doc: DocId,
        /// Filesystem path the *server* writes to; absolute paths avoid
        /// surprises about the server's working directory.
        path: String,
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        /// Export a named configuration without changing the active one.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        config: Option<String>,
    },

    /// Write a 3MF package of the selected entities' **world-space**
    /// geometry (default: every visible solid; hidden consumed boolean
    /// sources are skipped). Unlike STL, the build is multi-object and keeps
    /// per-object names and colors, with the model's unit set to millimeters.
    /// A session command, not part of the program — exporting changes no
    /// state.
    #[serde(rename = "export_3mf")]
    Export3mf {
        doc: DocId,
        /// Filesystem path the *server* writes to; absolute paths avoid
        /// surprises about the server's working directory.
        path: String,
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        /// Export a named configuration without changing the active one.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        config: Option<String>,
    },

    /// Write a 2D ASCII DXF (R12) drawing of sketches. Coordinates are the
    /// **sketch-local** (u, v) millimeters — the drawing's own 2D frame, not
    /// world XYZ. `entities` defaults to every sketch; explicitly naming an
    /// extrude/revolve/sweep/loft solid exports its source sketch profile
    /// instead, so a part's footprint can be exported without knowing the
    /// sketch id. A session command, not part of the program.
    #[serde(rename = "export_dxf")]
    ExportDxf {
        doc: DocId,
        /// Filesystem path the *server* writes to; absolute paths avoid
        /// surprises about the server's working directory.
        path: String,
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        /// Which curves to write. Defaults to the solved sketch elements;
        /// `profiles` writes only the closed loops an extrude/revolve
        /// consumes, and `both` writes both on separate layers.
        #[serde(default)]
        curves: CurveMode,
    },

    /// Write an SVG of sketches, with the same selection and coordinate
    /// rules as [`Command::ExportDxf`]: sketch-local millimeters, a viewBox
    /// around the drawing, construction geometry dashed and profile loops
    /// on their own group. A session command, not part of the program.
    #[serde(rename = "export_svg")]
    ExportSvg {
        doc: DocId,
        /// Filesystem path the *server* writes to; absolute paths avoid
        /// surprises about the server's working directory.
        path: String,
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        #[serde(default)]
        curves: CurveMode,
    },

    /// Write a STEP (ISO 10303-21, AP214 `AUTOMOTIVE_DESIGN`) file of the
    /// selected entities' **world-space** geometry (default: every visible
    /// solid; hidden consumed boolean sources are skipped). wright is a
    /// tessellation kernel, so the file is an
    /// explicit **faceted B-rep**: one planar `FACE_SURFACE` per triangle,
    /// welded `CARTESIAN_POINT`s shared between neighbours, and one
    /// `FACETED_BREP` per closed edge-manifold piece. Open or non-manifold
    /// pieces are written as `SHELL_BASED_SURFACE_MODEL`s instead of being
    /// rejected or mislabelled as solids. Analytic surfaces (true cylinders,
    /// cones, splines) are not reconstructed. A session command, not part of
    /// the program — exporting changes no state.
    #[serde(rename = "export_step")]
    ExportStep {
        doc: DocId,
        /// Filesystem path the *server* writes to; absolute paths avoid
        /// surprises about the server's working directory.
        path: String,
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        /// Export a named configuration without changing the active one.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        config: Option<String>,
    },

    /// Write a glTF 2.0 (`.gltf`) asset of the selected solids' **world-space**
    /// geometry (default: every visible solid; hidden consumed boolean sources
    /// and construction sketches are skipped). Mesh data are embedded in a
    /// base64 data URI, so the `.gltf` is self-contained. Nodes keep object
    /// names, colors, print materials and assembly instance hierarchy; a path
    /// ending in `.glb` writes the binary GLB container instead. A session
    /// command, not part of the program — exporting changes no state.
    #[serde(rename = "export_gltf")]
    ExportGltf {
        doc: DocId,
        /// Filesystem path the *server* writes to; absolute paths avoid
        /// surprises about the server's working directory.
        path: String,
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        /// Export a named configuration without changing the active one.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        config: Option<String>,
    },

    /// Write a binary glTF 2.0 (`.glb`) container of the selected solids'
    /// **world-space** geometry. Same selection, materials and instance
    /// hierarchy as [`Command::ExportGltf`], with the JSON and BIN chunks in
    /// one file. A session command, not part of the program.
    #[serde(rename = "export_glb")]
    ExportGlb {
        doc: DocId,
        path: String,
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        config: Option<String>,
    },

    /// Write a Wavefront OBJ of the selected solids' **world-space** geometry
    /// (default: every visible solid; sketches skipped). Keeps object names,
    /// flat/crease normals, material/color names and a companion `.mtl`
    /// library beside the file. A session command, not part of the program.
    #[serde(rename = "export_obj")]
    ExportObj {
        doc: DocId,
        path: String,
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        config: Option<String>,
    },

    /// Write an ASCII Stanford PLY of the selected solids' **world-space**
    /// geometry (default: every visible solid; sketches skipped), carrying
    /// positions, normals, per-vertex RGBA and triangle faces. A session
    /// command, not part of the program.
    #[serde(rename = "export_ply")]
    ExportPly {
        doc: DocId,
        path: String,
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        config: Option<String>,
    },

    /// Write the document to a `.wcad` file: its program plus the current
    /// parameter values (see [`DocumentSnapshot`]). Geometry is not stored;
    /// opening replays the program. The file is pretty-printed and
    /// byte-stable, so save → open → save is a no-op diff.
    ///
    /// Saving changes no model state. A provided `source` is remembered on
    /// the document, so `get_program` can hand the recipe back without a
    /// reopen; it is never executed.
    SaveDocument {
        doc: DocId,
        path: String,
        /// Optional authoring source to embed. It rides along as the
        /// canonical recipe; opening a document never executes it.
        #[serde(default)]
        source: Option<SourceDoc>,
    },

    /// Open a saved document as a new document (new id) and replay its
    /// program. Returns the new id and counts. The stored name wins unless
    /// `name` is given.
    OpenDocument {
        path: String,
        #[serde(default)]
        name: Option<String>,
    },

    /// Read-only view of the document's program and parameters — what a
    /// save would write. Useful for clients that render their own language
    /// (e.g. the Python client's `export_python`); the engine stays
    /// language-agnostic.
    GetProgram { doc: DocId },

    /// Edit the program in place: insert, remove, replace or reorder steps.
    ///
    /// Commands inside the ops address entities by their current ids. The
    /// engine replays the patched program against the current parameters and
    /// rewrites references whenever id allocation moves, so an inserted step
    /// that shifts later ids does not silently retarget a downstream fillet.
    /// The result reports surviving and renumbered entity ids, entities the
    /// edit removed, entities it created, and (for a dry run) a
    /// [`SceneDiffReport`] against the pre-edit scene. A dry run changes
    /// nothing; a real patch is one undo step.
    ///
    /// `suppressed` steps are carried through the edit as step properties, and
    /// a removed step's flag disappears with it.
    PatchProgram {
        doc: DocId,
        ops: Vec<ProgramOp>,
        /// Replay the patched program and report, but do not commit.
        #[serde(default)]
        dry_run: bool,
    },

    /// Turn program steps on or off without deleting them. A suppressed step
    /// is skipped by replay but keeps its place, so a variant can be flipped
    /// back with `suppress{suppress:false}`. Entity ids before the suppressed
    /// step are unchanged; ids after it may shift and the result reports the
    /// remapping. Suppressing a feature that later steps use is rejected with
    /// the referencing step named (suppress those too for an A/B variant).
    Suppress {
        doc: DocId,
        /// 0-based program step indexes, as `get_program` returns them.
        steps: Vec<usize>,
        /// `true` turns suppression on (the default), `false` clears it.
        #[serde(default = "default_true")]
        suppress: bool,
    },

    /// Run several commands as one unit. With `atomic: true` a failing
    /// command rolls every document, parameter and program change back to the
    /// state before the batch (undo history included); files already written
    /// are not retracted. Results come back in execution order.
    Batch {
        commands: Vec<Command>,
        #[serde(default)]
        atomic: bool,
    },

    /// Enumerate the planar faces of one solid with readable descriptors,
    /// stable ids, fingerprints and ready-made `add_sketch` selectors. A
    /// session command: it changes no state and is not part of the program.
    ///
    /// Faces are listed in deterministic mesh order. `fingerprint` identifies
    /// the face across rebuilds (normal + rank among parallel faces);
    /// `geometry` is the exact vertex hash and changes when a parameter
    /// resizes the face. Use the selector to address a face without guessing
    /// a `near` point.
    Faces { doc: DocId, entity: EntityId },

    /// Enumerate the logical sharp edges of one solid: collinear or tangent
    /// runs are grouped, so a tessellated cylinder rim is one edge with 32
    /// segments rather than 32 separate candidates. Each group carries its
    /// endpoints/direction (or curve midpoint), adjacent face ids, a
    /// fingerprint and a ready-to-use `fillet`/`chamfer` selector. A session
    /// command: it changes no state and is not part of the program.
    Edges {
        doc: DocId,
        entity: EntityId,
        /// Sharp-edge threshold in degrees (default 30), the same value
        /// `fillet`/`chamfer` use.
        #[serde(default)]
        min_angle_deg: Option<f64>,
    },

    /// Check the document's printable solids and sketches. For every solid
    /// this reports watertightness (open/non-manifold edges), degenerate
    /// triangles, self-intersections, signed world volume, world bbox and an
    /// approximate thinnest wall; for every sketch it reports solver status
    /// and whether the profile is closed. Stored selectors are also checked
    /// against their authored binding (M20): `ok`, `moved`, `ambiguous`,
    /// `missing`, `drift` or `unbound`. A session command: it changes no
    /// state and is not part of the program.
    ///
    /// `ok` is the mesh-trust answer: every solid is closed, manifold,
    /// self-intersection free, has positive volume and meets `min_wall_mm`
    /// when given; every sketch is solved and (if it has elements) closed.
    ///
    /// M23 adds a per-solid `print` report (overhangs, bridges, first-layer
    /// contact, minimum feature, shells/cavities and cups) and a top-level
    /// `printable` answer. The print report is always computed; print
    /// warnings are only added when one of the print parameters is supplied,
    /// so a modeling-only `validate` stays quiet about a scene that is not
    /// bed-aligned.
    Validate {
        doc: DocId,
        /// Restrict the check to these entities. Omit for the visible scene:
        /// hidden consumed boolean sources and construction sketches are
        /// skipped and counted in `skipped_hidden`; naming an entity checks it
        /// even when hidden.
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        /// Flag solids whose estimated thinnest wall is below this value
        /// (mm). Omit to report the estimate without failing on it.
        #[serde(default)]
        min_wall_mm: Option<f64>,
        /// Maximum self-supporting angle from the build plate in degrees
        /// (default 45). Downward faces within this angle of horizontal are
        /// reported as overhangs; bed-contact faces are excluded.
        #[serde(default)]
        overhang_angle_deg: Option<f64>,
        /// First-layer height in mm (default 0.2). Faces within this band of
        /// the lowest point count as bed contact.
        #[serde(default)]
        layer_height_mm: Option<f64>,
        /// Flag estimated features thinner than this value (mm). Uses the
        /// same inward-ray estimate as `min_wall_mm`; the two thresholds are
        /// independent.
        #[serde(default)]
        min_feature_mm: Option<f64>,
        /// Downward faces within this angle of horizontal are treated as
        /// bridge candidates (default 10 degrees).
        #[serde(default)]
        bridge_angle_deg: Option<f64>,
    },

    /// Score stable build orientations for one or more solids (default:
    /// visible solids; hidden consumed boolean sources are skipped). Candidate
    /// down directions are the six machine axes plus each solid's planar
    /// faces (named in the entity's current pose, before applying the
    /// candidate); every candidate is rotated so that direction lies on the
    /// bed, then scored by support area (overhangs), height and bed footprint.
    /// Each candidate's `rotation_deg`/`translation` REPLACE the entity's
    /// current transform with an absolute pose — apply with a plain
    /// `transform`, not `compose:true`. The candidate also reports the
    /// resulting world bbox, `z_min`, footprint dimensions and bed alignment
    /// (centered on the requested bed with the lowest point at z=0). A
    /// session command: it changes no state.
    SuggestOrientation {
        doc: DocId,
        /// Solids to evaluate. Omit for every solid in the document.
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        #[serde(default)]
        overhang_angle_deg: Option<f64>,
        #[serde(default)]
        layer_height_mm: Option<f64>,
        /// Build plate width (X) in mm, default 220.
        #[serde(default)]
        bed_width_mm: Option<f64>,
        /// Build plate depth (Y) in mm, default 220.
        #[serde(default)]
        bed_height_mm: Option<f64>,
        /// Maximum candidates returned per solid (default 8).
        #[serde(default)]
        limit: Option<usize>,
        /// Ranking priority: `balanced` (default), `printability` (overhang
        /// and bridge risk), `stability` (bed contact/footprint) or `speed`
        /// (short height and small footprint).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        priority: Option<OrientationPriority>,
    },

    /// Lay selected solids out on a build plate (default: visible solids;
    /// hidden consumed boolean sources are skipped). Each solid is translated
    /// so its lowest point is z=0 and its world AABB is packed into rows with
    /// `spacing_mm` between neighbors; the whole arrangement is centered on
    /// the bed. The moves are recorded as ordinary `transform` program steps,
    /// so they replay and undo as one action. It adds no `arrange` step of
    /// its own.
    Arrange {
        doc: DocId,
        /// Solids to arrange. Omit for every solid in the document.
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        /// Build plate width (X) in mm, default 220.
        #[serde(default)]
        bed_width_mm: Option<f64>,
        /// Build plate depth (Y) in mm, default 220.
        #[serde(default)]
        bed_height_mm: Option<f64>,
        /// Gap between parts in mm (default 2).
        #[serde(default)]
        spacing_mm: Option<f64>,
        /// Center the packed arrangement on the bed (default true).
        #[serde(default)]
        center: Option<bool>,
    },

    /// Translate a nominal shaft or hole into a modeled size for a fit class.
    /// The class supplies radial clearance (`free` 0.40, `sliding` 0.20,
    /// `snug` 0.10, `press` -0.05 mm); the material preset adds a hole-shrink
    /// allowance and an elephant-foot recommendation. A session command: it
    /// changes no state.
    Fit {
        doc: DocId,
        class: FitClass,
        /// Nominal shaft diameter (mm); returns the hole to model.
        #[serde(default)]
        nominal_mm: Option<f64>,
        /// Measured hole diameter (mm); returns the shaft it fits.
        #[serde(default)]
        hole_mm: Option<f64>,
        #[serde(default)]
        material: Option<String>,
        /// Extra per-side machine tolerance (mm, default 0).
        #[serde(default)]
        printer_tolerance_mm: Option<f64>,
        /// Override the material's hole-shrink allowance (mm per side).
        #[serde(default)]
        hole_shrink_mm: Option<f64>,
        /// Override the material's elephant-foot recommendation (mm).
        #[serde(default)]
        elephant_foot_mm: Option<f64>,
    },

    /// Measure distance, closest approach, angle and cross-section area
    /// between points, planar faces and solids (M24). `a` and `b` are the
    /// operands; `plane` asks for the section of `a` with that plane.
    /// Distance is exact for two points and the minimum surface-to-surface
    /// approach for faces and solids. Angles use face normals (or the
    /// direction of a point-to-point segment). A session command: it changes
    /// no state and is not part of the program.
    Measure {
        doc: DocId,
        a: MeasureTarget,
        /// Second operand. Omit it when only a cross-section is requested.
        #[serde(default)]
        b: Option<MeasureTarget>,
        /// Section plane for `a` (default: no section). Datum-plane offsets
        /// may be expressions and are resolved against the document.
        #[serde(default)]
        plane: Option<WorkPlane>,
    },

    /// Surface area, volume, centroid and inertia (M24) for selected solids
    /// and their assembly roll-up (default: every visible solid; hidden
    /// consumed boolean sources are skipped). Mass and inertia need a density:
    /// the document's `set_material` assignment, a `material` override for
    /// this report, or an explicit `density_g_cm3`. A session command: it
    /// changes no state and is not part of the program.
    MassProperties {
        doc: DocId,
        /// Solids to measure. Omit for every solid in the document.
        #[serde(default)]
        entities: Option<Vec<EntityId>>,
        /// Material preset (or custom name with `density_g_cm3`) applied to
        /// every selected solid for this report only.
        #[serde(default)]
        material: Option<String>,
        /// Density override in g/cm³, applied to every selected solid. Wins
        /// over `material` and per-entity assignments.
        #[serde(default)]
        density_g_cm3: Option<f64>,
    },

    /// Closest approach between two solids, classified against the M23 fit
    /// classes (M24). The measured minimum surface distance is the radial
    /// clearance; each class is compared against its recommended radial
    /// clearance plus optional printer tolerance and material hole shrink.
    /// A session command: it changes no state and is not part of the program.
    Clearance {
        doc: DocId,
        a: EntityId,
        b: EntityId,
        /// Requested fit class. Omit to report the full class table and the
        /// nearest class only.
        #[serde(default)]
        class: Option<FitClass>,
        /// Material preset whose hole shrink is added to the requirement.
        #[serde(default)]
        material: Option<String>,
        /// Extra per-side machine tolerance (mm, default 0).
        #[serde(default)]
        printer_tolerance_mm: Option<f64>,
        /// Override the material's hole-shrink allowance (mm per side).
        #[serde(default)]
        hole_shrink_mm: Option<f64>,
        /// Distance at or below which the solids count as touching
        /// (mm, default 1e-6).
        #[serde(default)]
        tolerance: Option<f64>,
    },

    /// List the built-in print material presets (density and price), the
    /// vocabulary `set_material` accepts. A session command.
    ListMaterials,

    /// Compare two revisions by entity signature. The baseline is either
    /// another open document (`against`) or a saved `.wcad` file (`path`),
    /// which is replayed privately and discarded — exactly one must be given.
    /// The diff classifies entities as added, removed, modified (with the
    /// changed fields and volume/triangle deltas) or unchanged, and includes
    /// parameter and program changes plus selectors whose logical binding
    /// changed. A session command: it changes no state.
    DiffScene {
        doc: DocId,
        /// Compare against this open document.
        #[serde(default)]
        against: Option<DocId>,
        /// Compare against this `.wcad` file. Read-only: the document is
        /// not opened into the document list.
        #[serde(default)]
        path: Option<String>,
    },

    /// Headless software render of the document's world-space scene to a
    /// PNG, returned inline as base64 (and optionally written to `path`).
    /// A session command — rendering changes no state. Deterministic:
    /// same scene + same camera → bit-identical bytes.
    RenderOffscreen {
        doc: DocId,
        #[serde(default)]
        width: Option<u32>,
        #[serde(default)]
        height: Option<u32>,
        /// Camera eye; omit for an auto-framed 3/4 view of the scene.
        #[serde(default)]
        eye: Option<Vec3>,
        #[serde(default)]
        target: Option<Vec3>,
        #[serde(default)]
        up: Option<Vec3>,
        #[serde(default)]
        fov_deg: Option<f64>,
        /// Parallel (orthographic) projection instead of perspective. With
        /// `fov_deg` this keeps the same framing, but sizes no longer change
        /// with depth — what standard front/top/side CAD views want.
        #[serde(default)]
        ortho: Option<bool>,
        #[serde(default)]
        background: Option<Rgba>,
        #[serde(default)]
        path: Option<String>,
        /// Draw consumed boolean sources and construction sketches too.
        /// Hidden entities are skipped by default so the render shows the
        /// finished solids without deleting the operands.
        #[serde(default, skip_serializing_if = "is_false")]
        include_hidden: bool,
        /// Restrict the render to these entities. Omit for every visible
        /// entity; naming an entity includes it even when hidden. The result
        /// echoes the drawn ids in ascending order.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        entities: Option<Vec<EntityId>>,
        /// Render-time pose overrides keyed by entity id. Each provided
        /// component replaces that component of the entity's placement for
        /// this render only; omitted components keep the entity's current
        /// value. Preview-only: not recorded in the program, not saved in
        /// `.wcad`, and not seen by exports or model queries. The result
        /// echoes the resolved poses.
        #[serde(
            default,
            skip_serializing_if = "Option::is_none",
            deserialize_with = "deserialize_render_poses"
        )]
        poses: Option<std::collections::BTreeMap<EntityId, RenderPose>>,
    },

    /// Bind a reference-image scale to this document (M25). Give either two
    /// pixel points plus the real distance between them (`a`, `b` and
    /// `length_mm`), a known pixel span plus its real length (`pixels` and
    /// `length_mm`), or a direct `mm_per_px`. The result is the scale plus,
    /// when `reference` names a readable PNG, that image's size in pixels and
    /// millimeters. Calibration is session state used by `compare_render`;
    /// it is not a program step and is not saved in `.wcad`.
    SetCalibration {
        doc: DocId,
        /// Reference PNG the scale belongs to. Optional, but binding it makes
        /// a later comparison against another image report that the scale was
        /// not applied.
        #[serde(default)]
        reference: Option<String>,
        /// First point in reference-image pixels (0,0 is the top-left).
        #[serde(default)]
        a: Option<[f64; 2]>,
        /// Second point in reference-image pixels.
        #[serde(default)]
        b: Option<[f64; 2]>,
        /// Real length between `a` and `b`, or of `pixels`, in millimeters.
        #[serde(default)]
        length_mm: Option<f64>,
        /// Pixel length corresponding to `length_mm` when two points are not
        /// given (for example the image width in pixels).
        #[serde(default)]
        pixels: Option<f64>,
        /// Direct millimeters per reference pixel.
        #[serde(default)]
        mm_per_px: Option<f64>,
        /// Forget the document's calibration instead of setting one.
        #[serde(default)]
        clear: bool,
    },

    /// Score a render against a reference image or mesh (M25). The model is
    /// rendered from the requested view(s) as a silhouette and compared to
    /// the reference's silhouette: bbox-normalized IoU, aspect delta, pixel
    /// bboxes and per-region mismatch. A mesh reference also gets an optional
    /// volume/bbox comparison. With `set_calibration`, image references gain
    /// physical width/height in mm; without it the report sets
    /// `needs_calibration` so the agent can ask for a known length instead of
    /// guessing. A session command: it changes no model state.
    CompareRender {
        doc: DocId,
        /// Reference used by every view without its own. PNG = image;
        /// STL/OBJ/3MF = mesh.
        #[serde(default)]
        reference: Option<String>,
        /// One named view: `front`, `back`, `left`, `right`, `top`,
        /// `bottom` or `iso` (the default).
        #[serde(default)]
        view: Option<String>,
        /// Several views, each with an optional own `reference`. Multi-view
        /// comparison catches an inner feature hidden behind one good
        /// silhouette. Give `view` or `views`, not both.
        #[serde(default)]
        views: Option<Vec<CompareView>>,
        /// Square render size in pixels (default 512).
        #[serde(default)]
        size: Option<u32>,
        /// Region grid cells per axis for the mismatch report (default 3).
        #[serde(default)]
        regions: Option<u32>,
        /// Reference foreground threshold (0..1, default 0.08): how far a
        /// pixel must differ from the image's border color to count as part
        /// of the part.
        #[serde(default)]
        tolerance: Option<f64>,
        /// IoU a view must reach for the overall `passed` flag (default
        /// 0.85).
        #[serde(default)]
        min_iou: Option<f64>,
        /// Compare volumes and bboxes against a mesh reference (default true
        /// when the reference is a mesh). Asking for it with only image
        /// references is an error.
        #[serde(default)]
        volumetric: Option<bool>,
    },

    /// Create an empty sketch: a 2D constraint-solved drawing placed in 3D
    /// by the entity transform. `plane` chooses where it sits — a standard
    /// datum plane (the default is XY at the origin), an explicit
    /// origin/normal, or a planar face of an existing solid. Sketches are
    /// recorded in the program like any other modeling command, so they
    /// replay parametrically — coordinates and constraint values may be
    /// expressions over parameters.
    AddSketch {
        doc: DocId,
        name: String,
        /// Placement frame. Omit for the XY datum plane at the origin.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        plane: Option<SketchPlane>,
    },

    /// Append a line segment to a sketch. 2D coordinates in sketch-local
    /// units (mm), may be expressions. A construction line guides constraints
    /// but is excluded from the extrudable profile.
    AddSketchLine {
        doc: DocId,
        sketch: EntityId,
        p1: [Scalar; 2],
        p2: [Scalar; 2],
        /// Construction geometry: solved and displayed, but never part of a
        /// closed profile. Defaults to false.
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },

    /// Append a circle to a sketch.
    AddSketchCircle {
        doc: DocId,
        sketch: EntityId,
        center: [Scalar; 2],
        radius: Scalar,
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },

    /// Append a circular arc to a sketch. Angles are degrees, measured
    /// counter-clockwise from the sketch's local +X; the arc runs from
    /// `start_deg` to `end_deg` counter-clockwise (a sweep of 360 is a full
    /// circle, so use `add_sketch_circle` for that).
    AddSketchArc {
        doc: DocId,
        sketch: EntityId,
        center: [Scalar; 2],
        radius: Scalar,
        start_deg: Scalar,
        end_deg: Scalar,
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },

    /// Append an interpolating spline through the given points (Catmull-Rom;
    /// the curve passes through every point). Open by default: its two
    /// endpoints connect to other sketch elements like a line. An open spline
    /// needs at least 2 points, a closed one at least 3.
    AddSketchSpline {
        doc: DocId,
        sketch: EntityId,
        points: Vec<[Scalar; 2]>,
        #[serde(default, skip_serializing_if = "is_false")]
        closed: bool,
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },

    /// Append an ellipse (or a partial elliptical arc) to a sketch. The
    /// ellipse is placed by its center, radii and rotation from the local +X.
    /// A full ellipse is a closed profile by itself; `start_deg`/`end_deg`
    /// turn it into a conic arc whose endpoints connect like a circular arc.
    AddSketchEllipse {
        doc: DocId,
        sketch: EntityId,
        center: [Scalar; 2],
        /// Radius along the local ellipse X axis (mm).
        rx: Scalar,
        /// Radius along the local ellipse Y axis (mm).
        ry: Scalar,
        /// Rotation of the ellipse axes from the sketch +X (degrees).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rotation_deg: Option<Scalar>,
        /// Arc start (degrees, measured in the ellipse's own frame). Omit
        /// both angles for a full ellipse.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        start_deg: Option<Scalar>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        end_deg: Option<Scalar>,
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },

    /// Append a standalone point to a sketch. It carries no profile area but
    /// participates in constraints (hole centers, symmetric marks, pattern
    /// anchors).
    AddSketchPoint {
        doc: DocId,
        sketch: EntityId,
        point: [Scalar; 2],
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },

    /// Append text as closed sketch profiles using the built-in single-stroke
    /// font, thickened to `stroke` width. The result is ordinary lines and
    /// arcs, so it extrudes, lofts and booleans like any other drawing.
    AddSketchText {
        doc: DocId,
        sketch: EntityId,
        text: String,
        /// Lower-left baseline point of the first glyph.
        origin: [Scalar; 2],
        /// Cap height (mm).
        height: Scalar,
        /// Stroke width (mm); default is height/8. Must be positive.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        stroke: Option<Scalar>,
        /// Baseline rotation (degrees, counter-clockwise).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rotation_deg: Option<Scalar>,
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },

    /// Round a corner between two line segments. `at` names the shared
    /// endpoint (within a small tolerance); the two lines are trimmed back by
    /// the tangent distance and a tangent arc of `radius` is inserted.
    SketchFillet {
        doc: DocId,
        sketch: EntityId,
        at: [Scalar; 2],
        radius: Scalar,
    },

    /// Replace a corner between two line segments with a straight bevel,
    /// setting both lines back by `distance`.
    SketchChamfer {
        doc: DocId,
        sketch: EntityId,
        at: [Scalar; 2],
        distance: Scalar,
    },

    /// Repeat sketch elements in the 2D plane, creating new elements (and
    /// copies of constraints whose refs are all selected). Count includes the
    /// originals.
    SketchPattern {
        doc: DocId,
        sketch: EntityId,
        elements: Vec<u64>,
        kind: SketchPatternKind,
    },

    /// Boolean of the closed regions of two or more sketches on the same
    /// plane. The result is a new sketch of polyline loops (session-style
    /// output, but recorded in the program and replayed like any sketch).
    SketchBoolean {
        doc: DocId,
        op: BooleanOp,
        /// Operand sketches, in order. `difference` keeps the first.
        sketches: Vec<EntityId>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        name: Option<String>,
    },

    /// Add a geometric/numeric constraint to a sketch and re-solve. The
    /// solver adjusts free element coordinates to satisfy all constraints;
    /// if it cannot, the constraint is still recorded and the failure is
    /// reported (over-constrained sketches stay inspectable, not hidden).
    Constrain {
        doc: DocId,
        sketch: EntityId,
        kind: ConstraintKind,
        /// Element references, meaning depends on `kind`:
        /// coincident → two point refs; distance → two point refs or one
        /// point and one whole line; horizontal/vertical → one whole line;
        /// parallel/perpendicular/angle → two whole lines; radius/diameter →
        /// one circle/arc; equal → two lines or two curves; concentric → two
        /// curves; symmetric → point, point, whole line (the mirror axis);
        /// point_on_line → one point and one whole line; tangent → one line
        /// and one curve, or two curves.
        refs: Vec<SketchRef>,
        /// Required by distance/radius/diameter (mm) and angle (degrees).
        /// May be an expression.
        #[serde(default)]
        value: Option<Scalar>,
    },

    /// Remove a constraint by id and re-solve.
    RemoveConstraint { doc: DocId, sketch: EntityId, constraint: u64 },

    /// Drag a sketch point to new 2D coordinates, then re-solve. Useful
    /// for steering the solver into a different configuration.
    MoveSketchPoint {
        doc: DocId,
        sketch: EntityId,
        element: u64,
        /// Point index: line 0=start,1=end; circle 0=center; arc
        /// 0=center,1=start,2=end; spline i=control point i.
        point: u8,
        to: [f64; 2],
    },

    /// Delete a sketch element; constraints referencing it are removed
    /// too (cascade), then the sketch re-solves.
    DeleteSketchElement { doc: DocId, sketch: EntityId, element: u64 },

    /// Trim a line/arc/circle at `at`: the piece containing that point is
    /// removed, bounded by its nearest intersections with other elements
    /// (construction guides included). Trim keeps the rest as one or two
    /// elements (new ids are returned); a circle with one cut becomes an arc.
    /// Constraints that still make sense for the kept geometry survive.
    /// Splines cannot be trimmed.
    TrimSketch {
        doc: DocId,
        sketch: EntityId,
        element: u64,
        /// A point near the piece to remove, in sketch-local coordinates.
        at: [f64; 2],
    },

    /// Extend one line endpoint (0 = start, 1 = end) along its own direction
    /// to the nearest intersection with another element (construction guides
    /// included). The line must point at something: with no intersection the
    /// command fails rather than guessing a length.
    ExtendSketch { doc: DocId, sketch: EntityId, element: u64, point: u8 },

    /// Offset sketch curves by `distance` (mm) to the left of each element's
    /// direction, creating new elements. Lines, circles, arcs and splines are
    /// supported. Select `elements` to copy just those, or omit it to offset
    /// every printable element — when that selection is one closed loop of
    /// lines, the copies are mitered into a proper offset outline (positive
    /// distance then moves outward).
    OffsetSketch {
        doc: DocId,
        sketch: EntityId,
        /// Elements to offset. Omit for all non-construction elements.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        elements: Option<Vec<u64>>,
        distance: Scalar,
        /// Mark the new elements as construction (default: copy the source).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        construction: Option<bool>,
    },

    /// Extrude a closed sketch profile into a printable solid along the
    /// sketch normal. The sketch must be made of closed loops (lines, arcs and
    /// open splines that form loops, and/or circles or closed splines); holes
    /// are handled (a circle inside a loop becomes a through-hole). The result
    /// is a watertight solid placed by the sketch's transform, and it follows
    /// later sketch edits.
    ///
    /// On a sketch placed on a solid face, the sketch normal is the face's
    /// outward normal: a positive distance adds material in front of the
    /// face and a negative one cuts into the body (use `boolean{difference}`
    /// to remove the cutter).
    Extrude {
        doc: DocId,
        sketch: EntityId,
        /// Height along the sketch normal (mm). Negative extrudes the other
        /// way. May be an expression.
        distance: Scalar,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Revolve a closed sketch profile around an in-plane axis into a
    /// printable solid. The profile must lie entirely on one side of the
    /// axis (touching it is fine).
    Revolve {
        doc: DocId,
        sketch: EntityId,
        /// Sweep angle in degrees (default 360). May be an expression.
        #[serde(default)]
        angle_deg: Option<Scalar>,
        /// Axis to revolve around, in sketch-local coordinates
        /// (default: the sketch's X axis).
        #[serde(default)]
        axis: Option<RevolveAxis>,
        /// Segments around the revolution; omit for an automatic count.
        #[serde(default)]
        segments: Option<u32>,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Repeat solids along a straight line, in world space. `count` includes
    /// the originals, so `count: 4` creates three copies per source. Copies
    /// are new entities with the source's mesh and color (unless overridden)
    /// and are kept in sync with the source while the program replays.
    LinearPattern {
        doc: DocId,
        /// Source solids to repeat. Sketches are display-only: extrude first.
        entities: Vec<EntityId>,
        /// Direction of the repetition (non-zero). May be expressions.
        direction: SVec3,
        /// Distance between adjacent copies (mm). May be an expression.
        spacing: Scalar,
        /// Number of instances including the original (2..=1000). May be an
        /// expression, so a knob changes the number of copies. A structural
        /// change renumbers downstream entities; the result reports the map.
        count: Scalar,
        /// When true, `count` is the number of visible copies and the source
        /// is hidden (kept for parametric replay); the first copy lands at the
        /// source pose. Default false keeps the source as one of `count`.
        #[serde(default, skip_serializing_if = "is_false")]
        exclude_original: bool,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Repeat solids around an axis, in world space. `count` includes the
    /// originals, and the copies are spread evenly over `angle_deg` (default
    /// 360): step = angle / count. Copies rotate with the pattern.
    CircularPattern {
        doc: DocId,
        entities: Vec<EntityId>,
        /// A point on the axis (default: the world origin). May be expressions.
        #[serde(default)]
        center: Option<SVec3>,
        /// Axis direction (default: +Z). Non-zero.
        #[serde(default)]
        axis: Option<[f64; 3]>,
        /// Total angle covered by the pattern (default 360). May be an
        /// expression.
        #[serde(default)]
        angle_deg: Option<Scalar>,
        /// Number of instances including the original (2..=1000). May be an
        /// expression.
        count: Scalar,
        /// Rotate the whole pattern about the axis by this angle (degrees,
        /// signed, may be an expression). With `exclude_original:false` the
        /// source itself rotates so the original stays part of the pattern;
        /// with `exclude_original:true` the visible copies start at this phase.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        phase_deg: Option<Scalar>,
        /// When true, `count` is the number of visible copies and the source
        /// is hidden (kept for parametric replay); the first copy lands at the
        /// source pose (or `phase_deg`). Default false keeps the source as one
        /// of `count`.
        #[serde(default, skip_serializing_if = "is_false")]
        exclude_original: bool,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Mirror solids across a plane, in world space. Creates one reflected
    /// copy per source (the originals are kept).
    Mirror {
        doc: DocId,
        entities: Vec<EntityId>,
        plane: MirrorPlane,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Hollow a solid in place, leaving a wall of `thickness` around every
    /// face. `open` lists outward face normals (world space) to leave open,
    /// so `[[0,0,1]]` turns a closed hollow box into a cup. The entity keeps
    /// its id, name, color and transform; only the mesh changes. Replays
    /// parametrically.
    Shell {
        doc: DocId,
        entity: EntityId,
        /// Wall thickness (mm). May be an expression; must be > 0.
        thickness: Scalar,
        /// Outward normals of faces to remove (e.g. `[[0,0,1]]` for the top).
        /// Omit for a closed hollow body.
        #[serde(default)]
        open: Vec<[f64; 3]>,
        /// Angular tolerance when matching `open` normals, in degrees
        /// (default 1).
        #[serde(default)]
        angle_tol_deg: Option<f64>,
    },

    /// Drill a hole into a solid, in place. `center` is a point on the entry
    /// surface and `normal` points out of the material; the hole runs along
    /// `-normal`. `counterbore_*` adds a larger cylindrical recess and
    /// `countersink_angle_deg` turns the recess into a cone, so the usual
    /// screw seats are one command. The entity keeps its id; only the mesh
    /// changes.
    ///
    /// The reported entry-face reference prefers the planar face that
    /// actually contains `center`, so two coplanar faces on a merged body do
    /// not make it ambiguous. Pass `face` to select the entry face explicitly
    /// when a point alone cannot (it accepts the `{entity, normal, near}`
    /// selector returned by `faces`/`pick`).
    Hole {
        doc: DocId,
        entity: EntityId,
        /// A point on the entry surface (world space). May be expressions.
        center: SVec3,
        /// Outward surface normal at the entry point (default +Z).
        #[serde(default = "default_up")]
        normal: [f64; 3],
        /// Hole diameter (mm). May be an expression.
        diameter: Scalar,
        /// Depth into the material (mm). Omit or use a negative value for a
        /// through-hole (it cuts past the far side).
        #[serde(default)]
        depth: Option<Scalar>,
        /// Drill through the whole body along the hole axis. Shorthand for
        /// omitting `depth`; cannot be combined with a positive `depth`.
        #[serde(default, skip_serializing_if = "is_false")]
        through: bool,
        /// Counterbore outer diameter (mm). For a conical countersink either
        /// this or the friendly alias `countersink_diameter` may be used.
        #[serde(default)]
        counterbore_diameter: Option<Scalar>,
        /// Countersink surface diameter (mm). Requires `countersink_angle_deg`
        /// and must be larger than the hole diameter; mutually exclusive with
        /// `counterbore_diameter`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        countersink_diameter: Option<Scalar>,
        /// Counterbore depth (mm). Required for a cylindrical recess.
        #[serde(default)]
        counterbore_depth: Option<Scalar>,
        /// Included countersink angle in degrees (e.g. 82 or 90). When set,
        /// the seat diameter (`countersink_diameter`, or `counterbore_diameter`
        /// for backward compatibility) defines the cone's surface diameter.
        #[serde(default)]
        countersink_angle_deg: Option<Scalar>,
        /// Segments around the hole; omit for an automatic count.
        #[serde(default)]
        segments: Option<u32>,
        /// Optional explicit entry-face selector, shaped like the `face`
        /// returned by `faces`/`pick`: `{entity, normal, near}`. `entity`
        /// must match the hole's target solid. Omit to resolve the entry face
        /// from `center` and `normal`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        face: Option<FaceSelector>,
    },

    /// Sweep a closed sketch profile along a 3D path into a printable solid.
    /// The profile frame is parallel-transported along the path, so a sketch
    /// on XY works for a path that runs or twists in any direction without
    /// flipping the profile. A helix path turns the same command into a
    /// spring, a worm or a screw thread. A skin that self-intersects is
    /// rejected with an actionable error instead of returning broken geometry.
    Sweep {
        doc: DocId,
        sketch: EntityId,
        path: SweepPath,
        /// Optional override for the number of stations along a helix. Ignored
        /// for a polyline (its points are the stations).
        #[serde(default)]
        segments: Option<u32>,
        /// How the profile frame is oriented along the path: `transport`
        /// (default, rotation-minimising parallel transport), `radial` (helix
        /// only: profile local +X follows the outward radial direction in the
        /// plane normal to the tangent), or `up` (profile local +Y follows
        /// `frame_up` projected into that plane).
        #[serde(default, skip_serializing_if = "SweepFrame::is_transport")]
        frame: SweepFrame,
        /// World-space reference direction for `frame:"up"` (profile local +Y,
        /// may be expressions). Required for `frame:"up"`, rejected otherwise.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        frame_up: Option<SVec3>,
        /// Total twist of the profile from the first to the last station
        /// (degrees, signed). May be an expression.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        twist_deg: Option<Scalar>,
        /// Profile scale at the last station (1 = constant). The profile is
        /// interpolated linearly along the path, so a sweep can taper.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        scale_end: Option<Scalar>,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Loft between two or more closed sketch profiles: a solid whose
    /// cross-section morphs from one profile to the next. Each sketch must
    /// have a single closed outer loop (holes are not lofted yet). Profiles
    /// are resampled to a common vertex count and rotated to the best
    /// correspondence, so a square can loft smoothly into a circle.
    Loft {
        doc: DocId,
        /// At least two sketches, in order.
        sketches: Vec<EntityId>,
        /// Resampled vertices per profile (default 64, minimum 8).
        #[serde(default)]
        segments: Option<u32>,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// A real screw thread as a standalone solid: a core cylinder with a
    /// helical V-shaped ridge swept around it (axis +Z, base at `origin`).
    /// Union it with a boss for a screw, or subtract it from a body for a
    /// threaded hole. `flank_angle_deg` is the included angle between the two
    /// flanks (default 60, the ISO metric value).
    Thread {
        doc: DocId,
        /// Major (crest) diameter (mm). May be an expression.
        major_diameter: Scalar,
        /// Minor (root) diameter (mm); default is the ISO metric
        /// `major - 1.0825 * pitch`.
        #[serde(default)]
        minor_diameter: Option<Scalar>,
        /// Distance between adjacent threads (mm).
        pitch: Scalar,
        /// Threaded length along +Z (mm).
        length: Scalar,
        #[serde(default)]
        hand: Hand,
        /// Included angle between the flanks (degrees, default 60).
        #[serde(default)]
        flank_angle_deg: Option<Scalar>,
        /// Stations around one full turn (default 48).
        #[serde(default)]
        segments_per_turn: Option<u32>,
        /// Base point of the thread axis (default: the world origin).
        #[serde(default)]
        origin: Option<SVec3>,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Split a solid with a plane. The source entity keeps its id and becomes
    /// the half on the plane's positive side; a new entity holds the negative
    /// half. Both are ordinary solids that can be moved independently.
    Split {
        doc: DocId,
        entity: EntityId,
        plane: WorkPlane,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Offset a solid's surface by `distance` (mm): positive grows material,
    /// negative shrinks it. Applied in place, like shell but both directions
    /// are allowed. The offset is a true surface offset (least-squares vertex
    /// displacement), so a box grows to a bigger box and a cylinder to a
    /// bigger cylinder.
    OffsetSolid {
        doc: DocId,
        entity: EntityId,
        distance: Scalar,
    },

    /// Thicken a closed sketch profile into a thin solid of `thickness`
    /// (mm): the same as extruding it, with the name `thicken` in program
    /// reports. Useful for gaskets, shims and plates.
    Thicken {
        doc: DocId,
        sketch: EntityId,
        thickness: Scalar,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Draft the walls of a solid in place. Each vertex moves in the plane
    /// perpendicular to `plane`'s normal by `height_above_neutral *
    /// tan(angle)`, using the vertex normal to decide the in-plane direction.
    /// Faces parallel to the pull direction therefore taper while the neutral
    /// plane and faces perpendicular to it stay put.
    Draft {
        doc: DocId,
        entity: EntityId,
        angle_deg: Scalar,
        /// Neutral plane and pull direction (default: XY at z=0, pulling +Z).
        #[serde(default)]
        plane: Option<WorkPlane>,
    },

    /// Build a thin rib along the lines/curves of a sketch: every printable
    /// element is thickened to `thickness`, extruded along the sketch normal
    /// by `distance`, and optionally unioned into `entity`.
    Rib {
        doc: DocId,
        sketch: EntityId,
        thickness: Scalar,
        distance: Scalar,
        /// Solid to union the rib into. Omit to keep the rib standalone.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        entity: Option<EntityId>,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        color: Option<Rgba>,
    },

    /// Emboss or engrave a sketch profile on a solid in place. The profile is
    /// extruded along the sketch normal by `height` and unioned (emboss) or
    /// subtracted (engrave).
    Emboss {
        doc: DocId,
        entity: EntityId,
        sketch: EntityId,
        height: Scalar,
        #[serde(default, skip_serializing_if = "is_false")]
        engrave: bool,
    },
}

/// What a command does to the scene and the document program.
///
/// This is the single classification the engine and server share; neither
/// keeps its own list. See [`Command::meta`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommandClass {
    /// Inspect, render or export. The scene and program are unchanged
    /// (exports may write files; `save_document` may remember the recipe).
    Query,
    /// Change the scene or program without adding a program step: imports,
    /// parameter edits, undo/redo, document lifecycle, arrange and batch.
    SessionMutation,
    /// Modeling command, recorded in the program and replayed.
    Modeling,
}

/// Metadata shared by every consumer of [`Command`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CommandMeta {
    /// JSON-RPC method tag (the `serde` `method` value).
    pub tag: &'static str,
    /// What the command does to the scene/program.
    pub class: CommandClass,
    /// Document the command addresses; `None` for document-less commands.
    pub doc: Option<DocId>,
}

impl CommandMeta {
    const fn query(tag: &'static str, doc: Option<DocId>) -> Self {
        Self { tag, class: CommandClass::Query, doc }
    }

    const fn session(tag: &'static str, doc: Option<DocId>) -> Self {
        Self { tag, class: CommandClass::SessionMutation, doc }
    }

    const fn modeling(tag: &'static str, doc: DocId) -> Self {
        Self { tag, class: CommandClass::Modeling, doc: Some(doc) }
    }
}

impl Command {
    /// Central command metadata: wire tag, command class and target
    /// document, in one exhaustive match.
    ///
    /// Adding a variant fails to compile here until it is classified, and a
    /// modeling command cannot be declared without a document. That replaces
    /// the hand-maintained per-consumer lists that used to drift silently.
    pub fn meta(&self) -> CommandMeta {
        match self {
            Command::Initialize => CommandMeta::query("initialize", None),
            Command::McpManifest => CommandMeta::query("mcp_manifest", None),
            Command::ListDocuments => CommandMeta::query("list_documents", None),
            Command::CreateDocument { .. } => CommandMeta::session("create_document", None),
            Command::CloseDocument { doc } => {
                CommandMeta::session("close_document", Some(*doc))
            },
            Command::ClearDocument { doc } => {
                CommandMeta::session("clear_document", Some(*doc))
            },
            Command::SetUnits { doc, .. } => CommandMeta::session("set_units", Some(*doc)),
            Command::GetUnits { doc } => CommandMeta::query("get_units", Some(*doc)),
            Command::AddBox { doc, .. } => CommandMeta::modeling("add_box", *doc),
            Command::AddSphere { doc, .. } => CommandMeta::modeling("add_sphere", *doc),
            Command::AddCylinder { doc, .. } => CommandMeta::modeling("add_cylinder", *doc),
            Command::ImportMesh { doc, .. } => CommandMeta::session("import_mesh", Some(*doc)),
            Command::AddMesh { doc, .. } => CommandMeta::modeling("add_mesh", *doc),
            Command::ImportDxf { doc, .. } => CommandMeta::session("import_dxf", Some(*doc)),
            Command::ImportSvg { doc, .. } => CommandMeta::session("import_svg", Some(*doc)),
            Command::AddSketchCurves { doc, .. } => {
                CommandMeta::modeling("add_sketch_curves", *doc)
            },
            Command::Section { doc, .. } => CommandMeta::modeling("section", *doc),
            Command::Project { doc, .. } => CommandMeta::modeling("project", *doc),
            Command::Primitives { doc, .. } => CommandMeta::query("primitives", Some(*doc)),
            Command::RepairMesh { doc, .. } => CommandMeta::modeling("repair_mesh", *doc),
            Command::Fillet { doc, dry_run, .. } => {
                if *dry_run {
                    CommandMeta::query("fillet", Some(*doc))
                } else {
                    CommandMeta::modeling("fillet", *doc)
                }
            },
            Command::Chamfer { doc, dry_run, .. } => {
                if *dry_run {
                    CommandMeta::query("chamfer", Some(*doc))
                } else {
                    CommandMeta::modeling("chamfer", *doc)
                }
            },
            Command::Boolean { doc, .. } => CommandMeta::modeling("boolean", *doc),
            Command::FuseMesh { doc, .. } => CommandMeta::modeling("fuse_mesh", *doc),
            Command::Transform { doc, .. } => CommandMeta::modeling("transform", *doc),
            Command::SetColor { doc, .. } => CommandMeta::modeling("set_color", *doc),
            Command::SetMaterial { doc, .. } => CommandMeta::modeling("set_material", *doc),
            Command::Delete { doc, .. } => CommandMeta::modeling("delete", *doc),
            Command::SetParameter { doc, .. } => {
                CommandMeta::session("set_parameter", Some(*doc))
            },
            Command::RemoveParameter { doc, .. } => {
                CommandMeta::session("remove_parameter", Some(*doc))
            },
            Command::GetParameters { doc } => CommandMeta::query("get_parameters", Some(*doc)),
            Command::SetConfig { doc, .. } => CommandMeta::session("set_config", Some(*doc)),
            Command::RemoveConfig { doc, .. } => {
                CommandMeta::session("remove_config", Some(*doc))
            },
            Command::ApplyConfig { doc, .. } => CommandMeta::session("apply_config", Some(*doc)),
            Command::GetConfigs { doc } => CommandMeta::query("get_configs", Some(*doc)),
            Command::DiffConfigs { doc, .. } => CommandMeta::query("diff_configs", Some(*doc)),
            Command::SetDatum { doc, .. } => CommandMeta::session("set_datum", Some(*doc)),
            Command::RemoveDatum { doc, .. } => CommandMeta::session("remove_datum", Some(*doc)),
            Command::GetDatums { doc } => CommandMeta::query("get_datums", Some(*doc)),
            Command::Undo { doc } => CommandMeta::session("undo", Some(*doc)),
            Command::Redo { doc } => CommandMeta::session("redo", Some(*doc)),
            Command::GetScene { doc, .. } => CommandMeta::query("get_scene", Some(*doc)),
            Command::ImportPart { doc, .. } => CommandMeta::session("import_part", Some(*doc)),
            Command::AddPart { doc, .. } => CommandMeta::modeling("add_part", *doc),
            Command::RefreshPart { doc, .. } => CommandMeta::session("refresh_part", Some(*doc)),
            Command::ReplacePart { doc, .. } => CommandMeta::modeling("replace_part", *doc),
            Command::AddInstance { doc, .. } => CommandMeta::modeling("add_instance", *doc),
            Command::SetInstanceAppearance { doc, .. } => {
                CommandMeta::modeling("set_instance_appearance", *doc)
            },
            Command::AddConnector { doc, .. } => CommandMeta::modeling("add_connector", *doc),
            Command::MoveInstance { doc, .. } => CommandMeta::modeling("move_instance", *doc),
            Command::Explode { doc, .. } => CommandMeta::modeling("explode", *doc),
            Command::Mate { doc, .. } => CommandMeta::modeling("mate", *doc),
            Command::AddMate { doc, .. } => CommandMeta::modeling("add_mate", *doc),
            Command::SolveMates { doc, .. } => CommandMeta::modeling("solve_mates", *doc),
            Command::GetMates { doc } => CommandMeta::query("get_mates", Some(*doc)),
            Command::GroundInstance { doc, .. } => {
                CommandMeta::modeling("ground_instance", *doc)
            },
            Command::BillOfMaterials { doc } => {
                CommandMeta::query("bill_of_materials", Some(*doc))
            },
            Command::CheckInterference { doc, .. } => {
                CommandMeta::query("check_interference", Some(*doc))
            },
            Command::ExportDrawing { doc, .. } => {
                CommandMeta::query("export_drawing", Some(*doc))
            },
            Command::Pick { doc, .. } => CommandMeta::query("pick", Some(*doc)),
            Command::ExportStl { doc, .. } => CommandMeta::query("export_stl", Some(*doc)),
            Command::Export3mf { doc, .. } => CommandMeta::query("export_3mf", Some(*doc)),
            Command::ExportDxf { doc, .. } => CommandMeta::query("export_dxf", Some(*doc)),
            Command::ExportSvg { doc, .. } => CommandMeta::query("export_svg", Some(*doc)),
            Command::ExportStep { doc, .. } => CommandMeta::query("export_step", Some(*doc)),
            Command::ExportGltf { doc, .. } => CommandMeta::query("export_gltf", Some(*doc)),
            Command::ExportGlb { doc, .. } => CommandMeta::query("export_glb", Some(*doc)),
            Command::ExportObj { doc, .. } => CommandMeta::query("export_obj", Some(*doc)),
            Command::ExportPly { doc, .. } => CommandMeta::query("export_ply", Some(*doc)),
            Command::SaveDocument { doc, .. } => CommandMeta::query("save_document", Some(*doc)),
            Command::OpenDocument { .. } => CommandMeta::session("open_document", None),
            Command::GetProgram { doc } => CommandMeta::query("get_program", Some(*doc)),
            Command::PatchProgram { doc, .. } => {
                CommandMeta::session("patch_program", Some(*doc))
            },
            Command::Suppress { doc, .. } => CommandMeta::session("suppress", Some(*doc)),
            Command::Batch { commands, .. } => {
                CommandMeta::session("batch", commands.iter().find_map(Command::doc))
            },
            Command::Faces { doc, .. } => CommandMeta::query("faces", Some(*doc)),
            Command::Edges { doc, .. } => CommandMeta::query("edges", Some(*doc)),
            Command::Validate { doc, .. } => CommandMeta::query("validate", Some(*doc)),
            Command::SuggestOrientation { doc, .. } => {
                CommandMeta::query("suggest_orientation", Some(*doc))
            },
            Command::Arrange { doc, .. } => CommandMeta::session("arrange", Some(*doc)),
            Command::Fit { doc, .. } => CommandMeta::query("fit", Some(*doc)),
            Command::Measure { doc, .. } => CommandMeta::query("measure", Some(*doc)),
            Command::MassProperties { doc, .. } => {
                CommandMeta::query("mass_properties", Some(*doc))
            },
            Command::Clearance { doc, .. } => CommandMeta::query("clearance", Some(*doc)),
            Command::ListMaterials => CommandMeta::query("list_materials", None),
            Command::DiffScene { doc, .. } => CommandMeta::query("diff_scene", Some(*doc)),
            Command::RenderOffscreen { doc, .. } => {
                CommandMeta::query("render_offscreen", Some(*doc))
            },
            Command::SetCalibration { doc, .. } => {
                CommandMeta::query("set_calibration", Some(*doc))
            },
            Command::CompareRender { doc, .. } => {
                CommandMeta::query("compare_render", Some(*doc))
            },
            Command::AddSketch { doc, .. } => CommandMeta::modeling("add_sketch", *doc),
            Command::AddSketchLine { doc, .. } => CommandMeta::modeling("add_sketch_line", *doc),
            Command::AddSketchCircle { doc, .. } => {
                CommandMeta::modeling("add_sketch_circle", *doc)
            },
            Command::AddSketchArc { doc, .. } => CommandMeta::modeling("add_sketch_arc", *doc),
            Command::AddSketchSpline { doc, .. } => {
                CommandMeta::modeling("add_sketch_spline", *doc)
            },
            Command::AddSketchEllipse { doc, .. } => {
                CommandMeta::modeling("add_sketch_ellipse", *doc)
            },
            Command::AddSketchPoint { doc, .. } => {
                CommandMeta::modeling("add_sketch_point", *doc)
            },
            Command::AddSketchText { doc, .. } => CommandMeta::modeling("add_sketch_text", *doc),
            Command::SketchFillet { doc, .. } => CommandMeta::modeling("sketch_fillet", *doc),
            Command::SketchChamfer { doc, .. } => CommandMeta::modeling("sketch_chamfer", *doc),
            Command::SketchPattern { doc, .. } => CommandMeta::modeling("sketch_pattern", *doc),
            Command::SketchBoolean { doc, .. } => CommandMeta::modeling("sketch_boolean", *doc),
            Command::Split { doc, .. } => CommandMeta::modeling("split", *doc),
            Command::OffsetSolid { doc, .. } => CommandMeta::modeling("offset_solid", *doc),
            Command::Thicken { doc, .. } => CommandMeta::modeling("thicken", *doc),
            Command::Draft { doc, .. } => CommandMeta::modeling("draft", *doc),
            Command::Rib { doc, .. } => CommandMeta::modeling("rib", *doc),
            Command::Emboss { doc, .. } => CommandMeta::modeling("emboss", *doc),
            Command::Constrain { doc, .. } => CommandMeta::modeling("constrain", *doc),
            Command::RemoveConstraint { doc, .. } => {
                CommandMeta::modeling("remove_constraint", *doc)
            },
            Command::MoveSketchPoint { doc, .. } => {
                CommandMeta::modeling("move_sketch_point", *doc)
            },
            Command::DeleteSketchElement { doc, .. } => {
                CommandMeta::modeling("delete_sketch_element", *doc)
            },
            Command::TrimSketch { doc, .. } => CommandMeta::modeling("trim_sketch", *doc),
            Command::ExtendSketch { doc, .. } => CommandMeta::modeling("extend_sketch", *doc),
            Command::OffsetSketch { doc, .. } => CommandMeta::modeling("offset_sketch", *doc),
            Command::Extrude { doc, .. } => CommandMeta::modeling("extrude", *doc),
            Command::Revolve { doc, .. } => CommandMeta::modeling("revolve", *doc),
            Command::LinearPattern { doc, .. } => {
                CommandMeta::modeling("linear_pattern", *doc)
            },
            Command::CircularPattern { doc, .. } => {
                CommandMeta::modeling("circular_pattern", *doc)
            },
            Command::Mirror { doc, .. } => CommandMeta::modeling("mirror", *doc),
            Command::Shell { doc, .. } => CommandMeta::modeling("shell", *doc),
            Command::Hole { doc, .. } => CommandMeta::modeling("hole", *doc),
            Command::Sweep { doc, .. } => CommandMeta::modeling("sweep", *doc),
            Command::Loft { doc, .. } => CommandMeta::modeling("loft", *doc),
            Command::Thread { doc, .. } => CommandMeta::modeling("thread", *doc),
        }
    }

    /// Wire method tag, without serializing the command payload.
    pub fn tag(&self) -> &'static str {
        self.meta().tag
    }

    /// Document the command addresses, if any. `batch` reports the first
    /// nested command that names one.
    pub fn doc(&self) -> Option<DocId> {
        self.meta().doc
    }

    /// True for commands recorded in the document program.
    pub fn is_modeling(&self) -> bool {
        self.meta().class == CommandClass::Modeling
    }

    /// True for commands that change the scene or program and therefore
    /// warrant a `scene_changed` notification.
    pub fn is_mutating(&self) -> bool {
        self.meta().class != CommandClass::Query
    }

    /// Rebind every embedded document id. Programs are per-document, so
    /// moving one to another document id rewrites them in one pass.
    pub fn set_doc(&mut self, doc: DocId) {
        match self {
            Command::CloseDocument { doc: d }
            | Command::ClearDocument { doc: d }
            | Command::SetUnits { doc: d, .. }
            | Command::GetUnits { doc: d }
            | Command::AddBox { doc: d, .. }
            | Command::AddSphere { doc: d, .. }
            | Command::AddCylinder { doc: d, .. }
            | Command::ImportMesh { doc: d, .. }
            | Command::AddMesh { doc: d, .. }
            | Command::ImportDxf { doc: d, .. }
            | Command::ImportSvg { doc: d, .. }
            | Command::AddSketchCurves { doc: d, .. }
            | Command::Section { doc: d, .. }
            | Command::Project { doc: d, .. }
            | Command::Primitives { doc: d, .. }
            | Command::RepairMesh { doc: d, .. }
            | Command::Fillet { doc: d, .. }
            | Command::Chamfer { doc: d, .. }
            | Command::Boolean { doc: d, .. }
            | Command::FuseMesh { doc: d, .. }
            | Command::Transform { doc: d, .. }
            | Command::SetColor { doc: d, .. }
            | Command::SetMaterial { doc: d, .. }
            | Command::Delete { doc: d, .. }
            | Command::SetParameter { doc: d, .. }
            | Command::RemoveParameter { doc: d, .. }
            | Command::GetParameters { doc: d }
            | Command::SetConfig { doc: d, .. }
            | Command::RemoveConfig { doc: d, .. }
            | Command::ApplyConfig { doc: d, .. }
            | Command::GetConfigs { doc: d }
            | Command::DiffConfigs { doc: d, .. }
            | Command::SetDatum { doc: d, .. }
            | Command::RemoveDatum { doc: d, .. }
            | Command::GetDatums { doc: d }
            | Command::Undo { doc: d }
            | Command::Redo { doc: d }
            | Command::GetScene { doc: d, .. }
            | Command::ImportPart { doc: d, .. }
            | Command::AddPart { doc: d, .. }
            | Command::RefreshPart { doc: d, .. }
            | Command::ReplacePart { doc: d, .. }
            | Command::AddInstance { doc: d, .. }
            | Command::SetInstanceAppearance { doc: d, .. }
            | Command::AddConnector { doc: d, .. }
            | Command::MoveInstance { doc: d, .. }
            | Command::Explode { doc: d, .. }
            | Command::Mate { doc: d, .. }
            | Command::AddMate { doc: d, .. }
            | Command::SolveMates { doc: d, .. }
            | Command::GetMates { doc: d }
            | Command::GroundInstance { doc: d, .. }
            | Command::BillOfMaterials { doc: d }
            | Command::CheckInterference { doc: d, .. }
            | Command::ExportDrawing { doc: d, .. }
            | Command::Pick { doc: d, .. }
            | Command::ExportStl { doc: d, .. }
            | Command::Export3mf { doc: d, .. }
            | Command::ExportDxf { doc: d, .. }
            | Command::ExportSvg { doc: d, .. }
            | Command::ExportStep { doc: d, .. }
            | Command::ExportGltf { doc: d, .. }
            | Command::ExportGlb { doc: d, .. }
            | Command::ExportObj { doc: d, .. }
            | Command::ExportPly { doc: d, .. }
            | Command::SaveDocument { doc: d, .. }
            | Command::GetProgram { doc: d }
            | Command::PatchProgram { doc: d, .. }
            | Command::Suppress { doc: d, .. }
            | Command::Faces { doc: d, .. }
            | Command::Edges { doc: d, .. }
            | Command::Validate { doc: d, .. }
            | Command::SuggestOrientation { doc: d, .. }
            | Command::Arrange { doc: d, .. }
            | Command::Fit { doc: d, .. }
            | Command::Measure { doc: d, .. }
            | Command::MassProperties { doc: d, .. }
            | Command::Clearance { doc: d, .. }
            | Command::DiffScene { doc: d, .. }
            | Command::RenderOffscreen { doc: d, .. }
            | Command::SetCalibration { doc: d, .. }
            | Command::CompareRender { doc: d, .. }
            | Command::AddSketch { doc: d, .. }
            | Command::AddSketchLine { doc: d, .. }
            | Command::AddSketchCircle { doc: d, .. }
            | Command::AddSketchArc { doc: d, .. }
            | Command::AddSketchSpline { doc: d, .. }
            | Command::AddSketchEllipse { doc: d, .. }
            | Command::AddSketchPoint { doc: d, .. }
            | Command::AddSketchText { doc: d, .. }
            | Command::SketchFillet { doc: d, .. }
            | Command::SketchChamfer { doc: d, .. }
            | Command::SketchPattern { doc: d, .. }
            | Command::SketchBoolean { doc: d, .. }
            | Command::Split { doc: d, .. }
            | Command::OffsetSolid { doc: d, .. }
            | Command::Thicken { doc: d, .. }
            | Command::Draft { doc: d, .. }
            | Command::Rib { doc: d, .. }
            | Command::Emboss { doc: d, .. }
            | Command::Constrain { doc: d, .. }
            | Command::RemoveConstraint { doc: d, .. }
            | Command::MoveSketchPoint { doc: d, .. }
            | Command::DeleteSketchElement { doc: d, .. }
            | Command::TrimSketch { doc: d, .. }
            | Command::ExtendSketch { doc: d, .. }
            | Command::OffsetSketch { doc: d, .. }
            | Command::Extrude { doc: d, .. }
            | Command::Revolve { doc: d, .. }
            | Command::LinearPattern { doc: d, .. }
            | Command::CircularPattern { doc: d, .. }
            | Command::Mirror { doc: d, .. }
            | Command::Shell { doc: d, .. }
            | Command::Hole { doc: d, .. }
            | Command::Sweep { doc: d, .. }
            | Command::Loft { doc: d, .. }
            | Command::Thread { doc: d, .. } => *d = doc,
            Command::Batch { commands, .. } => {
                for command in commands {
                    command.set_doc(doc);
                }
            },
            Command::Initialize
            | Command::McpManifest
            | Command::ListDocuments
            | Command::ListMaterials
            | Command::CreateDocument { .. }
            | Command::OpenDocument { .. } => {},
        }
    }
}

fn default_up() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}

fn default_true() -> bool {
    true
}

/// Which sharp edges a fillet/chamfer applies to, in **world space**.
///
/// Every condition that is set must hold (logical AND); with no conditions
/// every sharp edge is selected. Selection is geometric on purpose: entity
/// ids and edge indices are stable across replay, but a parameter change
/// moves edges, and "the edges parallel to Z" keeps meaning the same thing.
/// A `fingerprint` condition pins a logical edge group by identity instead
/// of coordinates; the ready-made selectors from `edges` use it so a curved
/// rim binds exactly that one logical edge.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct EdgeFilter {
    /// Keep edges parallel to this direction (either orientation).
    pub direction: Option<[f64; 3]>,
    /// Angular tolerance for `direction` and `normals`, in degrees
    /// (default 1).
    pub angle_tol_deg: Option<f64>,
    /// Keep edges whose midpoint is within `near_radius` of this point.
    pub near: Option<[f64; 3]>,
    /// Radius around `near` (mm). Required together with `near`.
    pub near_radius: Option<f64>,
    /// Keep edges that touch a face with one of these outward normals.
    /// One normal selects every edge of that face — `[[0,0,1]]` is "the
    /// whole top rim". Two select the edge between exactly those faces, in
    /// either order — `[[0,0,1],[1,0,0]]` is "where the top meets the +X
    /// side".
    pub normals: Option<Vec<[f64; 3]>>,
    /// Keep only convex (`true`) or concave (`false`) edges.
    pub convex: Option<bool>,
    /// Restrict selection to logical edge group(s) with this identity
    /// fingerprint from the matching `edges` listing. Ready-made edge
    /// selectors use it so a curve edge binds that one group instead of
    /// every nearby rim; it follows a resize or move, while a stale
    /// fingerprint matches nothing (re-author it from `edges`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fingerprint: Option<String>,
    /// Confirm a deliberately broad multi-group selection. A non-empty
    /// filter that matches more than the engine's safe limit of logical
    /// edge groups / sharp segments (for example a face-normal filter on a
    /// merged body matching 20+ groups) is rejected before geometry changes
    /// unless this is `true`. Normal narrow selectors never need it.
    #[serde(default, skip_serializing_if = "is_false")]
    pub allow_broad: bool,
    /// What this filter bound to when it was authored. The engine fills this
    /// in on the first live run and compares against it on later replays, so
    /// a selector that starts choosing different geometry is reported as
    /// drift instead of silently re-filleting another edge. Omit it to bind
    /// on first use.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expect: Option<RefExpect>,
}

/// A world-space ray. `direction` is normalized by the engine, so the
/// reported hit distance is in millimeters. A ray that misses is a valid
/// result (`hit: null`), not an error.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Ray {
    pub origin: Vec3,
    /// Non-zero; need not be unit length.
    pub direction: Vec3,
}

/// The result of a [`Command::Pick`]: the nearest solid hit, or `None`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PickHit {
    pub entity: EntityId,
    pub name: String,
    /// Distance along the ray in mm.
    pub distance: f64,
    /// The world-space hit point on the solid surface.
    pub point: Vec3,
    /// Outward normal of the hit face (the whole planar patch, not just
    /// the hit triangle).
    pub normal: Vec3,
    /// Immediately usable as `add_sketch{plane: face}`.
    pub face: FaceSelector,
    /// Present when the hit landed within the snap tolerance of a sharp
    /// edge; immediately usable as `fillet`/`chamfer`'s `edges` filter.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edge: Option<EdgeSelector>,
}

/// A planar face reference, shaped exactly like
/// [`SketchPlane::Face`] so it can be passed straight back to the engine.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FaceSelector {
    pub entity: EntityId,
    /// Outward face normal in world space.
    pub normal: Vec3,
    /// A world-space point on the face; selects between parallel faces
    /// and becomes the sketch origin (projected onto the face plane).
    pub near: Vec3,
}

/// A sharp-edge reference, shaped exactly like [`EdgeFilter`] so it can be
/// passed straight to `fillet`/`chamfer` as `edges`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EdgeSelector {
    /// Edge direction in world space.
    pub direction: Vec3,
    /// Midpoint of the picked edge segment.
    pub near: Vec3,
    /// A quarter of the edge length plus the snap tolerance. `near` is
    /// exact, so this radius also tracks the edge through modest parameter
    /// changes without swallowing the parallel edge on the other side of a
    /// thin wall.
    pub near_radius: f64,
}

/// What a selector bound to when it resolved successfully (M20).
///
/// The engine writes this into the program step on the first live run. It is
/// reporting metadata: it never changes which geometry a selector matches.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RefExpect {
    /// Identity fingerprint of the resolved group (or set of groups). Stable
    /// while the selector keeps binding to the same feature, even when a
    /// parameter moves or resizes it.
    pub fingerprint: String,
    /// Exact-geometry fingerprint of the same binding. It changes whenever
    /// the feature moves, so a reference can be reported as "same feature,
    /// different geometry" instead of drift.
    pub geometry: String,
    /// Number of logical groups that matched.
    pub matched: usize,
    /// Readable description of the binding, captured at authoring time.
    pub descriptor: String,
}

/// Why a bound selector no longer matches its stored [`RefExpect`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReferenceDrift {
    /// Fingerprint recorded when the selector was authored.
    pub expected: String,
    /// Fingerprint of the geometry it resolves to now.
    pub actual: String,
    pub expected_descriptor: String,
    pub actual_descriptor: String,
}

/// How one selector resolved against live geometry (M20).
///
/// Every modeling command that takes a geometric selector returns one of
/// these, and `validate`/`diff_scene` classify the stored binding to report
/// movement and drift after a rebuild.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReferenceReport {
    /// Number of logical groups (faces or edges) the selector matched.
    pub matched: usize,
    /// 1-based group ids in the corresponding `faces`/`edges` listing,
    /// ascending. For a face selector, `chosen` is the one that was used.
    pub groups: Vec<u32>,
    /// More than one logical group matched. Intentional broad selectors
    /// (for example "every vertical edge" or no edge filter at all) are
    /// common; the report makes the breadth visible rather than failing.
    pub ambiguous: bool,
    /// The group actually used, when the operation consumes exactly one
    /// (face planes). `None` for selectors that act on every match.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chosen: Option<u32>,
    /// Underlying sharp segments (edges) or triangles (faces) touched.
    pub elements: usize,
    /// Identity fingerprint of the binding (the chosen face or the matched
    /// set of edges). `None` when nothing matched.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fingerprint: Option<String>,
    /// Exact-geometry fingerprint of the same binding.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geometry: Option<String>,
    /// Readable descriptions of the matched groups (capped for large sets).
    #[serde(default)]
    pub descriptors: Vec<String>,
    /// Set when the selector carried a prior [`RefExpect`] and now binds to a
    /// different logical feature.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drift: Option<ReferenceDrift>,
    /// The same feature, with different exact geometry (a knob resized or
    /// moved it). This is expected for parametric edits and is not drift.
    #[serde(default)]
    pub moved: bool,
    /// Number of logical groups the filter's stored expectation bound to,
    /// when it carried one. Compare with `matched` in the immediate command
    /// result to catch a selector that grew to address more geometry.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_matched: Option<usize>,
}

impl ReferenceReport {
    /// A report for something that is not a geometric selector (a connector
    /// or a datum-derived plane): one logical match, no ambiguity.
    pub fn fixed(fingerprint: impl Into<String>, descriptor: impl Into<String>) -> Self {
        let descriptor = descriptor.into();
        Self {
            matched: 1,
            groups: Vec::new(),
            ambiguous: false,
            chosen: None,
            elements: 1,
            fingerprint: Some(fingerprint.into()),
            geometry: None,
            descriptors: vec![descriptor],
            drift: None,
            moved: false,
            expected_matched: None,
        }
    }
}

/// One enumerated planar face of a solid (see [`Command::Faces`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FaceGroupInfo {
    /// 1-based, deterministic within one `faces` call.
    pub id: u32,
    /// `planar` today; reserved for curved surfaces.
    pub kind: String,
    /// Area-weighted outward normal in world space.
    pub normal: Vec3,
    /// Area-weighted centroid (a point on the face plane).
    pub center: Vec3,
    /// World-space area in mm².
    pub area: f64,
    pub bbox: Bbox,
    pub tris: usize,
    /// Adjacent logical edge ids, ascending.
    pub edges: Vec<u32>,
    /// Human-readable description (`planar face #2: normal +Z, area ...`).
    pub descriptor: String,
    /// Identity fingerprint (stable while this face stays the same feature).
    pub fingerprint: String,
    /// Exact-geometry fingerprint.
    pub geometry: String,
    /// Ready to pass as `add_sketch{plane: ...}`. Stays canonical mm even
    /// when the report's numeric fields use a display unit.
    pub selector: FaceSelector,
}

/// One enumerated logical edge of a solid (see [`Command::Edges`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EdgeGroupInfo {
    /// 1-based, deterministic within one `edges` call.
    pub id: u32,
    /// `line` (straight run) or `curve` (a tessellated rim or freeform run).
    pub kind: String,
    /// Endpoints for a `line`; omitted for a closed or curved run.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub a: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub b: Option<Vec3>,
    /// Length-weighted midpoint (on a circular rim this is the circle
    /// center, not a rim point).
    pub midpoint: Vec3,
    /// Unit direction for a `line`; omitted for a curved run.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub direction: Option<Vec3>,
    /// Total length in mm.
    pub length: f64,
    /// Convex (`true`) or concave (`false`); omitted when a tessellated run
    /// mixes both.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub convex: Option<bool>,
    /// Interior dihedral angle in degrees, when the run is uniform.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dihedral_deg: Option<f64>,
    /// Sharp segments that make up this logical edge.
    pub segments: usize,
    /// Adjacent planar face ids, ascending.
    pub faces: Vec<u32>,
    pub descriptor: String,
    pub fingerprint: String,
    pub geometry: String,
    /// Ready to pass to `fillet`/`chamfer` as `edges` (a fingerprint
    /// selector binding this logical edge). Stays canonical mm even when the
    /// report's numeric fields use a display unit.
    pub selector: EdgeFilter,
}

/// One cylindrical surface found by [`Command::Primitives`] (M22).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CylinderInfo {
    /// 1-based, deterministic within one `primitives` call.
    pub id: u32,
    /// Unit cylinder axis in world space, canonicalized so its largest
    /// component is positive.
    pub axis: Vec3,
    /// A point on the axis (the mid-height point).
    pub center: Vec3,
    pub radius: f64,
    /// Axial extent of the surface.
    pub height: f64,
    /// `true` for a concave/inner surface (a hole), `false` for a boss or
    /// shaft.
    pub inner: bool,
    /// Surface area in mm².
    pub area: f64,
    pub bbox: Bbox,
    pub tris: usize,
    pub descriptor: String,
    /// Identity fingerprint (axis, inner/outer, rank) that survives a
    /// parameter change which resizes the cylinder.
    pub fingerprint: String,
}

/// One hole candidate derived from an inner cylindrical surface (M22).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HoleCandidate {
    /// 1-based, deterministic within one `primitives` call.
    pub id: u32,
    /// The [`CylinderInfo::id`] this hole came from.
    pub cylinder: u32,
    /// Mid-height point on the axis.
    pub center: Vec3,
    /// Canonical unit axis (same as the cylinder's).
    pub axis: Vec3,
    pub radius: f64,
    pub depth: f64,
    /// `true` when the cylinder spans essentially the whole solid along its
    /// axis (a through-hole rather than a blind pocket).
    pub through: bool,
    pub descriptor: String,
}

/// The result of [`Command::RepairMesh`]: what the repair changed.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RepairReport {
    pub vertices_before: usize,
    pub vertices_after: usize,
    pub triangles_before: usize,
    pub triangles_after: usize,
    /// Closed boundary loops that were filled.
    pub holes_filled: usize,
    /// Triangles added by those fills.
    pub triangles_added: usize,
    /// Triangles dropped as degenerate, duplicate or non-manifold junk.
    pub triangles_removed: usize,
    /// Triangles whose winding was flipped to make the shell consistent.
    pub flipped: usize,
    /// Boundary edges remaining after the repair (0 means watertight).
    pub open_edges: usize,
    /// Edges still used by more than two triangles.
    pub non_manifold_edges: usize,
    /// The repaired mesh is closed and manifold.
    pub watertight: bool,
}

/// One stored selector checked by [`Command::Validate`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReferenceCheck {
    /// 0-based program step that carries the selector.
    pub step: usize,
    /// `fillet`, `chamfer`, `add_sketch`, `hole`, `mirror` or `mate`.
    pub method: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entity: Option<EntityId>,
    /// `ok`, `moved`, `ambiguous`, `missing`, `drift` or `unbound`.
    pub status: String,
    pub matched: usize,
    pub ambiguous: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fingerprint: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_descriptor: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub actual_descriptor: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub message: Option<String>,
}

/// One selector whose binding changed between two revisions (see
/// [`Command::DiffScene`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReferenceChange {
    pub step: usize,
    pub method: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entity: Option<EntityId>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from_fingerprint: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub to_fingerprint: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from_descriptor: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub to_descriptor: Option<String>,
    pub matched_from: usize,
    pub matched_to: usize,
}

/// Validation of one printable solid (see [`Command::Validate`]).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SolidValidation {
    pub entity: EntityId,
    pub name: String,
    /// `box`, `sphere`, `cylinder`, `boolean`, `extrude`, `revolve`, `sweep`,
    /// `loft`, `thread`, `pattern` or `mirror`.
    pub kind: String,
    /// Watertight, manifold, no self-intersections, positive volume and (when
    /// a threshold was requested) not thinner than it.
    pub ok: bool,
    pub watertight: bool,
    /// Edges used by exactly one triangle — a hole in the surface.
    pub open_edges: usize,
    /// Edges used by more than two triangles.
    pub non_manifold_edges: usize,
    /// Zero-area triangles (tolerated on tangent seams, reported for trust).
    pub degenerate_tris: usize,
    /// Pairs of non-adjacent triangles that intersect. A cheap check with a
    /// deterministic spatial sweep; 0 means none found.
    pub self_intersections: usize,
    /// Up to a few representative locations (midpoints between the offending
    /// triangle centroids), for diagnosis.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub self_intersection_points: Vec<Vec3>,
    /// Signed volume in world space (mm³); positive means outward winding.
    pub volume: f64,
    pub tris: usize,
    pub bbox: Bbox,
    /// Approximate thinnest wall in mm, from inward ray casts at sampled
    /// triangles. `None` when the mesh is not closed or no opposite surface
    /// was found.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_wall: Option<f64>,
    /// Where the thinnest wall was measured (a surface point), if any.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_wall_at: Option<Vec3>,
    /// Whether `min_wall` fell below the requested `min_wall_mm` threshold.
    pub thin: bool,
    /// Mesh trust plus the print-specific blockers: `ok` and no feature
    /// below `min_feature_mm`, no closed trapped cavity and not below the
    /// build plate.
    pub printable: bool,
    /// Printability preflight (overhangs, bridges, bed contact, shells,
    /// cavities, cups).
    pub print: PrintReport,
    /// Content signature (name, placement, color and geometry).
    pub signature: String,
}

/// Validation of one sketch: solver status plus whether it can be extruded.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SketchValidation {
    pub entity: EntityId,
    pub name: String,
    /// Solved, and closed when it has any elements. An empty sketch is a
    /// valid scratch drawing, not a failure.
    pub ok: bool,
    pub solved: bool,
    /// Worst remaining constraint violation.
    pub residual: f64,
    /// Approximate degrees of freedom left.
    pub dof: i64,
    pub elements: usize,
    pub constraints: usize,
    /// The constraint set is redundant (over-constrained): removing a named
    /// constraint in `diagnostics` restores independence.
    #[serde(default)]
    pub over_constrained: bool,
    /// Unsatisfied or redundant constraints, named by id and reason.
    #[serde(default)]
    pub diagnostics: Vec<String>,
    /// Whether the elements form a closed profile that extrude/revolve can
    /// consume. Empty sketches are not closed.
    pub closed_profile: bool,
    pub loops: usize,
    /// Why the profile is not closed, when it has elements but cannot be
    /// extruded.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile_error: Option<String>,
    pub signature: String,
}

/// Document-level totals for [`Command::Validate`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ValidationTotals {
    pub solids: usize,
    pub sketches: usize,
    pub tris: usize,
    /// Sum of the solids' signed world volumes (mm³).
    pub volume: f64,
    pub open_edges: usize,
    pub non_manifold_edges: usize,
    pub self_intersections: usize,
    pub degenerate_tris: usize,
    /// Thinnest wall found across every solid.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_wall: Option<f64>,
    /// Union of every solid's world bbox.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bbox: Option<Bbox>,
}

/// Printability preflight for one solid (see [`Command::Validate`]).
///
/// The numbers are deterministic approximations: triangles are welded by
/// exact bits, faces are judged by their geometric normal, and the cup check
/// casts vertical rays from sampled upward faces. Sizes are millimeters and
/// areas mm². `printable` covers hard print blockers (a malformed mesh is
/// handled by the enclosing `SolidValidation`, a feature below the requested
/// minimum, a below-bed placement or a closed trapped cavity); overhangs,
/// bridges, floating islands and cups are reported as advisories.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PrintReport {
    pub overhang_angle_deg: f64,
    pub bridge_angle_deg: f64,
    pub layer_height_mm: f64,
    /// Total surface area of the mesh.
    pub surface_area: f64,
    /// Downward-facing area whose slope is within `overhang_angle_deg` of
    /// horizontal, excluding first-layer contact.
    pub overhang_area: f64,
    /// `overhang_area / surface_area` in 0..1.
    pub overhang_fraction: f64,
    pub overhang_region_count: usize,
    /// Up to eight largest connected overhang patches.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub overhang_regions: Vec<OverhangRegion>,
    /// Downward near-horizontal area above the first layer.
    pub bridge_area: f64,
    /// Longest short-axis span of a bridge candidate.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_bridge_span: Option<f64>,
    /// Up to eight largest bridge candidates, longest span first.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub bridges: Vec<BridgeSpan>,
    pub first_layer: FirstLayerReport,
    /// Thinnest feature estimate (the same inward-ray measurement as the
    /// thinnest wall).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_feature: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_feature_at: Option<Vec3>,
    /// The feature estimate fell below the requested `min_feature_mm`.
    pub small_feature: bool,
    /// Connected triangle shells, sorted by descending absolute volume.
    pub shells: Vec<ShellReport>,
    /// Extra material shells beyond the outer one.
    pub island_count: usize,
    /// Islands whose lowest point is above the first layer.
    pub floating_island_count: usize,
    /// Inward-wound inner shells: enclosed volumes.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cavities: Vec<CavityReport>,
    /// Closed cavity volume that needs a drainage hole (mm³).
    pub trapped_volume: f64,
    /// Upward faces covered directly above them: resin traps and cups.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cups: Vec<CupReport>,
    /// Approximate cupped volume (mm³).
    pub cupped_volume: f64,
    /// No print-specific blocker was found. The enclosing validation's `ok`
    /// still covers mesh integrity.
    pub printable: bool,
}

/// One connected overhang patch.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OverhangRegion {
    pub area: f64,
    pub tris: usize,
    /// Area-weighted centroid.
    pub at: Vec3,
    pub bbox: Bbox,
}

/// One bridge candidate: a downward near-horizontal patch above the bed.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BridgeSpan {
    pub area: f64,
    /// Short horizontal extent (the unsupported span).
    pub span: f64,
    /// Long horizontal extent.
    pub length: f64,
    pub at: Vec3,
    pub bbox: Bbox,
}

/// First-layer contact with the build plate (z=0).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FirstLayerReport {
    /// Lowest world Z of the solid.
    pub z_min: f64,
    pub layer_height_mm: f64,
    /// The lowest point is within one layer of the bed.
    pub on_bed: bool,
    /// The solid is above the bed by more than one layer.
    pub floating: bool,
    /// The solid extends below the bed.
    pub below_bed: bool,
    /// Projected bed-contact area, zero when the solid is not on the bed.
    pub contact_area: f64,
    /// Projected area of the downward faces at the lowest level, even when
    /// the solid floats.
    pub bottom_area: f64,
    /// XY area of the bottom face's bounding box.
    pub footprint_area: f64,
    pub bbox: Bbox,
}

/// One connected triangle shell.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ShellReport {
    /// Deterministic 0-based shell index.
    pub index: usize,
    /// Signed volume (mm³); outer shells are positive, cavity shells negative.
    pub volume: f64,
    pub tris: usize,
    pub bbox: Bbox,
    pub open_edges: usize,
    pub non_manifold_edges: usize,
    /// The largest positive shell: the part's outside.
    pub outer: bool,
    /// An inward-wound inner shell.
    pub cavity: bool,
    /// An extra shell whose lowest point is above the first layer.
    pub floating: bool,
}

/// One enclosed inner shell (see [`Command::Validate`]).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CavityReport {
    /// The [`ShellReport::index`] this cavity describes.
    pub shell: usize,
    /// Enclosed volume (mm³, positive).
    pub volume: f64,
    pub bbox: Bbox,
    /// The shell has boundary edges, so the cavity connects to the outside
    /// through a hole.
    pub drained: bool,
    /// Suggested drainage-hole diameter for a closed cavity (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drain_hole_mm: Option<f64>,
}

/// One cup: an upward face covered by material above it.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CupReport {
    pub area: f64,
    /// Deepest vertical gap between the cup floor and its ceiling.
    pub depth: f64,
    /// `area * depth`, a rough trapped-volume estimate.
    pub volume: f64,
    pub at: Vec3,
    pub bbox: Bbox,
}

/// Ranking priority for [`Command::SuggestOrientation`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OrientationPriority {
    /// Support risk + bed stability + print speed.
    #[default]
    Balanced,
    /// Weight overhang area and bridge span most heavily.
    Printability,
    /// Weight bed contact and footprint most heavily.
    Stability,
    /// Prefer short parts and small footprints.
    Speed,
}

impl OrientationPriority {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Balanced => "balanced",
            Self::Printability => "printability",
            Self::Stability => "stability",
            Self::Speed => "speed",
        }
    }
}

/// One scored build orientation (see [`Command::SuggestOrientation`]).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OrientationCandidate {
    /// 1-based rank, best first.
    pub rank: usize,
    /// `"machine -Z"`, `"machine +X"` or `"face #3"`, naming the candidate's
    /// down direction in the entity's CURRENT pose before applying
    /// `rotation_deg`. After the suggested rotation that direction points to
    /// machine -Z at the bed.
    pub label: String,
    /// Unit vector of the candidate's down direction in the entity's current
    /// pose, before applying `rotation_deg` (e.g. `[0,-1,0]` for `"machine
    /// -Y"`). This is the direction that ends up pointing at machine -Z.
    pub down_direction: Vec3,
    /// Absolute extrinsic XYZ rotation to apply to the entity. These REPLACE
    /// the current rotation; they do not compose with it.
    pub rotation_deg: Vec3,
    /// Absolute translation that centers the oriented solid on the bed with
    /// its lowest point at z=0. This REPLACES the current translation; it is
    /// not a delta.
    pub translation: Vec3,
    /// Lower is better: the weighted composite for the requested priority,
    /// including a large penalty when the part does not fit the bed.
    pub score: f64,
    /// Lower is better: overhang percentage + bridge-span risk (mm).
    pub printability_score: f64,
    /// Lower is better: weak bed contact and tall/tippy poses cost more.
    pub stability_score: f64,
    /// Lower is better: oriented height plus footprint/1000.
    pub speed_score: f64,
    /// The down face has real contact area.
    pub stable: bool,
    /// Oriented Z extent (mm).
    pub height: f64,
    /// Oriented XY bounding-box footprint (mm²).
    pub footprint: f64,
    /// Oriented XY footprint dimensions `[width_x, depth_y]` (mm).
    pub footprint_mm: [f64; 2],
    /// Oriented XY width along X (mm); equals `footprint_mm[0]`.
    pub width: f64,
    /// Oriented XY depth along Y (mm); equals `footprint_mm[1]`.
    pub depth: f64,
    /// Resulting world-space bounding box after applying `rotation_deg` and
    /// `translation` (lowest point on the bed, centered on the bed in XY).
    pub resulting_bbox: Bbox,
    /// Resulting world-space lowest Z after applying the suggested pose
    /// (0 = bed).
    pub z_min: f64,
    /// Resulting world-space highest Z after applying the suggested pose.
    pub z_max: f64,
    /// The resulting footprint is centered on the requested bed in X and Y.
    pub centered_on_bed: bool,
    pub contact_area: f64,
    /// Downward overhang area (support-contact proxy, mm²).
    pub overhang_area: f64,
    pub overhang_fraction: f64,
    /// Area of near-horizontal bridge/overhang patches (mm²).
    pub bridge_area: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_bridge_span: Option<f64>,
    pub fits_bed: bool,
}

/// Orientation report for one solid.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OrientationReport {
    pub entity: EntityId,
    pub name: String,
    /// Ranking priority used for `score` and the candidate order.
    #[serde(default)]
    pub priority: OrientationPriority,
    /// Explicit reminder that each candidate's `rotation_deg`/`translation`
    /// replaces this entity's current transform (apply with `transform`
    /// without `compose`); candidates are absolute poses, not deltas.
    pub apply_hint: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub best: Option<OrientationCandidate>,
    pub candidates: Vec<OrientationCandidate>,
}

/// One solid's bed-layout result (see [`Command::Arrange`]).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Arrangement {
    pub entity: EntityId,
    pub name: String,
    pub from: Bbox,
    pub to: Bbox,
    /// World translation applied to the entity.
    pub translation: Vec3,
}

/// How tightly a shaft and hole fit (see [`Command::Fit`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FitClass {
    /// Loose, drop-together fit.
    Free,
    /// Moves by hand with a little play.
    Sliding,
    /// Locates firmly, assembled by hand.
    Snug,
    /// Interference fit; needs force or thermal expansion.
    Press,
}

impl FitClass {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Free => "free",
            Self::Sliding => "sliding",
            Self::Snug => "snug",
            Self::Press => "press",
        }
    }

    /// Recommended radial clearance in mm.
    pub fn radial_clearance_mm(&self) -> f64 {
        match self {
            Self::Free => 0.40,
            Self::Sliding => 0.20,
            Self::Snug => 0.10,
            Self::Press => -0.05,
        }
    }

    pub fn description(&self) -> &'static str {
        match self {
            Self::Free => "loose, drops together",
            Self::Sliding => "moves by hand without wobble",
            Self::Snug => "locates firmly, hand assembly",
            Self::Press => "interference fit, needs force or heat",
        }
    }

    pub fn all() -> [Self; 4] {
        [Self::Free, Self::Sliding, Self::Snug, Self::Press]
    }
}

/// One row of the fit-class table in a [`FitReport`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FitClassInfo {
    pub class: FitClass,
    pub radial_clearance_mm: f64,
    pub diametral_clearance_mm: f64,
    pub description: String,
}

/// Result of [`Command::Fit`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FitReport {
    #[serde(default)]
    pub units: LengthUnit,
    pub class: FitClass,
    pub radial_clearance_mm: f64,
    pub diametral_clearance_mm: f64,
    pub printer_tolerance_mm: f64,
    /// Material allowance for hole shrink, per side (mm).
    pub hole_shrink_mm: f64,
    /// Recommended elephant-foot removal at the bottom edge (mm).
    pub elephant_foot_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub modeled_hole_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub modeled_shaft_mm: Option<f64>,
    pub classes: Vec<FitClassInfo>,
    pub notes: Vec<String>,
}

/// One operand of [`Command::Measure`] (M24).
///
/// Wire forms are internally tagged on `kind`:
///
/// ```json
/// {"kind": "point", "point": [0, 0, 0]}
/// {"kind": "face", "entity": 1, "normal": [0, 0, 1], "near": [0, 0, 10]}
/// {"kind": "solid", "entity": 1}
/// ```
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum MeasureTarget {
    /// A world-space point.
    Point { point: Vec3 },
    /// A planar face of a solid. Without `normal`, the largest face is used;
    /// `near` chooses between parallel faces, exactly like a sketch plane.
    Face {
        entity: EntityId,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        normal: Option<Vec3>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        near: Option<Vec3>,
        /// Angular tolerance for `normal` in degrees (default 1).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        angle_tol_deg: Option<f64>,
    },
    /// A whole solid, measured by its surface.
    Solid { entity: EntityId },
}

/// What a [`MeasureTarget`] resolved to, for the report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeasureTargetInfo {
    /// `point`, `face` or `solid`.
    pub kind: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entity: Option<EntityId>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    /// Representative world-space point: the point itself, the face center,
    /// or the solid's volume centroid.
    pub point: Vec3,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub normal: Option<Vec3>,
    /// Planar face area (mm²).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub area: Option<f64>,
    /// Solid volume (mm³).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub volume: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bbox: Option<Bbox>,
}

/// The closest points between two measured targets (M24).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClosestApproach {
    /// Point on target `a`.
    pub a: Vec3,
    /// Point on target `b`.
    pub b: Vec3,
    pub distance: f64,
    /// Unit direction from `a` to `b`; omitted at zero distance.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub direction: Option<Vec3>,
}

/// A plane cross-section of a solid (M24).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SectionReport {
    /// Resolved plane frame: origin, outward normal and in-plane X.
    pub origin: Vec3,
    pub normal: Vec3,
    pub x_axis: Vec3,
    /// Section area (mm²), holes excluded by the signed cut orientation.
    pub area: f64,
    /// Total cut boundary length (mm), holes included.
    pub perimeter: f64,
    /// Closed loops in the cut.
    pub loops: usize,
    /// Oriented cut segments before loop chaining.
    pub segments: usize,
    /// Area centroid in world space. Omitted for a zero-area cut.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub centroid: Option<Vec3>,
    /// Bounds of the cut geometry in world space.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bbox: Option<Bbox>,
    /// Triangles lying exactly in the plane. A plane coincident with a face
    /// is not a cut and contributes no area.
    pub coplanar_tris: usize,
}

/// Result of [`Command::Measure`] (M24). The report answers everything the
/// target pair makes meaningful, so a caller does not need a separate
/// "distance" or "angle" mode.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeasureReport {
    pub doc: DocId,
    /// Unit every length/area/volume field in this report is expressed in.
    #[serde(default)]
    pub units: LengthUnit,
    pub a: MeasureTargetInfo,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub b: Option<MeasureTargetInfo>,
    /// Minimum distance (mm): exact for points, closest approach for faces
    /// and solids.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub distance: Option<f64>,
    /// `b.point - a.point` between the representative points.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delta: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub closest: Option<ClosestApproach>,
    /// Distance between the two face planes when both targets are faces with
    /// parallel normals.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plane_distance: Option<f64>,
    /// Acute angle between two face planes (0–90°).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angle_deg: Option<f64>,
    /// Angle between the two face normals (0–180°).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub normal_angle_deg: Option<f64>,
    /// Unit direction from `a` to `b` for point targets and closest
    /// approaches.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub direction: Option<Vec3>,
    /// For two points: the segment direction's angle from world +X, +Y and +Z
    /// in degrees.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angles_to_axes: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section: Option<SectionReport>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

/// Mass properties of one solid (M24). Volume, area, centroid and bbox are
/// geometry only; mass and inertia are present when a density is known.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SolidMassProperties {
    pub entity: EntityId,
    pub name: String,
    pub kind: String,
    /// Positive volume in mm³.
    pub volume: f64,
    /// World-space surface area in mm².
    pub surface_area: f64,
    /// Volume centroid in world space.
    pub centroid: Vec3,
    pub bbox: Bbox,
    pub tris: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub density_g_cm3: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_g: Option<f64>,
    /// Inertia tensor about the centroid in world axes, in g·mm². Present
    /// when the density is known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inertia: Option<[[f64; 3]; 3]>,
}

/// Assembly roll-up of [`SolidMassProperties`] (M24). `centroid` is
/// volume-weighted; `center_of_mass` and `inertia` need a density for every
/// selected solid.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyMassProperties {
    pub solids: usize,
    pub volume: f64,
    pub surface_area: f64,
    pub bbox: Bbox,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub centroid: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub center_of_mass: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_g: Option<f64>,
    /// Inertia tensor about `center_of_mass` in world axes, in g·mm².
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inertia: Option<[[f64; 3]; 3]>,
    /// Distinct materials among the selected solids, sorted.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub materials: Vec<String>,
    /// Solids with no density material (mass and inertia are then omitted).
    pub unassigned: usize,
}

/// Result of [`Command::MassProperties`] (M24).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MassPropertiesReport {
    pub doc: DocId,
    /// Unit every length/area/volume/inertia field is expressed in.
    #[serde(default)]
    pub units: LengthUnit,
    pub solids: Vec<SolidMassProperties>,
    pub assembly: AssemblyMassProperties,
    /// The material override used for this report, when one was given.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    /// The density override used for this report, when one was given.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub density_g_cm3: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

/// One fit class compared against a measured clearance (M24).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClearanceClassInfo {
    pub class: FitClass,
    /// Radial clearance to model, including printer tolerance and material
    /// hole shrink (mm).
    pub required_radial_mm: f64,
    /// Measured minimum surface distance (mm).
    pub measured_radial_mm: f64,
    /// `measured - required`; positive means looser than the class.
    pub delta_mm: f64,
    pub fits: bool,
    pub description: String,
}

/// Result of [`Command::Clearance`] (M24).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClearanceReport {
    pub doc: DocId,
    /// Unit every length/area/volume field is expressed in.
    #[serde(default)]
    pub units: LengthUnit,
    pub a: EntityId,
    pub a_name: String,
    pub b: EntityId,
    pub b_name: String,
    /// Minimum surface-to-surface distance (mm); 0 when they touch or
    /// intersect.
    pub distance: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub closest: Option<ClosestApproach>,
    /// Distance is at or below the requested contact tolerance.
    pub contact: bool,
    /// The solids overlap volumetrically.
    pub interference: bool,
    /// Boolean-kernel intersection volume (mm³); 0 when separate or when the
    /// operands cannot be intersected reliably.
    pub overlap_volume: f64,
    /// The requested class, repeated from `classes`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fit: Option<ClearanceClassInfo>,
    /// Class with the smallest absolute delta.
    pub nearest_class: FitClass,
    pub classes: Vec<ClearanceClassInfo>,
    pub material: Option<String>,
    pub printer_tolerance_mm: f64,
    pub hole_shrink_mm: f64,
    pub elephant_foot_mm: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

/// A print material preset or a `set_material` value.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaterialSpec {
    /// Preset key (`pla`, `petg`, ...) or the custom name given.
    pub name: String,
    /// Density in g/cm³.
    pub density_g_cm3: f64,
    /// Price in USD per kilogram.
    pub cost_per_kg: f64,
}

/// Compact entity description used by [`Command::DiffScene`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EntitySummary {
    pub entity: EntityId,
    pub name: String,
    /// `box`, `sphere`, `cylinder`, `boolean`, `sketch`, `extrude`, `revolve`,
    /// `sweep`, `loft`, `thread`, `pattern` or `mirror`.
    pub kind: String,
    pub signature: String,
    /// Signed world volume (mm³); `None` for sketches.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub volume: Option<f64>,
    /// Triangle count; `None` for sketches (their mesh is display ribbons).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tris: Option<usize>,
    pub world_bbox: Bbox,
}

/// The full revision comparison behind `diff_scene` and the dry run of
/// `patch_program`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SceneDiffReport {
    pub doc: DocId,
    /// Unit every length/volume field is expressed in.
    #[serde(default)]
    pub units: LengthUnit,
    /// The baseline document id, when compared with `against`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub against: Option<DocId>,
    /// Baseline name (document name or `.wcad` path).
    pub against_name: String,
    /// True when anything differs (entities, parameters or program).
    pub changed: bool,
    /// Content fingerprint of the current scene.
    pub scene_signature: String,
    /// Content fingerprint of the baseline scene.
    pub against_signature: String,
    pub added: Vec<EntitySummary>,
    pub removed: Vec<EntitySummary>,
    pub modified: Vec<EntityChange>,
    /// Entities present in both revisions with identical signatures.
    pub unchanged: usize,
    pub parameters: Vec<ParameterChange>,
    pub program_changed: bool,
    pub commands_from: usize,
    pub commands_to: usize,
    /// Selectors whose binding changed between the revisions, even when the
    /// volume barely moved.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub references: Vec<ReferenceChange>,
}

/// One entity id that moved because a program edit changed id allocation.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct IdChange {
    pub from: EntityId,
    pub to: EntityId,
    /// The entity's name after the change, for readable reports.
    pub name: String,
}

/// One entity that exists in both revisions but differs.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EntityChange {
    pub entity: EntityId,
    /// The changed fields, in a stable order: `name`, `color`, `kind`,
    /// `translation`, `rotation_deg`, `scale`, `mesh`, `sketch`.
    pub changed: Vec<String>,
    pub from: EntitySummary,
    pub to: EntitySummary,
}

/// One parameter whose resolved value differs between revisions.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParameterChange {
    pub name: String,
    /// `None` when the parameter did not exist in the baseline (`to` is set),
    /// or was removed from the current revision (`from` is set).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub to: Option<f64>,
}

/// A triangle-mesh interchange format accepted by [`Command::ImportMesh`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MeshFormat {
    #[serde(rename = "stl")]
    Stl,
    #[serde(rename = "obj")]
    Obj,
    #[serde(rename = "3mf")]
    ThreeMf,
}

impl MeshFormat {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Stl => "stl",
            Self::Obj => "obj",
            Self::ThreeMf => "3mf",
        }
    }

    /// Recognize a filename extension (without the dot, case-insensitive).
    pub fn from_extension(ext: &str) -> Option<Self> {
        match ext.to_ascii_lowercase().as_str() {
            "stl" => Some(Self::Stl),
            "obj" => Some(Self::Obj),
            "3mf" => Some(Self::ThreeMf),
            _ => None,
        }
    }
}

impl std::fmt::Display for MeshFormat {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Which curves a 2D drawing export writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CurveMode {
    /// The solved sketch elements: lines, circles, arcs and splines (the
    /// latter as polylines, since DXF R12 has no spline entity).
    Elements,
    /// Only the closed profile loops an extrude/revolve consumes, as
    /// polylines — e.g. a laser-cutter outline.
    Profiles,
    /// Both: elements on the sketch layer, profile loops on a separate one.
    Both,
}

impl Default for CurveMode {
    fn default() -> Self {
        Self::Elements
    }
}

/// How an assembly mate positions instance `b` relative to instance `a`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MateKind {
    Coincident,
    Distance,
    Parallel,
    Angle,
    /// System mate only: parallel axes with B's rotation coupled to A's.
    Gear,
    /// System mate only: A's rotation drives B's translation.
    Rack,
    /// System mate only: A's rotation drives B's translation through a lift
    /// table.
    Cam,
}

impl MateKind {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Coincident => "coincident",
            Self::Distance => "distance",
            Self::Parallel => "parallel",
            Self::Angle => "angle",
            Self::Gear => "gear",
            Self::Rack => "rack",
            Self::Cam => "cam",
        }
    }

    /// True for the motion-coupling kinds that only `add_mate` accepts.
    pub fn is_drive(&self) -> bool {
        matches!(self, Self::Gear | Self::Rack | Self::Cam)
    }
}

impl std::fmt::Display for MateKind {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// One side of a mate: an instance and one of its named connectors.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MateRef {
    /// Instance id. Ignored when `datum` is set (kept at 0 by the default).
    #[serde(default)]
    pub instance: u64,
    /// Connector name on `instance`. Ignored when `datum` is set.
    #[serde(default)]
    pub connector: String,
    /// A named datum used as a fixed world reference (`a` only): a point
    /// contributes its position, an axis its origin and direction, a plane
    /// its origin and normal.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum: Option<String>,
}

/// One registered system mate and its current errors (M28).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MateInfo {
    /// 0-based registration order.
    pub index: usize,
    pub kind: MateKind,
    /// `instance.connector`, or the datum name for the fixed side.
    pub a: String,
    /// `instance.connector`.
    pub b: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub a_instance: Option<u64>,
    pub b_instance: u64,
    pub offset: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ratio: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pitch_radius: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub profile: Vec<[f64; 2]>,
    /// Point/plane/rack/cam displacement error in mm (0 for pure
    /// orientation mates).
    pub position_error_mm: f64,
    /// Axis alignment, angle or gear-coupling error in degrees (0 for pure
    /// translation mates).
    pub angle_error_deg: f64,
    /// Both errors are within the solve tolerances.
    pub satisfied: bool,
}

/// One participating instance's remaining freedom (M28).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InstanceDof {
    pub instance: u64,
    pub name: String,
    /// 6 minus the number of constrained freedoms (0 when grounded).
    pub dof: i64,
    pub grounded: bool,
}

/// A placement change made by the solver or an exploded view (M28).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InstanceMove {
    pub instance: u64,
    pub name: String,
    pub from: Vec3,
    pub to: Vec3,
    pub from_rotation_deg: Vec3,
    pub to_rotation_deg: Vec3,
}

/// Result of `add_mate`, `solve_mates` or `get_mates` (M28): the mate set,
/// remaining degrees of freedom, errors and conflicts.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MateSystemReport {
    pub doc: DocId,
    /// Unit every length field is expressed in.
    #[serde(default)]
    pub units: LengthUnit,
    /// Every registered mate is satisfied within tolerance.
    pub solved: bool,
    /// Remaining degrees of freedom over the movable participating instances.
    pub dof: i64,
    /// Scalar constraint equations in the system (before rank reduction).
    pub equations: usize,
    /// Solver iterations used (0 for `get_mates`).
    pub iterations: usize,
    pub tolerance_mm: f64,
    pub tolerance_deg: f64,
    /// Instances the solver holds fixed.
    #[serde(default)]
    pub grounded: Vec<String>,
    /// Participating instances and their remaining freedom.
    #[serde(default)]
    pub instances: Vec<InstanceDof>,
    /// Placed instances no system mate mentions.
    #[serde(default)]
    pub free: Vec<String>,
    pub mates: Vec<MateInfo>,
    /// Indexes into `mates` that could not be satisfied.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub conflicts: Vec<usize>,
    /// Instances the solve actually moved.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub moves: Vec<InstanceMove>,
}

/// A drawing sheet format. SVG/DXF reuse the existing deterministic 2D
/// writers; PDF is written by the engine's own multi-page vector writer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DrawingFormat {
    #[default]
    Svg,
    Dxf,
    Pdf,
}

impl DrawingFormat {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Svg => "svg",
            Self::Dxf => "dxf",
            Self::Pdf => "pdf",
        }
    }
}

/// Which projection a drawing view uses.
///
/// Third-angle placement: the front view looks along +Y (screen right +X,
/// up +Z), the top view looks down -Z (right +X, up +Y) and belongs above the
/// front view, and the right view looks along -X (right +Y, up +Z) and
/// belongs to the right of the front view.
///
/// [`Self::Section`], [`Self::Detail`] and [`Self::Auxiliary`] take their
/// frame from [`DrawingViewSpec::section`], [`DrawingViewSpec::detail`] and
/// [`DrawingViewSpec::auxiliary`] respectively.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ViewKind {
    Front,
    Back,
    Top,
    Bottom,
    Left,
    Right,
    Iso,
    Section,
    Detail,
    Auxiliary,
}

impl ViewKind {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Front => "front",
            Self::Back => "back",
            Self::Top => "top",
            Self::Bottom => "bottom",
            Self::Left => "left",
            Self::Right => "right",
            Self::Iso => "iso",
            Self::Section => "section",
            Self::Detail => "detail",
            Self::Auxiliary => "auxiliary",
        }
    }

    /// True for the six axis-aligned views. Automatic dimensions are only
    /// meaningful there; sections and auxiliary views may still opt in.
    pub fn is_orthographic(&self) -> bool {
        matches!(
            self,
            Self::Front | Self::Back | Self::Top | Self::Bottom | Self::Left | Self::Right
        )
    }

    /// True for views built from an arbitrary viewing frame (section,
    /// detail and auxiliary) rather than a named orthographic direction.
    pub fn is_derived(&self) -> bool {
        matches!(self, Self::Section | Self::Detail | Self::Auxiliary)
    }
}

impl std::fmt::Display for ViewKind {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// One view on a drawing sheet. `at` is the sheet position (millimeters) of
/// the projected geometry's bounding-box center; omit it for the automatic
/// third-angle layout. `dimensions` overrides the sheet-wide default for
/// this view and `scale` the sheet-wide scale (drawn/model).
///
/// Wire forms: a plain view name like `"front"` is shorthand for
/// `{"view": "front"}`. Derived views are always objects, e.g.
/// `{"view": "section", "section": {"origin": [0,0,0], "normal": [0,1,0]}}`.
#[derive(Debug, Clone, Serialize)]
pub struct DrawingViewSpec {
    pub view: ViewKind,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub at: Option<[f64; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub dimensions: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub scale: Option<f64>,
    /// Cutting-plane definition for [`ViewKind::Section`].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub section: Option<SectionSpec>,
    /// Crop and enlargement for [`ViewKind::Detail`].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub detail: Option<DetailSpec>,
    /// Viewing frame for [`ViewKind::Auxiliary`].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub auxiliary: Option<AuxiliarySpec>,
}

const VIEW_NAMES: &str = "front, back, top, bottom, left, right, iso, section, detail, auxiliary";
const DRAWING_VIEW_EXAMPLE: &str =
    r#"expected a view name like "front" or an object like {"view":"front","at":[10,20],"dimensions":false}"#;
const DRAWING_VIEW_DERIVED_EXAMPLE: &str =
    r#"derived views are objects too: {"view":"section","section":{"origin":[0,0,0],"normal":[0,1,0]}}, {"view":"detail","detail":{"view":"top","center":[0,0,0],"radius":5}}, or {"view":"auxiliary","auxiliary":{"direction":[1,1,0]}}"#;

fn view_kind_from_name(name: &str) -> Option<ViewKind> {
    Some(match name {
        "front" => ViewKind::Front,
        "back" => ViewKind::Back,
        "top" => ViewKind::Top,
        "bottom" => ViewKind::Bottom,
        "left" => ViewKind::Left,
        "right" => ViewKind::Right,
        "iso" => ViewKind::Iso,
        "section" => ViewKind::Section,
        "detail" => ViewKind::Detail,
        "auxiliary" => ViewKind::Auxiliary,
        _ => return None,
    })
}

#[derive(Deserialize)]
struct DrawingViewSpecObject {
    #[serde(alias = "kind")]
    view: ViewKind,
    #[serde(default)]
    at: Option<[f64; 2]>,
    #[serde(default)]
    dimensions: Option<bool>,
    #[serde(default)]
    scale: Option<f64>,
    #[serde(default)]
    section: Option<SectionSpec>,
    #[serde(default)]
    detail: Option<DetailSpec>,
    #[serde(default)]
    auxiliary: Option<AuxiliarySpec>,
}

impl<'de> Deserialize<'de> for DrawingViewSpec {
    fn deserialize<D>(deserializer: D) -> std::result::Result<Self, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        use serde::de::Error as _;
        let value = serde_json::Value::deserialize(deserializer)?;
        match value {
            serde_json::Value::String(name) => {
                let Some(view) = view_kind_from_name(&name) else {
                    return Err(D::Error::custom(format!(
                        "unknown drawing view {name:?}: accepted views are {VIEW_NAMES} \
                         ({DRAWING_VIEW_EXAMPLE}; {DRAWING_VIEW_DERIVED_EXAMPLE})"
                    )));
                };
                Ok(DrawingViewSpec {
                    view,
                    at: None,
                    dimensions: None,
                    scale: None,
                    section: None,
                    detail: None,
                    auxiliary: None,
                })
            },
            serde_json::Value::Object(_) => {
                let rendered = value.to_string();
                let fields: DrawingViewSpecObject =
                    serde_json::from_value(value).map_err(|err| {
                        D::Error::custom(format!(
                            "invalid drawing view {rendered}: {err} ({DRAWING_VIEW_EXAMPLE}; \
                             {DRAWING_VIEW_DERIVED_EXAMPLE})"
                        ))
                    })?;
                Ok(DrawingViewSpec {
                    view: fields.view,
                    at: fields.at,
                    dimensions: fields.dimensions,
                    scale: fields.scale,
                    section: fields.section,
                    detail: fields.detail,
                    auxiliary: fields.auxiliary,
                })
            },
            other => Err(D::Error::custom(format!(
                "invalid drawing view {other}: {DRAWING_VIEW_EXAMPLE}; accepted views are \
                 {VIEW_NAMES} ({DRAWING_VIEW_DERIVED_EXAMPLE})"
            ))),
        }
    }
}

/// A section view cuts the model with a plane and draws what is left behind
/// it, with the cut face hatched.
///
/// `normal` is the viewing direction. Geometry on the near side of the plane
/// (`dot(p - origin, normal) < 0`) is removed, so a front section through the
/// origin is `origin: [0,0,0], normal: [0,1,0]`. When `datum` names a plane
/// datum, its origin and normal override `origin`/`normal`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SectionSpec {
    #[serde(default)]
    pub origin: Vec3,
    #[serde(default = "section_default_normal")]
    pub normal: Vec3,
    /// A named plane datum to cut with instead of the explicit plane.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum: Option<String>,
    /// In-plane up direction; defaults to +Z (or +Y when the cut is vertical).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub up: Option<Vec3>,
    /// Hatch line angle in degrees (default 45).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hatch_angle_deg: Option<f64>,
    /// Hatch line spacing on the sheet in millimeters (default 2.2).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hatch_spacing_mm: Option<f64>,
    /// Label override, e.g. `"A-A"`. Defaults to `A-A`, `B-B`, ... in view
    /// order.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
}

fn section_default_normal() -> Vec3 {
    [0.0, 1.0, 0.0]
}

/// A detail view is a circular crop around a world-space point, enlarged so
/// small features can be dimensioned.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DetailSpec {
    /// Base projection direction the crop is taken from (default `front`).
    #[serde(default = "detail_default_view")]
    pub view: ViewKind,
    /// World-space center of the crop.
    pub center: Vec3,
    /// World-space crop radius.
    pub radius: f64,
    /// Enlargement on the sheet relative to the global scale (default 2).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scale: Option<f64>,
    /// Label override; defaults to `DETAIL A`, `DETAIL B`, ...
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
}

fn detail_default_view() -> ViewKind {
    ViewKind::Front
}

/// An auxiliary view looks along an inclined direction, typically the normal
/// of a face that is foreshortened in the main views.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AuxiliarySpec {
    /// Viewing direction (from the camera into the scene).
    pub direction: Vec3,
    /// In-plane up direction; defaults to +Z (or +Y when the view is vertical).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub up: Option<Vec3>,
    /// Label override; defaults to `AUX A`, `AUX B`, ...
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
}

/// A linear tolerance printed after a drawing annotation, in millimeters.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DimensionTolerance {
    /// Allowed deviation in +mm (the printed `+` value).
    #[serde(default)]
    pub upper: f64,
    /// Allowed deviation in -mm; equal to `upper` prints `±`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower: Option<f64>,
}

/// A feature-control frame (GD&T) attached to a drawing annotation.
///
/// `symbol` is a case-insensitive token: `position`, `flatness`,
/// `straightness`, `circularity`, `cylindricity`, `perpendicularity`,
/// `parallelism`, `angularity`, `concentricity`, `symmetry`, `profile`,
/// `runout`, `diameter` or `radius`. It is printed with its short engineering
/// abbreviation so the sheet stays readable in every format.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GdtFrame {
    pub symbol: String,
    /// Tolerance zone width/diameter in millimeters.
    pub tolerance: f64,
    /// Datum letters, in order (e.g. `["A", "B"]`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub datums: Vec<String>,
}

/// Free text on a drawing sheet, at sheet coordinates (millimeters).
///
/// `leader` draws a leader line from `at` to that sheet point (for callouts);
/// `tolerance` appends a `±`/`+/-` value and `frame` draws a GD&T box below
/// the text.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawingAnnotation {
    pub text: String,
    pub at: [f64; 2],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub leader: Option<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tolerance: Option<DimensionTolerance>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frame: Option<GdtFrame>,
}

/// One revision-table row.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawingRevision {
    /// Revision letter/number printed in the title block and the table.
    pub rev: String,
    pub description: String,
    /// Free text date. The engine never reads the clock.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub date: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub approved: Option<String>,
}

/// One page of a multi-sheet drawing set. Omitted fields fall back to the
/// export command's top-level values.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawingSheetSpec {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub title: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub views: Option<Vec<DrawingViewSpec>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub annotations: Option<Vec<DrawingAnnotation>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scale: Option<f64>,
}

/// One BOM line (see [`Command::BillOfMaterials`]).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BomRow {
    /// Stable item number, assigned from 1: instance rows in part-name order,
    /// then loose plain solids in entity order.
    pub item: u32,
    pub part: String,
    /// The part document's name, when it has one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    /// Number of placed instances (1 for a loose plain solid).
    pub quantity: u32,
    /// Member entities currently present.
    pub entities: usize,
    /// Total world volume of the present members (mm³).
    pub volume: f64,
    /// Total world-space surface area of the present members (mm²).
    #[serde(default)]
    pub surface_area: f64,
    /// Volume-weighted centroid of the present members, when they have volume.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub centroid: Option<Vec3>,
    /// Mass-weighted center of mass, when every member has a density.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub center_of_mass: Option<Vec3>,
    /// Material name when every member uses the same one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    /// Distinct materials among the members, sorted.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub materials: Vec<String>,
    /// Mass in grams (volume × density); zero for unassigned members.
    pub mass_g: f64,
    /// Cost in the BOM currency; zero for unassigned members.
    pub cost: f64,
    /// Inertia tensor about `center_of_mass` in g·mm², when every member has
    /// a density.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inertia: Option<[[f64; 3]; 3]>,
    /// Instance names, in creation order (empty for a loose plain solid).
    pub instances: Vec<String>,
}

/// One overlapping pair reported by [`Command::CheckInterference`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InterferenceHit {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub a_instance: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub b_instance: Option<u64>,
    pub a_name: String,
    pub b_name: String,
    pub a_entity: EntityId,
    pub b_entity: EntityId,
    /// Intersection volume in mm³.
    pub volume: f64,
    /// World-space bounds of the intersection.
    pub bbox: Bbox,
}

/// Which set operation a [`Command::Boolean`] performs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BooleanOp {
    Union,
    Difference,
    Intersection,
}

impl BooleanOp {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Union => "union",
            Self::Difference => "difference",
            Self::Intersection => "intersection",
        }
    }
}

impl std::fmt::Display for BooleanOp {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Which way a helix or thread winds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Hand {
    #[default]
    Right,
    Left,
}

impl Hand {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Right => "right",
            Self::Left => "left",
        }
    }

    /// +1 for a right-hand helix, -1 for a left-hand one.
    pub fn sign(&self) -> f64 {
        match self {
            Self::Right => 1.0,
            Self::Left => -1.0,
        }
    }
}

/// The plane a [`Command::Mirror`] reflects across, in world space.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MirrorPlane {
    /// A standard datum plane, optionally offset along its normal. The
    /// `xy` plane is Z = offset, `xz` is Y = -offset, `yz` is X = offset
    /// (the same frames sketches use).
    Datum {
        plane: DatumPlane,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        offset: Option<Scalar>,
    },
    /// A named datum plane defined with `set_datum`.
    Named { name: String },
    /// Any plane given by an origin and a non-zero normal. Components may be
    /// expressions over document parameters.
    Custom { origin: SVec3, normal: SVec3 },
}

/// How [`Command::SketchPattern`] repeats sketch elements.
///
/// Wire forms:
///
/// ```json
/// {"kind": "linear", "direction": [1,0], "spacing": 10, "count": 4}
/// {"kind": "circular", "center": [0,0], "angle_deg": 90, "count": 3}
/// ```
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SketchPatternKind {
    /// Repeat along `direction` in 2D. `count` includes the original.
    Linear { direction: [Scalar; 2], spacing: Scalar, count: Scalar },
    /// Repeat around `center`; `angle_deg` is the total sweep (degrees).
    /// `count` includes the original (2..=1000).
    Circular {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        center: Option<[Scalar; 2]>,
        angle_deg: Scalar,
        count: Scalar,
    },
}

/// How a [`Command::Sweep`] orients the profile frame along its path.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SweepFrame {
    /// Rotation-minimising parallel transport (the original default).
    #[default]
    Transport,
    /// Helix only: profile local +X follows the outward radial direction in
    /// the plane normal to the path tangent, so a ribbon stays radially
    /// aligned instead of inheriting holonomy roll.
    Radial,
    /// Profile local +Y follows `frame_up` projected into the plane normal to
    /// the path tangent (local X = Y × tangent); requires `frame_up`.
    Up,
}

impl SweepFrame {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Transport => "transport",
            Self::Radial => "radial",
            Self::Up => "up",
        }
    }

    pub fn is_transport(&self) -> bool {
        matches!(self, Self::Transport)
    }
}

/// The path a [`Command::Sweep`] follows.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SweepPath {
    /// A polyline through world-space points. `closed` joins the last point
    /// back to the first.
    Polyline {
        points: Vec<SVec3>,
        #[serde(default)]
        closed: bool,
    },
    /// A helix around `axis` through `origin`. The path starts at angle 0
    /// (on the frame's in-plane X axis) and advances `pitch` along the axis
    /// per turn.
    Helix {
        #[serde(default)]
        origin: Option<SVec3>,
        /// Axis direction (default +Z). Non-zero.
        #[serde(default)]
        axis: Option<[f64; 3]>,
        radius: Scalar,
        pitch: Scalar,
        turns: Scalar,
        #[serde(default)]
        hand: Hand,
        /// Angular offset of the start point around the axis (degrees,
        /// signed, may be an expression). Default 0 starts on the in-plane X
        /// axis; the offset follows the helix hand.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        phase_deg: Option<Scalar>,
        /// Stations per full turn. Omit for an automatic count.
        #[serde(default)]
        segments_per_turn: Option<u32>,
    },
}

/// Result of a successfully executed [`Command`]. Externally tagged:
/// `{"entity_created":{"doc":1,"entity":2,"mesh":{...}}}`.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CommandResult {
    Initialized {
        protocol_version: u32,
        server: String,
        /// Effective project root when the engine is confined to a workspace
        /// (`--workspace DIR`). File paths in hosted mode are relative to this
        /// directory; absent on an unrestricted local engine.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        workspace_root: Option<String>,
    },
    /// The engine-owned MCP manifest (see [`MCP_MANIFEST_JSON`]). The raw JSON
    /// value keeps the tool schemas and help guides free to grow additively.
    McpManifest { manifest: serde_json::Value },
    Documents { docs: Vec<DocInfo> },
    DocumentCreated { doc: DocId },
    Closed { doc: DocId },
    Cleared { doc: DocId },
    /// The document's display unit changed (see [`Command::SetUnits`]).
    UnitsSet { doc: DocId, units: LengthUnit },
    /// The document's current display unit (see [`Command::GetUnits`]).
    Units { doc: DocId, units: LengthUnit },
    EntityCreated {
        doc: DocId,
        entity: EntityId,
        mesh: Mesh,
        /// How the sketch's face-plane selector resolved, when it had one.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        reference: Option<ReferenceReport>,
        /// Advisory diagnostics raised at command time (for example a boolean
        /// result with a self-intersection naming the suspect input, or a
        /// degenerate triangle from coplanar faces).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        warnings: Vec<String>,
    },
    /// A part was registered for `add_instance` (see [`Command::ImportPart`]).
    /// `solids` is the number of printable solids an instance will create and
    /// `bytes` the embedded snapshot size.
    PartImported {
        doc: DocId,
        name: String,
        description: String,
        solids: usize,
        parameters: usize,
        bytes: usize,
    },
    /// A bare embedded part definition was registered (`add_part`).
    PartDefined { doc: DocId, name: String, solids: usize, parameters: usize },
    /// A part was placed; `entities` lists its member solids in creation order.
    InstanceCreated {
        doc: DocId,
        instance: u64,
        name: String,
        part: String,
        entities: Vec<EntityId>,
    },
    ConnectorAdded { doc: DocId, instance: u64, name: String },
    InstanceMoved { doc: DocId, instance: u64 },
    /// An instance's color/material override changed (M28).
    InstanceAppearanceSet {
        doc: DocId,
        instance: u64,
        name: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        color: Option<Rgba>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        material: Option<MaterialSpec>,
        /// Member entities carrying the override.
        entities: Vec<EntityId>,
    },
    /// An instance was pinned/released for the system mate solver (M28).
    InstanceGrounded { doc: DocId, instance: u64, name: String, grounded: bool },
    /// An embedded part was refreshed and its instances rebuilt (M28).
    PartRefreshed {
        doc: DocId,
        name: String,
        /// Instances of the part that were rebuilt.
        instances: usize,
        /// Member solids after the refresh.
        members: usize,
        added: Vec<EntityId>,
        removed: Vec<EntityId>,
        /// Surviving member entity ids whose assembly id changed by logical
        /// member identity. Matched members keep their ids, so this is
        /// normally empty; it follows the `renumbered` convention of other
        /// structural edits.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        renumbered: Vec<IdChange>,
        /// Part-local source solid ids that moved to a different numeric id
        /// across the source patch, mapped by logical member identity.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        source_renumbered: Vec<IdChange>,
        /// Every old part-local source solid id that still exists, mapped to
        /// its new source id (including identity mappings).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        source_map: Vec<IdChange>,
    },
    /// An exploded view was applied (M28).
    Exploded {
        doc: DocId,
        direction: Vec3,
        distance: f64,
        moves: Vec<InstanceMove>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        bbox: Option<Bbox>,
    },
    /// The system mate set was solved or inspected (M28).
    MatesReported(MateSystemReport),
    /// A mate was solved by moving instance `b` (see [`Command::Mate`]).
    MateSolved {
        doc: DocId,
        kind: MateKind,
        #[serde(default)]
        a_instance: u64,
        #[serde(default)]
        b_instance: u64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        a_datum: Option<String>,
        /// The connectors the mate resolved to.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        reference: Option<ReferenceReport>,
    },
    /// Bill of materials (see [`Command::BillOfMaterials`]).
    Bom {
        doc: DocId,
        /// Unit every length/area/volume field in this report is expressed in.
        #[serde(default)]
        units: LengthUnit,
        rows: Vec<BomRow>,
        /// Sum of `rows.volume` (in `units`³).
        total_volume: f64,
        /// Sum of `rows.surface_area` (in `units`²).
        total_surface_area: f64,
        /// Sum of `rows.mass_g`.
        total_mass_g: f64,
        /// Sum of `rows.cost`.
        total_cost: f64,
        /// Currency code for cost values (USD).
        currency: String,
        /// Mass-properties roll-up of every member in the BOM (M28), using
        /// the same density rules as `mass_properties`.
        assembly: AssemblyMassProperties,
    },
    /// Interference report (see [`Command::CheckInterference`]). `ok` is true
    /// when no pair overlapped above the tolerance. `checked` counts the pairs
    /// whose world AABBs overlapped and therefore reached the kernel.
    Interference {
        doc: DocId,
        #[serde(default)]
        units: LengthUnit,
        ok: bool,
        checked: usize,
        tolerance: f64,
        hits: Vec<InterferenceHit>,
    },
    /// A multi-view engineering drawing was written (see
    /// [`Command::ExportDrawing`]). `path` is the first file; `paths` lists
    /// every sheet written for SVG/DXF (PDF is one multi-page file) and is
    /// empty when the writer used the single `path`.
    DrawingExported {
        doc: DocId,
        path: String,
        format: String,
        views: usize,
        curves: usize,
        bytes: usize,
        /// Number of sheets/pages written (default 1).
        #[serde(default)]
        sheets: usize,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        paths: Vec<String>,
    },
    /// A mesh file was imported as a solid (see [`Command::ImportMesh`]).
    /// `vertices` and `triangles` are the cleaned counts, and `dropped`
    /// counts degenerate or duplicate input triangles that were discarded.
    MeshImported {
        doc: DocId,
        entity: EntityId,
        name: String,
        format: MeshFormat,
        path: String,
        bytes: usize,
        vertices: usize,
        triangles: usize,
        dropped: usize,
    },
    /// A 2D drawing file was imported as a sketch (see
    /// [`Command::ImportDxf`] and [`Command::ImportSvg`]).
    CurveImported {
        doc: DocId,
        sketch: EntityId,
        name: String,
        format: DrawingFormat,
        path: String,
        bytes: usize,
        /// Curves read from the file.
        curves: usize,
        /// Sketch elements written to the program (a polyline becomes lines).
        elements: usize,
        /// Inferred constraints (0 when auto-constraints are off).
        constraints: usize,
        /// Closed profile loops in the imported drawing.
        closed_loops: usize,
        solved: bool,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        warnings: Vec<String>,
    },
    /// A sketch was created with a complete set of elements (see
    /// [`Command::AddSketchCurves`], `section` and `project`).
    SketchBuilt {
        doc: DocId,
        sketch: EntityId,
        name: String,
        elements: usize,
        constraints: usize,
        /// Closed profile loops the elements form (0 for an open drawing).
        closed_loops: usize,
        solved: bool,
        residual: f64,
        dof: i64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        reference: Option<ReferenceReport>,
    },
    /// Analytic primitives of one solid (see [`Command::Primitives`]).
    Primitives {
        doc: DocId,
        #[serde(default)]
        units: LengthUnit,
        entity: EntityId,
        name: String,
        planar_faces: Vec<FaceGroupInfo>,
        cylinders: Vec<CylinderInfo>,
        holes: Vec<HoleCandidate>,
    },
    /// One or more solids were rebuilt into a single printable solid (see
    /// [`Command::FuseMesh`]). `shells` is the number of connected shells in
    /// the result, so `single_shell` answers whether the overlap really
    /// collapsed into one body.
    MeshFused {
        doc: DocId,
        entity: EntityId,
        name: String,
        /// Connected shells in the source geometry (summed per entity).
        shells_before: usize,
        /// Connected shells in the rebuilt result.
        shells: usize,
        /// `shells == 1`.
        single_shell: bool,
        /// New signed world volume (mm³).
        volume: f64,
        tris: usize,
        /// The fused local mesh.
        mesh: Mesh,
    },
    /// A mesh was repaired in place (see [`Command::RepairMesh`]).
    MeshRepaired {
        doc: DocId,
        entity: EntityId,
        /// New signed world volume (mm³).
        volume: f64,
        tris: usize,
        mesh: Mesh,
        report: RepairReport,
    },
    /// A solid was reshaped in place (fillet/chamfer). `edges` is how many
    /// sharp edges the selection matched, `volume` the new world-space
    /// volume in mm³, and `mesh` the new local mesh.
    EntityModified {
        doc: DocId,
        entity: EntityId,
        edges: u32,
        volume: f64,
        mesh: Mesh,
        /// How the edge selector resolved: matched logical edges, ambiguity
        /// and the identity fingerprint (M20).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        reference: Option<ReferenceReport>,
        /// Advisory diagnostics raised at command time (for example a broad
        /// multi-group edge filter that was confirmed with `allow_broad`).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        warnings: Vec<String>,
    },
    /// A fillet/chamfer dry-run preview (see [`Command::Fillet`]'s
    /// `dry_run`). The entity and program are untouched. `reference` always
    /// describes the resolved selection (even when `edges` was omitted);
    /// `would_apply` is false when the live command's broad-selection guard
    /// would refuse it; `clean` is true when the predicted mesh is
    /// watertight, manifold, non-self-intersecting and has positive volume.
    ReshapePreview {
        doc: DocId,
        entity: EntityId,
        /// `fillet` or `chamfer`.
        operation: String,
        /// Whether the live command would pass its selection guard.
        would_apply: bool,
        /// Whether the predicted result passes the mesh trust checks
        /// (watertight, manifold, no self-intersections, positive volume).
        clean: bool,
        /// Sharp segments the cut would act on.
        edges: u32,
        reference: ReferenceReport,
        tris_before: usize,
        tris_after: usize,
        tri_delta: i64,
        volume_before: f64,
        volume_after: f64,
        volume_delta: f64,
        watertight: bool,
        open_edges: usize,
        non_manifold_edges: usize,
        degenerate_tris: usize,
        self_intersections: usize,
        /// Up to a few representative crossing locations (world space).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        self_intersection_points: Vec<Vec3>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        warnings: Vec<String>,
    },
    /// A solid was reshaped in place by an operation that keeps the entity id
    /// (offset, draft, emboss/engrave).
    SolidModified {
        doc: DocId,
        entity: EntityId,
        /// `offset`, `draft`, `emboss` or `engrave`.
        operation: String,
        /// New signed world volume (mm³).
        volume: f64,
        tris: usize,
        mesh: Mesh,
    },
    /// A solid was split by a plane. `entity` keeps the positive half and
    /// `other` is the new negative-side entity.
    SolidSplit {
        doc: DocId,
        entity: EntityId,
        other: EntityId,
        volume: f64,
        other_volume: f64,
    },
    /// Several entities created at once (linear/circular patterns and
    /// mirrors). `entities` lists the copies in creation order.
    EntitiesCreated {
        doc: DocId,
        entities: Vec<EntityId>,
        tris: usize,
        /// The mirror plane or pattern definition the copies came from.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        reference: Option<ReferenceReport>,
    },
    /// A solid was reshaped in place without an edge count (shell, hole).
    /// `volume` is the new world-space volume and `mesh` the new local mesh.
    EntityReshaped {
        doc: DocId,
        entity: EntityId,
        volume: f64,
        tris: usize,
        mesh: Mesh,
        /// How the entry face or opened faces resolved (hole/shell).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        reference: Option<ReferenceReport>,
        /// Advisory diagnostics raised at command time (for example an
        /// ambiguous hole entry face, matching `validate`'s reference check).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        warnings: Vec<String>,
    },
    /// A solid was built from profiles or a path (sweep, loft, thread).
    /// `kind` is `sweep`, `loft` or `thread`.
    SolidBuilt {
        doc: DocId,
        entity: EntityId,
        kind: String,
        volume: f64,
        tris: usize,
    },
    Transformed {
        doc: DocId,
        entity: EntityId,
        /// Placement and world bounds before the command (`transform` only).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        before: Option<EntityPose>,
        /// Placement and world bounds after the command (`transform` only).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        after: Option<EntityPose>,
    },
    Deleted {
        doc: DocId,
        entity: EntityId,
        /// Dependent entities removed with it (for example solids built from
        /// a deleted sketch, or pattern copies of a deleted source), sorted
        /// by id. Empty when the delete removed only `entity`.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        cascaded: Vec<EntityId>,
    },
    ParameterSet {
        doc: DocId,
        name: String,
        value: f64,
        /// Geometry features that regenerated their mesh during this replay.
        #[serde(default)]
        rebuilt: usize,
        /// Geometry features whose mesh came from the content cache because
        /// neither they nor their upstream inputs changed.
        #[serde(default)]
        reused: usize,
        /// Program steps replayed (every step still runs; only geometry is
        /// memoized).
        #[serde(default)]
        steps: usize,
        /// Stored selectors whose logical binding changed during this replay
        /// (M20). Inspect `validate` for the details and descriptors.
        #[serde(default)]
        references_drifted: usize,
        /// Entities renumbered by a structural change (a pattern count
        /// expression that changed). Empty for ordinary knob turns.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        renumbered: Vec<IdChange>,
        /// Entities a structural change added (extra pattern copies).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        created: Vec<EntityId>,
        /// Entities a structural change removed (fewer pattern copies).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        removed: Vec<EntityId>,
    },
    ParameterRemoved { doc: DocId, name: String },
    Parameters { doc: DocId, params: Vec<ParamInfo> },
    /// A configuration was defined or updated.
    ConfigSet {
        doc: DocId,
        name: String,
        active: bool,
        overrides: usize,
        suppressed: usize,
    },
    ConfigRemoved { doc: DocId, name: String },
    ConfigApplied {
        doc: DocId,
        /// `None` after returning to the base configuration.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        config: Option<String>,
        params: Vec<ParamInfo>,
        suppressed: Vec<usize>,
        #[serde(default)]
        rebuilt: usize,
        #[serde(default)]
        reused: usize,
        #[serde(default)]
        steps: usize,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        renumbered: Vec<IdChange>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        created: Vec<EntityId>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        removed: Vec<EntityId>,
    },
    Configs {
        doc: DocId,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        active: Option<String>,
        configs: Vec<ConfigInfo>,
        /// Base parameters (what "base" resolves to).
        parameters: Vec<ParamInfo>,
        suppressed: Vec<usize>,
    },
    ConfigCompared(ConfigDiff),
    DatumSet {
        doc: DocId,
        name: String,
        kind: String,
    },
    DatumRemoved { doc: DocId, name: String },
    Datums { doc: DocId, datums: Vec<DatumInfo> },
    Undone { doc: DocId },
    Redone { doc: DocId },
    Scene {
        doc: DocId,
        /// For a full result every entity in the requested projection; for a
        /// delta result only entities added or changed since `since`.
        entities: Vec<EntitySnapshot>,
        /// The document's display unit. Scene geometry (meshes, transforms,
        /// bboxes) always stays in canonical millimeters so rendering and
        /// picking share one frame; this is metadata for labels/overlays.
        #[serde(default)]
        units: LengthUnit,
        /// Monotonic runtime scene revision. Pass it back as `since` to get
        /// an incremental delta. Runtime state (not saved in `.wcad`); it
        /// restarts when a document is reopened. `None` only when reading a
        /// response from an older engine that predates scene revisions.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        revision: Option<u64>,
        /// True when `entities`/`removed` are a delta relative to the
        /// caller's `since` revision. False for a full snapshot; the field is
        /// omitted when false so older scene payloads keep their shape.
        #[serde(default, skip_serializing_if = "is_false")]
        delta: bool,
        /// Entity ids that left the requested projection since `since`
        /// (delta results only).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        removed: Vec<EntityId>,
    },
    /// A ray query (see [`Command::Pick`]). `hit` is `None` when the ray
    /// missed every solid; that is a valid answer, not an error.
    Picked { doc: DocId, hit: Option<PickHit> },
    /// Enumerated planar faces (see [`Command::Faces`]).
    FacesResolved {
        doc: DocId,
        #[serde(default)]
        units: LengthUnit,
        entity: EntityId,
        name: String,
        faces: Vec<FaceGroupInfo>,
    },
    /// Enumerated logical edges (see [`Command::Edges`]).
    EdgesResolved {
        doc: DocId,
        #[serde(default)]
        units: LengthUnit,
        entity: EntityId,
        name: String,
        min_angle_deg: f64,
        edges: Vec<EdgeGroupInfo>,
    },
    /// Trust report for the document's solids and sketches (see
    /// [`Command::Validate`]). `ok` is false when any solid fails mesh trust
    /// or any sketch is unsolved/open; `printable` adds the print-specific
    /// checks. The per-entity reports say why.
    Validated {
        doc: DocId,
        /// Unit every length/area/volume field in this report is expressed in.
        #[serde(default)]
        units: LengthUnit,
        /// Mesh-trust answer (see [`Command::Validate`]).
        ok: bool,
        /// Every solid passed the print-specific checks too.
        printable: bool,
        solids: Vec<SolidValidation>,
        sketches: Vec<SketchValidation>,
        totals: ValidationTotals,
        /// Consumed boolean operands and construction sketches omitted from
        /// an implicit whole-document check. Zero when `entities` was given.
        #[serde(default, skip_serializing_if = "is_zero")]
        skipped_hidden: usize,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        warnings: Vec<String>,
        /// Stored selectors re-resolved against the current geometry.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        references: Vec<ReferenceCheck>,
    },
    /// Stable orientations (see [`Command::SuggestOrientation`]).
    OrientationSuggested {
        doc: DocId,
        #[serde(default)]
        units: LengthUnit,
        /// Build plate width (X) and depth (Y) used to center candidates.
        bed: [f64; 2],
        overhang_angle_deg: f64,
        layer_height_mm: f64,
        /// Ranking priority used for the reports.
        #[serde(default)]
        priority: OrientationPriority,
        reports: Vec<OrientationReport>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        warnings: Vec<String>,
    },
    /// Bed layout (see [`Command::Arrange`]).
    Arranged {
        doc: DocId,
        #[serde(default)]
        units: LengthUnit,
        bed: [f64; 2],
        spacing_mm: f64,
        placements: Vec<Arrangement>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        used_bbox: Option<Bbox>,
        /// The packed arrangement fits inside the requested bed.
        fits: bool,
    },
    /// A fit calculation (see [`Command::Fit`]).
    FitComputed { doc: DocId, report: FitReport },
    /// A measurement (see [`Command::Measure`]).
    Measured(MeasureReport),
    /// Mass properties (see [`Command::MassProperties`]).
    MassPropertiesMeasured(MassPropertiesReport),
    /// Closest approach between two solids (see [`Command::Clearance`]).
    ClearanceMeasured(ClearanceReport),
    /// Material presets (see [`Command::ListMaterials`]).
    Materials {
        materials: Vec<MaterialSpec>,
        currency: String,
    },
    /// A material was assigned (see [`Command::SetMaterial`]).
    MaterialSet {
        doc: DocId,
        entity: EntityId,
        material: MaterialSpec,
    },
    /// Revision comparison by entity signature (see [`Command::DiffScene`]).
    SceneDiff(SceneDiffReport),
    /// A program edit (see [`Command::PatchProgram`]). `diff` is present on a
    /// dry run: the patched scene compared with the current one, so an agent
    /// can prove the edit before committing it.
    ProgramPatched {
        doc: DocId,
        dry_run: bool,
        /// Steps in the patched program.
        steps: usize,
        /// Suppressed step indexes after the edit.
        #[serde(default)]
        suppressed: Vec<usize>,
        /// Entities that still exist after the edit.
        surviving: usize,
        /// Old ids that now answer to a different id, with the entity name.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        renumbered: Vec<IdChange>,
        /// Old entities the edit took out of the scene.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        removed: Vec<EntityId>,
        /// New entities the edit added.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        created: Vec<EntityId>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        diff: Option<SceneDiffReport>,
    },
    /// Suppression changed (see [`Command::Suppress`]).
    SuppressionChanged {
        doc: DocId,
        /// Suppressed step indexes, ascending.
        suppressed: Vec<usize>,
        /// Program steps replayed (every step still exists; `steps - suppressed`
        /// execute).
        steps: usize,
        /// Entities that disappeared because their step is now suppressed.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        removed: Vec<EntityId>,
        /// Entities that came back or moved id.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        renumbered: Vec<IdChange>,
        /// Entities that reappeared when a step was switched back on.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        created: Vec<EntityId>,
    },
    /// A batch ran (see [`Command::Batch`]). `results` are the individual
    /// command results, in execution order.
    BatchExecuted { commands: usize, atomic: bool, results: Vec<CommandResult> },
    StlExported { doc: DocId, path: String, tris: usize, bytes: usize },
    /// A 3MF package was written. `objects` is how many build items it
    /// contains, `tris` the total triangle count.
    #[serde(rename = "3mf_exported")]
    ThreeMfExported {
        doc: DocId,
        path: String,
        objects: usize,
        /// Placed assembly instances written as component objects + build items.
        #[serde(default)]
        instances: usize,
        /// Distinct material/color bases in the package.
        #[serde(default)]
        materials: usize,
        tris: usize,
        bytes: usize,
    },
    /// A 2D DXF drawing was written. `entities` counts the source entities
    /// exported, `curves` the primitives in the file.
    DxfExported {
        doc: DocId,
        path: String,
        entities: usize,
        curves: usize,
        bytes: usize,
    },
    /// A 2D SVG drawing was written (same fields as [`Self::DxfExported`]).
    SvgExported {
        doc: DocId,
        path: String,
        entities: usize,
        curves: usize,
        bytes: usize,
    },
    /// A STEP file was written. `entities` counts the source entities,
    /// `solids` the closed `FACETED_BREP` pieces, `surfaces` the open
    /// `SHELL_BASED_SURFACE_MODEL` pieces and `faces` the triangles written.
    StepExported {
        doc: DocId,
        path: String,
        entities: usize,
        solids: usize,
        surfaces: usize,
        faces: usize,
        /// Product definitions in the STEP assembly tree.
        #[serde(default)]
        products: usize,
        /// `NEXT_ASSEMBLY_USAGE_OCCURRENCE` placements.
        #[serde(default)]
        instances: usize,
        /// Distinct colors styled in the file.
        #[serde(default)]
        colors: usize,
        bytes: usize,
    },
    /// A glTF or GLB file was written. `nodes`, `meshes` and `materials`
    /// count the JSON asset entries; `tris` counts triangles in the placed
    /// scene (instances expand); `format` is `gltf` or `glb`.
    #[serde(rename = "gltf_exported")]
    GltfExported {
        doc: DocId,
        path: String,
        format: String,
        nodes: usize,
        meshes: usize,
        materials: usize,
        tris: usize,
        bytes: usize,
    },
    /// A binary GLB file was written (same fields as [`Self::GltfExported`]).
    #[serde(rename = "glb_exported")]
    GlbExported {
        doc: DocId,
        path: String,
        nodes: usize,
        meshes: usize,
        materials: usize,
        tris: usize,
        bytes: usize,
    },
    /// A Wavefront OBJ file was written. `materials_path` is the companion
    /// `.mtl` library when one was written.
    ObjExported {
        doc: DocId,
        path: String,
        entities: usize,
        vertices: usize,
        tris: usize,
        bytes: usize,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        materials_path: Option<String>,
    },
    /// An ASCII PLY file was written.
    PlyExported {
        doc: DocId,
        path: String,
        entities: usize,
        vertices: usize,
        tris: usize,
        bytes: usize,
    },
    DocumentSaved {
        doc: DocId,
        path: String,
        bytes: usize,
        commands: usize,
        params: usize,
    },
    DocumentOpened {
        doc: DocId,
        name: String,
        commands: usize,
        params: usize,
        entities: usize,
        #[serde(default)]
        units: LengthUnit,
    },
    Program {
        doc: DocId,
        name: String,
        /// Display length unit. Program commands and parameter values remain
        /// canonical mm/degrees (apply a unit suffix in expressions).
        #[serde(default)]
        units: LengthUnit,
        params: Vec<ParamInfo>,
        program: Vec<Command>,
        /// Program steps skipped on replay, ascending (see
        /// [`Command::Suppress`]).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        suppressed: Vec<usize>,
        /// The authoring source embedded in the document, when it was saved
        /// with one. The script on disk is the source of truth; this is the
        /// copy that rode along in the `.wcad` snapshot, so a handoff can
        /// recover the recipe without executing anything.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        source: Option<SourceDoc>,
        /// Base parameter table (what configurations override).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        base_params: Vec<ParamInfo>,
        /// Named configurations, with their resolved parameter values.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        configs: Vec<ConfigInfo>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        active_config: Option<String>,
        /// Named datum planes, axes and points.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        datums: Vec<DatumInfo>,
    },
    Rendered {
        doc: DocId,
        width: u32,
        height: u32,
        /// PNG bytes, base64-encoded (the bus is line-delimited JSON).
        png_base64: String,
        /// Set when the command also wrote the PNG to a file.
        #[serde(skip_serializing_if = "Option::is_none")]
        path: Option<String>,
        /// Entities actually drawn, ascending; present when the request
        /// restricted the render with `entities`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        entities: Option<Vec<EntityId>>,
        /// Resolved pose overrides applied for this render (omitted
        /// components filled from the entity); present when the request
        /// supplied `poses`.
        #[serde(
            default,
            skip_serializing_if = "Option::is_none",
            deserialize_with = "deserialize_render_poses"
        )]
        poses: Option<std::collections::BTreeMap<EntityId, RenderPose>>,
    },
    /// A reference-image scale was bound to the document (see
    /// [`Command::SetCalibration`]).
    Calibrated {
        doc: DocId,
        /// `true` when the command removed the calibration instead.
        cleared: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        reference: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        mm_per_px: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pixels_per_mm: Option<f64>,
        /// `two_points`, `known_length` or `mm_per_px`; absent when cleared.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        source: Option<String>,
        /// Reference image size when it was readable.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        image: Option<ReferenceImage>,
    },
    /// A render was scored against one or more references (see
    /// [`Command::CompareRender`]).
    RenderCompared {
        doc: DocId,
        #[serde(default)]
        units: LengthUnit,
        views: Vec<RenderViewScore>,
        /// Mean silhouette IoU over the views.
        iou: f64,
        /// Worst view's IoU.
        min_iou: f64,
        worst_view: String,
        /// Mean relative aspect delta over the views.
        aspect_delta: f64,
        /// Every view reached the requested `min_iou`.
        passed: bool,
        threshold: f64,
        /// True when at least one image reference had no applicable
        /// calibration; the agent should ask for a known length.
        needs_calibration: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        message: Option<String>,
        /// Volume/bbox comparison, one per mesh reference. Empty when the
        /// reference is an image or `volumetric:false`.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        volumes: Vec<VolumeComparison>,
    },
    SketchElementCreated { doc: DocId, sketch: EntityId, element: u64 },
    SketchElementDeleted { doc: DocId, sketch: EntityId, element: u64 },
    ConstraintCreated {
        doc: DocId,
        sketch: EntityId,
        constraint: u64,
        /// Whether the solver satisfied every constraint after this change.
        solved: bool,
        /// Worst constraint violation remaining (mm-ish units).
        residual: f64,
        /// Approximate degrees of freedom left (vars − equations).
        dof: i64,
        /// Redundant or unsatisfied constraints, named by id.
        #[serde(default)]
        diagnostics: Vec<String>,
        /// True when the equations are redundant even though they solve.
        #[serde(default)]
        over_constrained: bool,
    },
    ConstraintRemoved { doc: DocId, sketch: EntityId, constraint: u64 },
    SketchPointMoved { doc: DocId, sketch: EntityId, element: u64 },
    /// Sketch geometry was edited in place (trim, extend, offset).
    SketchEdited {
        doc: DocId,
        sketch: EntityId,
        /// New element ids, in creation order (empty when nothing was added).
        created: Vec<u64>,
        /// Element ids removed by the edit (empty when nothing was removed).
        removed: Vec<u64>,
        /// Existing element ids whose geometry changed.
        modified: Vec<u64>,
        solved: bool,
        residual: f64,
        dof: i64,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        diagnostics: Vec<String>,
    },
    /// A sketch was turned into a solid (extrude/revolve). `volume` is the
    /// enclosed volume in mm³ — a quick printability sanity check.
    SolidCreated {
        doc: DocId,
        entity: EntityId,
        sketch: EntityId,
        volume: f64,
        tris: usize,
    },
}

/// One view in a multi-view comparison (see [`Command::CompareRender`]).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CompareView {
    /// `front`, `back`, `left`, `right`, `top`, `bottom` or `iso`.
    pub view: String,
    /// Reference for this view. Falls back to the command's `reference`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference: Option<String>,
}

/// Pixel bbox of one silhouette, in the rendered/reference image.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SilhouetteBox {
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
    /// `width / height`.
    pub aspect: f64,
}

/// Width and height in millimeters.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SizeMm {
    pub width: f64,
    pub height: f64,
}

/// Axis-aligned world extents in millimeters.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Size3Mm {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// One cell of the aligned comparison grid. `mismatch` is `1 - iou`;
/// `missing` and `extra` are fractions of the region's foreground union.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CompareRegion {
    /// Readable name such as `top-left` or `center`; generic `r0c1` for
    /// non-3×3 grids.
    pub name: String,
    pub row: u32,
    pub col: u32,
    pub iou: f64,
    pub mismatch: f64,
    pub missing: f64,
    pub extra: f64,
    /// Foreground pixels in the reference or model inside this region.
    pub union_pixels: u32,
}

/// One view's score in a [`Command::CompareRender`] report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RenderViewScore {
    pub view: String,
    pub reference: String,
    /// `image` or `mesh`.
    pub reference_kind: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference_width: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference_height: Option<u32>,
    /// Bbox-normalized silhouette intersection-over-union, 0..1.
    pub iou: f64,
    /// Relative bbox aspect difference: `|model - reference| / reference`.
    pub aspect_delta: f64,
    pub model_bbox: SilhouetteBox,
    pub reference_bbox: SilhouetteBox,
    pub regions: Vec<CompareRegion>,
    /// Projected model width/height in mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model_size_mm: Option<SizeMm>,
    /// Reference width/height in mm (from calibration or the mesh).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference_size_mm: Option<SizeMm>,
    /// `model_size_mm - reference_size_mm`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub size_delta_mm: Option<SizeMm>,
    /// True when this view used an image reference without a usable scale.
    pub needs_calibration: bool,
}

/// Volume and world-bbox comparison against one mesh reference.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VolumeComparison {
    pub view: String,
    pub reference: String,
    /// Sum of the model solids' signed volumes (mm³). Overlapping solids are
    /// counted separately, exactly like `validate` does per solid.
    pub model_mm3: f64,
    pub reference_mm3: f64,
    /// `model - reference`.
    pub delta_mm3: f64,
    /// `model / reference`; `None` when the reference volume is zero.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ratio: Option<f64>,
    pub model_size_mm: Size3Mm,
    pub reference_size_mm: Size3Mm,
}

/// A reference image's pixel and physical size.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ReferenceImage {
    pub width: u32,
    pub height: u32,
    pub width_mm: f64,
    pub height_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DocInfo {
    pub doc: DocId,
    pub name: String,
    pub entity_count: usize,
    /// Display length unit (default `mm`). Geometry stays canonical mm.
    #[serde(default)]
    pub units: LengthUnit,
}

/// The on-disk form of a document (`.wcad`, JSON).
///
/// It stores the *parametric function* — the program and the current
/// parameter values — and nothing derived. Geometry is rebuilt by replaying
/// the program on open, which is deterministic (same program + parameters →
/// identical ids and meshes, bit for bit). Storing meshes would let the file
/// drift from the program; not storing them keeps the file small and
/// diffable.
///
/// `program` commands are normalized to `doc: 1` on write and rebound to the
/// document's real id on open, so save → open → save is byte-identical.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DocumentSnapshot {
    /// Must equal [`DOCUMENT_FORMAT`].
    pub format: String,
    /// File format version ([`DOCUMENT_VERSION`] when written).
    pub version: u32,
    /// Protocol version that produced the file (diagnostics).
    #[serde(default)]
    pub protocol: u32,
    pub name: String,
    /// Display length unit (default `mm`). Omitted when millimeters, so
    /// existing files and default saves keep their exact shape. Geometry,
    /// program commands and parameter values inside the snapshot are always
    /// canonical millimeters/degrees.
    #[serde(default, skip_serializing_if = "LengthUnit::is_millimeter")]
    pub units: LengthUnit,
    /// Current parameter values, sorted by name.
    #[serde(default)]
    pub parameters: std::collections::BTreeMap<String, SavedParameter>,
    /// Modeling commands in execution order.
    #[serde(default)]
    pub program: Vec<Command>,
    /// Program steps that replay skips, by 0-based index. Kept sorted; an
    /// empty set is not written, so unchanged documents keep their shape.
    /// This is the **effective** set; `base_suppressed` is the base one.
    #[serde(default, skip_serializing_if = "std::collections::BTreeSet::is_empty")]
    pub suppressed: std::collections::BTreeSet<usize>,
    /// Named configurations (design-table rows). Empty for an ordinary
    /// document, which keeps existing files byte-identical.
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub configs: std::collections::BTreeMap<String, SavedConfig>,
    /// The configuration currently applied, if any.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub active_config: Option<String>,
    /// The base parameter values that configurations override. Only written
    /// when `configs` is non-empty; otherwise `parameters` is the base.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base_parameters: Option<std::collections::BTreeMap<String, SavedParameter>>,
    /// The base suppression set when a configuration is active.
    #[serde(default, skip_serializing_if = "std::collections::BTreeSet::is_empty")]
    pub base_suppressed: std::collections::BTreeSet<usize>,
    /// Named datum planes, axes and points, keyed by name.
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub datums: std::collections::BTreeMap<String, Datum>,
    /// Authoring source: the canonical recipe that produced this instance.
    /// Opening a document replays `program`; it never executes `source`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<SourceDoc>,
}

/// One parameter in a saved document: the engine stores the resolved value.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SavedParameter {
    pub value: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unit: Option<String>,
    /// The defining expression for a derived parameter. Present only for
    /// read-only derived values.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expression: Option<String>,
}

/// One saved configuration: overrides plus the program steps it suppresses.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SavedConfig {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    #[serde(default)]
    pub overrides: std::collections::BTreeMap<String, Scalar>,
    #[serde(default, skip_serializing_if = "std::collections::BTreeSet::is_empty")]
    pub suppressed: std::collections::BTreeSet<usize>,
}

/// A configuration as reported by `get_configs`: authored overrides plus the
/// fully resolved parameter values it would apply.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConfigInfo {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    /// Overrides exactly as authored (values may be expressions).
    pub overrides: std::collections::BTreeMap<String, Scalar>,
    /// Effective parameter values, including derived parameters.
    pub parameters: std::collections::BTreeMap<String, f64>,
    pub suppressed: Vec<usize>,
    pub active: bool,
}

/// One changed parameter between two configurations.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConfigParameterDiff {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub a: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub b: Option<f64>,
    #[serde(default, skip_serializing_if = "is_false")]
    pub derived: bool,
}

/// Difference between two configurations (or a configuration and the base).
/// Only differences are listed; `derived` marks a read-only value that moved
/// because an upstream parameter did.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConfigDiff {
    pub a: String,
    pub b: String,
    pub parameters: Vec<ConfigParameterDiff>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub suppressed_only_a: Vec<usize>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub suppressed_only_b: Vec<usize>,
}

/// The authoring script for a document: the durable source of truth. It rides
/// along in the saved `.wcad` so a handoff can recover the recipe; opening a
/// document never executes it.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SourceDoc {
    pub language: String,
    pub text: String,
}

/// Reference to a point (or a whole element) inside a sketch.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct SketchRef {
    /// Sketch element id (from add_sketch_line / add_sketch_circle /
    /// add_sketch_arc / add_sketch_spline).
    pub element: u64,
    /// Point index, interpreted per element kind:
    /// line `0` = start, `1` = end; circle `0` = center;
    /// arc `0` = center, `1` = start, `2` = end; spline `i` = point `i`.
    /// `None` = the whole element (its direction/radius, for whole-element
    /// constraints).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub point: Option<u8>,
}

/// Which relationship a constraint enforces.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ConstraintKind {
    Coincident,
    Horizontal,
    Vertical,
    Parallel,
    Perpendicular,
    Distance,
    Radius,
    Diameter,
    /// Two lines of equal length, or two circles/arcs of equal radius.
    Equal,
    /// Two circles/arcs share a center point.
    Concentric,
    /// Two points mirrored about a line (refs: point, point, whole line).
    Symmetric,
    /// The angle between two lines, in degrees (`value`).
    Angle,
    /// A point lies on the supporting line of a line element.
    PointOnLine,
    /// A line is tangent to a circle/arc, or two circles/arcs are externally
    /// tangent.
    Tangent,
}

impl ConstraintKind {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Coincident => "coincident",
            Self::Horizontal => "horizontal",
            Self::Vertical => "vertical",
            Self::Parallel => "parallel",
            Self::Perpendicular => "perpendicular",
            Self::Distance => "distance",
            Self::Radius => "radius",
            Self::Diameter => "diameter",
            Self::Equal => "equal",
            Self::Concentric => "concentric",
            Self::Symmetric => "symmetric",
            Self::Angle => "angle",
            Self::PointOnLine => "point_on_line",
            Self::Tangent => "tangent",
        }
    }

    /// How many scalar equations this constraint contributes to the solver.
    pub fn equations(&self) -> i64 {
        match self {
            Self::Coincident | Self::Concentric | Self::Symmetric => 2,
            _ => 1,
        }
    }
}

/// Which in-plane axis a revolve turns around.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RevolveAxis {
    /// The sketch's local X axis (profile revolves in the XZ plane).
    X,
    /// The sketch's local Y axis (profile revolves in the YZ plane).
    Y,
}

impl RevolveAxis {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::X => "x",
            Self::Y => "y",
        }
    }
}

/// A standard datum plane. Each is right-handed with the listed local axes,
/// so the sketch's local +Z is the extrusion direction:
///
/// * `xy` — X = world +X, Y = +Y, normal = +Z
/// * `xz` — X = world +X, Y = +Z, normal = -Y (the front view looks along +Y)
/// * `yz` — X = world +Y, Y = +Z, normal = +X
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DatumPlane {
    Xy,
    Xz,
    Yz,
}

impl DatumPlane {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Xy => "xy",
            Self::Xz => "xz",
            Self::Yz => "yz",
        }
    }
}

/// A named, world-space datum. Vectors may be expressions over document
/// parameters, so a datum follows the knobs like any other geometry.
///
/// Wire forms:
///
/// ```json
/// {"kind": "plane", "origin": [0,0,10], "normal": [0,0,1], "x_axis": [1,0,0]}
/// {"kind": "axis",  "origin": [0,0,0],  "direction": [0,0,1]}
/// {"kind": "point", "position": [10,20,0]}
/// ```
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum DatumKind {
    Plane {
        origin: SVec3,
        /// Non-zero plane normal (does not need to be unit length).
        normal: SVec3,
        /// In-plane X; derived from the normal when omitted (same rule as
        /// [`SketchPlane::Custom`]).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        x_axis: Option<SVec3>,
    },
    Axis {
        origin: SVec3,
        /// Non-zero axis direction.
        direction: SVec3,
    },
    Point { position: SVec3 },
}

/// A named datum plus its human-readable description.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Datum {
    #[serde(flatten)]
    pub kind: DatumKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
}

/// A resolved named datum, as reported by `get_datums`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DatumInfo {
    pub name: String,
    /// `plane`, `axis` or `point`.
    pub kind: String,
    /// Plane origin, axis origin or point position.
    pub origin: Vec3,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub normal: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub x_axis: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub direction: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
}

/// Where a new sketch plane sits, in world space.
///
/// Wire forms (externally tagged):
///
/// ```json
/// {"datum": {"plane": "xy", "offset": 5}}
/// {"custom": {"origin": [0,0,10], "normal": [0,0,1], "x_axis": [1,0,0]}}
/// {"face": {"entity": 1, "normal": [0,0,1], "near": [0,0,10]}}
/// ```
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SketchPlane {
    /// A standard datum plane, optionally offset along its normal.
    Datum {
        plane: DatumPlane,
        /// Offset along the plane normal (mm). May be an expression.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        offset: Option<Scalar>,
    },
    /// Any plane given by a world-space origin and normal. The sketch's
    /// local +X is derived (world +X projected onto the plane, or world +Y
    /// when the plane is nearly perpendicular to X) unless `x_axis` is
    /// given; it is projected onto the plane either way. All vector
    /// components may be expressions over document parameters.
    Custom {
        origin: SVec3,
        /// Non-zero plane normal (does not need to be unit length). May be
        /// expressions.
        normal: SVec3,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        x_axis: Option<SVec3>,
    },
    /// A planar face of an existing solid. The sketch normal is the face's
    /// outward normal, so a positive extrude adds material in front of the
    /// face and a negative one cuts into the body. The in-plane X follows
    /// the same world-axis rule as [`SketchPlane::Custom`] — a plane has no
    /// intrinsic X, so a rotated body still gets a stable, predictable one.
    /// A named datum plane defined with `set_datum`. The sketch's local +Z
    /// is the datum normal; local +X follows the datum's `x_axis` (or the
    /// custom-plane rule when it was omitted).
    Named { name: String },
    Face {
        entity: EntityId,
        /// World-space point used to pick between parallel faces with the
        /// same normal. The sketch origin is this point projected onto the
        /// chosen face plane; omit it to use the face's center. May be an
        /// expression, so the origin can follow a parameter.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        near: Option<SVec3>,
        /// Required outward normal of the face (world space). Omit to pick
        /// the largest matching face. May be expressions.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        normal: Option<SVec3>,
        /// Angular tolerance for `normal`, in degrees (default 1).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        angle_tol_deg: Option<f64>,
        /// What this face reference bound to when it was authored. Filled in
        /// by the engine on the first live run and compared on later
        /// replays. Omit it to bind on first use.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        expect: Option<RefExpect>,
    },
}

/// A world-space working plane for `section` and `project` (M22). Unlike a
/// sketch plane there is no face variant: a cut or projection needs a plane,
/// not a solid's surface reference.
///
/// Wire forms:
///
/// ```json
/// {"datum": {"plane": "xy", "offset": 5}}
/// {"custom": {"origin": [0,0,10], "normal": [0,0,1], "x_axis": [1,0,0]}}
/// ```
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WorkPlane {
    /// A standard datum plane, optionally offset along its normal.
    Datum {
        plane: DatumPlane,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        offset: Option<Scalar>,
    },
    /// A named datum plane defined with `set_datum`.
    Named { name: String },
    /// Any plane given by a world-space origin and normal. Components may be
    /// expressions over document parameters.
    Custom {
        origin: SVec3,
        /// Non-zero plane normal (does not need to be unit length).
        normal: SVec3,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        x_axis: Option<SVec3>,
    },
}

impl Default for WorkPlane {
    fn default() -> Self {
        Self::Datum { plane: DatumPlane::Xy, offset: None }
    }
}

/// The resolved placement of a sketch, reported in snapshots. Sketch-local
/// coordinates map to world as `origin + x_axis*x + (normal × x_axis)*y`;
/// `normal` is the extrude direction.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SketchPlaneFrame {
    pub origin: Vec3,
    pub normal: Vec3,
    pub x_axis: Vec3,
}

/// A 2D element of a sketch. Coordinates are sketch-local (mm); the
/// sketch entity's transform places them in 3D. `construction` elements are
/// solved and displayed but excluded from the extrudable profile.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum SketchElement {
    Line {
        id: u64,
        p1: [f64; 2],
        p2: [f64; 2],
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },
    Circle {
        id: u64,
        center: [f64; 2],
        radius: f64,
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },
    /// Counter-clockwise arc from `start_deg` to `end_deg` (degrees).
    Arc {
        id: u64,
        center: [f64; 2],
        radius: f64,
        start_deg: f64,
        end_deg: f64,
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },
    /// Interpolating Catmull-Rom spline through `points`.
    Spline {
        id: u64,
        points: Vec<[f64; 2]>,
        #[serde(default, skip_serializing_if = "is_false")]
        closed: bool,
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },
    /// Ellipse or elliptical arc. Angles are degrees in the ellipse's own
    /// frame (before `rotation_deg`). A full ellipse (`start_deg`/`end_deg`
    /// both absent or a 360° sweep) is a closed profile on its own; otherwise
    /// its endpoints connect like an arc.
    Ellipse {
        id: u64,
        center: [f64; 2],
        rx: f64,
        ry: f64,
        #[serde(default)]
        rotation_deg: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        start_deg: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        end_deg: Option<f64>,
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },
    /// A standalone point: a constraint handle with no area.
    Point {
        id: u64,
        point: [f64; 2],
        #[serde(default, skip_serializing_if = "is_false")]
        construction: bool,
    },
}

fn is_false(b: &bool) -> bool {
    !*b
}

fn is_zero(n: &usize) -> bool {
    *n == 0
}

/// One constraint as stored in the sketch (value already resolved).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SketchConstraint {
    pub id: u64,
    pub kind: ConstraintKind,
    pub refs: Vec<SketchRef>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub value: Option<f64>,
}

/// Solver status + contents of a sketch, as reported in snapshots.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SketchSnapshot {
    pub elements: Vec<SketchElement>,
    pub constraints: Vec<SketchConstraint>,
    /// Whether the solver satisfied every constraint.
    pub solved: bool,
    /// Worst remaining violation across constraints.
    pub residual: f64,
    /// Approximate degrees of freedom left (variables − equations).
    pub dof: i64,
    /// True when the constraint equations are redundant (rank deficient) even
    /// if a solution exists. The diagnostics name the constraints to remove.
    #[serde(default)]
    pub over_constrained: bool,
    /// Conflict diagnostics: unsatisfied or redundant constraints named by id,
    /// with the reason. Empty when the sketch is clean.
    #[serde(default)]
    pub diagnostics: Vec<String>,
    /// Resolved world-space plane: origin, outward normal (the extrude
    /// direction) and in-plane X. Derived from the entity transform.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plane: Option<SketchPlaneFrame>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParamInfo {
    pub name: String,
    pub value: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unit: Option<String>,
    /// True for a read-only derived parameter.
    #[serde(default, skip_serializing_if = "is_false")]
    pub derived: bool,
    /// The defining expression for a derived parameter.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expression: Option<String>,
}

/// Triangle mesh in entity-local space (millimeters). Geometry is baked
/// centered on the entity origin (boolean/import results are recentered on
/// their bbox center, which is stored in the entity's translation); world
/// placement comes from the entity transform.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Mesh {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
}

/// Axis-aligned bounding box, in millimeters.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Bbox {
    pub min: Vec3,
    pub max: Vec3,
}

/// A render-time pose override (see [`Command::RenderOffscreen`]). Each
/// provided component replaces that component of the entity's placement for
/// one render; omitted components keep the entity's current value.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RenderPose {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub translation: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotation_deg: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scale: Option<Vec3>,
}

/// JSON object keys are strings, so parse the entity-id keys explicitly
/// (serde's derived map visitor expects an integer token and rejects `"2"`).
fn deserialize_render_poses<'de, D>(
    deserializer: D,
) -> Result<Option<std::collections::BTreeMap<EntityId, RenderPose>>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let raw =
        Option::<std::collections::BTreeMap<String, RenderPose>>::deserialize(deserializer)?;
    let Some(raw) = raw else { return Ok(None) };
    let mut poses = std::collections::BTreeMap::new();
    for (key, pose) in raw {
        let id = key.parse::<EntityId>().map_err(|_| {
            serde::de::Error::custom(format!(
                "render pose key '{key}' is not a non-negative integer entity id"
            ))
        })?;
        if poses.insert(id, pose).is_some() {
            return Err(serde::de::Error::custom(format!(
                "duplicate render pose for entity {id}"
            )));
        }
    }
    Ok(Some(poses))
}

/// An entity's placement and world bounds, reported before/after a
/// `transform` so an unintended replacement is immediately visible.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EntityPose {
    pub translation: Vec3,
    pub rotation_deg: Vec3,
    pub scale: Vec3,
    /// Model matrix `T * Rz * Ry * Rx * S`, column-major.
    pub transform: Mat4,
    pub world_bbox: Bbox,
}

/// Cheap mesh summary used when `get_scene` omits raw mesh arrays.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshStats {
    pub verts: usize,
    pub tris: usize,
    /// Bounds of the entity-local mesh, before placement transform.
    pub local_bbox: Option<Bbox>,
}

/// Everything a renderer needs to draw one entity.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EntitySnapshot {
    pub id: EntityId,
    pub name: String,
    pub translation: Vec3,
    pub rotation_deg: Vec3,
    pub scale: Vec3,
    /// Model matrix `T * Rz * Ry * Rx * S`, column-major.
    pub transform: Mat4,
    /// Bounds of the mesh **after** `transform`, i.e. world space. The
    /// `mesh.positions` inside are local; trust this for placement and size.
    /// Boolean/import results recenter the local mesh on its own bbox center
    /// (stored in `translation`), so the local box is centered near the
    /// origin while `world_bbox` already includes rotation and scale.
    pub world_bbox: Bbox,
    pub color: Rgba,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh: Option<Mesh>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_stats: Option<MeshStats>,
    /// For sketch entities: elements, constraints and solver status. The
    /// `mesh` of a sketch holds display ribbons, not printable geometry.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sketch: Option<SketchSnapshot>,
    /// For a solid placed by `add_instance`: the owning instance id. The
    /// instance moves every entity that shares it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub instance: Option<u64>,
    /// For a part member: the part name it was replayed from.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part: Option<String>,
    /// Derived display state: true when this entity is a consumed operand of
    /// an existing Boolean (or a sketch that only feeds consumed solids).
    /// Hidden entities stay in the document and replay; render, validate,
    /// pick, orientation, measurement and default exports skip them unless
    /// they are named explicitly (or `include_hidden` is set).
    #[serde(default, skip_serializing_if = "is_false")]
    pub hidden: bool,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn add_box(doc: DocId) -> Command {
        Command::AddBox {
            doc,
            name: "box".into(),
            center: [
                Scalar::Number(0.0),
                Scalar::Number(0.0),
                Scalar::Number(0.0),
            ],
            size: [
                Scalar::Number(1.0),
                Scalar::Number(1.0),
                Scalar::Number(1.0),
            ],
            color: None,
        }
    }

    #[test]
    fn modeling_commands_carry_a_document() {
        // The constructors make this structural (`CommandMeta::modeling`
        // takes a DocId); the test guards the contract callers rely on.
        let commands = [
            add_box(3),
            Command::SetMaterial {
                doc: 4,
                entity: 1,
                material: "pla".into(),
                density_g_cm3: None,
                cost_per_kg: None,
            },
            Command::Transform {
                doc: 5,
                entity: 1,
                translation: None,
                rotation_deg: None,
                scale: None,
                compose: false,
            pivot: None,
            },
            Command::Extrude {
                doc: 6,
                sketch: 1,
                distance: Scalar::Number(2.0),
                name: None,
                color: None,
            },
        ];
        for command in &commands {
            assert!(command.is_modeling(), "{command:?}");
            assert!(command.is_mutating(), "{command:?}");
            assert!(command.doc().is_some(), "{command:?}");
        }
    }

    #[test]
    fn set_material_and_arrange_are_mutations() {
        // These were the two silently omitted from the server's hand-written
        // list; modeling classification now makes SetMaterial automatic.
        let material = Command::SetMaterial {
            doc: 1,
            entity: 1,
            material: "petg".into(),
            density_g_cm3: None,
            cost_per_kg: None,
        };
        assert!(material.is_mutating());

        let arrange = Command::Arrange {
            doc: 1,
            entities: None,
            bed_width_mm: None,
            bed_height_mm: None,
            spacing_mm: None,
            center: None,
        };
        assert!(arrange.is_mutating());
        assert!(!arrange.is_modeling());
    }

    #[test]
    fn document_lifecycle_and_queries_classify_correctly() {
        let create = Command::CreateDocument { name: "a".into(), doc: Some(9), units: None };
        assert!(create.is_mutating());
        // The requested id is not an addressed document.
        assert_eq!(create.doc(), None);

        let open = Command::OpenDocument { path: "/tmp/a.wcad".into(), name: None };
        assert!(open.is_mutating());
        assert_eq!(open.doc(), None);

        let save = Command::SaveDocument {
            doc: 1,
            path: "/tmp/a.wcad".into(),
            source: None,
        };
        assert!(!save.is_mutating());
        assert_eq!(save.doc(), Some(1));
    }

    #[test]
    fn batch_reports_the_first_nested_document() {
        let batch = Command::Batch {
            commands: vec![
                Command::Initialize,
                add_box(9),
                Command::GetScene { doc: 9, include_meshes: true, include_hidden: true, since: None },
            ],
            atomic: false,
        };
        assert_eq!(batch.doc(), Some(9));
        assert!(batch.is_mutating());
        assert!(!batch.is_modeling());
    }

    #[test]
    fn set_doc_rebinds_nested_batch_commands() {
        let mut batch = Command::Batch {
            commands: vec![
                add_box(1),
                Command::Batch {
                    commands: vec![Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }],
                    atomic: true,
                },
            ],
            atomic: false,
        };
        batch.set_doc(7);
        assert_eq!(batch.doc(), Some(7));
        let Command::Batch { commands, .. } = &batch else { unreachable!() };
        assert_eq!(commands[0].doc(), Some(7));
        match &commands[1] {
            Command::Batch { commands, .. } => assert_eq!(commands[0].doc(), Some(7)),
            other => panic!("expected nested batch, got {other:?}"),
        }
    }

    #[test]
    fn tags_match_the_serialized_wire_method() {
        let commands = [
            add_box(1),
            Command::ExportDrawing {
                doc: 1,
                path: "/tmp/a.svg".into(),
                format: DrawingFormat::Svg,
                views: None,
                scale: None,
                hidden_lines: None,
                dimensions: None,
                balloons: None,
                bom: None,
                title: None,
                annotations: None,
                revisions: None,
                sheets: None,
                config: None,
            },
            Command::Export3mf { doc: 1, path: "/tmp/a.3mf".into(), entities: None, config: None },
            Command::ExportDxf {
                doc: 1,
                path: "/tmp/a.dxf".into(),
                entities: None,
                curves: CurveMode::Elements,
            },
            Command::ExportSvg {
                doc: 1,
                path: "/tmp/a.svg".into(),
                entities: None,
                curves: CurveMode::Elements,
            },
            Command::ExportStep { doc: 1, path: "/tmp/a.step".into(), entities: None, config: None },
            Command::ListDocuments,
        ];
        for command in &commands {
            let value = serde_json::to_value(command).expect("command serializes");
            assert_eq!(
                value.get("method").and_then(|m| m.as_str()),
                Some(command.tag()),
                "{command:?}"
            );
        }
    }

    #[test]
    fn drawing_views_accept_names_and_show_the_accepted_shape_on_error() {
        let command: Command = serde_json::from_str(
            r#"{"method":"export_drawing","doc":1,"path":"/tmp/a.svg",
                "views":["front",{"view":"top","dimensions":false},{"kind":"right"}]}"#,
        )
        .expect("plain view names parse");
        let Command::ExportDrawing { views: Some(views), .. } = command else {
            panic!("expected export_drawing");
        };
        assert_eq!(views.len(), 3);
        assert_eq!(views[0].view, ViewKind::Front);
        assert_eq!(views[1].view, ViewKind::Top);
        assert_eq!(views[1].dimensions, Some(false));
        assert_eq!(views[2].view, ViewKind::Right);

        for bad in [
            r#"{"method":"export_drawing","doc":1,"path":"/tmp/a.svg","views":["sideways"]}"#,
            r#"{"method":"export_drawing","doc":1,"path":"/tmp/a.svg","views":[42]}"#,
            r#"{"method":"export_drawing","doc":1,"path":"/tmp/a.svg","views":[{"view":"front","at":"oops"}]}"#,
        ] {
            let err = serde_json::from_str::<Command>(bad)
                .expect_err("invalid view");
            let message = err.to_string();
            assert!(
                message.contains(r#"{"view":"front""#),
                "error should show the accepted object shape: {message}"
            );
            assert!(
                message.contains("\"front\""),
                "error should list accepted view names: {message}"
            );
        }
    }

    #[test]
    fn the_mcp_manifest_is_embedded_and_complete() {
        let manifest = mcp_manifest();
        assert_eq!(manifest["manifest_version"], 1);
        assert!(
            manifest["instructions"]
                .as_str()
                .is_some_and(|text| !text.is_empty())
        );

        let tools = manifest["tools"].as_array().expect("tools array");
        let names: Vec<&str> = tools
            .iter()
            .map(|tool| tool["name"].as_str().expect("tool name"))
            .collect();
        assert_eq!(
            names,
            [
                "wright_help",
                "wright_execute",
                "wright_scene",
                "wright_render"
            ]
        );
        for tool in tools {
            assert!(
                tool["description"]
                    .as_str()
                    .is_some_and(|text| !text.is_empty())
            );
            assert!(tool["inputSchema"].is_object(), "{tool:?}");
            assert!(
                matches!(
                    tool["handler"].as_str(),
                    Some("help" | "execute" | "scene" | "render")
                ),
                "{tool:?}"
            );
        }

        let help = &manifest["help"];
        assert!(help["index"].as_str().is_some_and(|text| !text.is_empty()));
        assert!(!help["topics"].as_array().expect("topics").is_empty());
        assert!(
            help["guides"]["start"]
                .as_str()
                .is_some_and(|text| text.starts_with("WRIGHT: START HERE"))
        );
    }

    #[test]
    fn transform_defaults_to_replace_and_omits_compose_when_false() {
        let old: Command =
            serde_json::from_str(r#"{"method":"transform","doc":1,"entity":2,"translation":[1,2,3]}"#)
                .expect("legacy transform parses");
        match &old {
            Command::Transform { compose, .. } => assert!(!*compose),
            other => panic!("unexpected command {other:?}"),
        }
        let value = serde_json::to_value(&old).expect("serializes");
        assert!(value.get("compose").is_none(), "{value}");
        let composed: Command = serde_json::from_str(
            r#"{"method":"transform","doc":1,"entity":2,"rotation_deg":[0,0,90],"compose":true}"#,
        )
        .expect("compose parses");
        match composed {
            Command::Transform { compose, .. } => assert!(compose),
            other => panic!("unexpected command {other:?}"),
        }
    }

    #[test]
    fn render_offscreen_accepts_entity_filter_and_pose_overrides() {
        let command: Command = serde_json::from_str(
            r#"{"method":"render_offscreen","doc":1,"entities":[2,3],
                "poses":{"2":{"translation":[1,2,3]},
                         "3":{"rotation_deg":[0,0,90],"scale":[1,1,1]}}}"#,
        )
        .expect("render overrides parse");
        let value = serde_json::to_value(&command).expect("render overrides serialize");
        assert_eq!(
            value["poses"]["2"]["translation"],
            serde_json::json!([1.0, 2.0, 3.0])
        );
        assert_eq!(
            value["poses"]["3"]["rotation_deg"],
            serde_json::json!([0.0, 0.0, 90.0])
        );
        match command {
            Command::RenderOffscreen { entities, poses, .. } => {
                assert_eq!(entities, Some(vec![2, 3]));
                let poses = poses.expect("poses parsed");
                assert_eq!(poses[&2].translation, Some([1.0, 2.0, 3.0]));
                assert_eq!(poses[&2].rotation_deg, None);
                assert_eq!(poses[&3].rotation_deg, Some([0.0, 0.0, 90.0]));
                assert_eq!(poses[&3].scale, Some([1.0, 1.0, 1.0]));
            },
            other => panic!("unexpected command {other:?}"),
        }

        let mut poses = std::collections::BTreeMap::new();
        poses.insert(
            2,
            RenderPose {
                translation: Some([4.0, 5.0, 6.0]),
                rotation_deg: None,
                scale: None,
            },
        );
        let result = serde_json::to_value(CommandResult::Rendered {
            doc: 1,
            width: 10,
            height: 10,
            png_base64: String::new(),
            path: None,
            entities: Some(vec![2]),
            poses: Some(poses),
        })
        .expect("render result serializes");
        assert_eq!(
            result["rendered"]["poses"]["2"]["translation"],
            serde_json::json!([4.0, 5.0, 6.0])
        );
        assert_eq!(result["rendered"]["entities"], serde_json::json!([2]));
        match serde_json::from_value::<CommandResult>(result).expect("render result round-trips") {
            CommandResult::Rendered { entities, poses, .. } => {
                assert_eq!(entities, Some(vec![2]));
                assert_eq!(poses.unwrap()[&2].translation, Some([4.0, 5.0, 6.0]));
            },
            other => panic!("unexpected result {other:?}"),
        }

        let plain: Command = serde_json::from_str(
            r#"{"method":"render_offscreen","doc":1}"#,
        )
        .expect("plain render parses");
        match plain {
            Command::RenderOffscreen { entities, poses, .. } => {
                assert!(entities.is_none());
                assert!(poses.is_none());
            },
            other => panic!("unexpected command {other:?}"),
        }
    }

    #[test]
    fn hole_face_selector_is_optional_and_round_trips() {
        let old: Command = serde_json::from_str(
            r#"{"method":"hole","doc":1,"entity":2,"center":[0,0,5],"normal":[0,0,1],"diameter":4}"#,
        )
        .expect("legacy hole parses");
        match &old {
            Command::Hole { face, .. } => assert!(face.is_none()),
            other => panic!("unexpected command {other:?}"),
        }
        let value = serde_json::to_value(&old).expect("serializes");
        assert!(value.get("face").is_none(), "{value}");

        let selected: Command = serde_json::from_str(
            r#"{"method":"hole","doc":1,"entity":2,"center":[0,5,0],"normal":[0,1,0],"diameter":4,"face":{"entity":2,"normal":[0,1,0],"near":[6,5,0]}}"#,
        )
        .expect("explicit face parses");
        match selected {
            Command::Hole { face: Some(f), .. } => {
                assert_eq!(f.entity, 2);
                assert_eq!(f.near, [6.0, 5.0, 0.0]);
            },
            other => panic!("unexpected command {other:?}"),
        }
    }

    #[test]
    fn get_scene_projection_flags_default_true_and_parse_false() {
        let legacy: Command =
            serde_json::from_str(r#"{"method":"get_scene","doc":1}"#).expect("legacy parses");
        match legacy {
            Command::GetScene { doc, include_meshes, include_hidden, since } => {
                assert_eq!(doc, 1);
                assert!(include_meshes);
                assert!(include_hidden);
                assert!(since.is_none());
            },
            other => panic!("unexpected command {other:?}"),
        }

        let projected: Command = serde_json::from_str(
            r#"{"method":"get_scene","doc":2,"include_meshes":false,"include_hidden":false}"#,
        )
        .expect("projected parses");
        match projected {
            Command::GetScene { doc, include_meshes, include_hidden, since } => {
                assert_eq!(doc, 2);
                assert!(!include_meshes);
                assert!(!include_hidden);
                assert!(since.is_none());
            },
            other => panic!("unexpected command {other:?}"),
        }

        let delta: Command = serde_json::from_str(
            r#"{"method":"get_scene","doc":3,"since":17}"#,
        )
        .expect("delta parses");
        match delta {
            Command::GetScene { doc, since, .. } => {
                assert_eq!(doc, 3);
                assert_eq!(since, Some(17));
            },
            other => panic!("unexpected command {other:?}"),
        }
    }

    #[test]
    fn scene_delta_fields_are_additive_and_old_payloads_still_parse() {
        let delta = CommandResult::Scene {
            doc: 1,
            entities: Vec::new(),
            units: LengthUnit::Millimeter,
            revision: Some(4),
            delta: true,
            removed: vec![2, 3],
        };
        let value = serde_json::to_value(&delta).unwrap();
        assert_eq!(value["scene"]["revision"], 4);
        assert_eq!(value["scene"]["delta"], true);
        assert_eq!(value["scene"]["removed"], serde_json::json!([2, 3]));

        let full = CommandResult::Scene {
            doc: 1,
            entities: Vec::new(),
            units: LengthUnit::Millimeter,
            revision: Some(0),
            delta: false,
            removed: Vec::new(),
        };
        let value = serde_json::to_value(&full).unwrap();
        assert_eq!(value["scene"]["revision"], 0);
        assert!(value["scene"].get("delta").is_none());
        assert!(value["scene"].get("removed").is_none());

        let old: CommandResult =
            serde_json::from_value(serde_json::json!({"scene": {"doc": 1, "entities": []}}))
                .expect("old scene parses");
        match old {
            CommandResult::Scene { revision, delta, removed, .. } => {
                assert_eq!(revision, None);
                assert!(!delta);
                assert!(removed.is_empty());
            },
            other => panic!("unexpected result {other:?}"),
        }
    }

    #[test]
    fn entity_snapshot_mesh_and_stats_are_mutually_exclusive_on_the_wire() {
        let base = EntitySnapshot {
            id: 4,
            name: "box".into(),
            translation: [1.0, 2.0, 3.0],
            rotation_deg: [0.0; 3],
            scale: [1.0; 3],
            transform: [[0.0; 4]; 4],
            world_bbox: Bbox { min: [0.0; 3], max: [1.0; 3] },
            color: [1.0, 0.0, 0.0, 1.0],
            mesh: Some(Mesh {
                positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 2.0, 0.0]],
                normals: vec![[0.0, 0.0, 1.0]; 3],
                indices: vec![0, 1, 2],
            }),
            mesh_stats: None,
            sketch: None,
            instance: None,
            part: None,
            hidden: false,
        };
        let full = serde_json::to_value(&base).unwrap();
        assert!(full.get("mesh").is_some(), "{full}");
        assert!(full.get("mesh_stats").is_none(), "{full}");

        let summary = EntitySnapshot {
            mesh: None,
            mesh_stats: Some(MeshStats {
                verts: 3,
                tris: 1,
                local_bbox: Some(Bbox { min: [0.0, 0.0, 0.0], max: [1.0, 2.0, 0.0] }),
            }),
            ..base
        };
        let value = serde_json::to_value(&summary).unwrap();
        assert!(value.get("mesh").is_none(), "{value}");
        assert_eq!(value["mesh_stats"]["verts"], 3);
        assert_eq!(value["mesh_stats"]["tris"], 1);
        assert_eq!(value["mesh_stats"]["local_bbox"]["max"], serde_json::json!([1.0, 2.0, 0.0]));
        // Metadata stays identical in both projections.
        for key in ["id", "name", "translation", "rotation_deg", "scale", "transform", "world_bbox", "color"] {
            assert_eq!(full[key], value[key], "field {key} drifted");
        }
    }

    #[test]
    fn mcp_manifest_is_a_document_free_query() {
        let command: Command =
            serde_json::from_str(r#"{"method":"mcp_manifest"}"#).expect("command parses");
        assert_eq!(command.tag(), "mcp_manifest");
        assert_eq!(command.doc(), None);
        assert!(!command.is_mutating());
    }
}
