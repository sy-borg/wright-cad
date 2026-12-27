//! Multi-view engineering drawings.
//!
//! This is the *drawing* side of M19, distinct from the sketch-local 2D
//! exports in [`crate::drawing`]. It projects world geometry onto
//! orthographic (and one isometric) views, removes hidden lines, dimensions
//! each view's overall size, and can add part balloons, a BOM table and a
//! title block.
//!
//! Design choices worth knowing:
//!
//! * **Feature + silhouette edges.** A triangle mesh has no faces, so edges
//!   are rebuilt by welding vertices, pairing triangles, and keeping edges
//!   whose dihedral angle exceeds a threshold — plus edges where the two
//!   adjacent faces face opposite directions *for this view* (the silhouette
//!   of a cylinder). Boundary edges of an open mesh are drawn too.
//! * **Hidden lines are sampled.** Each candidate edge is sampled along its
//!   length and every sample is depth-tested against a deterministic 2D grid
//!   of projected triangles. Runs of visible samples become solid polylines,
//!   runs of occluded samples become dashed ones. Sampling is coarse enough
//!   to stay fast and fine enough for a readable sheet.
//! * **Sheet millimeters.** Coordinates are millimeters, `scale` scales the
//!   geometry on the sheet, and dimension text always reports the real model
//!   length. Nothing random, no timestamps: identical scenes produce
//!   identical bytes.
//!
//! The resulting [`Drawing`] is handed to the existing SVG/DXF writers, so
//! both formats share styling, layer names and number formatting.

use std::collections::{BTreeMap, BTreeSet};

use wright_protocol::{
    CommandResult, DocId, DrawingAnnotation, DrawingFormat, DrawingRevision, DrawingSheetSpec,
    DrawingViewSpec, LengthUnit, Mat4, Vec3, ViewKind,
};

use crate::drawing::{self, Curve, CurveKind, Drawing, Role};
use crate::mat4;
use crate::primitives;
use crate::vecmath::{cross, dot, normalize_finite as normalize};
use crate::{assembly, meshutil, Document, Error, Result};

/// Everything the sheet builder needs from an export command.
pub struct SheetOptions<'a> {
    pub title: Option<&'a str>,
    pub views: Option<&'a [DrawingViewSpec]>,
    pub scale: Option<f64>,
    pub hidden_lines: Option<bool>,
    pub dimensions: Option<bool>,
    pub balloons: Option<bool>,
    pub bom: Option<bool>,
    pub annotations: &'a [DrawingAnnotation],
    pub revisions: &'a [DrawingRevision],
}

const SHARP_DEG: f64 = 30.0;
const VIEW_GAP: f64 = 26.0;
const DIM_OFFSET: f64 = 12.0;
const MARGIN: f64 = 14.0;
const TITLE_W: f64 = 120.0;
const TITLE_H: f64 = 26.0;
/// Revision table columns: rev, description, date, approved. The approved
/// column must fit its header: the PDF writer uses Helvetica, whose uppercase
/// advance (~0.7 em) is wider than the 0.6 em estimate used for SVG and
/// bounds, so the old 16 mm column let "APPROVED" run past the border.
const REVISION_COLS: [f64; 4] = [12.0, 60.0, 20.0, 20.0];
const REVISION_HEADERS: [&str; 4] = ["REV", "DESCRIPTION", "DATE", "APPROVED"];
const TABLE_TEXT_H: f64 = 2.8;
const TABLE_TEXT_INSET: f64 = 1.5;

// --- projection frames --------------------------------------------------------

#[derive(Debug, Clone, Copy)]
struct Frame {
    /// Viewing direction (from the camera into the scene).
    dir: Vec3,
    right: Vec3,
    up: Vec3,
}

impl Frame {
    fn uv(&self, p: Vec3) -> [f64; 2] {
        [dot(p, self.right), dot(p, self.up)]
    }

    fn depth(&self, p: Vec3) -> f64 {
        dot(p, self.dir)
    }
}

fn frame(kind: ViewKind) -> Option<Frame> {
    let (dir, up_world) = match kind {
        ViewKind::Front => ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        ViewKind::Back => ([0.0, -1.0, 0.0], [0.0, 0.0, 1.0]),
        // Third-angle: the top view above the front has the front face at
        // its bottom edge, so screen up is +Y.
        ViewKind::Top => ([0.0, 0.0, -1.0], [0.0, 1.0, 0.0]),
        ViewKind::Bottom => ([0.0, 0.0, 1.0], [0.0, -1.0, 0.0]),
        // The right view's left edge is the front face, so screen right is +Y.
        ViewKind::Right => ([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        ViewKind::Left => ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        ViewKind::Iso => ([-1.0, 1.0, -1.0], [0.0, 0.0, 1.0]),
        ViewKind::Section | ViewKind::Detail | ViewKind::Auxiliary => return None,
    };
    Some(frame_from(dir, up_world))
}

fn frame_from(dir: Vec3, up_world: Vec3) -> Frame {
    let dir = normalize(dir);
    let mut up_world = normalize(up_world);
    // A vertical view (e.g. a section along +Z) cannot use +Z as its up
    // vector; fall back to +Y, then +X, deterministically.
    if dot(up_world, dir).abs() > 0.999 {
        up_world = if dot([0.0, 1.0, 0.0], dir).abs() < 0.999 {
            [0.0, 1.0, 0.0]
        } else {
            [1.0, 0.0, 0.0]
        };
    }
    let dir = if dir == [0.0; 3] { [0.0, 1.0, 0.0] } else { dir };
    let mut right = normalize(cross(dir, up_world));
    if right == [0.0; 3] {
        right = [1.0, 0.0, 0.0];
    }
    let up = normalize(cross(right, dir));
    Frame { dir, right, up }
}

// --- world geometry -----------------------------------------------------------

struct WorldItem {
    entity: u64,
    instance: Option<u64>,
    positions: Vec<Vec3>,
    indices: Vec<u32>,
    topo: Topo,
}

/// One face-on hole collected while dimensioning a view.
struct Hole {
    uv: [f64; 2],
    radius: f64,
    through: bool,
    depth: f64,
}

#[derive(Debug)]
struct Topo {
    /// Welded positions. `tris` and `edges` index this array, not the
    /// entity's original (crease-duplicated) vertex buffer.
    positions: Vec<Vec3>,
    tris: Vec<[u32; 3]>,
    edges: Vec<TopoEdge>,
}

#[derive(Debug, Clone, Copy)]
struct TopoEdge {
    a: u32,
    b: u32,
    n1: Vec3,
    n2: Vec3,
    /// Triangles that use this edge, including zero-area seam triangles.
    count: usize,
    /// Non-degenerate face normals available (0, 1 or 2). A degenerate
    /// neighbour still closes the edge pairing so the seam does not become a
    /// false boundary.
    normals: usize,
}

fn build_topo(positions: &[Vec3], indices: &[u32]) -> Topo {
    // Weld by exact f32 bits: the same rule the boolean kernel and sharp-edge
    // extraction use, so a seam does not become a false boundary.
    let mut map: BTreeMap<[u32; 3], u32> = BTreeMap::new();
    let mut welded: Vec<Vec3> = Vec::new();
    let mut remap: Vec<u32> = Vec::with_capacity(positions.len());
    for p in positions {
        let key = [
            (p[0] as f32).to_bits(),
            (p[1] as f32).to_bits(),
            (p[2] as f32).to_bits(),
        ];
        let next = welded.len() as u32;
        let id = *map.entry(key).or_insert_with(|| {
            welded.push(*p);
            next
        });
        remap.push(id);
    }

    let mut tris = Vec::new();
    struct EdgeRec {
        count: usize,
        normals: Vec<Vec3>,
    }
    let mut edges: BTreeMap<(u32, u32), EdgeRec> = BTreeMap::new();
    for tri in indices.chunks_exact(3) {
        let (i0, i1, i2) = (
            remap[tri[0] as usize],
            remap[tri[1] as usize],
            remap[tri[2] as usize],
        );
        if i0 == i1 || i1 == i2 || i2 == i0 {
            continue;
        }
        let p = [
            welded[i0 as usize],
            welded[i1 as usize],
            welded[i2 as usize],
        ];
        let n = normalize(cross(
            [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]],
            [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]],
        ));
        let degenerate = dot(n, n) < 0.5;
        if !degenerate {
            // Hidden-line tests use real faces only; zero-area slivers add
            // nothing to the image.
            tris.push([i0, i1, i2]);
        }
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            let key = if a < b { (a, b) } else { (b, a) };
            let entry = edges.entry(key).or_insert(EdgeRec {
                count: 0,
                normals: Vec::new(),
            });
            entry.count += 1;
            if !degenerate && entry.normals.len() < 2 {
                entry.normals.push(n);
            }
        }
    }

    let edges = edges
        .into_iter()
        .map(|((a, b), rec)| TopoEdge {
            a,
            b,
            n1: rec.normals.first().copied().unwrap_or([0.0; 3]),
            n2: rec.normals.get(1).copied().unwrap_or([0.0; 3]),
            count: rec.count,
            normals: rec.normals.len(),
        })
        .collect();
    Topo {
        positions: welded,
        tris,
        edges,
    }
}

fn collect_items(d: &Document) -> Result<Vec<WorldItem>> {
    let hidden = d.hidden_entities();
    let mut out = Vec::new();
    for e in d.entities().values() {
        if hidden.contains(&e.id)
            || matches!(e.shape, crate::Shape::Sketch { .. })
            || e.mesh.positions.is_empty()
        {
            continue;
        }
        let model: Mat4 = e.transform();
        meshutil::validate_export_mesh(
            &e.mesh,
            &model,
            &format!("entity '{}'", e.name.trim()),
        )?;
        let positions: Vec<Vec3> = e
            .mesh
            .positions
            .iter()
            .map(|&p| {
                let w = mat4::transform_point(&model, p);
                [w[0] as f64, w[1] as f64, w[2] as f64]
            })
            .collect();
        let topo = build_topo(&positions, &e.mesh.indices);
        if topo.tris.is_empty() {
            continue;
        }
        let instance = match &e.shape {
            crate::Shape::PartMember { instance, .. } => Some(*instance),
            _ => None,
        };
        out.push(WorldItem {
            entity: e.id,
            instance,
            positions,
            indices: e.mesh.indices.clone(),
            topo,
        });
    }
    Ok(out)
}

// --- hidden-line removal ------------------------------------------------------

struct ProjectedTri {
    uv: [[f64; 2]; 3],
    depth: [f64; 3],
}

struct Grid {
    lo: [f64; 2],
    cell: f64,
    nx: usize,
    ny: usize,
    cells: Vec<Vec<u32>>,
}

impl Grid {
    fn build(tris: &[ProjectedTri]) -> Grid {
        let mut lo = [f64::MAX; 2];
        let mut hi = [f64::MIN; 2];
        for t in tris {
            for p in t.uv {
                lo[0] = lo[0].min(p[0]);
                lo[1] = lo[1].min(p[1]);
                hi[0] = hi[0].max(p[0]);
                hi[1] = hi[1].max(p[1]);
            }
        }
        if !lo[0].is_finite() {
            return Grid {
                lo: [0.0; 2],
                cell: 1.0,
                nx: 1,
                ny: 1,
                cells: vec![Vec::new()],
            };
        }
        let extent = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(1.0);
        let cell = (extent / 160.0).max(0.5);
        let nx = (((hi[0] - lo[0]) / cell).floor() as usize + 1).max(1);
        let ny = (((hi[1] - lo[1]) / cell).floor() as usize + 1).max(1);
        let mut cells = vec![Vec::new(); nx * ny];
        for (i, t) in tris.iter().enumerate() {
            let mut tlo = [f64::MAX; 2];
            let mut thi = [f64::MIN; 2];
            for p in t.uv {
                tlo[0] = tlo[0].min(p[0]);
                tlo[1] = tlo[1].min(p[1]);
                thi[0] = thi[0].max(p[0]);
                thi[1] = thi[1].max(p[1]);
            }
            let x0 = (((tlo[0] - lo[0]) / cell).floor().max(0.0) as usize).min(nx - 1);
            let x1 = (((thi[0] - lo[0]) / cell).floor().max(0.0) as usize).min(nx - 1);
            let y0 = (((tlo[1] - lo[1]) / cell).floor().max(0.0) as usize).min(ny - 1);
            let y1 = (((thi[1] - lo[1]) / cell).floor().max(0.0) as usize).min(ny - 1);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    cells[y * nx + x].push(i as u32);
                }
            }
        }
        Grid {
            lo,
            cell,
            nx,
            ny,
            cells,
        }
    }

    fn cell_of(&self, p: [f64; 2]) -> (usize, usize) {
        let x = (((p[0] - self.lo[0]) / self.cell).floor().max(0.0) as usize).min(self.nx - 1);
        let y = (((p[1] - self.lo[1]) / self.cell).floor().max(0.0) as usize).min(self.ny - 1);
        (x, y)
    }

    fn candidates(&self, p: [f64; 2]) -> &[u32] {
        let (x, y) = self.cell_of(p);
        &self.cells[y * self.nx + x]
    }
}

/// Barycentric coverage of a projected point. Returns the three weights when
/// the point is inside (with a small tolerance for samples on an edge).
fn barycentric(t: &ProjectedTri, p: [f64; 2]) -> Option<[f64; 3]> {
    let a = t.uv[0];
    let b = t.uv[1];
    let c = t.uv[2];
    let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    if area.abs() < 1e-12 {
        return None;
    }
    let w0 = ((b[0] - p[0]) * (c[1] - p[1]) - (b[1] - p[1]) * (c[0] - p[0])) / area;
    let w1 = ((c[0] - p[0]) * (a[1] - p[1]) - (c[1] - p[1]) * (a[0] - p[0])) / area;
    let w2 = 1.0 - w0 - w1;
    let eps = -1e-9;
    if w0 >= eps && w1 >= eps && w2 >= eps {
        Some([w0, w1, w2])
    } else {
        None
    }
}

/// A cutting plane for a section view: keep the half-space
/// `dot(p - origin, normal) >= 0`.
#[derive(Debug, Clone, Copy)]
struct CutPlane {
    origin: Vec3,
    normal: Vec3,
}

impl CutPlane {
    fn signed(&self, p: Vec3) -> f64 {
        dot([p[0] - self.origin[0], p[1] - self.origin[1], p[2] - self.origin[2]], self.normal)
    }
}

/// Sutherland-Hodgman clip of one triangle against a cutting plane, emitted
/// as a fan of at most two triangles.
fn clip_triangle(p: [Vec3; 3], cut: Option<CutPlane>) -> Vec<[Vec3; 3]> {
    let Some(cut) = cut else {
        return vec![p];
    };
    let d = [cut.signed(p[0]), cut.signed(p[1]), cut.signed(p[2])];
    let eps = 1e-9;
    let mut poly: Vec<Vec3> = Vec::with_capacity(4);
    for i in 0..3 {
        let j = (i + 1) % 3;
        let inside_i = d[i] >= -eps;
        let inside_j = d[j] >= -eps;
        if inside_i {
            poly.push(p[i]);
        }
        if inside_i != inside_j {
            let t = d[i] / (d[i] - d[j]);
            poly.push([
                p[i][0] + (p[j][0] - p[i][0]) * t,
                p[i][1] + (p[j][1] - p[i][1]) * t,
                p[i][2] + (p[j][2] - p[i][2]) * t,
            ]);
        }
    }
    if poly.len() < 3 {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(poly.len() - 2);
    for i in 1..poly.len() - 1 {
        out.push([poly[0], poly[i], poly[i + 1]]);
    }
    out
}

/// Clip a segment to the kept half-space, returning the clipped endpoints.
fn clip_segment(a: Vec3, b: Vec3, cut: Option<CutPlane>) -> Option<(Vec3, Vec3)> {
    let Some(cut) = cut else {
        return Some((a, b));
    };
    let da = cut.signed(a);
    let db = cut.signed(b);
    let eps = 1e-9;
    let (mut a, mut b) = (a, b);
    if da < -eps && db < -eps {
        return None;
    }
    if da < -eps {
        let t = da / (da - db);
        a = [
            a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t,
        ];
    } else if db < -eps {
        let t = db / (db - da);
        b = [
            b[0] + (a[0] - b[0]) * t,
            b[1] + (a[1] - b[1]) * t,
            b[2] + (a[2] - b[2]) * t,
        ];
    }
    Some((a, b))
}

/// The triangle/plane intersection segments that form the cut face.
fn section_segments(items: &[WorldItem], cut: CutPlane) -> Vec<([f64; 3], [f64; 3])> {
    let mut out: Vec<([f64; 3], [f64; 3])> = Vec::new();
    let eps = 1e-9;
    for item in items {
        for tri in &item.topo.tris {
            let p = [
                item.topo.positions[tri[0] as usize],
                item.topo.positions[tri[1] as usize],
                item.topo.positions[tri[2] as usize],
            ];
            let d = [cut.signed(p[0]), cut.signed(p[1]), cut.signed(p[2])];
            let mut hits: Vec<Vec3> = Vec::new();
            for (i, j) in [(0, 1), (1, 2), (2, 0)] {
                if (d[i] > eps && d[j] < -eps) || (d[i] < -eps && d[j] > eps) {
                    let t = d[i] / (d[i] - d[j]);
                    hits.push([
                        p[i][0] + (p[j][0] - p[i][0]) * t,
                        p[i][1] + (p[j][1] - p[i][1]) * t,
                        p[i][2] + (p[j][2] - p[i][2]) * t,
                    ]);
                }
            }
            if hits.len() == 2 {
                out.push(([hits[0][0], hits[0][1], hits[0][2]], [hits[1][0], hits[1][1], hits[1][2]]));
            }
        }
    }
    out
}

struct Hlr {
    tris: Vec<ProjectedTri>,
    grid: Grid,
    eps: f64,
}

impl Hlr {
    fn new(items: &[WorldItem], frame: &Frame, cut: Option<CutPlane>) -> Hlr {
        let mut tris = Vec::new();
        let mut diag = 1.0f64;
        for item in items {
            for tri in &item.topo.tris {
                let p = [
                    item.topo.positions[tri[0] as usize],
                    item.topo.positions[tri[1] as usize],
                    item.topo.positions[tri[2] as usize],
                ];
                for piece in clip_triangle(p, cut) {
                    let uv = [frame.uv(piece[0]), frame.uv(piece[1]), frame.uv(piece[2])];
                    let depth = [
                        frame.depth(piece[0]),
                        frame.depth(piece[1]),
                        frame.depth(piece[2]),
                    ];
                    let (lo, hi) = uv_bounds(&uv);
                    diag = diag.max((hi[0] - lo[0]).abs()).max((hi[1] - lo[1]).abs());
                    tris.push(ProjectedTri { uv, depth });
                }
            }
        }
        let eps = (diag * 1e-4).max(1e-3);
        let grid = Grid::build(&tris);
        Hlr { tris, grid, eps }
    }

    fn visible(&self, uv: [f64; 2], depth: f64) -> bool {
        for &i in self.grid.candidates(uv) {
            let t = &self.tris[i as usize];
            if let Some(w) = barycentric(t, uv) {
                let d = w[0] * t.depth[0] + w[1] * t.depth[1] + w[2] * t.depth[2];
                if d < depth - self.eps {
                    return false;
                }
            }
        }
        true
    }
}

fn uv_bounds(uv: &[[f64; 2]; 3]) -> ([f64; 2], [f64; 2]) {
    let mut lo = [f64::MAX; 2];
    let mut hi = [f64::MIN; 2];
    for p in uv {
        lo[0] = lo[0].min(p[0]);
        lo[1] = lo[1].min(p[1]);
        hi[0] = hi[0].max(p[0]);
        hi[1] = hi[1].max(p[1]);
    }
    (lo, hi)
}

// --- views --------------------------------------------------------------------

/// Drop interior points of a straight run. Hidden-line sampling splits every
/// edge into many short segments; a visible straight edge should reach the
/// writer as two points.
fn simplify(points: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    if points.len() <= 2 {
        return points;
    }
    let mut out = Vec::with_capacity(points.len());
    out.push(points[0]);
    for i in 1..points.len() - 1 {
        let a = out[out.len() - 1];
        let b = points[i];
        let c = points[i + 1];
        let ab = [b[0] - a[0], b[1] - a[1]];
        let bc = [c[0] - b[0], c[1] - b[1]];
        let cross = ab[0] * bc[1] - ab[1] * bc[0];
        let dot = ab[0] * bc[0] + ab[1] * bc[1];
        let scale = (ab[0] * ab[0] + ab[1] * ab[1]).sqrt() * (bc[0] * bc[0] + bc[1] * bc[1]).sqrt();
        if cross.abs() > 1e-7 * scale.max(1.0) || dot < 0.0 {
            out.push(b);
        }
    }
    out.push(points[points.len() - 1]);
    out
}

struct ViewBuilt {
    kind: ViewKind,
    label: String,
    frame: Frame,
    /// Sheet origin of the projected bbox corner (set by layout).
    origin: [f64; 2],
    /// Projected bbox size in sheet millimeters.
    size: [f64; 2],
    /// Projected bbox size in model millimeters (dimension text).
    model_size: [f64; 2],
    visible: Vec<Vec<[f64; 2]>>,
    hidden: Vec<Vec<[f64; 2]>>,
    /// Section hatching, already in view-local sheet millimeters.
    hatch: Vec<Vec<[f64; 2]>>,
    /// Detail-view boundary circle as (center, radius) in view-local mm.
    detail_circle: Option<([f64; 2], f64)>,
    /// Bounds in model-view coordinates, for balloons and dimensions.
    min_uv: [f64; 2],
    scale: f64,
}

impl ViewBuilt {
    /// Model-view (frame) coordinates to sheet millimeters.
    fn sheet_uv(&self, uv: [f64; 2]) -> [f64; 2] {
        [
            self.origin[0] + (uv[0] - self.min_uv[0]) * self.scale,
            self.origin[1] + (uv[1] - self.min_uv[1]) * self.scale,
        ]
    }
}

struct ViewPlan {
    kind: ViewKind,
    label: String,
    frame: Frame,
    /// Absolute drawn/model scale for this view.
    scale: f64,
    cut: Option<CutPlane>,
    hatch: Option<HatchPlan>,
    detail: Option<DetailPlan>,
    show_hidden: bool,
}

struct HatchPlan {
    angle_deg: f64,
    spacing: f64,
}

struct DetailPlan {
    /// Crop center in the base frame.
    center_uv: [f64; 2],
    /// Crop radius in model millimeters.
    radius: f64,
}

fn view_letter(i: usize) -> String {
    ((b'A' + (i % 26) as u8) as char).to_string()
}

fn datum_plane(d: &Document, name: &str) -> Result<(Vec3, Vec3)> {
    let datums = d.datum_infos()?;
    let found = datums.iter().find(|x| x.name == name).ok_or_else(|| {
        Error::Invalid(format!(
            "section datum '{name}' does not exist (hint: get_datums lists names)"
        ))
    })?;
    let normal = found.normal.ok_or_else(|| {
        Error::Invalid(format!("datum '{name}' is not a plane (hint: use a plane datum)"))
    })?;
    Ok((found.origin, normal))
}

fn plan_views(
    d: &Document,
    specs: &[DrawingViewSpec],
    default_scale: f64,
    default_hidden: bool,
    hidden_explicit: bool,
) -> Result<Vec<ViewPlan>> {
    let mut plans = Vec::with_capacity(specs.len());
    let mut sections = 0usize;
    let mut details = 0usize;
    let mut auxes = 0usize;
    for spec in specs {
        let scale = spec.scale.unwrap_or(default_scale);
        if !scale.is_finite() || scale <= 0.0 {
            return Err(Error::Invalid("drawing scale must be > 0".into()));
        }
        let (frame, cut, hatch, detail, label, show_hidden) = match spec.view {
            ViewKind::Section => {
                let s = spec.section.as_ref().ok_or_else(|| {
                    Error::Invalid(
                        "a section view needs a `section` object with origin/normal or a datum"
                            .into(),
                    )
                })?;
                let (origin, normal) = match s.datum.as_deref() {
                    Some(name) => datum_plane(d, name)?,
                    None => (s.origin, s.normal),
                };
                if normalize(normal) == [0.0; 3] {
                    return Err(Error::Invalid(
                        "section normal must not be zero (hint: [0,1,0] cuts a front section)"
                            .into(),
                    ));
                }
                let up = s.up.unwrap_or([0.0, 0.0, 1.0]);
                let frame = frame_from(normal, up);
                let normal = normalize(normal);
                let label = s.label.clone().unwrap_or_else(|| {
                    let l = view_letter(sections);
                    format!("SECTION {l}-{l}")
                });
                sections += 1;
                let spacing = s.hatch_spacing_mm.unwrap_or(2.2).max(0.4);
                let angle = s.hatch_angle_deg.unwrap_or(45.0);
                (
                    frame,
                    Some(CutPlane { origin, normal }),
                    Some(HatchPlan { angle_deg: angle, spacing }),
                    None,
                    label,
                    hidden_explicit,
                )
            },
            ViewKind::Detail => {
                let s = spec.detail.as_ref().ok_or_else(|| {
                    Error::Invalid(
                        "a detail view needs a `detail` object with center and radius".into(),
                    )
                })?;
                let base = frame(s.view).ok_or_else(|| {
                    Error::Invalid(
                        "detail.view must be front/back/top/bottom/left/right/iso".into(),
                    )
                })?;
                if !(s.radius.is_finite() && s.radius > 0.0) {
                    return Err(Error::Invalid("detail radius must be > 0".into()));
                }
                let factor = s.scale.unwrap_or(2.0);
                if !(factor.is_finite() && factor > 0.0) {
                    return Err(Error::Invalid("detail scale must be > 0".into()));
                }
                let label = s.label.clone().unwrap_or_else(|| {
                    let l = view_letter(details);
                    format!("DETAIL {l}")
                });
                details += 1;
                let detail = Some(DetailPlan {
                    center_uv: base.uv(s.center),
                    radius: s.radius,
                });
                (base, None, None, detail, label, default_hidden)
            },
            ViewKind::Auxiliary => {
                let s = spec.auxiliary.as_ref().ok_or_else(|| {
                    Error::Invalid(
                        "an auxiliary view needs an `auxiliary` object with a direction".into(),
                    )
                })?;
                if normalize(s.direction) == [0.0; 3] {
                    return Err(Error::Invalid(
                        "auxiliary direction must not be zero".into(),
                    ));
                }
                let up = s.up.unwrap_or([0.0, 0.0, 1.0]);
                let label = s.label.clone().unwrap_or_else(|| {
                    let l = view_letter(auxes);
                    format!("AUX {l}")
                });
                auxes += 1;
                (
                    frame_from(s.direction, up),
                    None,
                    None,
                    None,
                    label,
                    default_hidden,
                )
            },
            kind => {
                let f = frame(kind).ok_or_else(|| {
                    Error::Invalid(format!("unsupported drawing view '{kind}'"))
                })?;
                let label = kind.as_str().to_uppercase();
                (f, None, None, None, label, default_hidden)
            },
        };
        let scale = match &detail {
            Some(_) => {
                let factor = spec
                    .detail
                    .as_ref()
                    .and_then(|d| d.scale)
                    .unwrap_or(2.0);
                spec.scale.unwrap_or(default_scale * factor)
            }
            None => scale,
        };
        plans.push(ViewPlan {
            kind: spec.view,
            label,
            frame,
            scale,
            cut,
            hatch,
            detail,
            show_hidden,
        });
    }
    Ok(plans)
}

/// Clip a polyline run to a circle in sheet-local coordinates.
fn clip_run_circle(points: &[[f64; 2]], center: [f64; 2], radius: f64) -> Vec<Vec<[f64; 2]>> {
    if points.len() < 2 {
        return Vec::new();
    }
    let inside = |p: [f64; 2]| {
        let dx = p[0] - center[0];
        let dy = p[1] - center[1];
        dx * dx + dy * dy <= radius * radius + 1e-9
    };
    let at = |a: [f64; 2], b: [f64; 2], t: f64| {
        [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
    };
    let mut out = Vec::new();
    let mut cur: Vec<[f64; 2]> = Vec::new();
    for pair in points.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        // Parameter values where the segment crosses the circle.
        let d = [b[0] - a[0], b[1] - a[1]];
        let f = [a[0] - center[0], a[1] - center[1]];
        let qa = d[0] * d[0] + d[1] * d[1];
        let qb = 2.0 * (f[0] * d[0] + f[1] * d[1]);
        let qc = f[0] * f[0] + f[1] * f[1] - radius * radius;
        let mut ts = vec![0.0, 1.0];
        if qa > 1e-18 {
            let disc = qb * qb - 4.0 * qa * qc;
            if disc >= 0.0 {
                let root = disc.sqrt();
                for t in [(-qb - root) / (2.0 * qa), (-qb + root) / (2.0 * qa)] {
                    if t > 1e-9 && t < 1.0 - 1e-9 {
                        ts.push(t);
                    }
                }
            }
        }
        ts.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
        for w in ts.windows(2) {
            let mid = at(a, b, (w[0] + w[1]) * 0.5);
            if inside(mid) {
                if cur.is_empty() {
                    cur.push(at(a, b, w[0]));
                }
                cur.push(at(a, b, w[1]));
            } else if cur.len() >= 2 {
                out.push(std::mem::take(&mut cur));
            } else {
                cur.clear();
            }
        }
    }
    if cur.len() >= 2 {
        out.push(cur);
    }
    out
}

/// Even-odd scanline hatching of a set of 2D boundary segments.
fn hatch_segments(
    segments: &[([f64; 2], [f64; 2])],
    angle_deg: f64,
    spacing: f64,
) -> Vec<Vec<[f64; 2]>> {
    if segments.is_empty() {
        return Vec::new();
    }
    let a = angle_deg.to_radians();
    let (ca, sa) = (a.cos(), a.sin());
    let to_rot = |p: [f64; 2]| [p[0] * ca + p[1] * sa, -p[0] * sa + p[1] * ca];
    let to_world = |p: [f64; 2]| [p[0] * ca - p[1] * sa, p[0] * sa + p[1] * ca];
    let mut lo_v = f64::MAX;
    let mut hi_v = f64::MIN;
    let rot: Vec<([f64; 2], [f64; 2])> = segments
        .iter()
        .map(|(a, b)| {
            let a = to_rot(*a);
            let b = to_rot(*b);
            lo_v = lo_v.min(a[1]).min(b[1]);
            hi_v = hi_v.max(a[1]).max(b[1]);
            (a, b)
        })
        .collect();
    let spacing = spacing.max(0.1);
    let mut out = Vec::new();
    let mut k = (lo_v / spacing).floor() as i64;
    let end = (hi_v / spacing).ceil() as i64;
    while k <= end {
        let v = k as f64 * spacing;
        let mut hits: Vec<f64> = Vec::new();
        for (a, b) in &rot {
            let (va, vb) = (a[1], b[1]);
            if (va <= v && vb >= v) || (vb <= v && va >= v) {
                let denom = vb - va;
                if denom.abs() < 1e-12 {
                    continue;
                }
                let t = (v - va) / denom;
                if (0.0..=1.0).contains(&t) {
                    hits.push(a[0] + (b[0] - a[0]) * t);
                }
            }
        }
        hits.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
        for pair in hits.chunks_exact(2) {
            if pair[1] - pair[0] < 1e-6 {
                continue;
            }
            out.push(vec![
                to_world([pair[0], v]),
                to_world([pair[1], v]),
            ]);
        }
        k += 1;
    }
    out
}

fn build_view(items: &[WorldItem], plan: &ViewPlan, hidden: bool) -> ViewBuilt {
    let frame = plan.frame;
    let scale = plan.scale;
    let mut lo = [f64::MAX; 2];
    let mut hi = [f64::MIN; 2];
    let cut_eps = 1e-9;
    if let Some(detail) = &plan.detail {
        lo = [
            detail.center_uv[0] - detail.radius,
            detail.center_uv[1] - detail.radius,
        ];
        hi = [
            detail.center_uv[0] + detail.radius,
            detail.center_uv[1] + detail.radius,
        ];
    } else {
        for item in items {
            for p in &item.positions {
                if let Some(cut) = plan.cut {
                    if cut.signed(*p) < -cut_eps {
                        continue;
                    }
                }
                let uv = frame.uv(*p);
                lo[0] = lo[0].min(uv[0]);
                lo[1] = lo[1].min(uv[1]);
                hi[0] = hi[0].max(uv[0]);
                hi[1] = hi[1].max(uv[1]);
            }
        }
        if let Some(cut) = plan.cut {
            for (a, b) in section_segments(items, cut) {
                for p in [a, b] {
                    let uv = frame.uv(p);
                    lo[0] = lo[0].min(uv[0]);
                    lo[1] = lo[1].min(uv[1]);
                    hi[0] = hi[0].max(uv[0]);
                    hi[1] = hi[1].max(uv[1]);
                }
            }
        }
    }
    if !lo[0].is_finite() {
        lo = [0.0; 2];
        hi = [0.0; 2];
    }
    let min_uv = lo;
    let model_size = [hi[0] - lo[0], hi[1] - lo[1]];
    let size = [model_size[0] * scale, model_size[1] * scale];
    let hlr = Hlr::new(items, &frame, plan.cut);
    let mut visible = Vec::new();
    let mut hidden_runs = Vec::new();

    for item in items {
        let mut seen: BTreeSet<(u32, u32)> = BTreeSet::new();
        for edge in &item.topo.edges {
            let key = if edge.a < edge.b {
                (edge.a, edge.b)
            } else {
                (edge.b, edge.a)
            };
            if !seen.insert(key) {
                continue;
            }
            let sharp = match edge.normals {
                2 => dot(edge.n1, edge.n2).clamp(-1.0, 1.0).acos().to_degrees() >= SHARP_DEG,
                _ => edge.count == 1,
            };
            let silhouette = edge.normals == 2 && {
                let a = dot(edge.n1, frame.dir);
                let b = dot(edge.n2, frame.dir);
                (a > 1e-9 && b < -1e-9) || (a < -1e-9 && b > 1e-9)
            };
            if !(sharp || silhouette) {
                continue;
            }
            let pa = item.topo.positions[edge.a as usize];
            let pb = item.topo.positions[edge.b as usize];
            let Some((pa, pb)) = clip_segment(pa, pb, plan.cut) else {
                continue;
            };
            let uva = frame.uv(pa);
            let uvb = frame.uv(pb);
            let len = ((uvb[0] - uva[0]).powi(2) + (uvb[1] - uva[1]).powi(2)).sqrt();
            let steps = ((len * scale / 0.7).ceil() as usize).clamp(2, 96);
            let mut vis = Vec::new();
            for i in 0..=steps {
                let t = i as f64 / steps as f64;
                let p = [
                    pa[0] + (pb[0] - pa[0]) * t,
                    pa[1] + (pb[1] - pa[1]) * t,
                    pa[2] + (pb[2] - pa[2]) * t,
                ];
                let uv = frame.uv(p);
                let d = frame.depth(p);
                vis.push((uv, hlr.visible(uv, d)));
            }
            let mut run: Vec<[f64; 2]> = Vec::new();
            let mut run_visible = false;
            for (i, (uv, v)) in vis.iter().enumerate() {
                if i > 0 && *v != run_visible {
                    // Keep the boundary sample in both runs so the split sits
                    // exactly on the visibility change.
                    if run.len() >= 2 {
                        if run_visible {
                            visible.push(std::mem::take(&mut run));
                        } else {
                            hidden_runs.push(std::mem::take(&mut run));
                        }
                    } else {
                        run.clear();
                    }
                }
                run.push(*uv);
                run_visible = *v;
            }
            if run.len() >= 2 {
                if run_visible {
                    visible.push(run);
                } else {
                    hidden_runs.push(run);
                }
            }
        }
    }

    // Local sheet coordinates: bbox min at zero.
    let to_local = |p: [f64; 2]| [(p[0] - min_uv[0]) * scale, (p[1] - min_uv[1]) * scale];
    let finish = |run: Vec<[f64; 2]>| -> Vec<Vec<[f64; 2]>> {
        let local: Vec<[f64; 2]> = run.into_iter().map(to_local).collect();
        if let Some(detail) = &plan.detail {
            let center = [
                (detail.center_uv[0] - min_uv[0]) * scale,
                (detail.center_uv[1] - min_uv[1]) * scale,
            ];
            clip_run_circle(&local, center, detail.radius * scale)
        } else {
            vec![simplify(local)]
        }
    };
    let visible: Vec<Vec<[f64; 2]>> = visible
        .into_iter()
        .flat_map(finish)
        .filter(|run| run.len() >= 2)
        .collect();
    let hidden_out: Vec<Vec<[f64; 2]>> = if hidden {
        hidden_runs
            .into_iter()
            .flat_map(finish)
            .filter(|run| run.len() >= 2)
            .collect()
    } else {
        Vec::new()
    };

    let mut hatch = Vec::new();
    if let (Some(cut), Some(h)) = (plan.cut, &plan.hatch) {
        let segments: Vec<([f64; 2], [f64; 2])> = section_segments(items, cut)
            .into_iter()
            .map(|(a, b)| (to_local(frame.uv(a)), to_local(frame.uv(b))))
            .collect();
        hatch = hatch_segments(&segments, h.angle_deg, h.spacing);
    }

    let detail_circle = plan.detail.as_ref().map(|detail| {
        (
            [
                (detail.center_uv[0] - min_uv[0]) * scale,
                (detail.center_uv[1] - min_uv[1]) * scale,
            ],
            detail.radius * scale,
        )
    });

    ViewBuilt {
        kind: plan.kind,
        label: plan.label.clone(),
        frame,
        origin: [0.0; 2],
        size,
        model_size,
        visible,
        hidden: hidden_out,
        hatch,
        detail_circle,
        min_uv,
        scale,
    }
}

fn layout(views: &mut [ViewBuilt], specs: &[DrawingViewSpec]) {
    // Explicit placements first.
    for (v, spec) in views.iter_mut().zip(specs.iter()) {
        if let Some(at) = spec.at {
            v.origin = [at[0] - v.size[0] * 0.5, at[1] - v.size[1] * 0.5];
        }
    }
    let front = views.iter().position(|v| v.kind == ViewKind::Front);
    let Some(front) = front else {
        // No front view: lay views out in a row.
        let mut x = 0.0;
        for v in views.iter_mut() {
            if let Some(_) = specs.iter().find(|s| s.view == v.kind).and_then(|s| s.at) {
                continue;
            }
            v.origin = [x, 0.0];
            x += v.size[0] + VIEW_GAP;
        }
        return;
    };
    let (fw, fh) = (views[front].size[0], views[front].size[1]);
    let (fx, fy) = (views[front].origin[0], views[front].origin[1]);
    let mut max_right = fx + fw;
    for (i, v) in views.iter_mut().enumerate() {
        if i == front || specs[i].at.is_some() {
            max_right = max_right.max(v.origin[0] + v.size[0]);
            continue;
        }
        match v.kind {
            ViewKind::Top => v.origin = [fx + (fw - v.size[0]) * 0.5, fy + fh + VIEW_GAP],
            ViewKind::Right => v.origin = [fx + fw + VIEW_GAP, fy + (fh - v.size[1]) * 0.5],
            ViewKind::Iso => v.origin = [fx + fw + VIEW_GAP, fy + fh + VIEW_GAP],
            _ => {
                v.origin = [max_right + VIEW_GAP, fy];
            }
        }
        max_right = max_right.max(v.origin[0] + v.size[0]);
    }
}

// --- sheet furniture ----------------------------------------------------------

fn line(d: &mut Drawing, layer: usize, a: [f64; 2], b: [f64; 2]) {
    if (a[0] - b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9 {
        return;
    }
    d.curves.push(Curve {
        layer,
        kind: CurveKind::Line { a, b },
    });
}

fn polyline(d: &mut Drawing, layer: usize, points: &[[f64; 2]]) {
    if points.len() >= 2 {
        d.curves.push(Curve {
            layer,
            kind: CurveKind::Polyline {
                points: points.to_vec(),
                closed: false,
            },
        });
    }
}

fn text(d: &mut Drawing, layer: usize, at: [f64; 2], s: impl Into<String>, height: f64) {
    d.curves.push(Curve {
        layer,
        kind: CurveKind::Text {
            at,
            text: s.into(),
            height,
        },
    });
}

fn centered_text(d: &mut Drawing, layer: usize, center: [f64; 2], s: &str, height: f64) {
    let w = drawing::text_width(s, height);
    text(d, layer, [center[0] - w * 0.5, center[1]], s, height);
}

fn rect(d: &mut Drawing, layer: usize, lo: [f64; 2], hi: [f64; 2]) {
    line(d, layer, lo, [hi[0], lo[1]]);
    line(d, layer, [hi[0], lo[1]], hi);
    line(d, layer, hi, [lo[0], hi[1]]);
    line(d, layer, [lo[0], hi[1]], lo);
}

fn arrowhead(d: &mut Drawing, layer: usize, tip: [f64; 2], dir: [f64; 2]) {
    // Two short barbs behind the tip, 25° off the line.
    let len = 1.8;
    let angle = 25.0f64.to_radians();
    for s in [-1.0, 1.0] {
        let ca = (angle * s).cos();
        let sa = (angle * s).sin();
        let vx = -(dir[0] * ca - dir[1] * sa);
        let vy = -(dir[0] * sa + dir[1] * ca);
        line(d, layer, tip, [tip[0] + vx * len, tip[1] + vy * len]);
    }
}

fn dimension_text(v: f64, unit: LengthUnit) -> String {
    // Model values are canonical mm; convert only the label. Millimeters keep
    // two decimals (existing drawing bytes stay stable); other units get
    // three so inch dimensions like 10 mm -> 0.394 remain useful.
    let v = unit.from_mm(v);
    let scale = if unit == LengthUnit::Millimeter { 100.0 } else { 1000.0 };
    let rounded = (v * scale).round() / scale;
    drawing::number(rounded)
}

fn horizontal_dimension(
    d: &mut Drawing,
    layer: usize,
    x0: f64,
    x1: f64,
    y: f64,
    value: f64,
    unit: LengthUnit,
) {
    let lo = x0.min(x1);
    let hi = x0.max(x1);
    if hi - lo < 1e-6 {
        return;
    }
    line(d, layer, [lo, y], [hi, y]);
    // Extension lines rise toward the geometry.
    line(d, layer, [lo, y - 2.0], [lo, y + 2.0]);
    line(d, layer, [hi, y - 2.0], [hi, y + 2.0]);
    arrowhead(d, layer, [lo, y], [1.0, 0.0]);
    arrowhead(d, layer, [hi, y], [-1.0, 0.0]);
    let s = dimension_text(value, unit);
    let w = drawing::text_width(&s, 3.0);
    text(d, layer, [(lo + hi) * 0.5 - w * 0.5, y + 1.2], s, 3.0);
}

fn vertical_dimension(
    d: &mut Drawing,
    layer: usize,
    y0: f64,
    y1: f64,
    x: f64,
    value: f64,
    unit: LengthUnit,
) {
    let lo = y0.min(y1);
    let hi = y0.max(y1);
    if hi - lo < 1e-6 {
        return;
    }
    line(d, layer, [x, lo], [x, hi]);
    line(d, layer, [x - 2.0, lo], [x + 2.0, lo]);
    line(d, layer, [x - 2.0, hi], [x + 2.0, hi]);
    arrowhead(d, layer, [x, lo], [0.0, 1.0]);
    arrowhead(d, layer, [x, hi], [0.0, -1.0]);
    let s = dimension_text(value, unit);
    let w = drawing::text_width(&s, 3.0);
    text(d, layer, [x - 3.0 - w, (lo + hi) * 0.5 - 1.5], s, 3.0);
}

fn world_mesh(item: &WorldItem) -> wright_protocol::Mesh {
    wright_protocol::Mesh {
        positions: item
            .positions
            .iter()
            .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
            .collect(),
        normals: Vec::new(),
        indices: item.indices.clone(),
    }
}

/// Add per-feature linear dimensions and hole callouts to one view (M29).
///
/// The controlling planar face gives the view its width/height dimensions,
/// so a pocketed or bossed part no longer reports only its outer silhouette.
/// Face-on holes get a `Ø…` leader (the callout a machinist actually needs);
/// holes whose axis lies in the view plane are left to the section view.
/// Only analytic features are used, so an imported mesh without a closed
/// topology simply gets the view's overall size as a fallback.
fn add_feature_dimensions(
    out: &mut Drawing,
    layer: usize,
    v: &ViewBuilt,
    reports: &[Option<primitives::Report>],
    scale: f64,
    unit: LengthUnit,
) {
    let dir = v.frame.dir;
    let mut face: Option<(f64, [f64; 2], [f64; 2], f64, f64)> = None;
    let mut planar_area = 0.0f64;
    let mut holes: Vec<Hole> = Vec::new();
    let mut seen: BTreeSet<(i64, i64, i64, i64)> = BTreeSet::new();
    for report in reports.iter().flatten() {
        for f in &report.planar_faces {
            planar_area += f.area;
            // A surface facing the camera has its outward normal opposite to
            // the viewing direction.
            if dot(f.normal, dir) > -0.99 {
                continue;
            }
            let mut lo = [f64::MAX; 2];
            let mut hi = [f64::MIN; 2];
            for cx in [f.bbox.min[0], f.bbox.max[0]] {
                for cy in [f.bbox.min[1], f.bbox.max[1]] {
                    for cz in [f.bbox.min[2], f.bbox.max[2]] {
                        let uv = v.frame.uv([cx, cy, cz]);
                        lo[0] = lo[0].min(uv[0]);
                        lo[1] = lo[1].min(uv[1]);
                        hi[0] = hi[0].max(uv[0]);
                        hi[1] = hi[1].max(uv[1]);
                    }
                }
            }
            let bigger = face.as_ref().map_or(true, |(a, ..)| f.area > *a);
            if bigger {
                face = Some((f.area, lo, hi, hi[0] - lo[0], hi[1] - lo[1]));
            }
        }
        for h in &report.holes {
            if dot(h.axis, dir).abs() < 0.995 {
                continue;
            }
            let uv = v.frame.uv(h.center);
            // Only holes the view actually shows; a face-on hole on a far
            // member must not drag a leader across the sheet.
            let mx = v.size[0] / v.scale;
            let my = v.size[1] / v.scale;
            if uv[0] < v.min_uv[0] - 1.0
                || uv[0] > v.min_uv[0] + mx + 1.0
                || uv[1] < v.min_uv[1] - 1.0
                || uv[1] > v.min_uv[1] + my + 1.0
            {
                continue;
            }
            let key = (
                (uv[0] * 100.0).round() as i64,
                (uv[1] * 100.0).round() as i64,
                (h.radius * 1000.0).round() as i64,
                h.through as i64,
            );
            if !seen.insert(key) {
                continue;
            }
            holes.push(Hole {
                uv,
                radius: h.radius,
                through: h.through,
                depth: h.depth,
            });
        }
    }

    if let Some((area, lo, hi, w, h)) = face {
        // A cylindrical facet can happen to point at an auxiliary view; a
        // real controlling face is a meaningful share of the part's planar
        // surface. Otherwise fall back to the view's overall size.
        if area >= planar_area * 0.01 && area >= 1.0 && w > 0.5 && h > 0.5 {
            let a = v.sheet_uv(lo);
            let b = v.sheet_uv(hi);
            horizontal_dimension(out, layer, a[0], b[0], a[1] - DIM_OFFSET, w, unit);
            vertical_dimension(out, layer, a[1], b[1], a[0] - DIM_OFFSET, h, unit);
            add_hole_callouts(out, layer, v, holes, scale, unit);
            return;
        }
    }
    {
        let (x, y) = (v.origin[0], v.origin[1]);
        horizontal_dimension(out, layer, x, x + v.size[0], y - DIM_OFFSET, v.model_size[0], unit);
        vertical_dimension(out, layer, y, y + v.size[1], x - DIM_OFFSET, v.model_size[1], unit);
        add_hole_callouts(out, layer, v, holes, scale, unit);
    }
}

fn add_hole_callouts(
    out: &mut Drawing,
    layer: usize,
    v: &ViewBuilt,
    mut holes: Vec<Hole>,
    scale: f64,
    unit: LengthUnit,
) {
    // Hole callouts to the right of the view, stacked so they cannot collide.
    holes.sort_by(|a, b| {
        b.uv[1]
            .partial_cmp(&a.uv[1])
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(
                a.uv[0]
                    .partial_cmp(&b.uv[0])
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
            .then(
                a.radius
                    .partial_cmp(&b.radius)
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
    });
    let mut y_text = v.origin[1] + v.size[1];
    for hole in holes {
        let center = v.sheet_uv(hole.uv);
        let r = (hole.radius * scale).max(0.8);
        let anchor = [center[0] + r * 0.707, center[1] + r * 0.707];
        let text_x = v.origin[0] + v.size[0] + 9.0;
        let callout = if hole.through {
            format!("Ø{} THRU", dimension_text(hole.radius * 2.0, unit))
        } else {
            format!(
                "Ø{} DEPTH {}",
                dimension_text(hole.radius * 2.0, unit),
                dimension_text(hole.depth, unit)
            )
        };
        line(out, layer, anchor, [text_x - 2.0, y_text + 1.2]);
        line(out, layer, [text_x - 2.0, y_text + 1.2], [text_x, y_text + 1.2]);
        text(out, layer, [text_x, y_text], callout, 3.0);
        y_text -= 5.0;
    }
}

fn gdt_symbol(token: &str) -> String {
    match token.trim().to_ascii_lowercase().as_str() {
        "position" | "pos" => "POS".into(),
        "flatness" | "flat" => "FLAT".into(),
        "straightness" | "straight" => "STR".into(),
        "circularity" | "roundness" => "CIRC".into(),
        "cylindricity" => "CYL".into(),
        "perpendicularity" | "perp" => "PERP".into(),
        "parallelism" | "parallel" => "PAR".into(),
        "angularity" | "angle" => "ANG".into(),
        "concentricity" | "concentric" => "CONC".into(),
        "symmetry" => "SYM".into(),
        "profile" => "PROF".into(),
        "runout" => "RUN".into(),
        "diameter" | "dia" => "Ø".into(),
        "radius" | "rad" => "R".into(),
        other => other.to_ascii_uppercase(),
    }
}

fn tolerance_text(t: &wright_protocol::DimensionTolerance, unit: LengthUnit) -> String {
    let upper = dimension_text(t.upper.abs(), unit);
    match t.lower {
        Some(lower) if (lower - t.upper).abs() < 1e-9 => format!(" ±{upper}"),
        Some(lower) => format!(" +{upper}/-{}", dimension_text(lower.abs(), unit)),
        None => format!(" ±{upper}"),
    }
}

fn add_annotation(d: &mut Drawing, layer: usize, a: &DrawingAnnotation, unit: LengthUnit) {
    let label = {
        let mut label = a.text.clone();
        if let Some(t) = &a.tolerance {
            label.push_str(&tolerance_text(t, unit));
        }
        label
    };
    if let Some(frame) = &a.frame {
        // Feature-control frame below the text: symbol | tolerance | datums.
        let cells = {
            let symbol = gdt_symbol(&frame.symbol);
            let value = match frame.symbol.trim().to_ascii_lowercase().as_str() {
                "position" | "pos" | "concentricity" | "concentric" => {
                    format!("Ø{}", dimension_text(frame.tolerance, unit))
                }
                _ => dimension_text(frame.tolerance, unit),
            };
            let mut v = vec![symbol, value];
            for d in &frame.datums {
                v.push(d.clone());
            }
            v
        };
        let cell_w: Vec<f64> = cells
            .iter()
            .map(|s| drawing::text_width(s, 3.0) + 3.0)
            .collect();
        let total: f64 = cell_w.iter().sum();
        let lo = [a.at[0], a.at[1] - 9.0];
        let hi = [a.at[0] + total.max(18.0), a.at[1] - 3.0];
        rect(d, layer, lo, hi);
        let mut x = a.at[0];
        for (cell, w) in cells.iter().zip(cell_w.iter()) {
            text(d, layer, [x + 1.5, lo[1] + 1.6], cell, 3.0);
            x += w;
            if x < hi[0] - 0.01 {
                line(d, layer, [x, lo[1]], [x, hi[1]]);
            }
        }
    }
    text(d, layer, [a.at[0], a.at[1]], &label, 3.5);
    if let Some(target) = a.leader {
        let start = [a.at[0], a.at[1] + 1.5];
        line(d, layer, start, target);
        let len = ((target[0] - start[0]).powi(2) + (target[1] - start[1]).powi(2)).sqrt();
        if len > 1e-6 {
            let dir = [(target[0] - start[0]) / len, (target[1] - start[1]) / len];
            arrowhead(d, layer, target, dir);
        }
    }
}

fn add_view_label(d: &mut Drawing, layer: usize, v: &ViewBuilt) {
    let mut label = v.label.clone();
    if v.kind == ViewKind::Detail {
        label = format!("{label}  SCALE {}", scale_label(v.scale));
    }
    text(
        d,
        layer,
        [v.origin[0], v.origin[1] + v.size[1] + 2.5],
        label,
        3.5,
    );
}

fn scale_label(scale: f64) -> String {
    if (scale - 1.0).abs() < 1e-9 {
        "1:1".into()
    } else if scale > 1.0 {
        format!("{}:1", drawing::number(scale))
    } else {
        format!("1:{}", drawing::number(1.0 / scale))
    }
}

fn sheet_bbox(d: &Drawing) -> Option<([f64; 2], [f64; 2])> {
    d.bounds()
}

// --- public entry points ------------------------------------------------------

pub fn build(d: &Document, opts: &SheetOptions<'_>) -> Result<(Drawing, usize)> {
    let items = collect_items(d)?;
    if items.is_empty() {
        return Err(Error::Invalid(
            "nothing to draw: the document has no printable solids (hint: extrude a sketch \
             or add a solid first)"
                .into(),
        ));
    }
    let scale = opts.scale.unwrap_or(1.0);
    if !scale.is_finite() || scale <= 0.0 {
        return Err(Error::Invalid("drawing scale must be > 0".into()));
    }
    let unit = d.units();
    // Analytic features feed the per-feature dimensions and hole callouts;
    // compute them once per sheet, not once per view.
    let reports: Vec<Option<primitives::Report>> = items
        .iter()
        .map(|item| primitives::primitives(&world_mesh(item), item.entity).ok())
        .collect();
    let default_hidden = true;
    let hidden = opts.hidden_lines.unwrap_or(default_hidden);
    let default_dims = true;
    let dimensions = opts.dimensions.unwrap_or(default_dims);
    let has_instances = !d.instances().is_empty();
    let balloons = opts.balloons.unwrap_or(has_instances);
    let bom = opts.bom.unwrap_or(has_instances);

    let default_specs: Vec<DrawingViewSpec> = [
        ViewKind::Front,
        ViewKind::Top,
        ViewKind::Right,
        ViewKind::Iso,
    ]
    .iter()
    .map(|&view| DrawingViewSpec {
        view,
        at: None,
        dimensions: None,
        scale: None,
        section: None,
        detail: None,
        auxiliary: None,
    })
    .collect();
    let specs: &[DrawingViewSpec] = opts.views.unwrap_or(&default_specs);
    if specs.is_empty() {
        return Err(Error::Invalid("the drawing needs at least one view".into()));
    }

    let plans = plan_views(d, specs, scale, hidden, opts.hidden_lines.is_some())?;
    let mut views: Vec<ViewBuilt> = plans
        .iter()
        .map(|plan| build_view(&items, plan, plan.show_hidden))
        .collect();
    layout(&mut views, specs);

    let mut title = opts.title.unwrap_or(&d.name).to_string();
    if title.chars().count() > 44 {
        title = title.chars().take(41).collect::<String>() + "...";
    }
    let mut out = Drawing::new(format!("{title} - drawing"));
    // Hidden lines first: the visible layer then paints over coincident
    // tangent seams instead of a dashed line landing on top of a solid one.
    let l_hidden = out.layer("hidden", Role::Hidden);
    let l_hatch = out.layer("hatch", Role::Hatch);
    let l_visible = out.layer("visible", Role::Visible);
    let l_dim = out.layer("dimensions", Role::Dimension);
    let l_note = out.layer("annotations", Role::Annotation);
    let l_sheet = out.layer("sheet", Role::Sheet);
    let l_bom = out.layer("bom", Role::Bom);

    for (vi, v) in views.iter().enumerate() {
        for run in &v.visible {
            let pts: Vec<[f64; 2]> = run
                .iter()
                .map(|p| [v.origin[0] + p[0], v.origin[1] + p[1]])
                .collect();
            polyline(&mut out, l_visible, &pts);
        }
        for run in &v.hidden {
            let pts: Vec<[f64; 2]> = run
                .iter()
                .map(|p| [v.origin[0] + p[0], v.origin[1] + p[1]])
                .collect();
            polyline(&mut out, l_hidden, &pts);
        }
        for run in &v.hatch {
            let pts: Vec<[f64; 2]> = run
                .iter()
                .map(|p| [v.origin[0] + p[0], v.origin[1] + p[1]])
                .collect();
            polyline(&mut out, l_hatch, &pts);
        }
        if let Some((center, radius)) = v.detail_circle {
            let c = [v.origin[0] + center[0], v.origin[1] + center[1]];
            let mut circle = Vec::with_capacity(49);
            for k in 0..48 {
                let a = k as f64 / 48.0 * std::f64::consts::TAU;
                circle.push([c[0] + radius * a.cos(), c[1] + radius * a.sin()]);
            }
            circle.push(circle[0]);
            polyline(&mut out, l_note, &circle);
            // A short leader from the boundary to the label.
            line(
                &mut out,
                l_note,
                [
                    c[0] + radius * std::f64::consts::FRAC_1_SQRT_2,
                    c[1] + radius * std::f64::consts::FRAC_1_SQRT_2,
                ],
                [c[0] + radius + 3.0, c[1] + radius + 3.0],
            );
        }
        add_view_label(&mut out, l_note, v);
        let want_dims = specs[vi].dimensions.unwrap_or(dimensions);
        if want_dims && !matches!(v.kind, ViewKind::Iso | ViewKind::Detail) {
            add_feature_dimensions(&mut out, l_dim, v, &reports, scale, unit);
        }
    }

    let (rows, _) = assembly::bill_of_materials(d);
    let item_of: BTreeMap<&str, u32> = rows.iter().map(|r| (r.part.as_str(), r.item)).collect();

    // Balloons in the first orthographic view. Anchors are projected
    // instance bboxes; balloons are staggered horizontally so two stacked
    // instances do not hide each other.
    if balloons && !rows.is_empty() {
        if let Some(v) = views.iter().find(|v| v.kind.is_orthographic()) {
            let f = v.frame;
            let mut balloons_found = Vec::new();
            for (iid, inst) in d.instances() {
                let mut lo = [f64::MAX; 3];
                let mut hi = [f64::MIN; 3];
                let mut any = false;
                for item in items.iter().filter(|i| i.instance == Some(*iid)) {
                    for p in &item.positions {
                        any = true;
                        for k in 0..3 {
                            lo[k] = lo[k].min(p[k]);
                            hi[k] = hi[k].max(p[k]);
                        }
                    }
                }
                if !any {
                    continue;
                }
                let mut uv_lo = [f64::MAX; 2];
                let mut uv_hi = [f64::MIN; 2];
                for cx in [lo[0], hi[0]] {
                    for cy in [lo[1], hi[1]] {
                        for cz in [lo[2], hi[2]] {
                            let uv = f.uv([cx, cy, cz]);
                            uv_lo[0] = uv_lo[0].min(uv[0]);
                            uv_lo[1] = uv_lo[1].min(uv[1]);
                            uv_hi[0] = uv_hi[0].max(uv[0]);
                            uv_hi[1] = uv_hi[1].max(uv[1]);
                        }
                    }
                }
                let cx = (uv_lo[0] + uv_hi[0]) * 0.5;
                let top = uv_hi[1];
                let sheet = |p: [f64; 2]| {
                    [
                        v.origin[0] + (p[0] - v.min_uv[0]) * v.scale,
                        v.origin[1] + (p[1] - v.min_uv[1]) * v.scale,
                    ]
                };
                let anchor = sheet([cx, top]);
                let item = item_of.get(inst.part.as_str()).copied().unwrap_or(0);
                balloons_found.push((*iid, anchor, item));
            }
            balloons_found.sort_by(|a, b| {
                a.1[0]
                    .partial_cmp(&b.1[0])
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then(a.0.cmp(&b.0))
            });
            let radius = 3.2;
            let mut last_x = f64::MIN;
            let floor = v.origin[0] + v.size[0] * 0.5 + 4.0;
            for (_, anchor, item) in balloons_found {
                let mut cx = anchor[0].max(floor);
                if last_x.is_finite() && cx < last_x + radius * 2.4 {
                    cx = last_x + radius * 2.4;
                }
                last_x = cx;
                let center = [cx, anchor[1] + 12.0];
                let mut circle = Vec::with_capacity(17);
                for k in 0..16 {
                    let a = k as f64 / 16.0 * std::f64::consts::TAU;
                    circle.push([center[0] + radius * a.cos(), center[1] + radius * a.sin()]);
                }
                circle.push(circle[0]);
                polyline(&mut out, l_note, &circle);
                line(&mut out, l_note, anchor, [center[0], center[1] - radius]);
                centered_text(
                    &mut out,
                    l_note,
                    [center[0], center[1] - 1.4],
                    &item.to_string(),
                    3.2,
                );
            }
        }
    }

    for a in opts.annotations {
        if a.text.trim().is_empty() && a.frame.is_none() {
            continue;
        }
        add_annotation(&mut out, l_note, a, unit);
    }

    // Content bounds (views, dimensions, labels, balloons, notes).
    let (content_lo, content_hi) = sheet_bbox(&out).unwrap_or(([0.0; 2], [100.0; 2]));

    let bom_rows_h = if bom && !rows.is_empty() {
        6.0 * (rows.len() as f64 + 1.0) + 2.0
    } else {
        0.0
    };
    let rev_rows_h = if opts.revisions.is_empty() {
        0.0
    } else {
        6.0 * (opts.revisions.len() as f64 + 1.0) + 2.0
    };
    let right = content_hi[0] + MARGIN;
    let left = (content_lo[0] - MARGIN).min(right - TITLE_W - MARGIN * 2.0);
    let bottom = content_lo[1] - MARGIN - TITLE_H - bom_rows_h - rev_rows_h - 8.0;
    let top = content_hi[1] + MARGIN;
    rect(&mut out, l_sheet, [left, bottom], [right, top]);

    // Title block, bottom-right.
    let tx = right - MARGIN - TITLE_W;
    let ty = bottom + 8.0;
    rect(&mut out, l_sheet, [tx, ty], [tx + TITLE_W, ty + TITLE_H]);
    line(
        &mut out,
        l_sheet,
        [tx, ty + TITLE_H - 9.0],
        [tx + TITLE_W, ty + TITLE_H - 9.0],
    );
    line(
        &mut out,
        l_sheet,
        [tx + 78.0, ty],
        [tx + 78.0, ty + TITLE_H - 9.0],
    );
    text(
        &mut out,
        l_sheet,
        [tx + 3.0, ty + TITLE_H - 4.0],
        &title,
        4.2,
    );
    text(&mut out, l_sheet, [tx + 3.0, ty + 5.5], "WRIGHT CAD", 3.0);
    text(
        &mut out,
        l_sheet,
        [tx + 82.0, ty + 13.0],
        format!("SCALE {}", scale_label(scale)),
        3.0,
    );
    let rev = opts.revisions.last().map(|r| r.rev.as_str()).unwrap_or("-");
    text(
        &mut out,
        l_sheet,
        [tx + 82.0, ty + 7.5],
        format!("REV {rev}"),
        3.0,
    );
    text(
        &mut out,
        l_sheet,
        [tx + 82.0, ty + 2.5],
        format!("UNITS {}", unit.as_str()),
        3.0,
    );

    // BOM table above the title block, right-aligned.
    if bom && !rows.is_empty() {
        let cols = [14.0, 66.0, 14.0];
        let table_w: f64 = cols.iter().sum();
        let bx = right - MARGIN - table_w;
        let by = ty + TITLE_H + 4.0;
        let mut y = by + 6.0 * (rows.len() as f64 + 1.0);
        // Header at the top, rows below it.
        line(&mut out, l_bom, [bx, y], [bx + table_w, y]);
        let mut x = bx;
        for (col, name) in cols.iter().zip(["ITEM", "PART", "QTY"]) {
            text(&mut out, l_bom, [x + 1.5, y - 4.0], name, 2.8);
            x += col;
            line(&mut out, l_bom, [x, y], [x, y - 6.0]);
        }
        y -= 6.0;
        for row in &rows {
            text(
                &mut out,
                l_bom,
                [bx + 1.5, y - 4.0],
                row.item.to_string(),
                2.8,
            );
            let mut part = row.part.clone();
            if part.chars().count() > 30 {
                part = part.chars().take(27).collect::<String>() + "...";
            }
            text(&mut out, l_bom, [bx + cols[0] + 1.5, y - 4.0], part, 2.8);
            text(
                &mut out,
                l_bom,
                [bx + cols[0] + cols[1] + 1.5, y - 4.0],
                row.quantity.to_string(),
                2.8,
            );
            y -= 6.0;
            line(&mut out, l_bom, [bx, y + 6.0], [bx + table_w, y + 6.0]);
        }
        line(&mut out, l_bom, [bx, by], [bx + table_w, by]);
        line(
            &mut out,
            l_bom,
            [bx, by],
            [bx, by + 6.0 * (rows.len() as f64 + 1.0)],
        );
        line(
            &mut out,
            l_bom,
            [bx + table_w, by],
            [bx + table_w, by + 6.0 * (rows.len() as f64 + 1.0)],
        );
    }

    // Revision table above the BOM (or directly above the title block).
    if !opts.revisions.is_empty() {
        let cols = REVISION_COLS;
        let table_w: f64 = cols.iter().sum();
        let bx = right - MARGIN - table_w;
        let by = ty + TITLE_H + 4.0 + bom_rows_h;
        let mut y = by + 6.0 * (opts.revisions.len() as f64 + 1.0);
        line(&mut out, l_bom, [bx, y], [bx + table_w, y]);
        let mut x = bx;
        for (col, name) in cols.iter().zip(REVISION_HEADERS) {
            text(
                &mut out,
                l_bom,
                [x + TABLE_TEXT_INSET, y - 4.0],
                name,
                TABLE_TEXT_H,
            );
            x += col;
            line(&mut out, l_bom, [x, y], [x, y - 6.0]);
        }
        y -= 6.0;
        for row in opts.revisions {
            text(
                &mut out,
                l_bom,
                [bx + TABLE_TEXT_INSET, y - 4.0],
                &row.rev,
                TABLE_TEXT_H,
            );
            let mut desc = row.description.clone();
            if desc.chars().count() > 32 {
                desc = desc.chars().take(29).collect::<String>() + "...";
            }
            text(
                &mut out,
                l_bom,
                [bx + cols[0] + TABLE_TEXT_INSET, y - 4.0],
                desc,
                TABLE_TEXT_H,
            );
            text(
                &mut out,
                l_bom,
                [bx + cols[0] + cols[1] + TABLE_TEXT_INSET, y - 4.0],
                row.date.clone().unwrap_or_default(),
                TABLE_TEXT_H,
            );
            text(
                &mut out,
                l_bom,
                [bx + cols[0] + cols[1] + cols[2] + TABLE_TEXT_INSET, y - 4.0],
                row.approved.clone().unwrap_or_default(),
                TABLE_TEXT_H,
            );
            y -= 6.0;
            line(&mut out, l_bom, [bx, y + 6.0], [bx + table_w, y + 6.0]);
        }
        line(&mut out, l_bom, [bx, by], [bx + table_w, by]);
        for x in [bx, bx + table_w] {
            line(
                &mut out,
                l_bom,
                [x, by],
                [x, by + 6.0 * (opts.revisions.len() as f64 + 1.0)],
            );
        }
    }

    Ok((out, views.len()))
}

fn sheet_path(path: &str, index: usize, count: usize) -> String {
    if count <= 1 {
        return path.to_string();
    }
    let slash = path.rfind('/').map(|p| p + 1).unwrap_or(0);
    match path[slash..].rfind('.') {
        Some(dot) if slash + dot > slash => {
            let at = slash + dot;
            format!("{}-{}{}", &path[..at], index + 1, &path[at..])
        }
        _ => format!("{}-{}", path, index + 1),
    }
}

pub fn export(
    workspace: &crate::Workspace,
    d: &Document,
    doc: DocId,
    path: &str,
    format: DrawingFormat,
    opts: SheetOptions<'_>,
    sheets: Option<&[DrawingSheetSpec]>,
) -> Result<CommandResult> {
    let sheets = sheets.filter(|s| !s.is_empty());
    if sheets.is_some() && opts.views.is_some() {
        return Err(Error::Invalid(
            "pass either `views` or `sheets`, not both (hint: a sheet has its own views)"
                .into(),
        ));
    }
    if let Some(sheets) = sheets {
        // Validate every actual output path (including derived sheet paths)
        // before building or writing any of them.
        match format {
            DrawingFormat::Pdf => {
                workspace.write(path)?;
            },
            DrawingFormat::Svg | DrawingFormat::Dxf => {
                let count = sheets.len();
                for i in 0..count {
                    let p = sheet_path(path, i, count);
                    workspace.write(&p)?;
                }
            },
        }
        let mut drawings = Vec::with_capacity(sheets.len());
        let mut views_total = 0usize;
        for sheet in sheets {
            let sheet_opts = SheetOptions {
                title: sheet.title.as_deref().or(opts.title),
                views: sheet.views.as_deref().or(opts.views),
                scale: sheet.scale.or(opts.scale),
                hidden_lines: opts.hidden_lines,
                dimensions: opts.dimensions,
                balloons: opts.balloons,
                bom: opts.bom,
                annotations: sheet.annotations.as_deref().unwrap_or(opts.annotations),
                revisions: opts.revisions,
            };
            let (drawing, views) = build(d, &sheet_opts)?;
            views_total += views;
            drawings.push(drawing);
        }
        let count = drawings.len();
        let content_total: usize = drawings.iter().map(|d| d.curves.len()).sum();
        let (paths, bytes) = match format {
            DrawingFormat::Pdf => {
                let (resolved, bytes) = crate::pdf::write_pdf_in(workspace, path, &drawings)?;
                (vec![resolved], bytes)
            }
            DrawingFormat::Svg | DrawingFormat::Dxf => {
                let mut paths = Vec::with_capacity(count);
                let mut bytes = 0usize;
                for (i, drawing) in drawings.iter().enumerate() {
                    let p = sheet_path(path, i, count);
                    let (resolved, n) = match format {
                        DrawingFormat::Svg => crate::svg::write_svg_in(workspace, &p, drawing)?,
                        DrawingFormat::Dxf => crate::dxf::write_dxf_in(workspace, &p, drawing)?,
                        DrawingFormat::Pdf => unreachable!(),
                    };
                    paths.push(resolved);
                    bytes += n;
                }
                (paths, bytes)
            }
        };
        return Ok(CommandResult::DrawingExported {
            doc,
            path: paths[0].clone(),
            format: format.as_str().to_string(),
            views: views_total,
            curves: content_total,
            bytes,
            sheets: count,
            paths: if paths.len() > 1 { paths } else { Vec::new() },
        });
    }

    workspace.write(path)?;
    let (drawing, views) = build(d, &opts)?;
    let curves = drawing.curves.len();
    let (resolved, bytes) = match format {
        DrawingFormat::Svg => crate::svg::write_svg_in(workspace, path, &drawing)?,
        DrawingFormat::Dxf => crate::dxf::write_dxf_in(workspace, path, &drawing)?,
        DrawingFormat::Pdf => {
            crate::pdf::write_pdf_in(workspace, path, std::slice::from_ref(&drawing))?
        },
    };
    Ok(CommandResult::DrawingExported {
        doc,
        path: resolved,
        format: format.as_str().to_string(),
        views,
        curves,
        bytes,
        sheets: 1,
        paths: Vec::new(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    use wright_protocol::{
        AuxiliarySpec, Command, DetailSpec, DimensionTolerance, DrawingRevision, DrawingSheetSpec,
        GdtFrame, Scalar, SectionSpec,
    };

    use crate::Engine;

    static NEXT_FILE: AtomicUsize = AtomicUsize::new(0);

    fn temp_file(tag: &str, ext: &str) -> String {
        let n = NEXT_FILE.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir()
            .join(format!(
                "wright_m19_draw_{tag}_{}_{n}.{ext}",
                std::process::id()
            ))
            .to_string_lossy()
            .into_owned()
    }

    fn create(e: &mut Engine, name: &str) -> DocId {
        match e
            .execute(Command::CreateDocument {
                name: name.into(),
                doc: None,
                units: None,
            })
            .unwrap()
        {
            CommandResult::DocumentCreated { doc } => doc,
            r => panic!("unexpected {r:?}"),
        }
    }

    fn add_box(e: &mut Engine, doc: DocId, name: &str, center: [f64; 3], size: [f64; 3]) {
        e.execute(Command::AddBox {
            doc,
            name: name.into(),
            center: center.map(Scalar::Number),
            size: size.map(Scalar::Number),
            color: None,
        })
        .unwrap();
    }

    fn export(
        e: &mut Engine,
        doc: DocId,
        path: &str,
        format: DrawingFormat,
        hidden: Option<bool>,
    ) -> CommandResult {
        e.execute(Command::ExportDrawing {
            doc,
            path: path.into(),
            format,
            views: None,
            scale: None,
            hidden_lines: hidden,
            dimensions: None,
            balloons: None,
            bom: None,
            title: Some("Test sheet".into()),
            annotations: None,
            revisions: None,
            sheets: None,
            config: None,
        })
        .unwrap()
    }

    #[test]
    fn a_box_drawing_has_views_dimensions_and_a_title_block() {
        let mut e = Engine::new();
        let doc = create(&mut e, "block");
        add_box(&mut e, doc, "block", [0.0, 0.0, 2.5], [20.0, 10.0, 5.0]);
        let path = temp_file("box", "svg");
        let result = export(&mut e, doc, &path, DrawingFormat::Svg, None);
        match result {
            CommandResult::DrawingExported { views, curves, .. } => {
                assert_eq!(views, 4);
                assert!(curves > 20, "expected real geometry, got {curves} curves");
            }
            r => panic!("unexpected {r:?}"),
        }
        let svg = std::fs::read_to_string(&path).unwrap();
        for needle in [
            "data-layer=\"visible\"",
            "data-layer=\"hidden\"",
            "data-layer=\"dimensions\"",
            "data-layer=\"annotations\"",
            "data-layer=\"sheet\"",
            "FRONT",
            "TOP",
            "RIGHT",
            "ISO",
            "Test sheet",
            "SCALE 1:1",
            "UNITS mm",
        ] {
            assert!(svg.contains(needle), "missing {needle} in SVG\n{svg}");
        }
        // Overall dimensions: width 20 appears in more than one view.
        assert!(
            svg.matches(">20</text>").count() >= 2,
            "width dimension missing"
        );
        assert!(svg.contains(">10</text>"), "depth dimension missing");
        assert!(svg.contains(">5</text>"), "height dimension missing");

        // Same scene + options -> identical bytes.
        let path2 = temp_file("box2", "svg");
        export(&mut e, doc, &path2, DrawingFormat::Svg, None);
        assert_eq!(
            std::fs::read(&path).unwrap(),
            std::fs::read(&path2).unwrap()
        );
        let _ = std::fs::remove_file(path);
        let _ = std::fs::remove_file(path2);
    }

    #[test]
    fn crease_duplicated_vertices_do_not_create_diagonal_edges() {
        // A boolean result carries one vertex per triangle corner (for crease
        // normals). Drawing topology must index the *welded* array; using the
        // raw buffer draws long diagonals between unrelated corners.
        let mut e = Engine::new();
        let doc = create(&mut e, "bored plate");
        add_box(&mut e, doc, "body", [0.0, 0.0, 2.5], [60.0, 30.0, 5.0]);
        for x in [-18.0, 18.0] {
            e.execute(Command::AddCylinder {
                doc,
                name: "hole".into(),
                center: [Scalar::Number(x), Scalar::Number(0.0), Scalar::Number(2.5)],
                radius: Scalar::Number(5.0),
                height: Scalar::Number(15.0),
                segments: Some(32),
                color: None,
            })
            .unwrap();
        }
        e.execute(Command::Boolean {
            doc,
            op: wright_protocol::BooleanOp::Difference,
            entities: vec![1, 2, 3],
            name: Some("plate".into()),
            color: None,
        })
        .unwrap();
        for id in [1, 2, 3] {
            e.execute(Command::Delete { doc, entity: id }).unwrap();
        }
        let d = e.doc_for_test(doc);
        let items = collect_items(d).unwrap();
        assert_eq!(items.len(), 1);
        let spec = DrawingViewSpec {
            view: ViewKind::Top,
            at: None,
            dimensions: None,
            scale: None,
            section: None,
            detail: None,
            auxiliary: None,
        };
        let plans = plan_views(d, std::slice::from_ref(&spec), 1.0, true, false).unwrap();
        let view = build_view(&items, &plans[0], true);
        for run in view.visible.iter().chain(view.hidden.iter()) {
            let a = run[0];
            let b = run[run.len() - 1];
            let dx = (b[0] - a[0]).abs();
            let dy = (b[1] - a[1]).abs();
            let long = ((dx * dx + dy * dy).sqrt()) > 12.0;
            assert!(
                !long || dx < 1e-6 || dy < 1e-6,
                "unexpected diagonal edge {a:?} -> {b:?} (dx={dx}, dy={dy})"
            );
        }
    }

    #[test]
    fn hidden_lines_can_be_turned_off() {
        let mut e = Engine::new();
        let doc = create(&mut e, "hidden");
        add_box(&mut e, doc, "a", [0.0, 0.0, 2.5], [20.0, 10.0, 5.0]);
        add_box(&mut e, doc, "b", [10.0, 0.0, 7.5], [20.0, 10.0, 5.0]);
        let on = temp_file("hidden_on", "svg");
        let off = temp_file("hidden_off", "svg");
        let on_bytes = match export(&mut e, doc, &on, DrawingFormat::Svg, Some(true)) {
            CommandResult::DrawingExported { bytes, .. } => bytes,
            r => panic!("unexpected {r:?}"),
        };
        let off_bytes = match export(&mut e, doc, &off, DrawingFormat::Svg, Some(false)) {
            CommandResult::DrawingExported { bytes, .. } => bytes,
            r => panic!("unexpected {r:?}"),
        };
        assert!(
            off_bytes < on_bytes,
            "hiding hidden lines should shorten the sheet"
        );
        let svg = std::fs::read_to_string(&off).unwrap();
        assert!(svg.contains("data-layer=\"hidden\""));
        // The hidden group is empty when the option is off.
        let start = svg.find("data-layer=\"hidden\"").unwrap();
        let end = svg[start..].find("</g>").unwrap() + start;
        let group = &svg[start..end];
        assert!(
            !group.contains("<path") && !group.contains("<line"),
            "{group}"
        );
        let _ = std::fs::remove_file(on);
        let _ = std::fs::remove_file(off);
    }

    #[test]
    fn dxf_drawing_carries_text_and_named_layers() {
        let mut e = Engine::new();
        let doc = create(&mut e, "dxf block");
        add_box(&mut e, doc, "block", [0.0, 0.0, 2.5], [20.0, 10.0, 5.0]);
        let path = temp_file("box", "dxf");
        export(&mut e, doc, &path, DrawingFormat::Dxf, None);
        let dxf = std::fs::read_to_string(&path).unwrap();
        assert!(dxf.contains("\nTEXT\n"));
        assert!(dxf.contains("Test sheet"));
        assert!(dxf.contains("\nvisible\n"));
        assert!(dxf.contains("\ndimensions\n"));
        assert!(dxf.contains("\nsheet\n"));
        assert!(dxf.contains("\nFRONT\n"));
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn assembly_drawings_get_balloons_and_a_bom() {
        let mut e = Engine::new();
        let part = create(&mut e, "screw part");
        add_box(&mut e, part, "body", [0.0, 0.0, 5.0], [6.0, 6.0, 10.0]);
        let asm = create(&mut e, "assembly");
        e.execute(Command::ImportPart {
            doc: asm,
            name: Some("screw".into()),
            path: None,
            from: Some(part),
        })
        .unwrap();
        for (i, name) in ["s1", "s2"].iter().enumerate() {
            e.execute(Command::AddInstance {
                doc: asm,
                part: "screw".into(),
                name: (*name).into(),
                translation: Some([
                    Scalar::Number(i as f64 * 20.0),
                    Scalar::Number(0.0),
                    Scalar::Number(0.0),
                ]),
                rotation_deg: None,
                scale: None,
                parameters: None,
                color: None,
                material: None,
            })
            .unwrap();
        }
        let path = temp_file("assembly", "svg");
        export(&mut e, asm, &path, DrawingFormat::Svg, None);
        let svg = std::fs::read_to_string(&path).unwrap();
        for needle in ["ITEM", "PART", "QTY", "screw", ">2</text>"] {
            assert!(svg.contains(needle), "missing {needle}");
        }
        // Two instances -> two balloons (item 1) in the front view.
        assert!(svg.matches(">1</text>").count() >= 2);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn drawing_views_and_annotations_are_configurable() {
        let mut e = Engine::new();
        let doc = create(&mut e, "custom");
        add_box(&mut e, doc, "block", [0.0, 0.0, 2.5], [20.0, 10.0, 5.0]);
        let path = temp_file("custom", "svg");
        e.execute(Command::ExportDrawing {
            doc,
            path: path.clone(),
            format: DrawingFormat::Svg,
            views: Some(vec![
                DrawingViewSpec {
                    view: ViewKind::Front,
                    at: Some([50.0, 50.0]),
                    dimensions: Some(false),
                    scale: None,
                    section: None,
                    detail: None,
                    auxiliary: None,
                },
                DrawingViewSpec {
                    view: ViewKind::Iso,
                    at: Some([150.0, 50.0]),
                    dimensions: None,
                    scale: None,
                    section: None,
                    detail: None,
                    auxiliary: None,
                },
            ]),
            scale: Some(2.0),
            hidden_lines: Some(false),
            dimensions: None,
            balloons: Some(false),
            bom: Some(false),
            title: Some("Custom".into()),
            annotations: Some(vec![DrawingAnnotation {
                text: "CHECK ALL EDGES".into(),
                at: [20.0, 20.0],
                leader: None,
                tolerance: None,
                frame: None,
            }]),
            revisions: None,
            sheets: None,
            config: None,
        })
        .unwrap();
        let svg = std::fs::read_to_string(&path).unwrap();
        assert!(svg.contains("FRONT"));
        assert!(svg.contains("ISO"));
        assert!(!svg.contains("TOP"));
        assert!(svg.contains("CHECK ALL EDGES"));
        assert!(svg.contains("SCALE 2:1"));
        // The front view's dimensions are disabled, so no 20 dimension text.
        assert!(!svg.contains(">20</text>"));
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn drawing_is_a_session_command_and_needs_solids() {
        let mut e = Engine::new();
        let doc = create(&mut e, "empty");
        let path = temp_file("empty", "svg");
        let err = e
            .execute(Command::ExportDrawing {
                doc,
                path: path.clone(),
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
            })
            .unwrap_err()
            .to_string();
        assert!(err.contains("no printable solids"), "{err}");
        assert!(!std::path::Path::new(&path).exists());

        add_box(&mut e, doc, "block", [0.0, 0.0, 2.5], [20.0, 10.0, 5.0]);
        let before = match e.execute(Command::GetProgram { doc }).unwrap() {
            CommandResult::Program { program, .. } => program.len(),
            r => panic!("unexpected {r:?}"),
        };
        export(&mut e, doc, &path, DrawingFormat::Svg, None);
        let after = match e.execute(Command::GetProgram { doc }).unwrap() {
            CommandResult::Program { program, .. } => program.len(),
            r => panic!("unexpected {r:?}"),
        };
        assert_eq!(before, after, "drawing export must not enter the program");
        let _ = std::fs::remove_file(path);
    }

    fn bored_plate(e: &mut Engine, name: &str) -> DocId {
        let doc = create(e, name);
        add_box(e, doc, "plate", [0.0, 0.0, 2.5], [60.0, 30.0, 5.0]);
        for x in [-18.0, 18.0] {
            e.execute(Command::AddCylinder {
                doc,
                name: "bore".into(),
                center: [Scalar::Number(x), Scalar::Number(0.0), Scalar::Number(2.5)],
                radius: Scalar::Number(4.0),
                height: Scalar::Number(20.0),
                segments: Some(32),
                color: None,
            })
            .unwrap();
        }
        e.execute(Command::Boolean {
            doc,
            op: wright_protocol::BooleanOp::Difference,
            entities: vec![1, 2, 3],
            name: Some("plate".into()),
            color: None,
        })
        .unwrap();
        for id in [1, 2, 3] {
            e.execute(Command::Delete { doc, entity: id }).unwrap();
        }
        doc
    }

    fn export_m29(
        e: &mut Engine,
        doc: DocId,
        path: &str,
        format: DrawingFormat,
        views: Option<Vec<DrawingViewSpec>>,
        annotations: Option<Vec<DrawingAnnotation>>,
        revisions: Option<Vec<DrawingRevision>>,
        sheets: Option<Vec<DrawingSheetSpec>>,
    ) -> CommandResult {
        e.execute(Command::ExportDrawing {
            doc,
            path: path.into(),
            format,
            views,
            scale: None,
            hidden_lines: None,
            dimensions: None,
            balloons: None,
            bom: None,
            title: Some("M29 sheet".into()),
            annotations,
            revisions,
            sheets,
            config: None,
        })
        .unwrap()
    }

    fn plain_view(view: ViewKind) -> DrawingViewSpec {
        DrawingViewSpec {
            view,
            at: None,
            dimensions: None,
            scale: None,
            section: None,
            detail: None,
            auxiliary: None,
        }
    }

    #[test]
    fn section_detail_and_auxiliary_views_carry_hatching_and_labels() {
        let mut e = Engine::new();
        let doc = bored_plate(&mut e, "m29 plate");
        let path = temp_file("m29_views", "svg");
        let views = vec![
            plain_view(ViewKind::Front),
            plain_view(ViewKind::Top),
            DrawingViewSpec {
                view: ViewKind::Section,
                at: None,
                dimensions: None,
                scale: None,
                section: Some(SectionSpec {
                    origin: [0.0, 0.0, 0.0],
                    normal: [0.0, 1.0, 0.0],
                    datum: None,
                    up: None,
                    hatch_angle_deg: Some(45.0),
                    hatch_spacing_mm: Some(2.0),
                    label: None,
                }),
                detail: None,
                auxiliary: None,
            },
            DrawingViewSpec {
                view: ViewKind::Detail,
                at: None,
                dimensions: None,
                scale: None,
                section: None,
                detail: Some(DetailSpec {
                    view: ViewKind::Top,
                    center: [18.0, 0.0, 2.5],
                    radius: 8.0,
                    scale: Some(2.5),
                    label: None,
                }),
                auxiliary: None,
            },
            DrawingViewSpec {
                view: ViewKind::Auxiliary,
                at: None,
                dimensions: None,
                scale: None,
                section: None,
                detail: None,
                auxiliary: Some(AuxiliarySpec {
                    direction: [0.5, 1.0, 0.0],
                    up: None,
                    label: None,
                }),
            },
        ];
        let result = export_m29(&mut e, doc, &path, DrawingFormat::Svg, Some(views), None, None, None);
        match result {
            CommandResult::DrawingExported {
                views,
                sheets,
                paths,
                ..
            } => {
                assert_eq!(views, 5);
                assert_eq!(sheets, 1);
                assert!(paths.is_empty());
            }
            r => panic!("unexpected {r:?}"),
        }
        let svg = std::fs::read_to_string(&path).unwrap();
        for needle in [
            "SECTION A-A",
            "DETAIL A  SCALE 2.5:1",
            "AUX A",
            "data-layer=\"hatch\"",
            "Ø8",
        ] {
            assert!(svg.contains(needle), "missing {needle}");
        }
        // The hatch group really contains geometry, not just an empty layer.
        let start = svg.find("data-layer=\"hatch\"").unwrap();
        let end = svg[start..].find("</g>").unwrap() + start;
        assert!(svg[start..end].contains("<path"), "empty hatch group");
        // The detail view draws its crop circle on the annotation layer.
        let start = svg.find("data-layer=\"annotations\"").unwrap();
        let end = svg[start..].find("</g>").unwrap() + start;
        assert!(
            svg[start..end].matches("<path").count() >= 1
                && svg[start..end].contains("<line"),
            "detail circle and leader missing"
        );
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn revision_table_columns_fit_their_headers() {
        // PDF text is Helvetica; uppercase advances at roughly 0.7 em, wider
        // than the 0.6 em estimate the SVG writer and bounds use. Every header
        // plus its left inset has to stay inside its column.
        const HELVETICA_UPPER_EM: f64 = 0.7;
        for (col, header) in REVISION_COLS.iter().zip(REVISION_HEADERS) {
            let width = header.chars().count() as f64 * TABLE_TEXT_H * HELVETICA_UPPER_EM;
            assert!(
                width + TABLE_TEXT_INSET <= *col,
                "{header} needs {width} mm in a {col} mm column"
            );
        }
    }

    #[test]
    fn tolerances_gdt_revisions_and_multi_sheet_pdf_are_written() {
        let mut e = Engine::new();
        let doc = bored_plate(&mut e, "m29 revision");
        let revisions = vec![
            DrawingRevision {
                rev: "A".into(),
                description: "Initial release".into(),
                date: Some("2026-01-10".into()),
                approved: Some("SK".into()),
            },
            DrawingRevision {
                rev: "B".into(),
                description: "Add counterbore".into(),
                date: Some("2026-02-02".into()),
                approved: Some("SK".into()),
            },
        ];
        let annotations = vec![
            DrawingAnnotation {
                text: "Ø8".into(),
                at: [10.0, 10.0],
                leader: Some([30.0, 30.0]),
                tolerance: Some(DimensionTolerance { upper: 0.1, lower: None }),
                frame: Some(GdtFrame {
                    symbol: "position".into(),
                    tolerance: 0.05,
                    datums: vec!["A".into(), "B".into()],
                }),
            },
            DrawingAnnotation {
                text: "12".into(),
                at: [10.0, -10.0],
                leader: None,
                tolerance: Some(DimensionTolerance { upper: 0.1, lower: Some(-0.05) }),
                frame: None,
            },
        ];

        // Single-sheet SVG: title block revision, revision table, tolerance,
        // feature-control frame and its leader.
        let svg_path = temp_file("m29_rev", "svg");
        export_m29(
            &mut e,
            doc,
            &svg_path,
            DrawingFormat::Svg,
            Some(vec![plain_view(ViewKind::Front)]),
            Some(annotations.clone()),
            Some(revisions.clone()),
            None,
        );
        let svg = std::fs::read_to_string(&svg_path).unwrap();
        for needle in [
            "REV B",
            "DESCRIPTION",
            "APPROVED",
            "2026-02-02",
            "±0.1",
            "POS",
            "Ø0.05",
            "Initial release",
            "+0.1/-0.05",
        ] {
            assert!(svg.contains(needle), "missing {needle}\n{svg}");
        }

        // Multi-sheet SVG: one numbered file per sheet and both listed.
        let multi = temp_file("m29_multi", "svg");
        let sheets = vec![
            DrawingSheetSpec {
                title: Some("Sheet one".into()),
                views: Some(vec![plain_view(ViewKind::Front)]),
                annotations: None,
                scale: None,
            },
            DrawingSheetSpec {
                title: Some("Sheet two".into()),
                views: Some(vec![plain_view(ViewKind::Top)]),
                annotations: Some(annotations.clone()),
                scale: Some(2.0),
            },
        ];
        match export_m29(
            &mut e,
            doc,
            &multi,
            DrawingFormat::Svg,
            None,
            None,
            Some(revisions.clone()),
            Some(sheets.clone()),
        ) {
            CommandResult::DrawingExported { sheets, paths, .. } => {
                assert_eq!(sheets, 2);
                assert_eq!(paths.len(), 2);
                assert!(paths[0].ends_with("-1.svg"), "{}", paths[0]);
                assert!(paths[1].ends_with("-2.svg"), "{}", paths[1]);
            }
            r => panic!("unexpected {r:?}"),
        }
        assert!(std::path::Path::new(&multi.replace(".svg", "-1.svg")).exists());
        assert!(std::path::Path::new(&multi.replace(".svg", "-2.svg")).exists());

        // Multi-page PDF: one file, two pages, byte-stable.
        let pdf = temp_file("m29_multi", "pdf");
        match export_m29(
            &mut e,
            doc,
            &pdf,
            DrawingFormat::Pdf,
            None,
            None,
            Some(revisions.clone()),
            Some(sheets.clone()),
        ) {
            CommandResult::DrawingExported { sheets, format, .. } => {
                assert_eq!(sheets, 2);
                assert_eq!(format, "pdf");
            }
            r => panic!("unexpected {r:?}"),
        }
        let bytes = std::fs::read(&pdf).unwrap();
        assert!(bytes.starts_with(b"%PDF-1.4"));
        let text = String::from_utf8_lossy(&bytes);
        assert!(text.contains("/Count 2"), "PDF is not two pages");
        let pdf2 = temp_file("m29_multi2", "pdf");
        export_m29(
            &mut e,
            doc,
            &pdf2,
            DrawingFormat::Pdf,
            None,
            None,
            Some(revisions),
            Some(sheets),
        );
        assert_eq!(
            bytes,
            std::fs::read(&pdf2).unwrap(),
            "PDF export must be byte-stable"
        );
        let _ = std::fs::remove_file(&pdf);
        let _ = std::fs::remove_file(&pdf2);
        let _ = std::fs::remove_file(&svg_path);
        let _ = std::fs::remove_file(&multi);
        let _ = std::fs::remove_file(multi.replace(".svg", "-1.svg"));
        let _ = std::fs::remove_file(multi.replace(".svg", "-2.svg"));
    }

    #[test]
    fn derived_views_validate_their_specs() {
        let mut e = Engine::new();
        let doc = bored_plate(&mut e, "m29 invalid");
        let path = temp_file("m29_bad", "svg");
        let err = e
            .execute(Command::ExportDrawing {
                doc,
                path: path.clone(),
                format: DrawingFormat::Svg,
                views: Some(vec![plain_view(ViewKind::Section)]),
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
            })
            .unwrap_err()
            .to_string();
        assert!(err.contains("section"), "{err}");

        // `sheets` and top-level `views` are mutually exclusive.
        let err = e
            .execute(Command::ExportDrawing {
                doc,
                path: path.clone(),
                format: DrawingFormat::Svg,
                views: Some(vec![plain_view(ViewKind::Front)]),
                scale: None,
                hidden_lines: None,
                dimensions: None,
                balloons: None,
                bom: None,
                title: None,
                annotations: None,
                revisions: None,
                sheets: Some(vec![DrawingSheetSpec {
                    title: None,
                    views: None,
                    annotations: None,
                    scale: None,
                }]),
                config: None,
            })
            .unwrap_err()
            .to_string();
        assert!(err.contains("either"), "{err}");
        assert!(!std::path::Path::new(&path).exists());
    }
}
