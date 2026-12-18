//! Shared mesh queries: bounds and welded-triangle geometry.
//!
//! `assembly`, `measure`, `validate`, `print`, `hole`, `shell` and `split`
//! each grew their own bounding-box walk, and `validate`/`print` duplicated a
//! triangle builder and a ray/triangle test almost line for line. This module
//! holds the single implementation.
//!
//! The empty-mesh convention is the one every caller already used: bounds are
//! a zero box (not infinities), so a diagonal is `0.0` and a solid with no
//! geometry reports no extent rather than a nonsensical one.

use wright_protocol::{Bbox, Mat4, Mesh, Vec3};

use crate::mat4;
use crate::vecmath::{cross, dot, length, length2, normalize, sub};
use crate::{Error, Result};

/// Reject a mesh whose buffers contain non-finite coordinates/normals or
/// out-of-range triangle indices. This is the mesh-boundary guard: geometry
/// is stored as `f32`, so an `f64` argument that overflowed on cast must fail
/// before it becomes an entity.
pub(crate) fn validate_mesh_finite(mesh: &Mesh, label: &str) -> Result<()> {
    if mesh.positions.iter().flatten().any(|v| !v.is_finite()) {
        return Err(Error::Invalid(format!(
            "{label} contains a non-finite vertex (hint: geometry coordinates must be finite 32-bit floats)"
        )));
    }
    if mesh.normals.iter().flatten().any(|v| !v.is_finite()) {
        return Err(Error::Invalid(format!(
            "{label} contains a non-finite normal (hint: geometry coordinates must be finite 32-bit floats)"
        )));
    }
    if mesh.indices.len() % 3 != 0 {
        return Err(Error::Invalid(format!(
            "{label} has an index count that is not a multiple of 3 (got {})",
            mesh.indices.len()
        )));
    }
    let len = mesh.positions.len();
    if let Some(bad) = mesh.indices.iter().find(|&&i| i as usize >= len) {
        return Err(Error::Invalid(format!(
            "{label} references vertex {bad}, but the mesh has only {len} vertices"
        )));
    }
    Ok(())
}

fn validate_transform_matrix(m: &Mat4, label: &str) -> Result<()> {
    if m.iter().flatten().any(|v| !v.is_finite()) {
        return Err(Error::Invalid(format!(
            "{label} has a non-finite transform (hint: translation, rotation and scale must be finite 32-bit floats)"
        )));
    }
    Ok(())
}

/// Check that every transformed vertex is finite, without requiring a
/// printable solid. Used when storing geometry (sketches may be empty or
/// flat); exports additionally require non-empty, non-collapsed triangles.
pub(crate) fn validate_placed_mesh(
    mesh: &Mesh,
    transform: &Mat4,
    label: &str,
) -> Result<()> {
    validate_mesh_finite(mesh, label)?;
    validate_transform_matrix(transform, label)?;
    for p in &mesh.positions {
        let w = mat4::transform_point(transform, *p);
        if w.iter().any(|v| !v.is_finite()) {
            return Err(Error::Invalid(format!(
                "{label} has a non-finite world-space coordinate after transform (hint: the placement overflows 32-bit floats)"
            )));
        }
    }
    Ok(())
}

/// Validate a mesh as exportable geometry: finite local/world coordinates,
/// structurally valid indices, at least one triangle, and at least one
/// non-degenerate (positive-area) triangle. Empty or collapsed geometry is
/// rejected before any writer can emit a corrupt or empty artifact.
pub(crate) fn validate_export_mesh(
    mesh: &Mesh,
    transform: &Mat4,
    label: &str,
) -> Result<()> {
    validate_transform_matrix(transform, label)?;
    validate_mesh_finite(mesh, label)?;
    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return Err(Error::Invalid(format!(
            "nothing to export: {label} has empty geometry"
        )));
    }
    let mut any_area = false;
    for tri in mesh.indices.chunks_exact(3) {
        let p: [[f32; 3]; 3] = std::array::from_fn(|i| {
            mat4::transform_point(transform, mesh.positions[tri[i] as usize])
        });
        if p.iter().flatten().any(|v| !v.is_finite()) {
            return Err(Error::Invalid(format!(
                "{label} has a non-finite world-space coordinate after transform (hint: the placement overflows 32-bit floats)"
            )));
        }
        let a = p[0].map(f64::from);
        let b = p[1].map(f64::from);
        let c = p[2].map(f64::from);
        let e1 = sub(b, a);
        let e2 = sub(c, a);
        let n = cross(e1, e2);
        let area2 = dot(n, n);
        if !area2.is_finite() {
            return Err(Error::Invalid(format!(
                "{label} has a triangle whose area overflows 32-bit float coordinates"
            )));
        }
        if area2 > 0.0 {
            any_area = true;
        }
    }
    if !any_area {
        return Err(Error::Invalid(format!(
            "{label} geometry is collapsed (every triangle has zero area)"
        )));
    }
    Ok(())
}

/// Zero-length box, the bounds of an empty mesh.
pub fn zero_bbox() -> Bbox {
    Bbox {
        min: [0.0; 3],
        max: [0.0; 3],
    }
}

/// Tight bounds over a mesh's local vertex positions.
pub fn bbox_of(mesh: &Mesh) -> Bbox {
    bbox_of_positions(
        mesh.positions
            .iter()
            .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64]),
    )
}

/// True when two boxes overlap or touch within `tol`.
pub fn bbox_overlaps(a: &Bbox, b: &Bbox, tol: f64) -> bool {
    (0..3).all(|i| a.min[i] <= b.max[i] + tol && b.min[i] <= a.max[i] + tol)
}

/// Tight bounds over already-f64 positions.
pub fn bbox_from_positions(positions: &[[f64; 3]]) -> Bbox {
    bbox_of_positions(positions.iter().copied())
}

fn bbox_of_positions(points: impl Iterator<Item = Vec3>) -> Bbox {
    let mut lo = [f64::MAX; 3];
    let mut hi = [f64::MIN; 3];
    let mut any = false;
    for p in points {
        any = true;
        for i in 0..3 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    if any {
        Bbox { min: lo, max: hi }
    } else {
        zero_bbox()
    }
}

/// `(min, max)` over f64 positions; a zero pair for an empty slice.
pub fn bounds(positions: &[[f64; 3]]) -> (Vec3, Vec3) {
    let b = bbox_from_positions(positions);
    (b.min, b.max)
}

/// Space diagonal of a box.
pub fn diagonal(b: &Bbox) -> f64 {
    length2(sub(b.max, b.min)).sqrt()
}

/// Distance from the box origin to its space-diagonal corner, i.e. the scale
/// most tolerances are derived from.
pub fn bbox_diagonal(mesh: &Mesh) -> f64 {
    diagonal(&bbox_of(mesh))
}

/// One welded triangle with the derived data the queries need.
///
/// `validate` uses `lo`/`hi` for its AABB sweep, `print` uses `hi` and the
/// `degenerate` flag; both get them from the same builder so their notions of
/// "same triangle" cannot drift.
#[derive(Debug, Clone, Copy)]
pub struct Tri {
    /// Welded vertex ids, in winding order.
    pub v: [u32; 3],
    pub p: [Vec3; 3],
    pub lo: Vec3,
    pub hi: Vec3,
    /// Unit normal; zero when the corner cross product is below `1e-12`.
    pub n: Vec3,
    /// Triangle area (mm²).
    pub area: f64,
    pub degenerate: bool,
}

impl Tri {
    /// True when the two triangles share a welded vertex id.
    pub fn shares_vertex(&self, other: &Tri) -> bool {
        self.v.iter().any(|x| other.v.contains(x))
    }
}

/// Build the welded triangle list. `welded` is a flat index buffer into
/// `positions` (the output of `edges::weld`).
pub fn build_triangles(positions: &[[f64; 3]], welded: &[u32]) -> Vec<Tri> {
    let mut out = Vec::with_capacity(welded.len() / 3);
    for tri in welded.chunks_exact(3) {
        let v = [tri[0], tri[1], tri[2]];
        let p = [
            positions[v[0] as usize],
            positions[v[1] as usize],
            positions[v[2] as usize],
        ];
        let c = cross(sub(p[1], p[0]), sub(p[2], p[0]));
        let len = length2(c).sqrt();
        let mut lo = [f64::MAX; 3];
        let mut hi = [f64::MIN; 3];
        for q in p {
            for i in 0..3 {
                lo[i] = lo[i].min(q[i]);
                hi[i] = hi[i].max(q[i]);
            }
        }
        out.push(Tri {
            v,
            p,
            lo,
            hi,
            n: normalize(c),
            area: 0.5 * len,
            degenerate: len < 1e-12,
        });
    }
    out
}

/// Centroid of a triangle's corners.
pub fn centroid(t: &Tri) -> Vec3 {
    [
        (t.p[0][0] + t.p[1][0] + t.p[2][0]) / 3.0,
        (t.p[0][1] + t.p[1][1] + t.p[2][1]) / 3.0,
        (t.p[0][2] + t.p[1][2] + t.p[2][2]) / 3.0,
    ]
}

/// Cut a welded mesh with a plane and return the intersection segments in
/// world space, plus the number of coplanar triangles.
///
/// `on_plane` is the signed-distance band that counts as "on the plane";
/// `dedup` welds repeated endpoints. They are separate arguments because the
/// callers derive them differently (a section weld is a fraction of the model
/// diagonal, a measurement uses the same value for both) and because the
/// tolerances are part of the result, not an implementation detail.
///
/// Each segment is oriented so that `d ∝ n_triangle × n_plane`, which makes a
/// cross-section counter-clockwise about the plane normal and lets inward-wound
/// hole surfaces subtract. Callers that only chain segments can ignore the
/// winding.
pub fn plane_cut(
    positions: &[[f64; 3]],
    welded: &[u32],
    origin: Vec3,
    normal: Vec3,
    on_plane: f64,
    dedup: f64,
) -> (Vec<[Vec3; 2]>, usize) {
    let mut segments = Vec::new();
    let mut coplanar = 0usize;
    for tri in welded.chunks_exact(3) {
        let p = [
            positions[tri[0] as usize],
            positions[tri[1] as usize],
            positions[tri[2] as usize],
        ];
        let d = p.map(|q| dot(sub(q, origin), normal));
        if d.iter().all(|v| v.abs() <= on_plane) {
            coplanar += 1;
            continue;
        }
        if d.iter().all(|v| *v > on_plane) || d.iter().all(|v| *v < -on_plane) {
            continue;
        }

        let mut points: Vec<Vec3> = Vec::with_capacity(3);
        for k in 0..3 {
            let j = (k + 1) % 3;
            if d[k].abs() <= on_plane {
                push_unique(&mut points, p[k], dedup);
            }
            if (d[k] > on_plane && d[j] < -on_plane) || (d[k] < -on_plane && d[j] > on_plane) {
                let t = d[k] / (d[k] - d[j]);
                let q = [
                    p[k][0] + t * (p[j][0] - p[k][0]),
                    p[k][1] + t * (p[j][1] - p[k][1]),
                    p[k][2] + t * (p[j][2] - p[k][2]),
                ];
                push_unique(&mut points, q, dedup);
            }
        }
        if points.len() != 2 || length(sub(points[0], points[1])) <= dedup {
            continue;
        }

        let tri_normal = cross(sub(p[1], p[0]), sub(p[2], p[0]));
        let guide = cross(tri_normal, normal);
        let (mut a, mut b) = (points[0], points[1]);
        if length(guide) > 1e-12 && dot(sub(b, a), guide) < 0.0 {
            std::mem::swap(&mut a, &mut b);
        }
        segments.push([a, b]);
    }
    (segments, coplanar)
}

fn push_unique(points: &mut Vec<Vec3>, p: Vec3, tol: f64) {
    if points.iter().all(|q| length(sub(*q, p)) > tol) {
        points.push(p);
    }
}

/// Ray/triangle intersection, returning the positive distance along a unit
/// `dir`. Two-sided: an inward ray fired from inside the solid still reaches
/// the opposite surface regardless of winding.
pub fn ray_triangle(origin: Vec3, dir: Vec3, tri: &[Vec3; 3]) -> Option<f64> {
    let (a, b, c) = (tri[0], tri[1], tri[2]);
    let e1 = sub(b, a);
    let e2 = sub(c, a);
    let h = cross(dir, e2);
    let det = dot(e1, h);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let s = sub(origin, a);
    let u = dot(s, h) * inv;
    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
        return None;
    }
    let q = cross(s, e1);
    let v = dot(dir, q) * inv;
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return None;
    }
    let t = dot(e2, q) * inv;
    (t > 1e-9).then_some(t)
}
