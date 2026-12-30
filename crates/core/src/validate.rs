//! Trust checks: is a triangle mesh a printable solid, how thin is it, and
//! did a rebuild really change anything?
//!
//! Everything here is deterministic and cheap enough to run in an agent loop:
//!
//! * **Topology** — weld vertices by exact f32 bits (the same rule as the
//!   boolean kernel and `edges::sharp_edges`) and count the triangles on
//!   every undirected edge. One triangle means a hole, more than two means a
//!   non-manifold edge.
//! * **Self-intersection** — a sweep over triangle AABBs sorted by min X,
//!   with a triangle/triangle test that skips topological neighbours. The
//!   check is intentionally approximate: it proves "none found", not
//!   "mathematically none exists".
//! * **Minimum wall** — one inward ray per sampled triangle; the nearest
//!   non-adjacent surface hit is the local thickness. Sampling is capped so
//!   the cost stays linear-ish in triangle count.
//! * **Signatures** — FNV-1a over entity name, placement, color and geometry.
//!   Same bits in, same hex string out, so a scene diff can compare two
//!   revisions without shipping meshes.
//!
//! No randomness, clocks, hash iteration or locale-dependent formatting.

use std::collections::BTreeMap;

use crate::hash::{sketch_elements, Fnv};
use crate::meshutil::{
    bbox_from_positions, bbox_of, build_triangles, centroid, diagonal, ray_triangle, Tri,
};
use crate::vecmath::{cross, dot, length, midpoint, sub};
use crate::{Entity, Shape, edges};
use wright_protocol::{Bbox, EntityId, Mesh, Vec3};

/// Cap on the number of reported self-intersection locations.
const MAX_INTERSECTION_POINTS: usize = 8;
/// Cap on the number of triangles sampled for the wall estimate.
const MAX_WALL_SAMPLES: usize = 256;

/// One boolean operand's descriptor used to attribute a result
/// self-intersection to the source whose bounding box contains it.
#[derive(Debug, Clone)]
pub struct IntersectionSource {
    pub id: EntityId,
    pub name: String,
    pub kind: &'static str,
    /// Last in-place geometry edit before the boolean (for example
    /// `chamfer at step 2 (distance=1.6)`), when the program has one.
    pub feature: Option<String>,
    /// World-space bounding box of the source solid.
    pub bbox: Bbox,
}

impl IntersectionSource {
    fn label(&self, index: usize) -> String {
        let feature = self
            .feature
            .as_deref()
            .map(|f| format!("; {f}"))
            .unwrap_or_default();
        format!(
            "input {} (entity {} '{}', {}{})",
            index + 1,
            self.id,
            self.name,
            self.kind,
            feature
        )
    }
}

/// Focused self-intersection sweep for callers that only need the count and
/// sample points (boolean command diagnostics), without the rest of the trust
/// check. Works in whatever space `mesh` is in; self-intersection is invariant
/// under translation.
pub fn self_intersection_report(mesh: &Mesh) -> (usize, Vec<Vec3>) {
    let (positions, welded) = match edges::weld(mesh) {
        Ok(pair) => pair,
        Err(_) => return (0, Vec::new()),
    };
    let triangles = build_triangles(&positions, &welded);
    self_intersections(&triangles, &positions)
}

fn triangle_is_degenerate(positions: &[[f64; 3]], tri: &[u32]) -> bool {
    let (p0, p1, p2) = (
        positions[tri[0] as usize],
        positions[tri[1] as usize],
        positions[tri[2] as usize],
    );
    let n = cross(sub(p1, p0), sub(p2, p0));
    dot(n, n) < 1e-24
}

/// Focused degenerate-triangle count for command-time diagnostics, matching
/// `check_solid`'s `degenerate_tris` without running the rest of the trust
/// check. Works in whatever space `mesh` is in.
pub fn degenerate_triangle_count(mesh: &Mesh) -> usize {
    let (positions, welded) = match edges::weld(mesh) {
        Ok(pair) => pair,
        Err(_) => return 0,
    };
    welded
        .chunks_exact(3)
        .filter(|tri| triangle_is_degenerate(&positions, tri))
        .count()
}

/// Shared wording for degenerate-triangle diagnostics in boolean warnings and
/// `validate`.
pub fn describe_degenerate_triangles(count: usize) -> String {
    format!(
        "{count} degenerate triangle(s) (zero area after welding; usually a \
         coplanar/coincident face, e.g. a boss or standoff top flush with its target \
         surface. validate tolerates them, but if a later boolean needs a clean mesh \
         extend the feature slightly past the surface and trim it flush with a cutter)"
    )
}

/// Format the first self-intersection point and which source bounding boxes
/// contain it. With one matching input that input is named as the suspect;
/// otherwise every candidate is listed so the caller can narrow it down.
pub fn describe_self_intersections(points: &[Vec3], sources: &[IntersectionSource]) -> String {
    let Some(p) = points.first().copied() else {
        return "no sample intersection point is available".into();
    };
    let at = format!("the first intersection is near ({:.2}, {:.2}, {:.2})", p[0], p[1], p[2]);
    let inside: Vec<(usize, &IntersectionSource)> = sources
        .iter()
        .enumerate()
        .filter(|(_, source)| point_in_bbox(p, source.bbox))
        .collect();
    match inside.len() {
        0 => format!("{at} and outside every input bounding box"),
        1 => {
            let (index, source) = inside[0];
            format!(
                "{at} and lies inside {} only (suspect this source)",
                source.label(index)
            )
        }
        n => {
            let labels = inside
                .iter()
                .map(|(index, source)| source.label(*index))
                .collect::<Vec<_>>()
                .join(", ");
            format!(
                "{at} and lies inside the bounding boxes of {n} inputs ({labels}); \
                 cannot narrow it to a single source"
            )
        }
    }
}

fn point_in_bbox(p: Vec3, bbox: Bbox) -> bool {
    let pad = (diagonal(&bbox) * 1e-5).max(1e-6);
    (0..3).all(|axis| p[axis] >= bbox.min[axis] - pad && p[axis] <= bbox.max[axis] + pad)
}

/// One source solid offered when attributing a thin-wall measurement or an
/// overhang patch to the feature that produced it. A Boolean result offers
/// its leaf operands, each with its defining step and last in-place edit.
#[derive(Debug, Clone)]
pub struct SurfaceSource {
    pub id: EntityId,
    pub name: String,
    pub kind: &'static str,
    /// Defining step and/or last in-place feature (for example
    /// `extrude at step 12 from sketch 3 'lip'; chamfer at step 20`).
    pub feature: Option<String>,
    /// World-space triangles, used to measure the closest source surface.
    pub triangles: Vec<[Vec3; 3]>,
}

impl SurfaceSource {
    fn label(&self) -> String {
        let feature = self
            .feature
            .as_deref()
            .map(|f| format!("; {f}"))
            .unwrap_or_default();
        format!(
            "entity {} '{}' ({}{})",
            self.id,
            self.name,
            self.kind,
            feature
        )
    }

    fn distance_to(&self, p: Vec3) -> f64 {
        self.triangles
            .iter()
            .map(|&tri| crate::refs::point_triangle_distance(p, tri))
            .fold(f64::INFINITY, f64::min)
    }
}

/// Pair a surface point with the nearest source surface. Equally-close
/// sources (coplanar/touching operands) are listed together instead of
/// picking one arbitrarily; `None` when there is nothing to attribute.
pub fn describe_nearest_surface(p: Vec3, sources: &[SurfaceSource]) -> Option<String> {
    if sources.is_empty() {
        return None;
    }
    let distances: Vec<f64> = sources.iter().map(|s| s.distance_to(p)).collect();
    let best = distances
        .iter()
        .copied()
        .filter(|d| d.is_finite())
        .fold(f64::INFINITY, f64::min);
    if !best.is_finite() {
        return None;
    }
    let tol = (best * 1e-3).max(1e-4);
    let mut near: Vec<usize> = distances
        .iter()
        .enumerate()
        .filter(|(_, d)| **d <= best + tol)
        .map(|(i, _)| i)
        .collect();
    near.sort_by_key(|&i| (distances[i].to_bits(), i));
    if near.len() == 1 {
        let i = near[0];
        return Some(format!(
            "nearest source {} ({:.2} mm away)",
            sources[i].label(),
            distances[i]
        ));
    }
    let labels = near
        .iter()
        .map(|&i| format!("{} ({:.2} mm)", sources[i].label(), distances[i]))
        .collect::<Vec<_>>()
        .join(", ");
    Some(format!(
        "{} equidistant nearest sources: {labels}",
        near.len()
    ))
}

/// The geometry part of a solid validation report.
#[derive(Debug, Clone)]
pub struct MeshCheck {
    pub watertight: bool,
    pub open_edges: usize,
    pub non_manifold_edges: usize,
    pub degenerate_tris: usize,
    pub self_intersections: usize,
    pub self_intersection_points: Vec<Vec3>,
    pub volume: f64,
    pub bbox: Bbox,
    pub tris: usize,
    pub min_wall: Option<f64>,
    pub min_wall_at: Option<Vec3>,
}

/// Check a **world-space** mesh. `min_wall` is measured as-is (the caller
/// decides whether to skip it for open meshes); it is always `None` when the
/// mesh is not watertight, because an inward ray would escape through the
/// hole and the number would be meaningless.
pub fn check_solid(mesh: &Mesh) -> MeshCheck {
    let tris = mesh.indices.len() / 3;
    let (positions, welded) = match edges::weld(mesh) {
        Ok(pair) => pair,
        Err(_) => {
            // Invalid indices are a malformed entity, not a document error:
            // report it as an open surface instead of failing the command.
            return MeshCheck {
                watertight: false,
                open_edges: 1,
                non_manifold_edges: 0,
                degenerate_tris: 0,
                self_intersections: 0,
                self_intersection_points: Vec::new(),
                volume: crate::fillet::signed_volume(mesh),
                bbox: bbox_of(mesh),
                tris,
                min_wall: None,
                min_wall_at: None,
            };
        }
    };

    let mut edge_count: BTreeMap<(u32, u32), u32> = BTreeMap::new();
    let mut degenerate_tris = 0usize;
    for tri in welded.chunks_exact(3) {
        let (i0, i1, i2) = (tri[0], tri[1], tri[2]);
        if triangle_is_degenerate(&positions, tri) {
            degenerate_tris += 1;
        }
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            let key = if a < b { (a, b) } else { (b, a) };
            *edge_count.entry(key).or_insert(0) += 1;
        }
    }
    let open_edges = edge_count.values().filter(|&&n| n == 1).count();
    let non_manifold_edges = edge_count.values().filter(|&&n| n > 2).count();
    let watertight = tris > 0 && open_edges == 0 && non_manifold_edges == 0;

    let triangles = build_triangles(&positions, &welded);
    let (self_intersections, self_intersection_points) = self_intersections(&triangles, &positions);
    let (min_wall, min_wall_at) = if watertight {
        estimate_min_wall(&triangles, &positions)
    } else {
        (None, None)
    };

    MeshCheck {
        watertight,
        open_edges,
        non_manifold_edges,
        degenerate_tris,
        self_intersections,
        self_intersection_points,
        volume: crate::fillet::signed_volume(mesh),
        bbox: bbox_from_positions(&positions),
        tris,
        min_wall,
        min_wall_at,
    }
}

/// A stable content fingerprint of one entity. It covers everything a scene
/// diff should notice: name, color, placement and the local mesh (solids) or
/// the solved drawing and constraints (sketches). Derived normals are left
/// out; they are a pure function of positions and indices.
pub fn entity_signature(entity: &Entity) -> String {
    let mut h = Fnv::new();
    h.str("wright/entity/1");
    h.str(&entity.name);
    h.vec3(entity.translation);
    h.vec3(entity.rotation_deg);
    h.vec3(entity.scale);
    for c in entity.color {
        h.f32(c);
    }
    h.str(entity.shape.kind());

    match &entity.shape {
        Shape::Sketch {
            elements,
            constraints,
            solved,
            residual,
            dof,
            ..
        } => {
            h.str("sketch");
            sketch_elements(&mut h, elements);
            h.u64(constraints.len() as u64);
            for constraint in constraints {
                h.u64(constraint.id);
                h.str(constraint.kind.as_str());
                h.u64(constraint.refs.len() as u64);
                for r in &constraint.refs {
                    h.u64(r.element);
                    h.u64(r.point.map_or(u64::MAX, u64::from));
                }
                match constraint.value {
                    Some(v) => {
                        h.u64(1);
                        h.f64(v);
                    }
                    None => h.u64(0),
                }
            }
            h.u64(u64::from(*solved));
            h.f64(*residual);
            h.u64(*dof as u64);
        }
        _ => {
            h.str("mesh");
            h.u64(entity.mesh.positions.len() as u64);
            for p in &entity.mesh.positions {
                h.vec3f(*p);
            }
            h.u64(entity.mesh.indices.len() as u64);
            for i in &entity.mesh.indices {
                h.u32(*i);
            }
        }
    }
    h.finish()
}

/// A fingerprint over every entity id + signature, in id order.
pub fn scene_signature(entities: &BTreeMap<EntityId, Entity>) -> String {
    let mut h = Fnv::new();
    h.str("wright/scene/1");
    h.u64(entities.len() as u64);
    for (id, entity) in entities {
        h.u64(*id);
        h.str(&entity_signature(entity));
    }
    h.finish()
}

// --- triangles -----------------------------------------------------------------

/// `(count, sample points)` of intersecting non-adjacent triangle pairs.
fn self_intersections(tris: &[Tri], positions: &[[f64; 3]]) -> (usize, Vec<Vec3>) {
    let diag = bbox_from_positions(positions);
    let scale = diagonal(&diag);
    // f32 mesh coordinates carry ~1e-5 relative error; the kernel's own
    // import tolerance is of the same order. Treat sub-tolerance plane
    // separations as contact, not crossing.
    let tol = (scale * 1e-5).max(1e-6);
    let min_area = negligible_area(scale);
    let mut order: Vec<usize> = (0..tris.len())
        .filter(|&i| !tris[i].degenerate && tris[i].area >= min_area)
        .collect();
    // Sweep by min X. The tie-break on the triangle index keeps the visit
    // order deterministic even for exactly coincident extents.
    order.sort_by(|&a, &b| {
        tris[a].lo[0]
            .total_cmp(&tris[b].lo[0])
            .then_with(|| a.cmp(&b))
    });
    let mut count = 0usize;
    let mut points = Vec::new();
    for (oi, &i) in order.iter().enumerate() {
        let a = &tris[i];
        for &j in &order[oi + 1..] {
            let b = &tris[j];
            if b.lo[0] > a.hi[0] + tol {
                break; // sorted by min X: no later triangle can overlap
            }
            let overlaps =
                (0..3).all(|k| a.lo[k] <= b.hi[k] + tol && b.lo[k] <= a.hi[k] + tol);
            if !overlaps {
                continue;
            }
            if tri_tri_intersect(a, b, tol) {
                count += 1;
                if points.len() < MAX_INTERSECTION_POINTS {
                    points.push(midpoint(centroid(a), centroid(b)));
                }
            }
        }
    }
    (count, points)
}

/// Smaller than this and a triangle is numerical debris (a sub-print-
/// resolution sliver), not a surface that should drive a trust decision.
fn negligible_area(scale: f64) -> f64 {
    (scale * scale * 1e-12).max(1e-3)
}

/// Non-coplanar intersection: both triangles must straddle the other's plane
/// by more than the tolerance, otherwise they can only touch at a vertex/edge
/// (which is not a defect). Coplanar triangles are handled separately by
/// clipping the overlap polygon.
fn tri_tri_intersect(a: &Tri, b: &Tri, tol: f64) -> bool {
    if a.degenerate || b.degenerate {
        return false;
    }
    let da: Vec<f64> =
        b.p.iter()
            .map(|p| dot(a.n, sub(*p, a.p[0])))
            .collect();
    let db: Vec<f64> =
        a.p.iter()
            .map(|p| dot(b.n, sub(*p, b.p[0])))
            .collect();
    if da.iter().all(|d| d.abs() <= tol) && db.iter().all(|d| d.abs() <= tol) {
        return coplanar_overlap(a, b, tol);
    }
    // A positive-length intersection requires each triangle to have vertices
    // strictly on both sides of the other's plane. This is what keeps tangent
    // seams and numerical slivers from being reported as self-intersections.
    let a_crosses = da.iter().any(|d| *d > tol) && da.iter().any(|d| *d < -tol);
    let b_crosses = db.iter().any(|d| *d > tol) && db.iter().any(|d| *d < -tol);
    if !a_crosses || !b_crosses {
        return false;
    }

    // Intersect each triangle with the other's plane and compare the two
    // resulting intervals along the planes' common line. Merely sharing a
    // vertex (or an edge) meets at a single point/length-zero interval and is
    // ordinary surface contact; only a positive-length overlap is a crossing.
    let line = cross(a.n, b.n);
    let line_len = length(line);
    if !line_len.is_finite() || line_len <= 1e-15 {
        return false;
    }
    let dir = [line[0] / line_len, line[1] / line_len, line[2] / line_len];
    let Some((a0, a1)) = triangle_plane_segment(&a.p, b.p[0], b.n, tol) else {
        return false;
    };
    let Some((b0, b1)) = triangle_plane_segment(&b.p, a.p[0], a.n, tol) else {
        return false;
    };
    let (a0s, a1s) = (dot(a0, dir), dot(a1, dir));
    let (b0s, b1s) = (dot(b0, dir), dot(b1, dir));
    let (amin, amax) = if a0s <= a1s { (a0s, a1s) } else { (a1s, a0s) };
    let (bmin, bmax) = if b0s <= b1s { (b0s, b1s) } else { (b1s, b0s) };
    let overlap = amax.min(bmax) - amin.max(bmin);
    overlap.is_finite() && overlap > tol
}

/// The segment where a triangle crosses a plane. Distances within `tol` are
/// snapped onto the plane so a shared vertex is represented by the exact same
/// point from both triangles. Returns `None` when the intersection is a single
/// point (or numerically indistinguishable from one).
fn triangle_plane_segment(
    tri: &[[f64; 3]; 3],
    origin: [f64; 3],
    normal: [f64; 3],
    tol: f64,
) -> Option<([f64; 3], [f64; 3])> {
    let d = tri.map(|p| {
        let value = dot(normal, sub(p, origin));
        if value.abs() <= tol {
            0.0
        } else {
            value
        }
    });
    let mut points: Vec<[f64; 3]> = Vec::with_capacity(4);
    let mut push = |p: [f64; 3]| {
        if points
            .iter()
            .all(|q| dot(sub(*q, p), sub(*q, p)) > tol * tol)
        {
            points.push(p);
        }
    };
    for i in 0..3 {
        let j = (i + 1) % 3;
        if d[i] == 0.0 {
            push(tri[i]);
        }
        if (d[i] > 0.0 && d[j] < 0.0) || (d[i] < 0.0 && d[j] > 0.0) {
            let t = d[i] / (d[i] - d[j]);
            push([
                tri[i][0] + (tri[j][0] - tri[i][0]) * t,
                tri[i][1] + (tri[j][1] - tri[i][1]) * t,
                tri[i][2] + (tri[j][2] - tri[i][2]) * t,
            ]);
        }
    }
    if points.len() < 2 {
        return None;
    }
    // Pick the farthest pair; typically there are exactly two points.
    let mut best = (points[0], points[1], 0.0);
    for i in 0..points.len() {
        for j in i + 1..points.len() {
            let delta = sub(points[j], points[i]);
            let dist2 = dot(delta, delta);
            if dist2 > best.2 {
                best = (points[i], points[j], dist2);
            }
        }
    }
    if best.2 <= tol * tol {
        None
    } else {
        Some((best.0, best.1))
    }
}

fn coplanar_overlap(a: &Tri, b: &Tri, tol: f64) -> bool {
    // Project along the dominant component of the shared plane normal.
    let axis = (0..3)
        .max_by(|&i, &j| a.n[i].abs().total_cmp(&a.n[j].abs()))
        .unwrap_or(0);
    let (u, v) = match axis {
        0 => (1, 2),
        1 => (0, 2),
        _ => (0, 1),
    };
    let pa: Vec<[f64; 2]> = a.p.iter().map(|p| [p[u], p[v]]).collect();
    let pb: Vec<[f64; 2]> = b.p.iter().map(|p| [p[u], p[v]]).collect();

    // The intersection of two coplanar triangles is a polygon. Compute its
    // area instead of treating a shared boundary as a defect: tangent seams
    // touch along edges all the time, and a sub-resolution sliver is noise.
    let clipped = clip_polygon(&pa, &pb);
    let area = polygon_area(&clipped).abs();
    let area_eps = (tol * tol * 100.0).max(1e-12);
    area > area_eps
}

/// Sutherland-Hodgman clip of `subject` by the CCW polygon `clip`.
fn clip_polygon(subject: &[[f64; 2]], clip: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let ccw = polygon_area(clip) >= 0.0;
    let mut out = subject.to_vec();
    for i in 0..clip.len() {
        if out.is_empty() {
            break;
        }
        let a = clip[i];
        let b = clip[(i + 1) % clip.len()];
        let side = |p: [f64; 2]| cross2([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
        let inside = |d: f64| if ccw { d >= 0.0 } else { d <= 0.0 };
        let input = out;
        out = Vec::new();
        for j in 0..input.len() {
            let p = input[j];
            let q = input[(j + 1) % input.len()];
            let dp = side(p);
            let dq = side(q);
            if inside(dp) {
                out.push(p);
            }
            if inside(dp) != inside(dq) {
                let denom = dp - dq;
                if denom.abs() > 1e-18 {
                    let t = dp / denom;
                    out.push([p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t]);
                }
            }
        }
    }
    out
}

fn polygon_area(poly: &[[f64; 2]]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..poly.len() {
        let p = poly[i];
        let q = poly[(i + 1) % poly.len()];
        sum += p[0] * q[1] - q[0] * p[1];
    }
    sum * 0.5
}

fn cross2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

// --- minimum wall ---------------------------------------------------------------

/// Cast one ray inward from every sampled triangle and return the nearest
/// non-edge-adjacent hit. The estimate is deliberately conservative: it
/// reports the local material thickness at the sampled surface point, not a
/// global medial-axis thickness.
fn estimate_min_wall(tris: &[Tri], positions: &[[f64; 3]]) -> (Option<f64>, Option<Vec3>) {
    if tris.is_empty() {
        return (None, None);
    }
    let diag = bbox_from_positions(positions);
    let scale = diagonal(&diag);
    let offset = (scale * 1e-6).max(1e-4);
    // Contact thinner than print resolution is numerical noise (tangent
    // seams leave sub-micron slivers), not a wall we should fail. 0.05 mm is
    // an order of magnitude below a typical nozzle, so nothing printable is
    // hidden by this cutoff.
    let min_measure = (scale * 1e-5).max(0.05);
    let min_area = negligible_area(scale);
    let stride = tris.len().div_ceil(MAX_WALL_SAMPLES).max(1);

    let mut best = f64::INFINITY;
    let mut best_at = None;
    for i in (0..tris.len()).step_by(stride) {
        let t = &tris[i];
        if t.degenerate || t.area < min_area {
            continue;
        }
        let center = centroid(t);
        let origin = sub(center, crate::vecmath::scale(t.n, offset));
        let dir = crate::vecmath::scale(t.n, -1.0);
        let mut local = f64::INFINITY;
        for (j, u) in tris.iter().enumerate() {
            if j == i || shares_edge(t, u) || u.degenerate || u.area < min_area {
                continue;
            }
            if let Some(distance) = ray_triangle(origin, dir, &u.p) {
                // The ray starts `offset` inside the surface, so the wall
                // thickness is the hit distance plus that offset.
                let thickness = distance + offset;
                if thickness >= min_measure && thickness < local {
                    local = thickness;
                }
            }
        }
        if local < best {
            best = local;
            best_at = Some(center);
        }
    }
    if best.is_finite() {
        (Some(best), best_at)
    } else {
        (None, None)
    }
}

/// Edge-adjacent (or identical) triangles are the surface the ray starts on;
/// hitting one at grazing incidence is not a wall measurement.
fn shares_edge(a: &Tri, b: &Tri) -> bool {
    let shared = a.v.iter().filter(|x| b.v.contains(x)).count();
    shared >= 2
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo;

    fn concat(a: &Mesh, b: &Mesh) -> Mesh {
        let mut out = Mesh::default();
        out.positions.extend_from_slice(&a.positions);
        out.normals.extend_from_slice(&a.normals);
        out.indices.extend_from_slice(&a.indices);
        let base = a.positions.len() as u32;
        out.indices.extend(b.indices.iter().map(|i| i + base));
        out.positions.extend_from_slice(&b.positions);
        out.normals.extend_from_slice(&b.normals);
        out
    }

    fn shifted(mesh: &Mesh, by: [f32; 3]) -> Mesh {
        let mut out = mesh.clone();
        for p in &mut out.positions {
            for i in 0..3 {
                p[i] += by[i];
            }
        }
        out
    }

    #[test]
    fn a_box_is_watertight_with_the_expected_volume_and_wall() {
        let check = check_solid(&geo::box_mesh([10.0, 20.0, 30.0]));
        assert!(check.watertight);
        assert_eq!(check.open_edges, 0);
        assert_eq!(check.non_manifold_edges, 0);
        assert_eq!(check.self_intersections, 0);
        assert!(
            (check.volume - 6000.0).abs() < 1e-6,
            "volume {}",
            check.volume
        );
        assert_eq!(check.tris, 12);
        let wall = check.min_wall.expect("closed box has a wall estimate");
        assert!((wall - 10.0).abs() < 1e-3, "min wall {wall}, expected 10");
        let bb = check.bbox;
        assert!(
            (bb.min[0] + 5.0).abs() < 1e-5 && (bb.max[2] - 15.0).abs() < 1e-5,
            "{bb:?}"
        );
    }

    #[test]
    fn an_open_mesh_reports_the_hole_and_skips_the_wall() {
        let mut mesh = geo::box_mesh([10.0; 3]);
        mesh.indices.truncate(mesh.indices.len() - 3);
        let check = check_solid(&mesh);
        assert!(!check.watertight);
        assert_eq!(
            check.open_edges, 3,
            "removing a triangle opens its three edges"
        );
        assert_eq!(check.min_wall, None);
    }

    #[test]
    fn interpenetrating_components_are_self_intersections() {
        // Two closed boxes merged into one entity without a boolean: every
        // edge still has two triangles, but the surfaces cross.
        let a = geo::box_mesh([10.0; 3]);
        let b = shifted(&a, [4.0, 0.0, 0.0]);
        let check = check_solid(&concat(&a, &b));
        assert!(
            check.watertight,
            "two closed components are still watertight"
        );
        assert!(check.self_intersections > 0, "overlap must be detected");
        assert!(!check.self_intersection_points.is_empty());
    }

    #[test]
    fn overlapping_triangles_sharing_a_vertex_are_self_intersections() {
        let mut mesh = Mesh::default();
        mesh.positions = vec![
            [0.0, 0.0, 0.0],
            [3.0, 0.0, 0.0],
            [0.0, 3.0, 0.0],
            [0.5, 0.25, 0.0],
            [0.25, 0.5, 0.0],
        ];
        mesh.indices = vec![0, 1, 2, 0, 3, 4];
        let check = check_solid(&mesh);
        assert!(
            check.self_intersections > 0,
            "coplanar triangles sharing a vertex with positive overlap must be flagged"
        );

        // Same topology but merely touching at the shared vertex: ordinary
        // contact, not a self-intersection.
        let mut touch = Mesh::default();
        touch.positions = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
        ];
        touch.indices = vec![0, 1, 2, 0, 3, 4];
        let check = check_solid(&touch);
        assert_eq!(
            check.self_intersections, 0,
            "shared-vertex-only contact must not be reported"
        );
    }

    #[test]
    fn a_fan_triangulated_concave_polygon_reports_coplanar_overlaps() {
        let poly = [
            [0.0f32, 0.0, 0.0],
            [3.0, 0.0, 0.0],
            [3.0, 3.0, 0.0],
            [2.0, 3.0, 0.0],
            [2.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
            [1.0, 3.0, 0.0],
            [0.0, 3.0, 0.0],
        ];
        let mut mesh = Mesh::default();
        mesh.positions = poly.to_vec();
        mesh.indices = vec![0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5, 0, 5, 6, 0, 6, 7];
        let check = check_solid(&mesh);
        assert!(
            check.self_intersections > 0,
            "fan triangles sharing the fan origin overlap in the concave cap"
        );
    }

    #[test]
    fn non_coplanar_triangles_sharing_a_vertex_can_still_cross() {
        let mut mesh = Mesh::default();
        mesh.positions = vec![
            [0.0, 0.0, 0.0],
            [4.0, 0.0, 0.0],
            [0.0, 4.0, 0.0],
            [2.0, 0.5, -1.0],
            [2.0, 0.5, 1.0],
        ];
        // Second triangle (0,3,4) crosses the first along a positive segment
        // starting at their shared vertex.
        mesh.indices = vec![0, 1, 2, 0, 3, 4];
        let check = check_solid(&mesh);
        assert!(
            check.self_intersections > 0,
            "vertex-adjacent crossing triangles must be flagged"
        );
    }

    #[test]
    fn a_thin_plate_has_its_thickness_as_the_minimum_wall() {
        let check = check_solid(&geo::box_mesh([20.0, 20.0, 0.8]));
        let wall = check.min_wall.expect("closed plate has a wall estimate");
        assert!((wall - 0.8).abs() < 1e-3, "min wall {wall}, expected 0.8");
    }

    #[test]
    fn self_intersection_report_finds_overlapping_boxes_without_full_validation() {
        let a = geo::box_mesh([4.0, 4.0, 2.0]);
        let b = shifted(&a, [1.0, 0.0, 0.0]);
        let (count, points) = self_intersection_report(&concat(&a, &b));
        assert!(count > 0, "overlapping boxes must cross");
        assert!(!points.is_empty());
    }

    #[test]
    fn self_intersection_attribution_names_the_only_input_containing_the_point() {
        let source = |id, name: &str, feature: Option<&str>, min: [f64; 3], max: [f64; 3]| {
            IntersectionSource {
                id,
                name: name.to_string(),
                kind: "box",
                feature: feature.map(str::to_string),
                bbox: Bbox { min, max },
            }
        };
        let sources = vec![
            source(1, "plate", Some("chamfer at step 2 (distance=1.6)"), [-10.0; 3], [10.0; 3]),
            source(2, "arm", None, [20.0; 3], [40.0; 3]),
        ];
        let only_plate = describe_self_intersections(&[[-1.0, 0.0, 0.0]], &sources);
        assert!(only_plate.contains("input 1"), "{only_plate}");
        assert!(only_plate.contains("'plate'"), "{only_plate}");
        assert!(only_plate.contains("chamfer at step 2"), "{only_plate}");
        assert!(only_plate.contains("only"), "{only_plate}");
        assert!(only_plate.contains("suspect"), "{only_plate}");

        let both = describe_self_intersections(&[[25.0; 3]], &sources);
        assert!(both.contains("lies inside input 2"), "{both}");
        assert!(!both.contains("input 1"), "{both}");

        let outside = describe_self_intersections(&[[100.0; 3]], &sources);
        assert!(outside.contains("outside every input"), "{outside}");
    }

    #[test]
    fn nearest_surface_source_names_the_closest_feature() {
        let source = |id, name: &str, feature: &str, tri: [[f64; 3]; 3]| SurfaceSource {
            id,
            name: name.to_string(),
            kind: "extrude",
            feature: Some(feature.to_string()),
            triangles: vec![tri],
        };
        let sources = vec![
            source(
                1,
                "plate",
                "box at step 0",
                [[0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]],
            ),
            source(
                2,
                "lip",
                "extrude at step 12",
                [[0.0, 0.0, 5.0], [0.0, 1.0, 5.0], [1.0, 0.0, 5.0]],
            ),
        ];
        let near_lip = describe_nearest_surface([0.2, 0.2, 5.0], &sources).unwrap();
        assert!(near_lip.contains("entity 2 'lip'"), "{near_lip}");
        assert!(near_lip.contains("extrude at step 12"), "{near_lip}");
        assert!(!near_lip.contains("'plate'"), "{near_lip}");
        let between = describe_nearest_surface([0.2, 0.2, 2.5], &sources).unwrap();
        assert!(between.contains("equidistant nearest sources"), "{between}");
        assert!(between.contains("'plate'") && between.contains("'lip'"), "{between}");
    }
}
