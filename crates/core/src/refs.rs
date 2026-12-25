//! Stable references: enumerate the faces and edges a selector can address,
//! and report what a selector actually bound to.
//!
//! A triangle mesh has no faces or edges, only welded triangle pairs. This
//! module rebuilds the topology an agent talks about:
//!
//! * **Faces** are maximal coplanar patches (the same grouping
//!   [`crate::plane::planar_faces`] uses for sketch planes). Each face gets a
//!   deterministic 1-based id, a readable descriptor and a fingerprint.
//! * **Edges** are logical runs: sharp segments that share an endpoint and
//!   continue in (nearly) the same direction are one edge. A 32-segment
//!   cylinder rim is therefore one edge, not 32 candidates, while a box
//!   corner still splits into three edges at 90°.
//!
//! Two hashes travel with every group:
//!
//! * `fingerprint` is an **identity**: kind + convexity + direction + adjacent
//!   face normals + a rank among identical groups. It ignores absolute
//!   position, so a knob that resizes a part keeps the same reference.
//! * `geometry` hashes the exact welded vertices. It changes when the same
//!   feature moves, which is reported as `moved`, not as drift.
//!
//! Selectors that carry a [`wright_protocol::RefExpect`] are compared against
//! the live binding. Drift means the selector now selects a different logical
//! feature; that is the failure mode this milestone exists to make loud.
//!
//! Everything here is deterministic: welded ids come from a `BTreeMap`,
//! groups keep mesh order, and hashes are FNV-1a over exact bits.

use std::collections::{BTreeMap, BTreeSet};

use wright_protocol::{
    Bbox, EdgeFilter, EdgeGroupInfo, FaceGroupInfo, FaceSelector, Mesh, RefExpect,
    ReferenceDrift, ReferenceReport, Vec3,
};

use crate::edges::{self, SharpEdge};
use crate::hash::Fnv;
use crate::plane;
use crate::vecmath::{add, dot, mul, normalize, sub};
use crate::Error;

/// Two sharp segments continue the same logical edge when their directions
/// differ by no more than this. 32-segment rims turn 11.25° per facet;
/// 90° box corners are far above it. Deliberately independent of
/// `min_angle_deg`: that threshold decides what is sharp, this one decides
/// what is one run.
const RUN_TANGENT_DEG: f64 = 20.0;

/// A resolved planar face.
#[derive(Debug, Clone)]
pub struct FaceGroup {
    pub id: u32,
    pub normal: Vec3,
    pub center: Vec3,
    pub area: f64,
    pub bbox: Bbox,
    pub tris: usize,
    pub edge_ids: Vec<u32>,
    pub fingerprint: String,
    pub geometry: String,
    pub descriptor: String,
    pub selector: FaceSelector,
    /// World-space triangles of the coplanar patch, used to test whether a
    /// point actually lies on the face (not just in its plane).
    pub(crate) triangles: Vec<[Vec3; 3]>,
}

/// A resolved logical edge.
#[derive(Debug, Clone)]
pub struct EdgeGroup {
    pub id: u32,
    pub kind: &'static str,
    pub a: Option<Vec3>,
    pub b: Option<Vec3>,
    pub midpoint: Vec3,
    pub direction: Option<Vec3>,
    pub length: f64,
    pub convex: Option<bool>,
    pub dihedral_deg: Option<f64>,
    pub segments: usize,
    pub faces: Vec<u32>,
    pub fingerprint: String,
    pub geometry: String,
    pub descriptor: String,
    pub selector: EdgeFilter,
}

/// The complete face/edge listing of one solid, in world space.
#[derive(Debug, Clone)]
pub struct Topology {
    pub faces: Vec<FaceGroup>,
    pub edges: Vec<EdgeGroup>,
    /// The underlying sharp segments, in `edges::sharp_edges` order.
    pub sharp: Vec<SharpEdge>,
    pub bbox_diagonal: f64,
    /// Segment index → logical edge id (1-based).
    segment_to_group: Vec<u32>,
}

/// Build the face and logical-edge listing of a **world-space** mesh.
pub fn topology(mesh: &Mesh, entity: u64, min_angle_deg: f64) -> Result<Topology, Error> {
    let (positions, welded_tris) = edges::weld(mesh)?;
    let (lo, hi) = crate::meshutil::bounds(&positions);
    let diag = (0..3)
        .map(|i| (hi[i] - lo[i]) * (hi[i] - lo[i]))
        .sum::<f64>()
        .sqrt();

    let patches = plane::planar_faces(mesh)?;
    let mut faces: Vec<FaceGroup> = Vec::with_capacity(patches.len());
    let mut ranks: BTreeMap<String, u32> = BTreeMap::new();
    for (index, patch) in patches.iter().enumerate() {
        let (nx, ny, nz) = vec_key(patch.normal, 1e4, false);
        let base = format!("face:{nx}:{ny}:{nz}");
        let ordinal = ranks.get(&base).copied().unwrap_or(0);
        ranks.insert(base.clone(), ordinal + 1);
        let fingerprint = hash_str(&format!("wright/face/1|{base}#{ordinal}"));

        let mut bbox = Bbox { min: [f64::MAX; 3], max: [f64::MIN; 3] };
        let mut verts: BTreeSet<[u64; 3]> = BTreeSet::new();
        let mut triangles = Vec::with_capacity(patch.triangles.len());
        for &t in &patch.triangles {
            let corners = &welded_tris[t * 3..t * 3 + 3];
            triangles.push([
                positions[corners[0] as usize],
                positions[corners[1] as usize],
                positions[corners[2] as usize],
            ]);
            for &i in corners {
                let p = positions[i as usize];
                include(&mut bbox, p);
                verts.insert([p[0].to_bits(), p[1].to_bits(), p[2].to_bits()]);
            }
        }
        let geometry = face_geometry(&verts);

        let id = (index + 1) as u32;
        let descriptor = format!(
            "planar face #{id}: normal {}, area {:.2} mm², center {}",
            axis_name(patch.normal),
            patch.area,
            point(patch.centroid)
        );
        faces.push(FaceGroup {
            id,
            normal: patch.normal,
            center: patch.centroid,
            area: patch.area,
            bbox,
            tris: patch.triangles.len(),
            edge_ids: Vec::new(),
            fingerprint,
            geometry,
            descriptor,
            selector: FaceSelector { entity, normal: patch.normal, near: patch.centroid },
            triangles,
        });
    }

    let sharp = edges::sharp_edges(mesh, min_angle_deg)?;
    let groups = group_segments(&sharp);
    let fingerprints = edge_fingerprints(&sharp, &groups);
    let mut segment_to_group = vec![0u32; sharp.len()];
    let mut out_edges: Vec<EdgeGroup> = Vec::with_capacity(groups.len());
    for (index, members) in groups.iter().enumerate() {
        let id = (index + 1) as u32;
        for &m in members {
            segment_to_group[m] = id;
        }
        let mut info = describe_edge(id, members, &sharp, &faces, diag);
        info.fingerprint = fingerprints[index].clone();
        // The ready-made selector binds the logical group by identity, so a
        // curved rim does not fall back to a broad near-radius on a dense body.
        info.selector.fingerprint = Some(info.fingerprint.clone());
        info.descriptor = describe_text(&info);
        out_edges.push(info);
    }

    // Face ↔ edge adjacency, now that both sides have ids.
    for edge in &out_edges {
        for &fid in &edge.faces {
            if let Some(face) = faces.iter_mut().find(|f| f.id == fid) {
                face.edge_ids.push(edge.id);
            }
        }
    }
    for face in &mut faces {
        face.edge_ids.sort_unstable();
        face.edge_ids.dedup();
    }

    Ok(Topology { faces, edges: out_edges, sharp, bbox_diagonal: diag, segment_to_group })
}

/// Public listing for `faces{entity}`.
pub fn face_groups(topology: &Topology) -> Vec<FaceGroupInfo> {
    topology
        .faces
        .iter()
        .map(|f| FaceGroupInfo {
            id: f.id,
            kind: "planar".into(),
            normal: f.normal,
            center: f.center,
            area: f.area,
            bbox: f.bbox,
            tris: f.tris,
            edges: f.edge_ids.clone(),
            descriptor: f.descriptor.clone(),
            fingerprint: f.fingerprint.clone(),
            geometry: f.geometry.clone(),
            selector: f.selector,
        })
        .collect()
}

/// Public listing for `edges{entity}`.
pub fn edge_groups(topology: &Topology) -> Vec<EdgeGroupInfo> {
    topology
        .edges
        .iter()
        .map(|e| EdgeGroupInfo {
            id: e.id,
            kind: e.kind.into(),
            a: e.a,
            b: e.b,
            midpoint: e.midpoint,
            direction: e.direction,
            length: e.length,
            convex: e.convex,
            dihedral_deg: e.dihedral_deg,
            segments: e.segments,
            faces: e.faces.clone(),
            descriptor: e.descriptor.clone(),
            fingerprint: e.fingerprint.clone(),
            geometry: e.geometry.clone(),
            selector: e.selector.clone(),
        })
        .collect()
}

/// Resolve an [`EdgeFilter`] to logical edge groups, reporting ambiguity and
/// drift against the filter's own stored expectation.
pub fn match_edges(topology: &Topology, filter: &EdgeFilter) -> ReferenceReport {
    let mut per_group: BTreeMap<u32, usize> = BTreeMap::new();
    for (index, segment) in topology.sharp.iter().enumerate() {
        let gid = topology.segment_to_group[index];
        if let Some(want) = &filter.fingerprint {
            if topology.edges.get(gid as usize - 1).map(|g| &g.fingerprint) != Some(want) {
                continue;
            }
        }
        if edges::matches(filter, segment) {
            *per_group.entry(gid).or_insert(0) += 1;
        }
    }

    let groups: Vec<&EdgeGroup> = topology
        .edges
        .iter()
        .filter(|g| per_group.contains_key(&g.id))
        .collect();
    let ids: Vec<u32> = groups.iter().map(|g| g.id).collect();
    let elements = per_group.values().sum();
    let mut report = ReferenceReport {
        matched: ids.len(),
        groups: ids,
        ambiguous: groups.len() > 1 && !filter_is_empty(filter),
        chosen: None,
        elements,
        fingerprint: one_or_set(&groups, true),
        geometry: one_or_set(&groups, false),
        descriptors: descriptors_of(groups.iter().map(|g| g.descriptor.as_str())),
        drift: None,
        moved: false,
        expected_matched: None,
    };
    apply_expect(filter.expect.as_ref(), &mut report);
    report
}

/// Resolve a face-plane reference (normal filter + optional near point) to
/// planar faces. `chosen` follows the same rule as `add_sketch`: the nearest
/// plane when `near` is given, otherwise the largest face.
pub fn match_faces(
    topology: &Topology,
    near: Option<Vec3>,
    normal: Option<Vec3>,
    angle_tol_deg: Option<f64>,
    expect: Option<&RefExpect>,
) -> ReferenceReport {
    let tol = angle_tol_deg.unwrap_or(1.0).clamp(1e-6, 90.0);
    let min_cos = tol.to_radians().cos();
    let want = normal.map(normalize);

    let candidates: Vec<&FaceGroup> = topology
        .faces
        .iter()
        .filter(|f| match want {
            Some(w) => dot(f.normal, w) >= min_cos,
            None => true,
        })
        .collect();

    let chosen = match near {
        Some(p) => candidates.iter().copied().min_by(|a, b| {
            let da = (dot(a.normal, p) - dot(a.normal, a.center)).abs();
            let db = (dot(b.normal, p) - dot(b.normal, b.center)).abs();
            da.total_cmp(&db)
                .then_with(|| {
                    distance(a.center, p).total_cmp(&distance(b.center, p))
                })
                .then_with(|| b.area.total_cmp(&a.area))
                .then_with(|| a.id.cmp(&b.id))
        }),
        None => candidates
            .iter()
            .copied()
            .max_by(|a, b| a.area.total_cmp(&b.area).then_with(|| b.id.cmp(&a.id))),
    };

    let ids: Vec<u32> = candidates.iter().map(|f| f.id).collect();
    let chosen_id = chosen.map(|f| f.id);
    let mut ordered: Vec<&FaceGroup> = Vec::new();
    if let Some(c) = chosen {
        ordered.push(c);
    }
    for f in &candidates {
        if chosen_id != Some(f.id) {
            ordered.push(f);
        }
    }

    let mut report = ReferenceReport {
        matched: ids.len(),
        groups: ids,
        ambiguous: candidates.len() > 1,
        chosen: chosen_id,
        elements: chosen.map_or(0, |f| f.tris),
        fingerprint: chosen.map(|f| f.fingerprint.clone()),
        geometry: chosen.map(|f| f.geometry.clone()),
        descriptors: descriptors_of(ordered.into_iter().map(|f| f.descriptor.as_str())),
        drift: None,
        moved: false,
        expected_matched: None,
    };
    apply_expect(expect, &mut report);
    report
}

/// Resolve the entry face of a hole from its center and outward normal.
/// Unlike a sketch plane there is no "largest face" fallback: the point is
/// on the surface, so every face whose plane contains it and whose normal
/// agrees is a candidate. Coplanar patches are disambiguated by preferring
/// faces whose patch actually contains the point; only if none does (for
/// example a point on a seam or just outside the surface) do all coplanar
/// candidates remain, with ambiguity reported as before.
pub fn match_entry_face(
    topology: &Topology,
    center: Vec3,
    normal: Vec3,
    angle_tol_deg: Option<f64>,
) -> ReferenceReport {
    match_entry_face_with_selector(topology, center, normal, None, angle_tol_deg)
}

/// Like [`match_entry_face`], with an optional explicit face selector (the
/// `{entity, normal, near}` form from `faces`/`pick`). The explicit selector
/// is resolved against its own normal and near point, preferring the patch
/// that contains `near` and falling back to the nearest patch center when the
/// patch's centroid lies outside a concave patch.
pub fn match_entry_face_with_selector(
    topology: &Topology,
    center: Vec3,
    normal: Vec3,
    face: Option<&FaceSelector>,
    angle_tol_deg: Option<f64>,
) -> ReferenceReport {
    let tol = angle_tol_deg.unwrap_or(5.0).clamp(1e-6, 90.0);
    let min_cos = tol.to_radians().cos();
    let plane_tol = (topology.bbox_diagonal * 1e-5).max(1e-4);
    let (search_point, want) = match face {
        Some(selector) => (selector.near, normalize(selector.normal)),
        None => (center, normalize(normal)),
    };
    let normal_candidates: Vec<&FaceGroup> = topology
        .faces
        .iter()
        .filter(|f| dot(f.normal, want) >= min_cos)
        .collect();
    let candidates: Vec<&FaceGroup> = if face.is_some() {
        let same_plane: Vec<&FaceGroup> = normal_candidates
            .iter()
            .copied()
            .filter(|f| {
                (dot(f.normal, search_point) - dot(f.normal, f.center)).abs() <= plane_tol
            })
            .collect();
        if !same_plane.is_empty() {
            same_plane
        } else {
            let best = normal_candidates
                .iter()
                .map(|f| (dot(f.normal, search_point) - dot(f.normal, f.center)).abs())
                .fold(f64::MAX, f64::min);
            normal_candidates
                .into_iter()
                .filter(|f| {
                    (dot(f.normal, search_point) - dot(f.normal, f.center)).abs()
                        <= best + plane_tol
                })
                .collect()
        }
    } else {
        normal_candidates
            .into_iter()
            .filter(|f| {
                (dot(f.normal, search_point) - dot(f.normal, f.center)).abs() <= plane_tol
            })
            .collect()
    };
    let containing: Vec<&FaceGroup> = candidates
        .iter()
        .copied()
        .filter(|f| face_contains(f, search_point, plane_tol))
        .collect();
    let pool: Vec<&FaceGroup> = if !containing.is_empty() {
        containing
    } else if face.is_some() && !candidates.is_empty() {
        let best = candidates
            .iter()
            .map(|f| distance(f.center, search_point))
            .fold(f64::MAX, f64::min);
        candidates
            .iter()
            .copied()
            .filter(|f| distance(f.center, search_point) <= best + plane_tol)
            .collect()
    } else {
        candidates
    };
    let chosen = pool
        .iter()
        .copied()
        .min_by(|a, b| a.area.total_cmp(&b.area).then_with(|| a.id.cmp(&b.id)));
    let chosen_id = chosen.map(|f| f.id);
    let mut ordered: Vec<&FaceGroup> = Vec::new();
    if let Some(c) = chosen {
        ordered.push(c);
    }
    for f in &pool {
        if chosen_id != Some(f.id) {
            ordered.push(f);
        }
    }
    let ids: Vec<u32> = ordered.iter().map(|f| f.id).collect();
    ReferenceReport {
        matched: ids.len(),
        groups: ids,
        ambiguous: pool.len() > 1,
        chosen: chosen_id,
        elements: chosen.map_or(0, |f| f.tris),
        fingerprint: chosen.map(|f| f.fingerprint.clone()),
        geometry: chosen.map(|f| f.geometry.clone()),
        descriptors: descriptors_of(ordered.into_iter().map(|f| f.descriptor.as_str())),
        drift: None,
        moved: false,
        expected_matched: None,
    }
}

/// True when `p` lies on the planar patch (within `tol` of one of its
/// triangles) and not merely somewhere in its infinite plane.
fn face_contains(face: &FaceGroup, p: Vec3, tol: f64) -> bool {
    let plane_distance = (dot(face.normal, p) - dot(face.normal, face.center)).abs();
    if plane_distance > tol {
        return false;
    }
    let projected = sub(p, mul(face.normal, dot(face.normal, p) - dot(face.normal, face.center)));
    face.triangles
        .iter()
        .any(|tri| point_triangle_distance(projected, *tri) <= tol)
}

/// Closest-point distance from a point to a triangle in 3D.
pub(crate) fn point_triangle_distance(p: Vec3, [a, b, c]: [Vec3; 3]) -> f64 {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return distance(p, a);
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return distance(p, b);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return distance(p, add(a, mul(ab, v)));
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return distance(p, c);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return distance(p, add(a, mul(ac, w)));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return distance(p, add(b, mul(sub(c, b), w)));
    }
    let denom = va + vb + vc;
    if denom.abs() <= 1e-30 {
        return distance(p, a).min(distance(p, b)).min(distance(p, c));
    }
    let v = vb / denom;
    let w = vc / denom;
    distance(p, add(a, add(mul(ab, v), mul(ac, w))))
}

/// Check a selector's stored expectation against the live report.
fn apply_expect(expect: Option<&RefExpect>, report: &mut ReferenceReport) {
    let Some(expect) = expect else { return };
    report.expected_matched = Some(expect.matched);
    match (&report.fingerprint, &report.geometry) {
        (Some(actual), Some(geometry)) => {
            if actual != &expect.fingerprint {
                report.drift = Some(ReferenceDrift {
                    expected: expect.fingerprint.clone(),
                    actual: actual.clone(),
                    expected_descriptor: expect.descriptor.clone(),
                    actual_descriptor: report
                        .descriptors
                        .first()
                        .cloned()
                        .unwrap_or_else(|| "no matching geometry".into()),
                });
            } else {
                report.moved = geometry != &expect.geometry;
            }
        },
        _ => {
            report.drift = Some(ReferenceDrift {
                expected: expect.fingerprint.clone(),
                actual: String::new(),
                expected_descriptor: expect.descriptor.clone(),
                actual_descriptor: "no matching geometry".into(),
            });
        },
    }
}

/// The expectation to store for a successfully resolved report.
pub fn expect_of(report: &ReferenceReport) -> Option<RefExpect> {
    let fingerprint = report.fingerprint.clone()?;
    let geometry = report.geometry.clone().unwrap_or_default();
    let descriptor = match (report.descriptors.first(), report.matched) {
        (None, _) => "no matching geometry".to_string(),
        (Some(first), 1) => first.clone(),
        (Some(first), n) => format!("{n} matched: {first}; …"),
    };
    Some(RefExpect { fingerprint, geometry, matched: report.matched, descriptor })
}

/// A report for a non-geometric reference (a mirror plane, a pair of named
/// connectors) with a deterministic fingerprint.
pub fn fixed_report(domain: &str, values: &[f64], descriptor: String) -> ReferenceReport {
    let mut h = Fnv::new();
    h.str(domain);
    for v in values {
        h.u64(v.to_bits());
    }
    ReferenceReport::fixed(h.finish(), descriptor)
}

/// The report for a mirror plane: one logical match, no ambiguity.
pub fn mirror_report(origin: Vec3, normal: Vec3) -> ReferenceReport {
    let n = normalize(normal);
    fixed_report(
        "wright/mirror-plane/1",
        &[origin[0], origin[1], origin[2], n[0], n[1], n[2]],
        format!("mirror plane through {}, normal {}", point(origin), axis_name(n)),
    )
}

/// True when the filter has no conditions (select every sharp edge).
pub fn filter_is_empty(filter: &EdgeFilter) -> bool {
    filter.direction.is_none()
        && filter.angle_tol_deg.is_none()
        && filter.near.is_none()
        && filter.near_radius.is_none()
        && filter.normals.is_none()
        && filter.convex.is_none()
        && filter.fingerprint.is_none()
}

// --- internals ---------------------------------------------------------------

/// The identity fields of one logical edge group, shared by the topology
/// listing and the segment-only lookup used by fillet/chamfer.
struct EdgeIdentity {
    kind: &'static str,
    direction: Option<Vec3>,
    convex: Option<bool>,
    base: String,
}

fn edge_identity(segs: &[&SharpEdge]) -> EdgeIdentity {
    let dirs: Vec<Vec3> = segs.iter().map(|e| e.direction()).collect();
    let first_dir = dirs[0];
    let straight = dirs
        .iter()
        .all(|d| dot(*d, first_dir).abs() >= 1.0 - 1e-9);
    let kind = if straight { "line" } else { "curve" };
    let direction = straight.then(|| canonical_dir(first_dir));
    let convex = uniform_bool(segs.iter().map(|e| e.convex));

    // Identity: kind, convexity, direction (for a line), and the set of
    // adjacent face normals. Excludes absolute positions so resizes keep the
    // same fingerprint.
    let mut normals: BTreeSet<String> = BTreeSet::new();
    for e in segs {
        normals.insert(key_string(e.n1, 1e4, false));
        normals.insert(key_string(e.n2, 1e4, false));
    }
    let dir_token = direction
        .map(|d| key_string(d, 1e4, true))
        .unwrap_or_else(|| "curve".into());
    let convex_token = match convex {
        Some(true) => "convex",
        Some(false) => "concave",
        None => "mixed",
    };
    let base = format!(
        "edge:{}:{}:{}:{}",
        kind,
        convex_token,
        dir_token,
        normals.into_iter().collect::<Vec<_>>().join(",")
    );
    EdgeIdentity { kind, direction, convex, base }
}

/// Split sharp segments into runs that share an endpoint and continue in the
/// same direction.
fn group_segments(sharp: &[SharpEdge]) -> Vec<Vec<usize>> {
    let n = sharp.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    fn union(parent: &mut [usize], a: usize, b: usize) {
        let (ra, rb) = (find(parent, a), find(parent, b));
        if ra != rb {
            let (lo, hi) = (ra.min(rb), ra.max(rb));
            parent[hi] = lo;
        }
    }

    let mut at: BTreeMap<[i64; 3], Vec<usize>> = BTreeMap::new();
    for (i, e) in sharp.iter().enumerate() {
        at.entry(vertex_key(e.a)).or_default().push(i);
        at.entry(vertex_key(e.b)).or_default().push(i);
    }
    let tangent_cos = RUN_TANGENT_DEG.to_radians().cos();
    for members in at.values() {
        for i in 0..members.len() {
            for j in (i + 1)..members.len() {
                let (a, b) = (members[i], members[j]);
                if dot(sharp[a].direction(), sharp[b].direction()).abs() >= tangent_cos {
                    union(&mut parent, a, b);
                }
            }
        }
    }

    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..n {
        let root = find(&mut parent, i);
        groups.entry(root).or_default().push(i);
    }
    let mut out: Vec<Vec<usize>> = groups.into_values().collect();
    for g in &mut out {
        g.sort_unstable();
    }
    out.sort_by_key(|g| g[0]);
    out
}

/// Fingerprint each logical group, in group order. The ordinal separates
/// otherwise-identical groups (for example the four vertical edges of a box).
fn edge_fingerprints(sharp: &[SharpEdge], groups: &[Vec<usize>]) -> Vec<String> {
    let mut ranks: BTreeMap<String, u32> = BTreeMap::new();
    let mut out = Vec::with_capacity(groups.len());
    for members in groups {
        let segs: Vec<&SharpEdge> = members.iter().map(|&i| &sharp[i]).collect();
        let base = edge_identity(&segs).base;
        let ordinal = ranks.get(&base).copied().unwrap_or(0);
        ranks.insert(base.clone(), ordinal + 1);
        out.push(hash_str(&format!("wright/edge/1|{base}#{ordinal}")));
    }
    out
}

/// Identity fingerprint of the logical edge group each sharp segment belongs
/// to, in `sharp` order. Mirrors the fingerprints `topology` assigns, so a
/// filter carrying `fingerprint` works from raw segments too.
pub fn segment_fingerprints(sharp: &[SharpEdge]) -> Vec<String> {
    let groups = group_segments(sharp);
    let fingerprints = edge_fingerprints(sharp, &groups);
    let mut out = vec![String::new(); sharp.len()];
    for (members, fp) in groups.iter().zip(fingerprints) {
        for &m in members {
            out[m] = fp.clone();
        }
    }
    out
}

fn describe_edge(
    id: u32,
    members: &[usize],
    sharp: &[SharpEdge],
    faces: &[FaceGroup],
    diag: f64,
) -> EdgeGroup {
    let segs: Vec<&SharpEdge> = members.iter().map(|&i| &sharp[i]).collect();
    let identity = edge_identity(&segs);
    let length: f64 = segs.iter().map(|e| e.length()).sum();
    let midpoint = length_weighted_midpoint(&segs, length);

    let (a, b) = if let Some(dir) = identity.direction {
        let mut low = f64::MAX;
        let mut high = f64::MIN;
        let mut pa = midpoint;
        let mut pb = midpoint;
        for e in &segs {
            for p in [e.a, e.b] {
                let t = dot(p, dir);
                if t < low {
                    low = t;
                    pa = p;
                }
                if t > high {
                    high = t;
                    pb = p;
                }
            }
        }
        (Some(pa), Some(pb))
    } else {
        (None, None)
    };

    let dihedral = uniform_f64(segs.iter().map(|e| e.dihedral_deg()));

    let mut face_ids: BTreeSet<u32> = BTreeSet::new();
    let plane_tol = (diag * 1e-5).max(1e-4);
    for e in &segs {
        for n in [e.n1, e.n2] {
            if let Some(f) = face_for(faces, e.midpoint(), n, plane_tol) {
                face_ids.insert(f);
            }
        }
    }
    let faces_vec: Vec<u32> = face_ids.into_iter().collect();

    // Exact geometry: welded endpoints and face normals, in segment order.
    let mut geometry = Fnv::new();
    geometry.str("wright/edge-geom/1");
    for e in &segs {
        for v in [e.a, e.b, e.n1, e.n2] {
            for x in v {
                geometry.u64(x.to_bits());
            }
        }
    }

    EdgeGroup {
        id,
        kind: identity.kind,
        a,
        b,
        midpoint,
        direction: identity.direction,
        length,
        convex: identity.convex,
        dihedral_deg: dihedral,
        segments: segs.len(),
        faces: faces_vec,
        fingerprint: String::new(),
        geometry: geometry.finish(),
        descriptor: String::new(),
        selector: EdgeFilter::default(),
    }
}

fn describe_text(info: &EdgeGroup) -> String {
    let face_text = match info.faces.len() {
        0 => "no adjacent face".to_string(),
        1 => format!("face #{}", info.faces[0]),
        2 => format!("faces #{} and #{}", info.faces[0], info.faces[1]),
        3 => {
            format!("faces #{}, #{} and #{}", info.faces[0], info.faces[1], info.faces[2])
        },
        n => format!("{n} adjacent faces"),
    };
    let convex = match info.convex {
        Some(true) => "convex",
        Some(false) => "concave",
        None => "mixed",
    };
    let dir = info
        .direction
        .map(|d| format!(", direction {}", axis_name(d)))
        .unwrap_or_default();
    format!(
        "{} edge #{}: {:.2} mm, {} segment(s){dir}, {convex}, between {face_text}, midpoint {}",
        info.kind,
        info.id,
        info.length,
        info.segments,
        point(info.midpoint)
    )
}

// --- small helpers -----------------------------------------------------------

fn vertex_key(p: Vec3) -> [i64; 3] {
    [
        (p[0] * 1000.0).round() as i64,
        (p[1] * 1000.0).round() as i64,
        (p[2] * 1000.0).round() as i64,
    ]
}

pub(crate) fn include(b: &mut Bbox, p: Vec3) {
    for i in 0..3 {
        b.min[i] = b.min[i].min(p[i]);
        b.max[i] = b.max[i].max(p[i]);
    }
}

fn length_weighted_midpoint(segs: &[&SharpEdge], total: f64) -> Vec3 {
    if total <= 0.0 {
        return segs.first().map_or([0.0; 3], |e| e.midpoint());
    }
    let mut sum = [0.0; 3];
    for e in segs {
        let w = e.length();
        let m = e.midpoint();
        for i in 0..3 {
            sum[i] += m[i] * w;
        }
    }
    [sum[0] / total, sum[1] / total, sum[2] / total]
}

/// Make an undirected edge direction point toward the positive side of its
/// first non-zero axis, so descriptors read "+Z" regardless of mesh winding.
fn canonical_dir(d: Vec3) -> Vec3 {
    let n = normalize(d);
    let first = if n[0].abs() > 1e-9 {
        n[0]
    } else if n[1].abs() > 1e-9 {
        n[1]
    } else {
        n[2]
    };
    if first < 0.0 {
        [-n[0], -n[1], -n[2]]
    } else {
        n
    }
}

fn uniform_bool(mut values: impl Iterator<Item = bool>) -> Option<bool> {    let first = values.next()?;
    if values.all(|v| v == first) {
        Some(first)
    } else {
        None
    }
}

fn uniform_f64(mut values: impl Iterator<Item = f64>) -> Option<f64> {
    let first = values.next()?;
    if values.all(|v| (v - first).abs() < 1e-6) {
        Some(first)
    } else {
        None
    }
}

fn face_for(faces: &[FaceGroup], point: Vec3, normal: Vec3, tol: f64) -> Option<u32> {
    let want = normalize(normal);
    let min_cos = 1e-4f64.to_radians().cos();
    faces
        .iter()
        .filter(|f| dot(f.normal, want) >= min_cos)
        .filter(|f| {
            (dot(f.normal, point) - dot(f.normal, f.center)).abs() <= tol
        })
        .min_by(|a, b| a.area.total_cmp(&b.area).then_with(|| a.id.cmp(&b.id)))
        .map(|f| f.id)
}

fn distance(a: Vec3, b: Vec3) -> f64 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    dot(d, d).sqrt()
}

fn descriptors_of<'a>(items: impl Iterator<Item = &'a str>) -> Vec<String> {
    const CAP: usize = 8;
    let mut out = Vec::new();
    let mut more = 0;
    for item in items {
        if out.len() < CAP {
            out.push(item.to_string());
        } else {
            more += 1;
        }
    }
    if more > 0 {
        out.push(format!("… and {more} more"));
    }
    out
}

/// The group's own fingerprint when exactly one matched, otherwise a hash of
/// the matched set. Keeps a single-edge reference readable and comparable
/// with the `edges` listing.
fn one_or_set(groups: &[&EdgeGroup], identity: bool) -> Option<String> {
    match groups {
        [] => None,
        [only] => Some(if identity {
            only.fingerprint.clone()
        } else {
            only.geometry.clone()
        }),
        _ => set_hash(groups.iter().map(|g| {
            if identity {
                g.fingerprint.as_str()
            } else {
                g.geometry.as_str()
            }
        })),
    }
}

fn set_hash<'a>(items: impl Iterator<Item = &'a str>) -> Option<String> {    let mut sorted: Vec<&str> = items.collect();
    if sorted.is_empty() {
        return None;
    }
    sorted.sort_unstable();
    let mut h = Fnv::new();
    h.str("wright/ref-set/1");
    for s in sorted {
        h.str(s);
    }
    Some(h.finish())
}

pub(crate) fn hash_str(s: &str) -> String {
    let mut h = Fnv::new();
    h.str(s);
    h.finish()
}

/// Exact-geometry hash for a planar face, from its welded vertex bits. Shared
/// with the open-mesh fallback in `primitives` so both paths describe the same
/// face identically.
pub(crate) fn face_geometry(verts: &BTreeSet<[u64; 3]>) -> String {
    let mut h = Fnv::new();
    h.str("wright/face-geom/1");
    for v in verts {
        for x in v {
            h.u64(*x);
        }
    }
    h.finish()
}

pub(crate) fn point(p: Vec3) -> String {
    format!("({:.2}, {:.2}, {:.2})", p[0], p[1], p[2])
}

pub(crate) fn axis_name(v: Vec3) -> String {
    let n = normalize(v);
    let axes = [
        ([1.0, 0.0, 0.0], "+X"),
        ([-1.0, 0.0, 0.0], "-X"),
        ([0.0, 1.0, 0.0], "+Y"),
        ([0.0, -1.0, 0.0], "-Y"),
        ([0.0, 0.0, 1.0], "+Z"),
        ([0.0, 0.0, -1.0], "-Z"),
    ];
    for (axis, name) in axes {
        if dot(n, axis) >= 1.0 - 1e-6 {
            return name.to_string();
        }
    }
    format!("({:.3}, {:.3}, {:.3})", n[0], n[1], n[2])
}

pub(crate) fn vec_key(v: Vec3, scale: f64, canonical: bool) -> (i64, i64, i64) {
    let mut q = [
        (v[0] * scale).round() as i64,
        (v[1] * scale).round() as i64,
        (v[2] * scale).round() as i64,
    ];
    if canonical && (q[0] < 0 || (q[0] == 0 && (q[1] < 0 || (q[1] == 0 && q[2] < 0)))) {
        q = [-q[0], -q[1], -q[2]];
    }
    (q[0], q[1], q[2])
}

fn key_string(v: Vec3, scale: f64, canonical: bool) -> String {
    let (x, y, z) = vec_key(v, scale, canonical);
    format!("{x},{y},{z}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo;

    fn box_topology(size: f64) -> Topology {
        topology(&geo::box_mesh([size; 3]), 1, 30.0).unwrap()
    }

    fn set(items: impl IntoIterator<Item = String>) -> BTreeSet<String> {
        items.into_iter().collect()
    }

    #[test]
    fn a_box_has_six_faces_and_twelve_logical_edges() {
        let t = box_topology(10.0);
        assert_eq!(t.faces.len(), 6);
        assert_eq!(t.edges.len(), 12);
        for face in &t.faces {
            assert_eq!(face.area, 100.0, "{}", face.descriptor);
            assert_eq!(face.edge_ids.len(), 4, "{}", face.descriptor);
            assert_eq!(face.tris, 2);
        }
        for edge in &t.edges {
            assert_eq!(edge.kind, "line");
            assert_eq!(edge.segments, 1);
            assert_eq!(edge.faces.len(), 2, "{}", edge.descriptor);
            assert!((edge.length - 10.0).abs() < 1e-6);
            assert_eq!(edge.convex, Some(true));
            assert_eq!(edge.dihedral_deg, Some(90.0));
        }
    }

    #[test]
    fn every_listed_group_selector_re_selects_exactly_that_group() {
        let t = box_topology(10.0);
        for edge in &t.edges {
            let report = match_edges(&t, &edge.selector);
            assert_eq!(report.groups, vec![edge.id], "{}", edge.descriptor);
            assert_eq!(report.matched, 1);
            assert!(!report.ambiguous, "group selectors are precise");
            assert_eq!(
                report.fingerprint.as_deref(),
                Some(edge.fingerprint.as_str())
            );
        }
        for face in &t.faces {
            let report = match_faces(
                &t,
                Some(face.selector.near),
                Some(face.selector.normal),
                None,
                None,
            );
            assert_eq!(report.chosen, Some(face.id), "{}", face.descriptor);
            assert_eq!(
                report.fingerprint.as_deref(),
                Some(face.fingerprint.as_str())
            );
        }
    }

    #[test]
    fn a_tessellated_rim_is_one_curve_edge() {
        let mesh = geo::cylinder_mesh(5.0, 10.0, 32);
        let t = topology(&mesh, 1, 30.0).unwrap();
        let curves: Vec<&EdgeGroup> = t.edges.iter().filter(|e| e.kind == "curve").collect();
        assert_eq!(curves.len(), 2, "one rim per cap");
        for curve in curves {
            assert_eq!(curve.segments, 32, "{}", curve.descriptor);
            assert!(curve.faces.len() > 30, "cap + every side facet");
            let report = match_edges(&t, &curve.selector);
            assert_eq!(report.groups, vec![curve.id], "{}", curve.descriptor);
        }
    }

    #[test]
    fn a_fingerprint_narrows_a_broad_curve_selector_to_one_logical_edge() {
        // A short cylinder puts both rims inside one wide near-radius. The
        // ready-made selector still binds exactly one curve by identity, and a
        // manually broad filter can be pinned the same way.
        let mesh = geo::cylinder_mesh(10.0, 1.0, 32);
        let t = topology(&mesh, 1, 30.0).unwrap();
        let curves: Vec<&EdgeGroup> = t.edges.iter().filter(|e| e.kind == "curve").collect();
        assert_eq!(curves.len(), 2);
        let curve = curves
            .iter()
            .copied()
            .max_by(|a, b| a.midpoint[2].total_cmp(&b.midpoint[2]))
            .expect("top rim");
        assert_eq!(
            curve.selector.fingerprint.as_deref(),
            Some(curve.fingerprint.as_str())
        );
        let report = match_edges(&t, &curve.selector);
        assert_eq!(report.groups, vec![curve.id]);
        assert!(!report.ambiguous);

        let broad = EdgeFilter {
            near: Some(curve.midpoint),
            near_radius: Some(12.0),
            convex: Some(true),
            ..Default::default()
        };
        let unprecise = match_edges(&t, &broad);
        assert!(unprecise.matched > 1, "the geometric filter is broad: {unprecise:?}");

        let pinned = EdgeFilter { fingerprint: curve.selector.fingerprint.clone(), ..broad };
        let report = match_edges(&t, &pinned);
        assert_eq!(report.groups, vec![curve.id]);
        assert!(!report.ambiguous, "identity narrows the broad geometry");
    }

    #[test]
    fn a_direction_filter_reports_every_matching_group() {
        let t = box_topology(10.0);
        let vertical = EdgeFilter { direction: Some([0.0, 0.0, 1.0]), ..Default::default() };
        let report = match_edges(&t, &vertical);
        assert_eq!(report.matched, 4);
        assert!(report.ambiguous);
        let ids: Vec<u32> = t
            .edges
            .iter()
            .filter(|e| edges::matches(&vertical, &t.sharp[e.id as usize - 1]))
            .map(|e| e.id)
            .collect();
        assert_eq!(report.groups, ids);
    }

    #[test]
    fn fingerprints_survive_a_resize_while_geometry_is_reported_as_moved() {
        let small = box_topology(10.0);
        let large = box_topology(11.0);

        assert_eq!(
            set(small.faces.iter().map(|f| f.fingerprint.clone())),
            set(large.faces.iter().map(|f| f.fingerprint.clone()))
        );
        assert_eq!(
            set(small.edges.iter().map(|e| e.fingerprint.clone())),
            set(large.edges.iter().map(|e| e.fingerprint.clone()))
        );
        assert_ne!(
            set(small.edges.iter().map(|e| e.geometry.clone())),
            set(large.edges.iter().map(|e| e.geometry.clone()))
        );

        let mut filter = small.edges[0].selector.clone();
        filter.expect = expect_of(&match_edges(&small, &filter));
        let report = match_edges(&large, &filter);
        assert!(report.drift.is_none(), "same logical edge");
        assert!(report.moved, "the edge moved/resized");
    }

    #[test]
    fn an_expectation_that_names_another_feature_is_drift() {
        let t = box_topology(10.0);
        let mut filter = t.edges[0].selector.clone();
        filter.expect = Some(RefExpect {
            fingerprint: "0000000000000000".into(),
            geometry: "0000000000000000".into(),
            matched: 1,
            descriptor: "the edge that used to be here".into(),
        });
        let report = match_edges(&t, &filter);
        let drift = report.drift.expect("mismatched expectation is drift");
        assert_eq!(drift.expected, "0000000000000000");
        assert_eq!(drift.actual, t.edges[0].fingerprint);
    }

    #[test]
    fn coplanar_faces_are_disambiguated_by_the_point_that_contains_it() {
        let mut mesh = Mesh::default();
        for (index, x) in [-6.0f32, 6.0].into_iter().enumerate() {
            let box_mesh = geo::box_mesh([10.0; 3]);
            let base = mesh.positions.len() as u32;
            for (p, n) in box_mesh.positions.iter().zip(box_mesh.normals.iter()) {
                mesh.positions.push([p[0] + x, p[1], p[2]]);
                mesh.normals.push(*n);
            }
            let _ = index;
            mesh.indices.extend(box_mesh.indices.iter().map(|i| i + base));
        }
        let topology = topology(&mesh, 1, 30.0).unwrap();
        let positive_y: Vec<&FaceGroup> = topology
            .faces
            .iter()
            .filter(|f| f.normal[1] > 0.9)
            .collect();
        assert_eq!(positive_y.len(), 2, "two coplanar +Y patches");

        let left = match_entry_face(&topology, [-6.0, 5.0, 0.0], [0.0, 1.0, 0.0], None);
        assert_eq!(left.matched, 1, "{left:?}");
        assert!(!left.ambiguous);
        let chosen = topology
            .faces
            .iter()
            .find(|f| Some(f.id) == left.chosen)
            .expect("chosen face");
        assert!(chosen.center[0] < 0.0, "picked the left patch: {}", chosen.descriptor);

        let right = match_entry_face_with_selector(
            &topology,
            [0.0, 5.0, 0.0],
            [0.0, 1.0, 0.0],
            Some(&FaceSelector { entity: 1, normal: [0.0, 1.0, 0.0], near: [6.0, 5.0, 0.0] }),
            None,
        );
        assert_eq!(right.matched, 1);
        assert!(!right.ambiguous);
        let chosen = topology
            .faces
            .iter()
            .find(|f| Some(f.id) == right.chosen)
            .expect("chosen face");
        assert!(chosen.center[0] > 0.0, "picked the right patch: {}", chosen.descriptor);

        // A point on the shared plane but in neither patch keeps the old
        // fallback: both coplanar faces are reported, visibly ambiguous.
        let gap = match_entry_face(&topology, [0.0, 5.0, 0.0], [0.0, 1.0, 0.0], None);
        assert_eq!(gap.matched, 2);
        assert!(gap.ambiguous);
    }

    #[test]
    fn a_missing_face_reports_no_binding_and_drift_against_an_expectation() {
        let t = box_topology(10.0);
        let expect = RefExpect {
            fingerprint: "abc".into(),
            geometry: "def".into(),
            matched: 1,
            descriptor: "gone".into(),
        };
        let report = match_faces(&t, None, Some([1.0, 1.0, 1.0]), None, Some(&expect));
        assert_eq!(report.matched, 0);
        assert!(report.drift.is_some());
    }
}
