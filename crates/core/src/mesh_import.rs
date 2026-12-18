//! Mesh import: turn STL (binary or ASCII), OBJ and 3MF files into the
//! triangle-mesh solid representation the rest of the engine uses.
//!
//! Import is deliberately data, not a live file reference. The parsed
//! triangles become an [`wright_protocol::Command::AddMesh`] program step, so a
//! `.wcad` save replays without the original file. Everything here is
//! deterministic: vertices are welded by exact `f32` position bits, triangles
//! are visited in file order, and degenerate/duplicate triangles are dropped
//! before shading normals are derived.
//!
//! Two repairs are applied, because real interchange files are messy:
//!
//! * a globally inward winding (negative signed volume) is flipped outward;
//! * vertices are welded and duplicate triangles removed.
//!
//! Anything beyond that — cracks from coordinate drift, self-intersections,
//! non-manifold contacts — is left alone so `validate` can report it honestly
//! instead of the importer silently changing the part.

use std::collections::{BTreeMap, BTreeSet};
use std::io::Read;
use std::path::Path;

use wright_protocol::{Mesh, MeshFormat};

use crate::vecmath::{cross, dot};
use crate::{Error, Result};

/// Default crease angle for shading normals, matching the edge extractor's
/// definition of a real edge.
pub const DEFAULT_SMOOTH_ANGLE_DEG: f64 = 30.0;

/// A parsed file, before welding and clean-up. Coordinates are in the file's
/// own units and `unit_scale` converts them to millimeters.
#[derive(Debug)]
struct Parsed {
    positions: Vec<[f64; 3]>,
    triangles: Vec<[u32; 3]>,
    name: Option<String>,
    unit_scale: f64,
}

/// Cleaned import data: welded vertices and the triangles that survived.
#[derive(Debug)]
pub struct CleanMesh {
    pub positions: Vec<[f32; 3]>,
    pub triangles: Vec<[u32; 3]>,
    /// Degenerate or duplicate input triangles that were discarded.
    pub dropped: usize,
}

/// The result of reading a mesh file, ready to hand to `add_mesh`.
#[derive(Debug)]
pub struct Imported {
    pub format: MeshFormat,
    pub name: String,
    pub positions: Vec<[f32; 3]>,
    /// Flat triangle indices (three per triangle).
    pub indices: Vec<u32>,
    pub vertices: usize,
    pub triangles: usize,
    pub dropped: usize,
    pub bytes: usize,
}

/// Read `path` and parse it as a mesh. `format` overrides detection; `scale`
/// is a uniform multiplier applied after the file's own unit conversion.
pub fn import_file(path: &str, format: Option<MeshFormat>, scale: f64) -> Result<Imported> {
    if !scale.is_finite() || scale <= 0.0 {
        return Err(Error::Invalid(format!(
            "scale must be a finite value > 0 (got {scale}; hint: use 25.4 for inches when the \
             file has no unit metadata)"
        )));
    }
    let bytes = std::fs::read(path).map_err(|e| {
        Error::Document(format!(
            "cannot read mesh '{path}': {e} (hint: use an absolute path the server can read)"
        ))
    })?;
    let format = match format {
        Some(f) => f,
        None => detect_format(&bytes, path)?,
    };

    let parsed = match format {
        MeshFormat::Stl => parse_stl(&bytes),
        MeshFormat::Obj => parse_obj(&bytes),
        MeshFormat::ThreeMf => parse_3mf(&bytes),
    }
    .map_err(|e| Error::Document(format!("cannot import '{path}' as {format}: {e}")))?;

    let total_scale = parsed.unit_scale * scale;
    let mut raw = Vec::with_capacity(parsed.positions.len());
    for p in &parsed.positions {
        let q = [
            (p[0] * total_scale) as f32,
            (p[1] * total_scale) as f32,
            (p[2] * total_scale) as f32,
        ];
        if q.iter().any(|v| !v.is_finite()) {
            return Err(Error::Document(format!(
                "mesh '{path}' contains a non-finite vertex (hint: check the file for NaN/inf \
                 coordinates)"
            )));
        }
        raw.push(q);
    }

    let cleaned = clean(&raw, &parsed.triangles)?;
    let name = parsed
        .name
        .filter(|n| !n.trim().is_empty())
        .unwrap_or_else(|| file_stem(path));
    Ok(Imported {
        format,
        name,
        vertices: cleaned.positions.len(),
        triangles: cleaned.triangles.len(),
        indices: cleaned.triangles.iter().flatten().copied().collect(),
        positions: cleaned.positions,
        dropped: cleaned.dropped,
        bytes: bytes.len(),
    })
}

/// Build the renderable/indexed mesh for `add_mesh`: clean the raw triangles,
/// then derive crease-aware normals. Returns the cleaned topology so callers
/// can report counts.
pub fn build(positions: &[[f32; 3]], indices: &[u32], smooth_angle_deg: f64) -> Result<(Mesh, CleanMesh)> {
    if !smooth_angle_deg.is_finite() {
        return Err(Error::Invalid(format!(
            "smooth_angle_deg must be a finite angle in degrees (got {smooth_angle_deg})"
        )));
    }
    if !indices.len().is_multiple_of(3) {
        return Err(Error::Invalid(format!(
            "mesh indices must be a multiple of 3 (got {}; hint: each triangle is three vertex \
             indices)",
            indices.len()
        )));
    }
    if indices.is_empty() {
        return Err(Error::Invalid(
            "mesh has no triangles (hint: pass at least three indices)".into(),
        ));
    }
    let triangles: Vec<[u32; 3]> = indices
        .chunks_exact(3)
        .map(|c| [c[0], c[1], c[2]])
        .collect();
    let cleaned = clean(positions, &triangles)?;
    let mesh = with_normals(&cleaned.positions, &cleaned.triangles, smooth_angle_deg);
    Ok((mesh, cleaned))
}

// --- clean-up ---------------------------------------------------------------

/// Weld vertices by exact `f32` bits, drop triangles that cannot contribute
/// (repeated corners, exact duplicates), and flip the winding when the signed
/// volume is inward. Zero-area triangles with distinct corners are kept: they
/// can be structural seam triangles.
pub fn clean(positions: &[[f32; 3]], triangles: &[[u32; 3]]) -> Result<CleanMesh> {
    let mut unique: Vec<[f32; 3]> = Vec::with_capacity(positions.len());
    let mut ids: BTreeMap<[u32; 3], u32> = BTreeMap::new();
    let mut remap: Vec<u32> = Vec::with_capacity(positions.len());
    for p in positions {
        let q = p.map(|v| if v == 0.0 { 0.0 } else { v });
        if q.iter().any(|v| !v.is_finite()) {
            return Err(Error::Invalid(
                "mesh contains a non-finite vertex (hint: check for NaN/inf coordinates)".into(),
            ));
        }
        let key = q.map(|v| v.to_bits());
        let id = match ids.get(&key) {
            Some(&id) => id,
            None => {
                let id = unique.len() as u32;
                ids.insert(key, id);
                unique.push(q);
                id
            },
        };
        remap.push(id);
    }

    let mut seen: BTreeSet<[u32; 3]> = BTreeSet::new();
    let mut kept: Vec<[u32; 3]> = Vec::with_capacity(triangles.len());
    let mut dropped = 0usize;
    for tri in triangles {
        let t = [
            *remap.get(tri[0] as usize).ok_or_else(|| bad_index(tri[0], positions.len()))?,
            *remap.get(tri[1] as usize).ok_or_else(|| bad_index(tri[1], positions.len()))?,
            *remap.get(tri[2] as usize).ok_or_else(|| bad_index(tri[2], positions.len()))?,
        ];
        if t[0] == t[1] || t[1] == t[2] || t[0] == t[2] {
            dropped += 1;
            continue;
        }
        // Zero-area triangles with distinct corners are deliberately kept:
        // the manifold kernel emits them on tangent seams and using them is
        // what keeps the surrounding edge pairing closed.
        let mut key = t;
        key.sort_unstable();
        if !seen.insert(key) {
            dropped += 1;
            continue;
        }
        kept.push(t);
    }
    if kept.is_empty() {
        return Err(Error::Invalid(
            "mesh has no usable triangles (hint: every triangle was degenerate or duplicate; \
             check the file)"
                .into(),
        ));
    }

    // A single global winding flip is the best we can do without connectivity
    // analysis; it catches the common "exported inside out" case.
    if signed_volume(&unique, &kept) < 0.0 {
        for t in &mut kept {
            t.swap(1, 2);
        }
    }

    // Drop vertices no surviving triangle references and renumber compactly.
    let mut used = vec![false; unique.len()];
    for t in &kept {
        for &i in t {
            used[i as usize] = true;
        }
    }
    let mut new_id = vec![u32::MAX; unique.len()];
    let mut out_positions = Vec::with_capacity(unique.len());
    for (i, keep) in used.iter().enumerate() {
        if *keep {
            new_id[i] = out_positions.len() as u32;
            out_positions.push(unique[i]);
        }
    }
    for t in &mut kept {
        for i in t {
            *i = new_id[*i as usize];
        }
    }

    Ok(CleanMesh { positions: out_positions, triangles: kept, dropped })
}

fn bad_index(index: u32, len: usize) -> Error {
    Error::Invalid(format!(
        "mesh index {index} is out of range for {len} vertices (hint: indices are 0-based)"
    ))
}

fn signed_volume(positions: &[[f32; 3]], triangles: &[[u32; 3]]) -> f64 {
    let p = |i: u32| -> [f64; 3] {
        let v = positions[i as usize];
        [v[0] as f64, v[1] as f64, v[2] as f64]
    };
    let mut volume = 0.0;
    for t in triangles {
        let a = p(t[0]);
        let b = p(t[1]);
        let c = p(t[2]);
        volume += dot(a, cross(b, c)) / 6.0;
    }
    volume
}

// --- normals ----------------------------------------------------------------

/// Crease-aware normals: at each corner, average the incident face normals
/// whose directions are within `smooth_angle_deg` of the corner's own face.
/// Faces are area-weighted, so a dense fan does not out-vote a large face.
fn with_normals(positions: &[[f32; 3]], triangles: &[[u32; 3]], smooth_angle_deg: f64) -> Mesh {
    let angle = smooth_angle_deg.clamp(0.0, 180.0);
    let threshold = angle.to_radians().cos();

    let faces: Vec<([f64; 3], f64)> = triangles
        .iter()
        .map(|t| {
            let a = to_f64(positions[t[0] as usize]);
            let b = to_f64(positions[t[1] as usize]);
            let c = to_f64(positions[t[2] as usize]);
            let n = cross([b[0] - a[0], b[1] - a[1], b[2] - a[2]], [
                c[0] - a[0],
                c[1] - a[1],
                c[2] - a[2],
            ]);
            let len = dot(n, n).sqrt();
            if len > 0.0 {
                ([n[0] / len, n[1] / len, n[2] / len], len * 0.5)
            } else {
                ([0.0, 0.0, 1.0], 0.0)
            }
        })
        .collect();

    let mut incident: Vec<Vec<u32>> = vec![Vec::new(); positions.len()];
    for (fi, t) in triangles.iter().enumerate() {
        for &v in t {
            incident[v as usize].push(fi as u32);
        }
    }

    let mut mesh = Mesh::default();
    let mut lookup: BTreeMap<([u32; 3], [u32; 3]), u32> = BTreeMap::new();
    for (fi, t) in triangles.iter().enumerate() {
        let (face_normal, _) = faces[fi];
        let mut ids = [0u32; 3];
        for (corner, &v) in t.iter().enumerate() {
            let mut sum = [0.0; 3];
            for &gi in &incident[v as usize] {
                let (other, area) = faces[gi as usize];
                if dot(face_normal, other) >= threshold - 1e-12 {
                    sum[0] += other[0] * area;
                    sum[1] += other[1] * area;
                    sum[2] += other[2] * area;
                }
            }
            let normal = normalize(sum).unwrap_or_else(|| {
                normalize(face_normal).unwrap_or([0.0, 0.0, 1.0])
            });
            let p = positions[v as usize];
            let key = (
                p.map(|x| (if x == 0.0 { 0.0 } else { x }).to_bits()),
                normal.map(f32::to_bits),
            );
            let id = *lookup.entry(key).or_insert_with(|| {
                let id = mesh.positions.len() as u32;
                mesh.positions.push(p);
                mesh.normals.push(normal);
                id
            });
            ids[corner] = id;
        }
        mesh.indices.extend_from_slice(&ids);
    }
    mesh
}

fn normalize(v: [f64; 3]) -> Option<[f32; 3]> {
    let len = dot(v, v).sqrt();
    if !len.is_finite() || len <= 0.0 {
        return None;
    }
    Some([
        clean_zero((v[0] / len) as f32),
        clean_zero((v[1] / len) as f32),
        clean_zero((v[2] / len) as f32),
    ])
}

fn clean_zero(v: f32) -> f32 {
    if v == 0.0 { 0.0 } else { v }
}

fn to_f64(p: [f32; 3]) -> [f64; 3] {
    [p[0] as f64, p[1] as f64, p[2] as f64]
}

// --- format detection -------------------------------------------------------

fn detect_format(bytes: &[u8], path: &str) -> Result<MeshFormat> {
    if let Some(format) = Path::new(path)
        .extension()
        .and_then(|e| e.to_str())
        .and_then(MeshFormat::from_extension)
    {
        return Ok(format);
    }
    if bytes.starts_with(b"PK\x03\x04") {
        return Ok(MeshFormat::ThreeMf);
    }
    if binary_stl_count(bytes).is_some() {
        return Ok(MeshFormat::Stl);
    }
    let head = &bytes[..bytes.len().min(4096)];
    if let Ok(text) = std::str::from_utf8(head) {
        let lower = text.to_ascii_lowercase();
        if lower.contains("facet") || lower.contains("vertex") {
            return Ok(MeshFormat::Stl);
        }
        let mut has_v = false;
        let mut has_f = false;
        for line in text.lines() {
            let line = line.trim_start();
            has_v |= line.starts_with("v ");
            has_f |= line.starts_with("f ");
        }
        if has_v && has_f {
            return Ok(MeshFormat::Obj);
        }
    }
    Err(Error::Document(format!(
        "cannot detect the mesh format of '{path}' (hint: supported formats are STL, OBJ and 3MF; \
         name the file .stl/.obj/.3mf or pass `format`)"
    )))
}

fn file_stem(path: &str) -> String {
    Path::new(path)
        .file_stem()
        .and_then(|s| s.to_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("mesh")
        .to_string()
}

// --- STL --------------------------------------------------------------------

fn binary_stl_count(bytes: &[u8]) -> Option<usize> {
    if bytes.len() < 84 {
        return None;
    }
    let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
    let expected = 84usize.checked_add(count.checked_mul(50)?)?;
    (expected == bytes.len()).then_some(count)
}

fn looks_ascii_stl(bytes: &[u8]) -> bool {
    let head = &bytes[..bytes.len().min(4096)];
    let Ok(text) = std::str::from_utf8(head) else {
        return false;
    };
    let trimmed = text.trim_start();
    if !trimmed.to_ascii_lowercase().starts_with("solid") {
        return false;
    }
    let lower = text.to_ascii_lowercase();
    lower.contains("facet") || lower.contains("vertex")
}

fn parse_stl(bytes: &[u8]) -> Result<Parsed> {
    if let Some(count) = binary_stl_count(bytes) {
        return parse_binary_stl(bytes, count);
    }
    if looks_ascii_stl(bytes) {
        return parse_ascii_stl(bytes);
    }
    if bytes.len() >= 84 {
        // Tolerate trailing bytes after the declared triangles.
        let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        let fits = count
            .checked_mul(50)
            .and_then(|n| 84usize.checked_add(n))
            .is_some_and(|n| n <= bytes.len());
        if count > 0 && fits {
            return parse_binary_stl(bytes, count);
        }
    }
    Err(Error::Document(
        "STL: not a binary or ASCII STL (hint: binary STL is 84 + 50*triangles bytes; ASCII STL \
         starts with `solid` and uses `vertex` lines)"
            .into(),
    ))
}

fn parse_binary_stl(bytes: &[u8], count: usize) -> Result<Parsed> {
    let mut positions = Vec::with_capacity(count * 3);
    let mut triangles = Vec::with_capacity(count);
    for i in 0..count {
        let base = 84 + i * 50;
        // Skip the facet normal (12 bytes); three vertices follow.
        for corner in 0..3 {
            let at = base + 12 + corner * 12;
            let x = read_f32(bytes, at)? as f64;
            let y = read_f32(bytes, at + 4)? as f64;
            let z = read_f32(bytes, at + 8)? as f64;
            positions.push([x, y, z]);
        }
        let base_id = (i * 3) as u32;
        triangles.push([base_id, base_id + 1, base_id + 2]);
    }
    if positions.is_empty() {
        return Err(Error::Document(
            "STL: file contains no triangles (hint: the triangle count is zero)".into(),
        ));
    }
    Ok(Parsed {
        positions,
        triangles,
        name: None,
        unit_scale: 1.0,
    })
}

fn parse_ascii_stl(bytes: &[u8]) -> Result<Parsed> {
    let text = String::from_utf8_lossy(bytes);
    let mut name = None;
    if let Some(first) = text.lines().next() {
        let first = first.trim();
        if first.get(..5).is_some_and(|head| head.eq_ignore_ascii_case("solid")) {
            let rest = first[5..].trim();
            if !rest.is_empty() {
                name = Some(rest.to_string());
            }
        }
    }

    let tokens: Vec<&str> = text.split_ascii_whitespace().collect();
    let mut positions = Vec::new();
    let mut i = 0;
    while i < tokens.len() {
        if tokens[i].eq_ignore_ascii_case("vertex") {
            if i + 3 >= tokens.len() {
                return Err(Error::Document(
                    "STL: a `vertex` line is missing coordinates".into(),
                ));
            }
            positions.push([
                tokens[i + 1].parse::<f64>().map_err(|_| bad_stl_number(tokens[i + 1]))?,
                tokens[i + 2].parse::<f64>().map_err(|_| bad_stl_number(tokens[i + 2]))?,
                tokens[i + 3].parse::<f64>().map_err(|_| bad_stl_number(tokens[i + 3]))?,
            ]);
            i += 4;
        } else {
            i += 1;
        }
    }
    if positions.is_empty() {
        return Err(Error::Document(
            "STL: no `vertex` lines found (hint: is this really an ASCII STL?)".into(),
        ));
    }
    if positions.len() % 3 != 0 {
        return Err(Error::Document(format!(
            "STL: found {} vertices, not a multiple of 3 (hint: every triangle has three)",
            positions.len()
        )));
    }
    let triangles = (0..positions.len() / 3)
        .map(|i| {
            let b = (i * 3) as u32;
            [b, b + 1, b + 2]
        })
        .collect();
    Ok(Parsed {
        positions,
        triangles,
        name,
        unit_scale: 1.0,
    })
}

fn bad_stl_number(raw: &str) -> Error {
    Error::Document(format!("STL: `{raw}` is not a number"))
}

fn read_f32(bytes: &[u8], at: usize) -> Result<f32> {
    let b = bytes.get(at..at + 4).ok_or_else(|| {
        Error::Document("STL: file is truncated (hint: binary STL needs 50 bytes per triangle)".into())
    })?;
    Ok(f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

// --- OBJ --------------------------------------------------------------------

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    cross(a, b)
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    dot(a, b)
}

fn len3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

/// Deterministic ear-clipping triangulation of one OBJ face. Simple planar
/// concave polygons are supported; malformed faces (non-planar, self-
/// intersecting, degenerate) are rejected rather than turned into overlapping
/// or outside-the-face triangles.
fn triangulate_face(
    positions: &[[f64; 3]],
    corners: &[u32],
    line_no: usize,
) -> Result<Vec<[u32; 3]>> {
    let face_err = |msg: String| {
        Error::Document(format!("OBJ line {}: {msg}", line_no + 1))
    };
    let n = corners.len();
    if n == 3 {
        return Ok(vec![[corners[0], corners[1], corners[2]]]);
    }
    for i in 0..n {
        for j in i + 1..n {
            if corners[i] == corners[j] {
                return Err(face_err(format!(
                    "face repeats vertex {} (hint: a face must be a simple polygon)",
                    corners[i] + 1
                )));
            }
        }
    }

    let pts: Vec<[f64; 3]> = corners
        .iter()
        .map(|&index| positions[index as usize])
        .collect();
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in &pts {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let mut diag2 = 0.0;
    for k in 0..3 {
        let d = hi[k] - lo[k];
        diag2 += d * d;
    }
    let scale = diag2.sqrt();
    if !scale.is_finite() || scale <= 0.0 {
        return Err(face_err(
            "face has zero extent and cannot be triangulated safely".into(),
        ));
    }

    // Newell's method gives the polygon area vector, robust to concavity.
    let p0 = pts[0];
    let mut normal = [0.0; 3];
    for i in 0..n {
        let a = sub3(pts[i], p0);
        let b = sub3(pts[(i + 1) % n], p0);
        let c = cross3(a, b);
        for k in 0..3 {
            normal[k] += c[k];
        }
    }
    let normal_len = len3(normal);
    if !normal_len.is_finite() || normal_len <= scale * scale * 1e-12 {
        return Err(face_err(
            "face is degenerate and cannot be triangulated safely".into(),
        ));
    }
    let unit = [normal[0] / normal_len, normal[1] / normal_len, normal[2] / normal_len];

    let plane_tol = (scale * 1e-5).max(1e-9);
    for p in &pts {
        let distance = dot3(sub3(*p, p0), unit);
        if !distance.is_finite() || distance.abs() > plane_tol {
            return Err(face_err(
                "polygon face is not planar (hint: split it into triangles or planar faces)".into(),
            ));
        }
    }

    // Build a right-handed basis so the projected polygon is CCW when the
    // source winding follows the Newell normal.
    let reference = if unit[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u_raw = cross3(reference, unit);
    let u_len = len3(u_raw);
    let u = [u_raw[0] / u_len, u_raw[1] / u_len, u_raw[2] / u_len];
    let v = cross3(unit, u);
    let pts2: Vec<[f64; 2]> = pts
        .iter()
        .map(|p| {
            let d = sub3(*p, p0);
            [dot3(d, u), dot3(d, v)]
        })
        .collect();

    let signed_area = polygon_area2(&pts2);
    if !signed_area.is_finite() || signed_area.abs() <= scale * scale * 1e-12 {
        return Err(face_err(
            "face is degenerate and cannot be triangulated safely".into(),
        ));
    }
    let flipped = signed_area < 0.0;
    let mut poly: Vec<usize> = (0..n).collect();
    if flipped {
        poly.reverse();
    }

    let eps_area = (scale * scale * 1e-12).max(1e-18);
    let point_eps = (scale * 1e-12).max(1e-15);
    validate_simple_polygon(&pts2, &poly, eps_area, point_eps)
        .map_err(|msg| face_err(msg))?;

    let mut local_tris: Vec<[usize; 3]> = Vec::with_capacity(n - 2);
    while poly.len() > 3 {
        let m = poly.len();
        let mut selected = None;
        'ears: for pos in 0..m {
            let ip = poly[(pos + m - 1) % m];
            let ic = poly[pos];
            let inx = poly[(pos + 1) % m];
            let a = pts2[ip];
            let b = pts2[ic];
            let c = pts2[inx];
            let e1 = [b[0] - a[0], b[1] - a[1]];
            let e2 = [c[0] - b[0], c[1] - b[1]];
            let turn = cross2(e1, e2);
            if turn < -eps_area {
                continue; // reflex corner
            }
            let collinear = turn.abs() <= eps_area;
            if collinear {
                // A straight continuation is a degenerate ear; preserve the
                // collinear vertex's edges with a zero-area triangle. A
                // reversal (spike) is not a simple polygon.
                if e1[0] * e2[0] + e1[1] * e2[1] <= 0.0 {
                    continue;
                }
                for &io in &poly {
                    if io == ip || io == ic || io == inx {
                        continue;
                    }
                    if point_on_segment(pts2[io], a, c, eps_area, point_eps) {
                        continue 'ears;
                    }
                }
            } else {
                for &io in &poly {
                    if io == ip || io == ic || io == inx {
                        continue;
                    }
                    if point_in_triangle(pts2[io], a, b, c, eps_area) {
                        continue 'ears;
                    }
                }
            }
            selected = Some((pos, [ip, ic, inx]));
            break;
        }
        let Some((pos, tri)) = selected else {
            return Err(face_err(
                "polygon face cannot be triangulated safely (hint: check for \
                 self-intersections or use triangle faces)"
                    .into(),
            ));
        };
        local_tris.push(tri);
        poly.remove(pos);
    }
    local_tris.push([poly[0], poly[1], poly[2]]);

    let clipped_area: f64 = local_tris
        .iter()
        .map(|t| triangle_area2(pts2[t[0]], pts2[t[1]], pts2[t[2]]))
        .sum();
    let area_tol = (signed_area.abs() * 1e-9).max(scale * scale * 1e-12);
    if !clipped_area.is_finite() || (clipped_area - signed_area.abs()).abs() > area_tol {
        return Err(face_err(
            "polygon face triangulation did not preserve its area (hint: check \
             for self-intersections)"
                .into(),
        ));
    }

    let mut out = Vec::with_capacity(local_tris.len());
    for t in local_tris {
        let tri = [corners[t[0]], corners[t[1]], corners[t[2]]];
        out.push(if flipped {
            [tri[0], tri[2], tri[1]]
        } else {
            tri
        });
    }
    Ok(out)
}

fn cross2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

fn polygon_area2(points: &[[f64; 2]]) -> f64 {
    let mut sum = 0.0;
    for i in 0..points.len() {
        let p = points[i];
        let q = points[(i + 1) % points.len()];
        sum += p[0] * q[1] - q[0] * p[1];
    }
    0.5 * sum
}

fn triangle_area2(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    0.5 * cross2([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]])
}

fn point_in_triangle(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2], eps: f64) -> bool {
    let ab = cross2([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
    let bc = cross2([c[0] - b[0], c[1] - b[1]], [p[0] - b[0], p[1] - b[1]]);
    let ca = cross2([a[0] - c[0], a[1] - c[1]], [p[0] - c[0], p[1] - c[1]]);
    ab >= -eps && bc >= -eps && ca >= -eps
}

fn point_on_segment(
    p: [f64; 2],
    a: [f64; 2],
    b: [f64; 2],
    eps_area: f64,
    eps_point: f64,
) -> bool {
    let ab = cross2([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
    if ab.abs() > eps_area {
        return false;
    }
    p[0] >= a[0].min(b[0]) - eps_point
        && p[0] <= a[0].max(b[0]) + eps_point
        && p[1] >= a[1].min(b[1]) - eps_point
        && p[1] <= a[1].max(b[1]) + eps_point
}

fn segments_intersect(
    a: [f64; 2],
    b: [f64; 2],
    c: [f64; 2],
    d: [f64; 2],
    eps_area: f64,
    eps_point: f64,
) -> bool {
    let o1 = cross2([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
    let o2 = cross2([b[0] - a[0], b[1] - a[1]], [d[0] - a[0], d[1] - a[1]]);
    let o3 = cross2([d[0] - c[0], d[1] - c[1]], [a[0] - c[0], a[1] - c[1]]);
    let o4 = cross2([d[0] - c[0], d[1] - c[1]], [b[0] - c[0], b[1] - c[1]]);
    let sign = |v: f64| {
        if v > eps_area {
            1
        } else if v < -eps_area {
            -1
        } else {
            0
        }
    };
    let (s1, s2, s3, s4) = (sign(o1), sign(o2), sign(o3), sign(o4));
    if s1 * s2 < 0 && s3 * s4 < 0 {
        return true;
    }
    (s1 == 0 && point_on_segment(c, a, b, eps_area, eps_point))
        || (s2 == 0 && point_on_segment(d, a, b, eps_area, eps_point))
        || (s3 == 0 && point_on_segment(a, c, d, eps_area, eps_point))
        || (s4 == 0 && point_on_segment(b, c, d, eps_area, eps_point))
}

fn validate_simple_polygon(
    pts: &[[f64; 2]],
    poly: &[usize],
    eps_area: f64,
    eps_point: f64,
) -> std::result::Result<(), String> {
    let m = poly.len();
    for i in 0..m {
        let a = pts[poly[i]];
        let b = pts[poly[(i + 1) % m]];
        let edge = [b[0] - a[0], b[1] - a[1]];
        if edge[0] * edge[0] + edge[1] * edge[1] <= eps_point * eps_point {
            return Err("face has a zero-length edge and cannot be triangulated safely".into());
        }
    }
    for i in 0..m {
        let ai = poly[i];
        let bi = poly[(i + 1) % m];
        let a = pts[ai];
        let b = pts[bi];
        for j in i + 1..m {
            if j == i + 1 || (i == 0 && j == m - 1) {
                continue;
            }
            let cj = poly[j];
            let dj = poly[(j + 1) % m];
            let c = pts[cj];
            let d = pts[dj];
            if segments_intersect(a, b, c, d, eps_area, eps_point) {
                return Err(
                    "polygon face is self-intersecting (hint: a face must be a simple polygon)"
                        .into(),
                );
            }
        }
    }
    // Reject spikes where adjacent edges overlap in the reverse direction.
    for i in 0..m {
        let prev = pts[poly[(i + m - 1) % m]];
        let curr = pts[poly[i]];
        let next = pts[poly[(i + 1) % m]];
        let e1 = [curr[0] - prev[0], curr[1] - prev[1]];
        let e2 = [next[0] - curr[0], next[1] - curr[1]];
        let turn = cross2(e1, e2);
        if turn.abs() <= eps_area && e1[0] * e2[0] + e1[1] * e2[1] < 0.0 {
            return Err(
                "polygon face has a folded edge (hint: a face must be a simple polygon)".into(),
            );
        }
    }
    Ok(())
}

fn parse_obj(bytes: &[u8]) -> Result<Parsed> {
    let text = String::from_utf8_lossy(bytes);
    let mut positions: Vec<[f64; 3]> = Vec::new();
    let mut triangles: Vec<[u32; 3]> = Vec::new();
    let mut name = None;
    for (line_no, raw) in text.lines().enumerate() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let mut parts = line.split_ascii_whitespace();
        match parts.next() {
            Some("v") => {
                let x = obj_number(parts.next(), line_no)?;
                let y = obj_number(parts.next(), line_no)?;
                let z = obj_number(parts.next(), line_no)?;
                positions.push([x, y, z]);
            },
            Some("o") => {
                if name.is_none() {
                    let rest = parts.collect::<Vec<_>>().join(" ");
                    if !rest.trim().is_empty() {
                        name = Some(rest);
                    }
                }
            },
            Some("f") => {
                let mut corners = Vec::new();
                for token in parts {
                    let raw = token.split('/').next().unwrap_or("");
                    let index: i64 = raw.parse().map_err(|_| {
                        Error::Document(format!(
                            "OBJ line {}: `{token}` is not a vertex reference",
                            line_no + 1
                        ))
                    })?;
                    let resolved = if index > 0 {
                        index - 1
                    } else if index < 0 {
                        positions.len() as i64 + index
                    } else {
                        return Err(Error::Document(format!(
                            "OBJ line {}: vertex index 0 is not valid (hint: OBJ indices are \
                             1-based; negative indices count from the end)",
                            line_no + 1
                        )));
                    };
                    if resolved < 0 || resolved >= positions.len() as i64 {
                        return Err(Error::Document(format!(
                            "OBJ line {}: vertex index {index} is out of range ({} vertices so far)",
                            line_no + 1,
                            positions.len()
                        )));
                    }
                    corners.push(resolved as u32);
                }
                if corners.len() < 3 {
                    return Err(Error::Document(format!(
                        "OBJ line {}: a face needs at least 3 vertices",
                        line_no + 1
                    )));
                }
                triangles.extend(triangulate_face(&positions, &corners, line_no)?);
            },
            _ => {},
        }
    }
    if positions.is_empty() {
        return Err(Error::Document("OBJ: no `v` vertex lines found".into()));
    }
    if triangles.is_empty() {
        return Err(Error::Document(
            "OBJ: no `f` faces found (hint: points and lines are not a solid)".into(),
        ));
    }
    Ok(Parsed {
        positions,
        triangles,
        name,
        unit_scale: 1.0,
    })
}

fn obj_number(raw: Option<&str>, line_no: usize) -> Result<f64> {
    let raw = raw.ok_or_else(|| {
        Error::Document(format!("OBJ line {}: `v` needs three coordinates", line_no + 1))
    })?;
    raw.parse::<f64>().map_err(|_| {
        Error::Document(format!("OBJ line {}: `{raw}` is not a number", line_no + 1))
    })
}

// --- 3MF --------------------------------------------------------------------

fn parse_3mf(bytes: &[u8]) -> Result<Parsed> {
    let entries = zip_entries(bytes)?;
    let part = model_part(&entries)?;
    let xml = std::str::from_utf8(entries.get(&part).unwrap()).map_err(|_| {
        Error::Document(format!("3MF: model part `{part}` is not valid UTF-8"))
    })?;

    let mut unit_scale = 1.0;
    let mut objects: BTreeMap<u32, Object> = BTreeMap::new();
    let mut current: Option<Object> = None;
    let mut in_vertices = false;
    let mut in_triangles = false;
    let mut in_build = false;
    let mut items: Vec<BuildItem> = Vec::new();

    for_each_tag(xml, |tag, closing, self_closing, attrs| {
        let name = local_name(tag);
        match name {
            "model" if !closing => {
                unit_scale = unit_scale_of(attr(attrs, "unit"))?;
            },
            "object" => {
                if closing {
                    let obj = current.take().ok_or_else(|| {
                        Error::Document("3MF: stray </object> (hint: malformed model XML)".into())
                    })?;
                    let id = obj.id;
                    if objects.insert(id, obj).is_some() {
                        return Err(Error::Document(format!("3MF: duplicate object id {id}")));
                    }
                } else {
                    if current.is_some() {
                        return Err(Error::Document("3MF: nested <object> elements".into()));
                    }
                    let id = attr_u32(attrs, "id", "object")?;
                    current = Some(Object {
                        id,
                        name: attr(attrs, "name").map(str::to_string),
                        positions: Vec::new(),
                        triangles: Vec::new(),
                        components: Vec::new(),
                    });
                }
            },
            "vertices" => in_vertices = !closing && !self_closing,
            "triangles" => in_triangles = !closing && !self_closing,
            "build" => in_build = !closing && !self_closing,
            "vertex" if in_vertices && !closing => {
                let obj = current.as_mut().ok_or_else(|| {
                    Error::Document("3MF: <vertex> outside an <object>".into())
                })?;
                obj.positions.push([
                    attr_f64(attrs, "x", "vertex")?,
                    attr_f64(attrs, "y", "vertex")?,
                    attr_f64(attrs, "z", "vertex")?,
                ]);
            },
            "triangle" if in_triangles && !closing => {
                let obj = current.as_mut().ok_or_else(|| {
                    Error::Document("3MF: <triangle> outside an <object>".into())
                })?;
                obj.triangles.push([
                    attr_u32(attrs, "v1", "triangle")?,
                    attr_u32(attrs, "v2", "triangle")?,
                    attr_u32(attrs, "v3", "triangle")?,
                ]);
            },
            "component" if !closing => {
                let obj = current.as_mut().ok_or_else(|| {
                    Error::Document("3MF: <component> outside an <object>".into())
                })?;
                obj.components.push((
                    attr_u32(attrs, "objectid", "component")?,
                    parse_transform(attr(attrs, "transform"))?,
                ));
            },
            "item" if in_build && !closing => {
                items.push(BuildItem {
                    object: attr_u32(attrs, "objectid", "item")?,
                    transform: parse_transform(attr(attrs, "transform"))?,
                });
            },
            _ => {},
        }
        Ok(())
    })?;

    if objects.is_empty() {
        return Err(Error::Document(
            "3MF: model has no objects (hint: an empty 3MF has nothing to import)".into(),
        ));
    }

    // Validate every object's local indices before resolving.
    for obj in objects.values() {
        for tri in &obj.triangles {
            for &i in tri {
                if i as usize >= obj.positions.len() {
                    return Err(Error::Document(format!(
                        "3MF object {}: triangle index {i} is out of range for {} vertices",
                        obj.id,
                        obj.positions.len()
                    )));
                }
            }
        }
    }

    // The build section is authoritative. If it is missing (or empty) fall
    // back to every object that has geometry and is not used as a component.
    if items.is_empty() {
        let referenced: BTreeSet<u32> = objects
            .values()
            .flat_map(|o| o.components.iter().map(|(id, _)| *id))
            .collect();
        items = objects
            .values()
            .filter(|o| {
                (!o.triangles.is_empty() || !o.components.is_empty())
                    && !referenced.contains(&o.id)
            })
            .map(|o| BuildItem { object: o.id, transform: None })
            .collect();
    }
    if items.is_empty() {
        return Err(Error::Document(
            "3MF: the build is empty (hint: no <item> in <build> and no standalone mesh objects)"
                .into(),
        ));
    }

    let name = if items.len() == 1 {
        objects.get(&items[0].object).and_then(|o| o.name.clone())
    } else {
        None
    };

    let mut positions = Vec::new();
    let mut triangles = Vec::new();
    let mut stack = Vec::new();
    let mut instances = 0usize;
    for item in &items {
        resolve_object(
            item.object,
            item.transform,
            &objects,
            &mut positions,
            &mut triangles,
            &mut stack,
            &mut instances,
        )?;
    }
    if triangles.is_empty() {
        return Err(Error::Document(
            "3MF: the build resolves to no triangles (hint: objects may only contain components \
             that do not exist)"
                .into(),
        ));
    }
    Ok(Parsed {
        positions,
        triangles,
        name,
        unit_scale,
    })
}

struct Object {
    id: u32,
    name: Option<String>,
    positions: Vec<[f64; 3]>,
    triangles: Vec<[u32; 3]>,
    components: Vec<(u32, Option<[f64; 12]>)>,
}

struct BuildItem {
    object: u32,
    transform: Option<[f64; 12]>,
}

/// Hard cap on expanded component instances and triangles. A tiny component
/// DAG can describe exponentially many copies; reject before allocating.
const MAX_3MF_INSTANCES: usize = 100_000;
const MAX_3MF_TRIANGLES: usize = 200_000;

fn resolve_object(
    id: u32,
    parent: Option<[f64; 12]>,
    objects: &BTreeMap<u32, Object>,
    positions: &mut Vec<[f64; 3]>,
    triangles: &mut Vec<[u32; 3]>,
    stack: &mut Vec<u32>,
    instances: &mut usize,
) -> Result<()> {
    if stack.len() > 64 {
        return Err(Error::Document(
            "3MF: component nesting is too deep (hint: possible cycle)".into(),
        ));
    }
    if stack.contains(&id) {
        return Err(Error::Document(format!(
            "3MF: component cycle through object {id}"
        )));
    }
    *instances = instances.checked_add(1).ok_or_else(|| {
        Error::Document("3MF: component expansion exceeds the instance limit".into())
    })?;
    if *instances > MAX_3MF_INSTANCES {
        return Err(Error::Document(format!(
            "3MF: component expansion exceeds the limit of {MAX_3MF_INSTANCES} instances \
             (hint: reduce repeated component references)"
        )));
    }
    let obj = objects.get(&id).ok_or_else(|| {
        Error::Document(format!(
            "3MF: build references object {id}, which does not exist"
        ))
    })?;
    let expanded_triangles = triangles.len().checked_add(obj.triangles.len()).ok_or_else(|| {
        Error::Document("3MF: component expansion triangle count overflowed".into())
    })?;
    if expanded_triangles > MAX_3MF_TRIANGLES {
        return Err(Error::Document(format!(
            "3MF: component expansion exceeds the limit of {MAX_3MF_TRIANGLES} triangles \
             (hint: reduce repeated component references)"
        )));
    }
    let added_positions = obj.triangles.len().checked_mul(3).ok_or_else(|| {
        Error::Document("3MF: component expansion vertex count overflowed".into())
    })?;
    let expanded_positions = positions.len().checked_add(added_positions).ok_or_else(|| {
        Error::Document("3MF: component expansion vertex count overflowed".into())
    })?;
    if expanded_positions > MAX_3MF_TRIANGLES.saturating_mul(3) {
        return Err(Error::Document(format!(
            "3MF: component expansion exceeds the vertex limit for {MAX_3MF_TRIANGLES} \
             triangles"
        )));
    }
    for tri in &obj.triangles {
        let base = u32::try_from(positions.len()).map_err(|_| {
            Error::Document("3MF: component expansion exceeds the vertex index limit".into())
        })?;
        for &vi in tri {
            let p = obj.positions[vi as usize];
            positions.push(match parent {
                Some(m) => apply_transform(&m, p),
                None => p,
            });
        }
        triangles.push([base, base + 1, base + 2]);
    }
    stack.push(id);
    for (child, transform) in &obj.components {
        let combined = match (parent, transform) {
            (None, None) => None,
            (Some(p), None) => Some(p),
            (None, Some(c)) => Some(*c),
            // Row-vector convention: p * component * item.
            (Some(p), Some(c)) => Some(mat_mul(c, &p)),
        };
        resolve_object(*child, combined, objects, positions, triangles, stack, instances)?;
    }
    stack.pop();
    Ok(())
}

/// 3MF transforms are 4x3 row-major matrices with an implied last row
/// `0 0 0 1`; points are row vectors (`p' = p * M`).
fn apply_transform(m: &[f64; 12], p: [f64; 3]) -> [f64; 3] {
    [
        p[0] * m[0] + p[1] * m[3] + p[2] * m[6] + m[9],
        p[0] * m[1] + p[1] * m[4] + p[2] * m[7] + m[10],
        p[0] * m[2] + p[1] * m[5] + p[2] * m[8] + m[11],
    ]
}

/// Row-vector matrix product `a * b`, with the implied `[0,0,0,1]` column.
fn mat_mul(a: &[f64; 12], b: &[f64; 12]) -> [f64; 12] {
    let av = |r: usize, c: usize| if c == 3 {
        if r == 3 { 1.0 } else { 0.0 }
    } else {
        a[r * 3 + c]
    };
    let bv = |r: usize, c: usize| if c == 3 {
        if r == 3 { 1.0 } else { 0.0 }
    } else {
        b[r * 3 + c]
    };
    let mut out = [0.0; 12];
    for r in 0..4 {
        for c in 0..3 {
            let mut sum = 0.0;
            for k in 0..4 {
                sum += av(r, k) * bv(k, c);
            }
            out[r * 3 + c] = sum;
        }
    }
    out
}

fn parse_transform(raw: Option<&str>) -> Result<Option<[f64; 12]>> {
    let Some(raw) = raw else { return Ok(None) };
    let values: Vec<f64> = raw
        .split_ascii_whitespace()
        .map(|v| {
            v.parse::<f64>().map_err(|_| {
                Error::Document(format!("3MF: `{v}` in a transform is not a number"))
            })
        })
        .collect::<Result<_>>()?;
    if values.len() != 12 {
        return Err(Error::Document(format!(
            "3MF: a transform needs 12 numbers (got {}; hint: 4x3 row-major matrix)",
            values.len()
        )));
    }
    if values.iter().any(|v| !v.is_finite()) {
        return Err(Error::Document("3MF: a transform contains a non-finite number".into()));
    }
    let mut m = [0.0; 12];
    m.copy_from_slice(&values);
    Ok(Some(m))
}

fn unit_scale_of(unit: Option<&str>) -> Result<f64> {
    let unit = unit.unwrap_or("millimeter");
    match unit.to_ascii_lowercase().as_str() {
        "micron" => Ok(0.001),
        "millimeter" => Ok(1.0),
        "centimeter" => Ok(10.0),
        "inch" => Ok(25.4),
        "foot" => Ok(304.8),
        "meter" => Ok(1000.0),
        other => Err(Error::Document(format!(
            "3MF: unknown unit `{other}` (hint: micron, millimeter, centimeter, inch, foot or \
             meter)"
        ))),
    }
}

fn local_name(tag: &str) -> &str {
    tag.rsplit(':').next().unwrap_or(tag)
}

/// Parse one XML attribute from the raw attribute text of a start tag.
fn attr<'a>(attrs: &'a str, key: &str) -> Option<&'a str> {
    let mut rest = attrs;
    loop {
        rest = rest.trim_start();
        if rest.is_empty() {
            return None;
        }
        let eq = rest.find('=')?;
        let name = rest[..eq].trim_end();
        let after = rest[eq + 1..].trim_start();
        let (value, tail) = match after.as_bytes().first() {
            Some(b'"') => {
                let end = after[1..].find('"')? + 1;
                (&after[1..end], &after[end + 1..])
            },
            Some(b'\'') => {
                let end = after[1..].find('\'')? + 1;
                (&after[1..end], &after[end + 1..])
            },
            _ => return None,
        };
        if name == key {
            return Some(value);
        }
        rest = tail;
    }
}

fn attr_f64(attrs: &str, key: &str, context: &str) -> Result<f64> {
    let raw = attr(attrs, key)
        .ok_or_else(|| Error::Document(format!("3MF: <{context}> is missing `{key}`")))?;
    raw.parse::<f64>()
        .map_err(|_| Error::Document(format!("3MF: <{context}> `{key}=\"{raw}\"` is not a number")))
}

fn attr_u32(attrs: &str, key: &str, context: &str) -> Result<u32> {
    let raw = attr(attrs, key)
        .ok_or_else(|| Error::Document(format!("3MF: <{context}> is missing `{key}`")))?;
    raw.parse::<u32>().map_err(|_| {
        Error::Document(format!(
            "3MF: <{context}> `{key}=\"{raw}\"` is not a non-negative integer"
        ))
    })
}

/// Minimal XML start/end-tag scanner. 3MF model XML is regular enough that a
/// full parser would be dead weight; this skips declarations and comments and
/// hands each element's raw attribute text to `f`.
fn for_each_tag(
    xml: &str,
    mut f: impl FnMut(&str, bool, bool, &str) -> Result<()>,
) -> Result<()> {
    let bytes = xml.as_bytes();
    let mut i = 0;
    while let Some(found) = xml[i..].find('<') {
        let start = i + found;
        if xml[start..].starts_with("<!--") {
            i = xml[start + 4..]
                .find("-->")
                .map(|p| start + 4 + p + 3)
                .ok_or_else(|| Error::Document("3MF: unterminated XML comment".into()))?;
            continue;
        }
        if xml[start..].starts_with("<?") {
            i = xml[start + 2..]
                .find("?>")
                .map(|p| start + 2 + p + 2)
                .ok_or_else(|| Error::Document("3MF: unterminated XML declaration".into()))?;
            continue;
        }
        if xml[start..].starts_with("<!") {
            i = xml[start + 2..]
                .find('>')
                .map(|p| start + 2 + p + 1)
                .ok_or_else(|| Error::Document("3MF: unterminated XML declaration".into()))?;
            continue;
        }
        let mut j = start + 1;
        let mut quote = None;
        while j < bytes.len() {
            let c = bytes[j];
            if let Some(q) = quote {
                if c == q {
                    quote = None;
                }
            } else if c == b'"' || c == b'\'' {
                quote = Some(c);
            } else if c == b'>' {
                break;
            }
            j += 1;
        }
        if j >= bytes.len() {
            return Err(Error::Document(
                "3MF: unterminated XML element (hint: the model part is truncated)".into(),
            ));
        }
        let inner = &xml[start + 1..j];
        let closing = inner.starts_with('/');
        let inner = if closing { &inner[1..] } else { inner };
        let (inner, self_closing) = match inner.trim_end().strip_suffix('/') {
            Some(body) => (body, true),
            None => (inner, false),
        };
        let inner = inner.trim();
        if !inner.is_empty() {
            let name_end = inner
                .find(|c: char| c.is_ascii_whitespace())
                .unwrap_or(inner.len());
            f(&inner[..name_end], closing, self_closing, &inner[name_end..])?;
        }
        i = j + 1;
    }
    Ok(())
}

// --- ZIP reader (store and deflate) -----------------------------------------

/// Decompressed package limits. The central-directory size fields are
/// attacker-controlled, and deflate streams can expand enormously, so neither
/// reservation nor reading may trust them.
const MAX_3MF_ENTRY_BYTES: usize = 32 * 1024 * 1024;
const MAX_3MF_TOTAL_BYTES: usize = 64 * 1024 * 1024;

fn zip_entries(bytes: &[u8]) -> Result<BTreeMap<String, Vec<u8>>> {
    let eocd = find_eocd(bytes).ok_or_else(|| {
        Error::Document(
            "3MF: not a ZIP package (hint: a 3MF file is an OPC/ZIP archive; no end-of-central-\
             directory record found)"
                .into(),
        )
    })?;
    let count = read_u16(bytes, eocd + 10)? as usize;
    let cd_offset = read_u32(bytes, eocd + 16)? as usize;
    if count == 0xffff || cd_offset == 0xffff_ffff {
        return Err(Error::Document("3MF: ZIP64 packages are not supported".into()));
    }

    let mut out = BTreeMap::new();
    let mut total = 0usize;
    let mut p = cd_offset;
    for _ in 0..count {
        if read_u32(bytes, p)? != 0x0201_4b50 {
            return Err(Error::Document(
                "3MF: corrupt ZIP central directory (hint: is this a valid 3MF package?)".into(),
            ));
        }
        let method = read_u16(bytes, p + 10)?;
        let compressed = read_u32(bytes, p + 20)? as usize;
        let uncompressed = read_u32(bytes, p + 24)? as usize;
        let name_len = read_u16(bytes, p + 28)? as usize;
        let extra_len = read_u16(bytes, p + 30)? as usize;
        let comment_len = read_u16(bytes, p + 32)? as usize;
        let local = read_u32(bytes, p + 42)? as usize;
        let name = bytes
            .get(p + 46..p + 46 + name_len)
            .map(|b| String::from_utf8_lossy(b).into_owned())
            .ok_or_else(|| Error::Document("3MF: truncated ZIP entry name".into()))?;
        p += 46 + name_len + extra_len + comment_len;
        if name.ends_with('/') {
            continue;
        }
        if uncompressed > MAX_3MF_ENTRY_BYTES {
            return Err(Error::Document(format!(
                "3MF: ZIP entry `{name}` declares {uncompressed} uncompressed bytes, exceeding \
                 the limit of {MAX_3MF_ENTRY_BYTES}"
            )));
        }
        if compressed > MAX_3MF_ENTRY_BYTES {
            return Err(Error::Document(format!(
                "3MF: ZIP entry `{name}` is too large ({compressed} bytes, limit \
                 {MAX_3MF_ENTRY_BYTES})"
            )));
        }

        if read_u32(bytes, local)? != 0x0403_4b50 {
            return Err(Error::Document("3MF: corrupt ZIP local header".into()));
        }
        let local_name = read_u16(bytes, local + 26)? as usize;
        let local_extra = read_u16(bytes, local + 28)? as usize;
        let data_start = local
            .checked_add(30)
            .and_then(|v| v.checked_add(local_name))
            .and_then(|v| v.checked_add(local_extra))
            .ok_or_else(|| Error::Document("3MF: corrupt ZIP local header".into()))?;
        let data_end = data_start
            .checked_add(compressed)
            .ok_or_else(|| Error::Document("3MF: corrupt ZIP entry size".into()))?;
        let data = bytes
            .get(data_start..data_end)
            .ok_or_else(|| Error::Document("3MF: truncated ZIP entry data".into()))?;
        let remaining = MAX_3MF_TOTAL_BYTES.saturating_sub(total);
        let entry_limit = MAX_3MF_ENTRY_BYTES.min(remaining);
        let data = match method {
            0 => {
                if data.len() > entry_limit {
                    return Err(Error::Document(format!(
                        "3MF: ZIP entry `{name}` exceeds the decompressed package limit of \
                         {MAX_3MF_TOTAL_BYTES} bytes"
                    )));
                }
                data.to_vec()
            },
            8 => inflate(data, uncompressed, entry_limit)?,
            other => {
                return Err(Error::Document(format!(
                    "3MF: unsupported ZIP compression method {other} (hint: only store and \
                     deflate are supported)"
                )));
            },
        };
        if uncompressed != 0 && data.len() != uncompressed {
            return Err(Error::Document(
                "3MF: ZIP entry size does not match its central-directory record".into(),
            ));
        }
        total = total.checked_add(data.len()).ok_or_else(|| {
            Error::Document("3MF: decompressed package size overflowed".into())
        })?;
        if total > MAX_3MF_TOTAL_BYTES {
            return Err(Error::Document(format!(
                "3MF: decompressed package exceeds the limit of {MAX_3MF_TOTAL_BYTES} bytes"
            )));
        }
        out.insert(name, data);
    }
    Ok(out)
}

fn find_eocd(bytes: &[u8]) -> Option<usize> {
    if bytes.len() < 22 {
        return None;
    }
    let start = bytes.len().saturating_sub(22 + 65_535);
    (start..=bytes.len() - 22)
        .rev()
        .find(|&pos| bytes[pos..].starts_with(b"PK\x05\x06"))
}

fn inflate(data: &[u8], hint: usize, limit: usize) -> Result<Vec<u8>> {
    // The hint comes from the archive, so keep the upfront reservation small.
    let mut out = Vec::with_capacity(hint.min(limit).min(64 * 1024));
    let mut decoder = flate2::read::DeflateDecoder::new(data);
    let mut buf = [0u8; 32 * 1024];
    loop {
        let n = decoder
            .read(&mut buf)
            .map_err(|e| Error::Document(format!("3MF: cannot inflate ZIP entry: {e}")))?;
        if n == 0 {
            break;
        }
        let new_len = out
            .len()
            .checked_add(n)
            .ok_or_else(|| Error::Document("3MF: inflated ZIP entry size overflowed".into()))?;
        if new_len > limit {
            return Err(Error::Document(format!(
                "3MF: ZIP entry expands beyond the decompressed size limit ({limit} bytes)"
            )));
        }
        out.extend_from_slice(&buf[..n]);
    }
    Ok(out)
}

fn read_u16(bytes: &[u8], at: usize) -> Result<u16> {
    let b = bytes
        .get(at..at + 2)
        .ok_or_else(|| Error::Document("3MF: truncated ZIP data".into()))?;
    Ok(u16::from_le_bytes([b[0], b[1]]))
}

fn read_u32(bytes: &[u8], at: usize) -> Result<u32> {
    let b = bytes
        .get(at..at + 4)
        .ok_or_else(|| Error::Document("3MF: truncated ZIP data".into()))?;
    Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

fn model_part(entries: &BTreeMap<String, Vec<u8>>) -> Result<String> {
    if let Some(text) = entries
        .get("_rels/.rels")
        .and_then(|b| std::str::from_utf8(b).ok())
    {
        let mut target = None;
        if for_each_tag(text, |tag, closing, _self_closing, attrs| {
            if !closing && local_name(tag) == "Relationship" {
                if let (Some(kind), Some(path)) = (attr(attrs, "Type"), attr(attrs, "Target")) {
                    if kind.ends_with("/3dmodel") {
                        target = Some(path.trim_start_matches('/').replace('\\', "/"));
                    }
                }
            }
            Ok(())
        })
        .is_ok()
        {
            if let Some(t) = target.filter(|t| entries.contains_key(t)) {
                return Ok(t);
            }
        }
    }
    if entries.contains_key("3D/3dmodel.model") {
        return Ok("3D/3dmodel.model".into());
    }
    if let Some(key) = entries.keys().find(|k| k.ends_with(".model")) {
        return Ok(key.clone());
    }
    Err(Error::Document(
        "3MF: package has no model part (hint: expected 3D/3dmodel.model)".into(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    use std::io::Write;

    use crate::{geo, mat4, stl, threemf};

    fn temp(name: &str, ext: &str) -> std::path::PathBuf {
        std::env::temp_dir().join(format!(
            "wright_import_{}_{}.{}",
            std::process::id(),
            name,
            ext
        ))
    }

    fn box_stl() -> Vec<u8> {
        let mesh = geo::box_mesh([10.0, 20.0, 30.0]);
        stl::stl_bytes(&[(mesh, mat4::identity())]).0
    }

    fn triangles(mesh: &Mesh) -> Vec<[u32; 3]> {
        mesh.indices
            .chunks_exact(3)
            .map(|c| [c[0], c[1], c[2]])
            .collect()
    }

    fn mesh_volume(mesh: &Mesh) -> f64 {
        signed_volume(&mesh.positions, &triangles(mesh))
    }

    fn bounds(positions: &[[f32; 3]]) -> ([f32; 3], [f32; 3]) {
        let mut lo = [f32::MAX; 3];
        let mut hi = [f32::MIN; 3];
        for p in positions {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
        (lo, hi)
    }

    #[test]
    fn binary_stl_round_trips_through_export() {
        let path = temp("binary_box", "stl");
        std::fs::write(&path, box_stl()).unwrap();
        let imported = import_file(path.to_str().unwrap(), None, 1.0).unwrap();
        assert_eq!(imported.format, MeshFormat::Stl);
        assert_eq!(imported.triangles, 12);
        assert_eq!(imported.vertices, 8, "welding collapses the shared box corners");
        let (lo, hi) = bounds(&imported.positions);
        assert_eq!(lo, [-5.0, -10.0, -15.0]);
        assert_eq!(hi, [5.0, 10.0, 15.0]);

        let (mesh, _) = build(&imported.positions, &imported.indices, DEFAULT_SMOOTH_ANGLE_DEG).unwrap();
        assert!((mesh_volume(&mesh).abs() - 6000.0).abs() < 1e-3);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn binary_stl_with_a_solid_header_is_parsed_as_binary() {
        let mut bytes = box_stl();
        bytes[..5].copy_from_slice(b"solid");
        let path = temp("binary_solid_header", "stl");
        std::fs::write(&path, &bytes).unwrap();
        let imported = import_file(path.to_str().unwrap(), Some(MeshFormat::Stl), 1.0).unwrap();
        assert_eq!(imported.triangles, 12);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn ascii_stl_parses_and_names_the_solid() {
        let text = "solid tetra\n\
            facet normal 0 0 -1\n outer loop\n  vertex 0 0 0\n  vertex 0 1 0\n  vertex 1 0 0\n endloop\nendfacet\n\
            facet normal -1 0 0\n outer loop\n  vertex 0 0 0\n  vertex 0 0 1\n  vertex 0 1 0\n endloop\nendfacet\n\
            facet normal 0 -1 0\n outer loop\n  vertex 0 0 0\n  vertex 1 0 0\n  vertex 0 0 1\n endloop\nendfacet\n\
            facet normal 1 1 1\n outer loop\n  vertex 1 0 0\n  vertex 0 1 0\n  vertex 0 0 1\n endloop\nendfacet\n\
            endsolid tetra\n";
        let path = temp("ascii_tetra", "stl");
        std::fs::write(&path, text).unwrap();
        let imported = import_file(path.to_str().unwrap(), Some(MeshFormat::Stl), 1.0).unwrap();
        assert_eq!(imported.name, "tetra");
        assert_eq!(imported.triangles, 4);
        let (mesh, _) = build(&imported.positions, &imported.indices, DEFAULT_SMOOTH_ANGLE_DEG).unwrap();
        assert!((mesh_volume(&mesh) - 1.0 / 6.0).abs() < 1e-6);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn obj_polygons_and_negative_indices() {
        let text = "o plate\n\
            v 0 0 0\nv 10 0 0\nv 10 10 0\nv 0 10 0\n\
            f 1 2 3 4\n\
            v 0 0 5\nv 10 0 5\nv 10 10 5\nv 0 10 5\n\
            f -4 -3 -2 -1\n";
        let path = temp("obj_plate", "obj");
        std::fs::write(&path, text).unwrap();
        let imported = import_file(path.to_str().unwrap(), None, 1.0).unwrap();
        assert_eq!(imported.name, "plate");
        assert_eq!(imported.triangles, 4, "two quads fan to two triangles each");
        assert_eq!(imported.vertices, 8);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn obj_concave_polygon_triangulates_without_covering_the_void() {
        let poly = [
            (0.0, 0.0),
            (3.0, 0.0),
            (3.0, 3.0),
            (2.0, 3.0),
            (2.0, 1.0),
            (1.0, 1.0),
            (1.0, 3.0),
            (0.0, 3.0),
        ];
        let mut text = String::new();
        for (x, y) in poly {
            text.push_str(&format!("v {x} {y} 0\n"));
        }
        text.push_str("f 1 2 3 4 5 6 7 8\n");
        let parsed = parse_obj(text.as_bytes()).unwrap();
        assert_eq!(parsed.triangles.len(), 6);

        let mut area = 0.0;
        for t in &parsed.triangles {
            let a = parsed.positions[t[0] as usize];
            let b = parsed.positions[t[1] as usize];
            let c = parsed.positions[t[2] as usize];
            let ab = [b[0] - a[0], b[1] - a[1]];
            let ac = [c[0] - a[0], c[1] - a[1]];
            let signed = 0.5 * (ab[0] * ac[1] - ab[1] * ac[0]);
            assert!(signed >= 0.0, "winding must follow the source face");
            area += signed;
            // The missing notch is x in (1, 2), y in (1, 3): the point
            // (1.5, 2) must not be covered by any triangle.
            let p = [1.5, 2.0];
            let inside = [
                (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]),
                (c[0] - b[0]) * (p[1] - b[1]) - (c[1] - b[1]) * (p[0] - b[0]),
                (a[0] - c[0]) * (p[1] - c[1]) - (a[1] - c[1]) * (p[0] - c[0]),
            ];
            assert!(
                !inside.iter().all(|&v| v >= 0.0),
                "triangle {t:?} covers the U-shaped void"
            );
        }
        assert!((area - 7.0).abs() < 1e-9, "expected area 7, got {area}");
    }

    #[test]
    fn obj_rejects_faces_it_cannot_triangulate_safely() {
        // Bow-tie (self-intersecting) quad with a non-zero signed area.
        let bowtie = "v 0 0 0\nv 2 2 0\nv 2 0 0\nv 0 1 0\nf 1 2 3 4\n";
        let Err(err) = parse_obj(bowtie.as_bytes()) else {
            panic!("self-intersecting face must be rejected");
        };
        let err = err.to_string();
        assert!(err.contains("self-intersecting"), "{err}");

        // Non-planar quad.
        let nonplanar = "v 0 0 0\nv 2 0 0\nv 2 2 1\nv 0 2 0\nf 1 2 3 4\n";
        let Err(err) = parse_obj(nonplanar.as_bytes()) else {
            panic!("non-planar face must be rejected");
        };
        let err = err.to_string();
        assert!(err.contains("not planar"), "{err}");
    }

    #[test]
    fn three_mf_export_round_trips() {
        let mesh = geo::box_mesh([10.0, 20.0, 30.0]);
        let (bytes, tris) = threemf::threemf_bytes(
            &[threemf::Part {
                name: "box",
                mesh: &mesh,
                transform: mat4::identity(),
                color: [0.2, 0.4, 0.6, 1.0],
            }],
            "round trip",
        );
        assert_eq!(tris, 12);
        let path = temp("threemf_box", "3mf");
        std::fs::write(&path, &bytes).unwrap();
        let imported = import_file(path.to_str().unwrap(), None, 1.0).unwrap();
        assert_eq!(imported.format, MeshFormat::ThreeMf);
        assert_eq!(imported.triangles, 12);
        assert_eq!(imported.vertices, 8);
        let (lo, hi) = bounds(&imported.positions);
        assert_eq!(lo, [-5.0, -10.0, -15.0]);
        assert_eq!(hi, [5.0, 10.0, 15.0]);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn three_mf_applies_build_transform_and_units() {
        let xml = concat!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n",
            "<model unit=\"inch\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n",
            "  <resources>\n",
            "    <object id=\"1\" name=\"tri\"><mesh><vertices>\n",
            "      <vertex x=\"0\" y=\"0\" z=\"0\"/>\n",
            "      <vertex x=\"1\" y=\"0\" z=\"0\"/>\n",
            "      <vertex x=\"0\" y=\"1\" z=\"0\"/>\n",
            "    </vertices><triangles>\n",
            "      <triangle v1=\"0\" v2=\"1\" v3=\"2\"/>\n",
            "    </triangles></mesh></object>\n",
            "  </resources>\n",
            "  <build><item objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 1 10 20 30\"/></build>\n",
            "</model>\n"
        );
        let path = temp("threemf_transform", "3mf");
        std::fs::write(&path, zip_package(&[("3D/3dmodel.model", xml.as_bytes())], false)).unwrap();
        let imported = import_file(path.to_str().unwrap(), Some(MeshFormat::ThreeMf), 1.0).unwrap();
        assert_eq!(imported.name, "tri");
        let (lo, hi) = bounds(&imported.positions);
        // One inch = 25.4 mm; the item translates by (10,20,30) inches too.
        assert!((lo[0] - 254.0).abs() < 1e-3, "lo={lo:?}");
        assert!((lo[1] - 508.0).abs() < 1e-3, "lo={lo:?}");
        assert!((lo[2] - 762.0).abs() < 1e-3, "lo={lo:?}");
        assert!((hi[0] - 279.4).abs() < 1e-3, "hi={hi:?}");
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn three_mf_composes_component_and_build_transforms() {
        let xml = concat!(
            "<model unit=\"millimeter\"><resources>\n",
            "<object id=\"1\"><mesh><vertices>\n",
            "<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/>\n",
            "</vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object>\n",
            "<object id=\"2\"><components>\n",
            "<component objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 1 0 0 10\"/>\n",
            "</components></object>\n",
            "</resources><build><item objectid=\"2\" transform=\"1 0 0 0 1 0 0 0 1 100 0 0\"/></build>\n</model>\n"
        );
        let path = temp("threemf_component", "3mf");
        std::fs::write(&path, zip_package(&[("3D/3dmodel.model", xml.as_bytes())], false)).unwrap();
        let imported = import_file(path.to_str().unwrap(), Some(MeshFormat::ThreeMf), 1.0).unwrap();
        assert_eq!(imported.triangles, 1);
        let (lo, hi) = bounds(&imported.positions);
        assert!((lo[0] - 100.0).abs() < 1e-6, "lo={lo:?}");
        assert!((lo[1] - 0.0).abs() < 1e-6, "lo={lo:?}");
        assert!((lo[2] - 10.0).abs() < 1e-6, "lo={lo:?}");
        assert!((hi[0] - 101.0).abs() < 1e-6, "hi={hi:?}");
        assert!((hi[1] - 1.0).abs() < 1e-6, "hi={hi:?}");
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn three_mf_reads_deflated_zip_entries() {
        let xml = concat!(
            "<model unit=\"millimeter\">\n<resources>\n",
            "<object id=\"1\"><mesh><vertices>\n",
            "<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/>\n",
            "</vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object>\n",
            "</resources><build><item objectid=\"1\"/></build>\n</model>\n"
        );
        let path = temp("threemf_deflate", "3mf");
        std::fs::write(&path, zip_package(&[("3D/3dmodel.model", xml.as_bytes())], true)).unwrap();
        let imported = import_file(path.to_str().unwrap(), Some(MeshFormat::ThreeMf), 1.0).unwrap();
        assert_eq!(imported.triangles, 1);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn three_mf_rejects_untrusted_zip_size_metadata_and_inflation_bombs() {
        let xml = b"<model unit=\"millimeter\"><resources></resources></model>";
        let mut bytes = zip_package(&[("3D/3dmodel.model", xml)], false);
        let central = bytes
            .windows(4)
            .rposition(|w| w == [0x50, 0x4b, 0x01, 0x02])
            .expect("central directory header");
        bytes[central + 24..central + 28].copy_from_slice(&0x4000_0000u32.to_le_bytes());
        let err = parse_3mf(&bytes).unwrap_err().to_string();
        assert!(err.contains("limit") && err.contains("uncompressed"), "{err}");

        let mut enc = flate2::write::DeflateEncoder::new(Vec::new(), flate2::Compression::default());
        let payload = vec![b'A'; 4096];
        enc.write_all(&payload).unwrap();
        let compressed = enc.finish().unwrap();
        let err = inflate(&compressed, 0x4000_0000, 1024).unwrap_err().to_string();
        assert!(err.contains("limit"), "{err}");
        assert_eq!(inflate(&compressed, 64, 4096).unwrap(), payload);
    }

    #[test]
    fn three_mf_rejects_exponential_component_dags() {
        let mut xml = String::from("<model unit=\"millimeter\"><resources>");
        xml.push_str(
            "<object id=\"1\"><mesh><vertices>\
             <vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/>\
             <vertex x=\"0\" y=\"1\" z=\"0\"/></vertices><triangles>\
             <triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object>",
        );
        for id in 2..=21 {
            xml.push_str(&format!(
                "<object id=\"{id}\"><components>\
                 <component objectid=\"{prev}\"/><component objectid=\"{prev}\"/>\
                 </components></object>",
                prev = id - 1
            ));
        }
        xml.push_str("</resources><build><item objectid=\"21\"/></build></model>");
        let bytes = zip_package(&[("3D/3dmodel.model", xml.as_bytes())], false);
        let err = parse_3mf(&bytes).unwrap_err().to_string();
        assert!(
            err.contains("limit") || err.contains("exceeds"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn inward_winding_is_flipped_outward() {
        let mesh = geo::box_mesh([10.0, 10.0, 10.0]);
        let flipped = triangles(&mesh)
            .into_iter()
            .map(|t| [t[0], t[2], t[1]])
            .collect::<Vec<_>>();
        let cleaned = clean(&mesh.positions, &flipped).unwrap();
        assert!(signed_volume(&cleaned.positions, &cleaned.triangles) > 0.0);
    }

    #[test]
    fn degenerate_and_duplicate_triangles_are_dropped() {
        let positions = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [2.0, 0.0, 0.0],
        ];
        let triangles = [
            [0, 1, 2],
            [0, 0, 1],       // repeated corner
            [0, 1, 2],       // duplicate
            [1, 2, 3],
            [0, 1, 4],       // collinear but distinct: a seam triangle
        ];
        let cleaned = clean(&positions, &triangles).unwrap();
        assert_eq!(cleaned.triangles.len(), 3, "zero-area seam triangles survive");
        assert_eq!(cleaned.dropped, 2, "repeated-corner and duplicate triangles go");
    }

    #[test]
    fn crease_angle_splits_or_smooths_box_normals() {
        let mesh = geo::box_mesh([10.0, 10.0, 10.0]);
        let (hard, _) = build(&mesh.positions, &mesh.indices, 30.0).unwrap();
        assert_eq!(hard.positions.len(), 24, "six flat faces keep hard edges");
        for n in &hard.normals {
            let axis = n.iter().filter(|v| v.abs() > 0.99).count();
            assert_eq!(axis, 1, "a box face normal is an axis: {n:?}");
        }
        let (soft, _) = build(&mesh.positions, &mesh.indices, 179.0).unwrap();
        assert_eq!(soft.positions.len(), 8, "smoothing shares one normal per corner");
    }

    #[test]
    fn malformed_inputs_have_actionable_errors() {
        let path = temp("bad_obj", "obj");
        std::fs::write(&path, "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 9\n").unwrap();
        let err = import_file(path.to_str().unwrap(), None, 1.0).unwrap_err().to_string();
        assert!(err.contains("out of range"), "{err}");
        let _ = std::fs::remove_file(path);

        let err = build(&[[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], &[0, 1], 30.0)
            .unwrap_err()
            .to_string();
        assert!(err.contains("multiple of 3"), "{err}");
    }

    /// Minimal store-or-deflate ZIP writer for the tests. The reader ignores
    /// CRC, so a zero CRC keeps the helper small.
    fn zip_package(entries: &[(&str, &[u8])], deflate: bool) -> Vec<u8> {
        fn u16v(out: &mut Vec<u8>, v: u16) {
            out.extend_from_slice(&v.to_le_bytes());
        }
        fn u32v(out: &mut Vec<u8>, v: u32) {
            out.extend_from_slice(&v.to_le_bytes());
        }
        let mut out = Vec::new();
        let mut central = Vec::new();
        for (name, data) in entries {
            let (method, payload) = if deflate {
                let mut enc = flate2::write::DeflateEncoder::new(
                    Vec::new(),
                    flate2::Compression::default(),
                );
                enc.write_all(data).unwrap();
                (8u16, enc.finish().unwrap())
            } else {
                (0u16, data.to_vec())
            };
            let offset = out.len() as u32;
            u32v(&mut out, 0x0403_4b50);
            u16v(&mut out, 20);
            u16v(&mut out, 0x0800);
            u16v(&mut out, method);
            u16v(&mut out, 0);
            u16v(&mut out, 0x0021);
            u32v(&mut out, 0); // crc (not checked by our reader)
            u32v(&mut out, payload.len() as u32);
            u32v(&mut out, data.len() as u32);
            u16v(&mut out, name.len() as u16);
            u16v(&mut out, 0);
            out.extend_from_slice(name.as_bytes());
            out.extend_from_slice(&payload);

            u32v(&mut central, 0x0201_4b50);
            u16v(&mut central, 20);
            u16v(&mut central, 20);
            u16v(&mut central, 0x0800);
            u16v(&mut central, method);
            u16v(&mut central, 0);
            u16v(&mut central, 0x0021);
            u32v(&mut central, 0);
            u32v(&mut central, payload.len() as u32);
            u32v(&mut central, data.len() as u32);
            u16v(&mut central, name.len() as u16);
            u16v(&mut central, 0);
            u16v(&mut central, 0);
            u16v(&mut central, 0);
            u16v(&mut central, 0);
            u32v(&mut central, 0);
            u32v(&mut central, offset);
            central.extend_from_slice(name.as_bytes());
        }
        let offset = out.len() as u32;
        let size = central.len() as u32;
        out.extend_from_slice(&central);
        u32v(&mut out, 0x0605_4b50);
        u16v(&mut out, 0);
        u16v(&mut out, 0);
        u16v(&mut out, entries.len() as u16);
        u16v(&mut out, entries.len() as u16);
        u32v(&mut out, size);
        u32v(&mut out, offset);
        u16v(&mut out, 0);
        out
    }
}
