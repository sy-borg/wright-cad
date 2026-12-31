//! Sweeps: a closed sketch profile carried along a 3D path.
//!
//! The solid is a skin: one copy of the normalized profile at every path
//! station, joined by quad strips and capped at the open ends. Each station
//! frame is carried along the path by parallel transport (the shortest
//! rotation between consecutive tangents), so a twisting 3D polyline or helix
//! keeps a coherent profile instead of flipping over. A closed path joins
//! back to the first station; the residual parallel-transport holonomy is
//! spread evenly around the loop so the seam stays untwisted.
//!
//! This is deliberately the same machinery for a polyline and a helix, which
//! is what makes a spring, a worm and the ridge of a screw thread one shape.
//! The `thread` feature goes further and sweeps a V-profile with a pitch
//! advance around the axis directly; a generic sweep is the flexible tool.

use wright_protocol::{Hand, Mesh, Scalar, SweepPath, Vec3};

use crate::vecmath::{add, cross, dot, mul, normalize, sub};
use crate::{boolean, solid, Error};

/// Re-exported from [`crate::plane::in_plane_x`] for callers that only need
/// the sweep path helpers.
pub use crate::plane::in_plane_x;

/// Resolve a sweep path into world-space stations.
///
/// `resolve` turns a `Scalar` into a number (the document supplies it).
pub fn path_points(
    path: &SweepPath,
    segments: Option<u32>,
    resolve: impl Fn(&Scalar) -> Result<f64, Error>,
) -> Result<Vec<Vec3>, Error> {
    match path {
        SweepPath::Polyline { points, closed } => {
            if points.len() < 2 {
                return Err(Error::Invalid(
                    "sweep polyline needs at least 2 points (hint: the profile is placed at each \
                     station, perpendicular to the path)"
                        .into(),
                ));
            }
            let mut out = Vec::with_capacity(points.len() + usize::from(*closed));
            for p in points {
                out.push([resolve(&p[0])?, resolve(&p[1])?, resolve(&p[2])?]);
            }
            if *closed {
                out.push(out[0]);
            }
            Ok(out)
        },
        SweepPath::Helix {
            origin,
            axis,
            radius,
            pitch,
            turns,
            hand,
            phase_deg,
            segments_per_turn,
        } => {
            let origin = match origin {
                Some(o) => [resolve(&o[0])?, resolve(&o[1])?, resolve(&o[2])?],
                None => [0.0; 3],
            };
            let axis = axis.map(|a| normalize(a)).unwrap_or([0.0, 0.0, 1.0]);
            if dot(axis, axis) < 0.5 {
                return Err(Error::Invalid(
                    "helix axis must be a non-zero vector (e.g. [0,0,1])".into(),
                ));
            }
            let radius = resolve(radius)?;
            let pitch = resolve(pitch)?;
            let turns = resolve(turns)?;
            let phase_deg = match phase_deg {
                Some(v) => resolve(v)?,
                None => 0.0,
            };
            if !phase_deg.is_finite() {
                return Err(Error::Invalid("helix phase_deg must be finite".into()));
            }
            if !(radius.is_finite() && radius > 0.0) {
                return Err(Error::Invalid(format!("helix radius must be > 0 (got {radius})")));
            }
            if !(pitch.is_finite() && pitch > 0.0) {
                return Err(Error::Invalid(format!("helix pitch must be > 0 (got {pitch})")));
            }
            if !(turns.is_finite() && turns > 0.0 && turns <= 1000.0) {
                return Err(Error::Invalid(format!(
                    "helix turns must be in (0, 1000] (got {turns})"
                )));
            }
            let per_turn = segments
                .or(*segments_per_turn)
                .map(|n| n.clamp(6, 360))
                .unwrap_or(32);
            let total = (turns * per_turn as f64).round().max(2.0) as u32;
            if total > 2048 {
                return Err(Error::Invalid(format!(
                    "helix sweep would use {total} stations (limit 2048; hint: reduce turns or \
                     segments_per_turn)"
                )));
            }
            let x = in_plane_x(axis);
            let y = cross(axis, x);
            let sign = hand.sign();
            let mut out = Vec::with_capacity(total as usize + 1);
            let phase = phase_deg.to_radians();
            for i in 0..=total {
                let frac = i as f64 / per_turn as f64; // turns completed
                let theta = sign * (phase + frac * std::f64::consts::TAU);
                let (s, c) = theta.sin_cos();
                let radial = add(mul(x, c * radius), mul(y, s * radius));
                out.push(add(add(origin, radial), mul(axis, pitch * frac)));
            }
            Ok(out)
        },
    }
}

/// Sweep `loops` (2D, sketch-local) along `path` (world), orienting the
/// profile's local X by `x_ref` (a world direction from the sketch).
pub fn sweep(
    loops: &[Vec<[f64; 2]>],
    x_ref: Vec3,
    path: &[Vec3],
) -> Result<Mesh, Error> {
    sweep_tapered(loops, x_ref, path, 0.0, 1.0)
}

/// Rotate `v` about the unit `axis` by `angle` radians (Rodrigues).
fn rotate_about(v: Vec3, axis: Vec3, angle: f64) -> Vec3 {
    let (s, c) = angle.sin_cos();
    add(
        add(mul(v, c), mul(cross(axis, v), s)),
        mul(axis, dot(axis, v) * (1.0 - c)),
    )
}

/// Carry a unit in-plane X from one tangent to the next by the shortest
/// rotation that maps `prev_dir` onto `dir` (parallel transport). `prev_x` is
/// assumed perpendicular to `prev_dir`; the result is perpendicular to `dir`
/// up to normalisation.
fn transport_x(prev_dir: Vec3, prev_x: Vec3, dir: Vec3) -> Vec3 {
    let cos = dot(prev_dir, dir).clamp(-1.0, 1.0);
    if cos > 1.0 - 1e-12 {
        return prev_x;
    }
    if cos < -1.0 + 1e-12 {
        // A 180 degree reversal about prev_x keeps X fixed and flips Y/dir.
        return prev_x;
    }
    let axis = normalize(cross(prev_dir, dir));
    rotate_about(prev_x, axis, cos.acos())
}

fn orthogonal_x(candidate: Vec3, tangent: Vec3) -> Vec3 {
    let mut x = sub(candidate, mul(tangent, dot(candidate, tangent)));
    if dot(x, x).sqrt() < 1e-9 {
        x = in_plane_x(tangent);
    }
    normalize(x)
}

fn signed_angle_about(from: Vec3, to: Vec3, axis: Vec3) -> f64 {
    let s = dot(cross(from, to), axis);
    let c = dot(from, to).clamp(-1.0, 1.0);
    s.atan2(c)
}

/// Sweep with an optional twist (total degrees) and end scale. The profile is
/// rotated and scaled at each station, so a sweep can become a twisted or
/// tapered blade.
pub fn sweep_tapered(
    loops: &[Vec<[f64; 2]>],
    x_ref: Vec3,
    path: &[Vec3],
    twist_deg: f64,
    scale_end: f64,
) -> Result<Mesh, Error> {
    if path.len() < 2 {
        return Err(Error::Invalid("sweep path needs at least 2 points".into()));
    }
    if !scale_end.is_finite() || scale_end <= 0.0 {
        return Err(Error::Invalid(format!(
            "sweep scale_end must be positive (got {scale_end})"
        )));
    }
    if !twist_deg.is_finite() {
        return Err(Error::Invalid("sweep twist_deg must be finite".into()));
    }
    let polys = solid::normalize(loops)?;
    let x_ref = normalize(x_ref);
    if dot(x_ref, x_ref) < 0.5 {
        return Err(Error::Invalid(
            "sweep profile has no usable in-plane X direction".into(),
        ));
    }

    // Drop repeated consecutive points, then detect a closed loop by the
    // duplicated endpoint that `path_points` appends (or that the caller
    // supplied directly).
    let mut pts: Vec<Vec3> = Vec::with_capacity(path.len());
    for &p in path {
        if pts.last().is_some_and(|q| dot(sub(*q, p), sub(*q, p)).sqrt() < 1e-9) {
            continue;
        }
        pts.push(p);
    }
    if pts.len() < 2 {
        return Err(Error::Invalid(
            "sweep path needs at least 2 distinct points".into(),
        ));
    }
    let closed = dot(sub(pts[0], *pts.last().unwrap()), sub(pts[0], *pts.last().unwrap())).sqrt()
        < 1e-9;
    if closed {
        pts.pop();
        if pts.len() < 3 {
            return Err(Error::Invalid(
                "closed sweep path needs at least 3 distinct points".into(),
            ));
        }
    }
    let n = pts.len();
    let segment_count = if closed { n } else { n - 1 };
    let mut dirs: Vec<Vec3> = Vec::with_capacity(segment_count);
    let mut lens: Vec<f64> = Vec::with_capacity(segment_count);
    for i in 0..segment_count {
        let d = sub(pts[(i + 1) % n], pts[i]);
        let len = dot(d, d).sqrt();
        if len < 1e-12 {
            return Err(Error::Invalid("sweep path has a zero-length segment".into()));
        }
        dirs.push(normalize(d));
        lens.push(len);
    }
    let total: f64 = lens.iter().sum();

    // Tangent at each station: the segment direction at the open ends, and the
    // normalized average at interior vertices / the closed-loop seam.
    let tangents: Vec<Vec3> = (0..n)
        .map(|i| {
            let candidate = if closed {
                let prev = dirs[(i + n - 1) % n];
                let next = dirs[i];
                let sum = add(prev, next);
                if dot(sum, sum) < 1e-12 { next } else { normalize(sum) }
            } else if i == 0 {
                dirs[0]
            } else if i == n - 1 {
                dirs[segment_count - 1]
            } else {
                let sum = add(dirs[i - 1], dirs[i]);
                if dot(sum, sum) < 1e-12 { dirs[i] } else { normalize(sum) }
            };
            normalize(candidate)
        })
        .collect();

    // Rotation-minimising frame: start with the sketch X projected onto the
    // first station plane, then carry X by parallel transport. Projecting the
    // fixed sketch X at every station (the old behaviour) twists the profile
    // whenever the path turns toward it, folding helix and polyline sweeps.
    let mut xs: Vec<Vec3> = Vec::with_capacity(n);
    xs.push(orthogonal_x(x_ref, tangents[0]));
    for i in 1..n {
        let carried = transport_x(tangents[i - 1], xs[i - 1], tangents[i]);
        xs.push(orthogonal_x(carried, tangents[i]));
    }
    if closed {
        // Parallel transport around a 3D loop can return rotated by a
        // holonomy angle. Spread that error evenly so station 0 still meets
        // station n-1 without a twisted seam.
        let carried = transport_x(tangents[n - 1], xs[n - 1], tangents[0]);
        let carried = orthogonal_x(carried, tangents[0]);
        let delta = signed_angle_about(carried, xs[0], tangents[0]);
        if delta.abs() > 1e-12 {
            for i in 1..n {
                let angle = delta * (i as f64 / n as f64);
                xs[i] = orthogonal_x(rotate_about(xs[i], tangents[i], angle), tangents[i]);
            }
        }
    }

    // Cumulative arc length per station drives twist and taper.
    let mut along = vec![0.0; n];
    for i in 1..n {
        along[i] = along[i - 1] + lens[i - 1];
    }
    let frac_at = |i: usize| if total > 1e-12 { along[i] / total } else { 0.0 };

    let cap_tris = manifold_rust::polygon::triangulate(&polys, -1.0, true);
    let contours: Vec<(usize, usize)> = {
        let mut out = Vec::with_capacity(polys.len());
        let mut offset = 0usize;
        for poly in &polys {
            if poly.len() < 3 {
                return Err(Error::Invalid(
                    "sweep profile contour needs at least 3 points".into(),
                ));
            }
            out.push((offset, poly.len()));
            offset += poly.len();
        }
        out
    };
    let n_cross: usize = contours.iter().map(|(_, len)| *len).sum();

    let mut mesh = Mesh::default();
    mesh.positions.reserve(n * n_cross);
    mesh.normals.reserve(n * n_cross);
    for (i, station) in pts.iter().enumerate() {
        let tangent = tangents[i];
        let x = xs[i];
        let y = normalize(cross(tangent, x));
        let frac = frac_at(i);
        let scale = 1.0 + (scale_end - 1.0) * frac;
        let (sin_t, cos_t) = (twist_deg * frac).to_radians().sin_cos();
        for poly in &polys {
            for p in poly {
                let u = (p.x * cos_t - p.y * sin_t) * scale;
                let v = (p.x * sin_t + p.y * cos_t) * scale;
                let pos = add(add(*station, mul(x, u)), mul(y, v));
                mesh.positions.push([pos[0] as f32, pos[1] as f32, pos[2] as f32]);
                mesh.normals.push([0.0; 3]);
            }
        }
    }

    let index = |station: usize, contour_offset: usize, point: usize| -> u32 {
        (station * n_cross + contour_offset + point) as u32
    };
    let side_pairs = if closed { n } else { n - 1 };
    for k in 0..side_pairs {
        let k2 = (k + 1) % n;
        for &(offset, len) in &contours {
            for j in 0..len {
                let jp = (j + len - 1) % len;
                let this = index(k2, offset, j);
                let last = index(k2, offset, jp);
                let this_below = index(k, offset, j);
                let last_below = index(k, offset, jp);
                mesh.indices.extend_from_slice(&[
                    this,
                    last,
                    this_below,
                    last,
                    last_below,
                    this_below,
                ]);
            }
        }
    }
    if !closed {
        let base = ((n - 1) * n_cross) as u32;
        for tri in cap_tris {
            let (a, b, c) = (tri.x as u32, tri.y as u32, tri.z as u32);
            // Bottom faces -tangent, top faces +tangent.
            mesh.indices.extend_from_slice(&[a, c, b]);
            mesh.indices.extend_from_slice(&[base + a, base + b, base + c]);
        }
    }
    if mesh.indices.is_empty() {
        return Err(Error::Invalid("sweep produced no geometry".into()));
    }

    let mut mesh = boolean::validate_mesh(&mesh).map_err(|e| {
        Error::Invalid(format!(
            "sweep produced a non-manifold skin: {e} (hint: narrow the profile or smooth the path)"
        ))
    })?;
    let (mut intersections, mut points) = crate::validate::self_intersection_report(&mesh);
    if intersections > 0 {
        // A coarse helix can graze its neighbouring coil (for example when the
        // pitch equals the wire diameter). Rebuild the skin by winding number
        // to resolve the overlap; if crossings remain, reject with a hint.
        if let Ok(rebuilt) = boolean::fuse(&[mesh.clone()]) {
            let (rebuilt_intersections, rebuilt_points) =
                crate::validate::self_intersection_report(&rebuilt);
            if rebuilt_intersections < intersections {
                intersections = rebuilt_intersections;
                points = rebuilt_points;
                mesh = rebuilt;
            }
        }
    }
    if intersections > 0 {
        let at = points
            .first()
            .map(|p| format!("near ({:.2}, {:.2}, {:.2})", p[0], p[1], p[2]))
            .unwrap_or_else(|| "unknown location".into());
        return Err(Error::Invalid(format!(
            "sweep self-intersects ({intersections} triangle pair(s) {at}); hint: the profile is \
             too large for the path curvature — narrow it or use more segments"
        )));
    }
    Ok(mesh)
}

/// A helix path used by the thread builder: stations along the helix with the
/// radius and axial advance. Kept here so the sweep and the thread agree on
/// the frame and hand.
pub fn helix_stations(
    origin: Vec3,
    axis: Vec3,
    radius: f64,
    pitch: f64,
    turns: f64,
    hand: Hand,
    per_turn: u32,
) -> Vec<Vec3> {
    let axis = normalize(axis);
    let x = in_plane_x(axis);
    let y = cross(axis, x);
    let sign = hand.sign();
    let total = (turns * per_turn as f64).round().max(2.0) as u32;
    (0..=total)
        .map(|i| {
            let frac = i as f64 / per_turn as f64;
            let theta = sign * frac * std::f64::consts::TAU;
            let (s, c) = theta.sin_cos();
            add(
                add(origin, add(mul(x, c * radius), mul(y, s * radius))),
                mul(axis, pitch * frac),
            )
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fillet::signed_volume;
    use crate::geo;

    fn square(half: f64) -> Vec<[f64; 2]> {
        vec![[-half, -half], [half, -half], [half, half], [-half, half]]
    }

    #[test]
    fn a_straight_sweep_is_an_extrusion() {
        let path = vec![[0.0, 0.0, 0.0], [0.0, 0.0, 20.0]];
        let m = sweep(&[square(5.0)], [1.0, 0.0, 0.0], &path).unwrap();
        let v = signed_volume(&m);
        assert!((v - 100.0 * 20.0).abs() / (100.0 * 20.0) < 1e-4, "volume {v}");
        let check = crate::validate::check_solid(&m);
        assert!(check.watertight && check.non_manifold_edges == 0, "{check:?}");
    }

    #[test]
    fn helix_phase_rotates_the_start_point() {
        let path = SweepPath::Helix {
            origin: None,
            axis: Some([0.0, 0.0, 1.0]),
            radius: Scalar::Number(10.0),
            pitch: Scalar::Number(5.0),
            turns: Scalar::Number(0.25),
            hand: Hand::Right,
            phase_deg: Some(Scalar::Number(90.0)),
            segments_per_turn: Some(16),
        };
        let pts = path_points(&path, None, |s| match s {
            Scalar::Number(v) => Ok(*v),
            Scalar::Expression(_) => Err(Error::Invalid("unexpected expression".into())),
        })
        .unwrap();
        let first = pts[0];
        let last = *pts.last().unwrap();
        assert!((first[0]).abs() < 1e-9 && (first[1] - 10.0).abs() < 1e-9, "{first:?}");
        // Quarter turn later: 90 + 90 = 180 degrees.
        assert!((last[0] + 10.0).abs() < 1e-9 && (last[1]).abs() < 1e-9, "{last:?}");
        assert!((last[2] - 1.25).abs() < 1e-9, "{last:?}");
    }

    #[test]
    fn a_helix_has_the_requested_radius_and_rise() {
        let pts = helix_stations([0.0; 3], [0.0, 0.0, 1.0], 10.0, 5.0, 2.0, Hand::Right, 24);
        let last = *pts.last().unwrap();
        assert!((last[2] - 10.0).abs() < 1e-9, "{last:?}");
        let radius = (last[0] * last[0] + last[1] * last[1]).sqrt();
        assert!((radius - 10.0).abs() < 1e-9, "{last:?}");
        assert!(pts.len() > 40);
    }

    #[test]
    fn a_helical_sweep_is_closed() {
        let path = helix_stations([0.0; 3], [0.0, 0.0, 1.0], 12.0, 8.0, 1.0, Hand::Right, 16);
        let m = sweep(&[square(2.0)], [1.0, 0.0, 0.0], &path).unwrap();
        let check = crate::validate::check_solid(&m);
        assert!(check.watertight && check.non_manifold_edges == 0, "{check:?}");
        assert!(check.volume > 0.0);
    }

    #[test]
    fn a_thin_ribbon_on_a_long_helix_has_no_self_intersections() {
        // Regression from the AEROFLOW 76 bottle cage: projecting the fixed
        // sketch X onto every helix station twisted the ribbon until adjacent
        // prisms crossed. A transport frame keeps the profile coherent.
        let path = helix_stations([0.0; 3], [0.0, 0.0, 1.0], 39.8, 250.0, 0.54, Hand::Right, 144);
        let ribbon = vec![vec![
            [-1.0, -4.0],
            [1.0, -4.0],
            [1.0, 4.0],
            [-1.0, 4.0],
        ]];
        let m = sweep(&ribbon, [1.0, 0.0, 0.0], &path).unwrap();
        let check = crate::validate::check_solid(&m);
        assert!(check.watertight, "{check:?}");
        assert_eq!(check.non_manifold_edges, 0, "{check:?}");
        assert_eq!(check.self_intersections, 0, "{check:?}");
    }

    #[test]
    fn a_touching_coil_helix_resolves_into_a_clean_solid() {
        // Pitch equals the wire diameter: a coarse polyline coil grazes its
        // neighbouring turn. The skin is rebuilt by winding number instead of
        // being returned with crossings.
        let mut circle = Vec::new();
        for i in 0..32 {
            let t = i as f64 * std::f64::consts::TAU / 32.0;
            circle.push([2.0 * t.cos(), 2.0 * t.sin()]);
        }
        let path = helix_stations([0.0; 3], [0.0, 0.0, 1.0], 6.0, 4.0, 1.0, Hand::Right, 6);
        let m = sweep(&[circle], [1.0, 0.0, 0.0], &path).unwrap();
        let check = crate::validate::check_solid(&m);
        assert!(check.watertight, "{check:?}");
        assert_eq!(check.non_manifold_edges, 0, "{check:?}");
        assert_eq!(check.self_intersections, 0, "{check:?}");
    }

    #[test]
    fn a_circle_profile_makes_a_spring_like_tube() {
        let mut circle = Vec::new();
        for i in 0..24 {
            let t = i as f64 * std::f64::consts::TAU / 24.0;
            circle.push([1.0 * t.cos(), 1.0 * t.sin()]);
        }
        let path = helix_stations([0.0; 3], [0.0, 0.0, 1.0], 10.0, 6.0, 1.0, Hand::Right, 16);
        let m = sweep(&[circle], [1.0, 0.0, 0.0], &path).unwrap();
        let check = crate::validate::check_solid(&m);
        assert!(check.watertight && check.non_manifold_edges == 0, "{check:?}");
        let _ = geo::box_mesh([1.0; 3]);
    }
}
