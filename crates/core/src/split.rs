//! Split a solid with a plane.
//!
//! Each half is the intersection of the body with a large box lying on one
//! side of the plane. The box is built in the plane's own frame, so an
//! arbitrary plane works; the intersection keeps the original mesh's
//! tessellation, so both halves remain watertight and printable.

use wright_protocol::{BooleanOp, Mesh, Vec3};

use crate::{boolean, geo, sweep, Error};

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize(v: Vec3) -> Vec3 {
    let len = dot(v, v).sqrt();
    if len < 1e-12 { [0.0; 3] } else { [v[0] / len, v[1] / len, v[2] / len] }
}

fn bbox_diagonal(mesh: &Mesh) -> f64 {
    let mut lo = [f64::MAX; 3];
    let mut hi = [f64::MIN; 3];
    for p in &mesh.positions {
        for i in 0..3 {
            lo[i] = lo[i].min(p[i] as f64);
            hi[i] = hi[i].max(p[i] as f64);
        }
    }
    if lo[0] > hi[0] {
        return 0.0;
    }
    ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt()
}

/// A box covering `2*reach` on the requested side of the plane.
fn half_box(origin: Vec3, normal: Vec3, reach: f64, positive: bool) -> Mesh {
    let n = normalize(normal);
    let u = sweep::in_plane_x(n);
    let v = cross(n, u);
    let mut box_mesh = geo::box_mesh([reach * 2.0; 3]);
    for p in &mut box_mesh.positions {
        let z = p[2] as f64 + if positive { reach } else { -reach };
        let w = [
            origin[0] + u[0] * p[0] as f64 + v[0] * p[1] as f64 + n[0] * z,
            origin[1] + u[1] * p[0] as f64 + v[1] * p[1] as f64 + n[1] * z,
            origin[2] + u[2] * p[0] as f64 + v[2] * p[1] as f64 + n[2] * z,
        ];
        *p = [w[0] as f32, w[1] as f32, w[2] as f32];
    }
    for nrm in &mut box_mesh.normals {
        let w = [
            u[0] * nrm[0] as f64 + v[0] * nrm[1] as f64 + n[0] * nrm[2] as f64,
            u[1] * nrm[0] as f64 + v[1] * nrm[1] as f64 + n[1] * nrm[2] as f64,
            u[2] * nrm[0] as f64 + v[2] * nrm[1] as f64 + n[2] * nrm[2] as f64,
        ];
        *nrm = [w[0] as f32, w[1] as f32, w[2] as f32];
    }
    box_mesh
}

/// Split a world-space solid with a plane. Returns `(positive, negative)`
/// halves; either may be empty when the plane does not cut the body.
pub fn split(mesh: &Mesh, origin: Vec3, normal: Vec3) -> Result<(Mesh, Mesh), Error> {
    let n = normalize(normal);
    if dot(n, n) < 0.5 {
        return Err(Error::Invalid("split plane needs a non-zero normal".into()));
    }
    let reach = bbox_diagonal(mesh).max(1.0) * 2.0 + 10.0;
    let plus = half_box(origin, n, reach, true);
    let minus = half_box(origin, n, reach, false);
    let a = boolean::boolean(BooleanOp::Intersection, &[mesh.clone(), plus]).map_err(|e| {
        Error::Invalid(format!(
            "split failed on the positive side: {e} (hint: the plane must cut a closed solid)"
        ))
    })?;
    let b = boolean::boolean(BooleanOp::Intersection, &[mesh.clone(), minus]).map_err(|e| {
        Error::Invalid(format!(
            "split failed on the negative side: {e} (hint: the plane must cut a closed solid)"
        ))
    })?;
    if a.positions.is_empty() && b.positions.is_empty() {
        return Err(Error::Invalid("split produced two empty halves".into()));
    }
    Ok((a, b))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fillet::signed_volume;

    #[test]
    fn a_box_splits_into_two_equal_halves() {
        let body = geo::box_mesh([40.0, 20.0, 10.0]);
        let (a, b) = split(&body, [0.0; 3], [1.0, 0.0, 0.0]).unwrap();
        let total = signed_volume(&body);
        let va = signed_volume(&a);
        let vb = signed_volume(&b);
        assert!((va - total / 2.0).abs() / total < 0.01, "va {va}");
        assert!((vb - total / 2.0).abs() / total < 0.01, "vb {vb}");
        for m in [&a, &b] {
            let check = crate::validate::check_solid(m);
            assert!(check.watertight && check.non_manifold_edges == 0, "{check:?}");
        }
    }

    #[test]
    fn an_oblique_split_stays_watertight() {
        let body = geo::box_mesh([40.0, 20.0, 10.0]);
        let (a, b) = split(&body, [2.0, 1.0, 0.0], [1.0, 1.0, 0.0]).unwrap();
        for m in [&a, &b] {
            let check = crate::validate::check_solid(m);
            assert!(check.watertight && check.non_manifold_edges == 0, "{check:?}");
        }
        assert!(signed_volume(&a) + signed_volume(&b) > 0.0);
    }
}
