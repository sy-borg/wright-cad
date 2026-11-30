//! Solid vocabulary: surface offset and draft.
//!
//! Both are vertex moves on a welded mesh. Offsetting solves `n·d = distance`
//! over the face planes meeting at a vertex (the same least-squares system
//! shell uses inward); draft moves each vertex in the plane perpendicular to
//! the pull direction by `height · tan(angle)`.

use wright_protocol::{Mesh, Vec3};

use crate::{boolean, edges, fillet, Error};

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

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

fn solve_symmetric(a: [[f64; 3]; 3], b: Vec3) -> Option<Vec3> {
    let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[1][2])
        - a[0][1] * (a[0][1] * a[2][2] - a[1][2] * a[0][2])
        + a[0][2] * (a[0][1] * a[1][2] - a[1][1] * a[0][2]);
    if !det.is_finite() || det.abs() < 1e-16 {
        return None;
    }
    let inv = 1.0 / det;
    let i00 = (a[1][1] * a[2][2] - a[1][2] * a[1][2]) * inv;
    let i01 = (a[0][2] * a[1][2] - a[0][1] * a[2][2]) * inv;
    let i02 = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * inv;
    let i11 = (a[0][0] * a[2][2] - a[0][2] * a[0][2]) * inv;
    let i12 = (a[0][2] * a[0][1] - a[0][0] * a[1][2]) * inv;
    let i22 = (a[0][0] * a[1][1] - a[0][1] * a[0][1]) * inv;
    Some([
        i00 * b[0] + i01 * b[1] + i02 * b[2],
        i01 * b[0] + i11 * b[1] + i12 * b[2],
        i02 * b[0] + i12 * b[1] + i22 * b[2],
    ])
}

/// Offset a world-space closed solid. Positive grows, negative shrinks.
pub fn offset(mesh: &Mesh, distance: f64) -> Result<Mesh, Error> {
    if !distance.is_finite() || distance.abs() < 1e-12 {
        return Err(Error::Invalid(
            "offset distance must be a non-zero number of millimeters".into(),
        ));
    }
    let (positions, tris) = edges::weld(mesh)
        .map_err(|e| Error::Invalid(format!("offset needs a closed solid: {e}")))?;
    let count = tris.len() / 3;
    let mut normals: Vec<Option<Vec3>> = Vec::with_capacity(count);
    for t in 0..count {
        let i = &tris[t * 3..t * 3 + 3];
        let p0 = positions[i[0] as usize];
        let p1 = positions[i[1] as usize];
        let p2 = positions[i[2] as usize];
        let n = normalize(cross(sub(p1, p0), sub(p2, p0)));
        normals.push(if dot(n, n) < 0.5 { None } else { Some(n) });
    }
    let mut a = vec![[[0.0f64; 3]; 3]; positions.len()];
    let mut b = vec![[0.0f64; 3]; positions.len()];
    for t in 0..count {
        let Some(n) = normals[t] else { continue };
        let i = &tris[t * 3..t * 3 + 3];
        for &v in i {
            let v = v as usize;
            for r in 0..3 {
                for c in 0..3 {
                    a[v][r][c] += n[r] * n[c];
                }
                b[v][r] += n[r] * distance;
            }
        }
    }
    let mut out: Vec<[f32; 3]> = Vec::with_capacity(positions.len());
    for v in 0..positions.len() {
        for r in 0..3 {
            a[v][r][r] += 1e-7;
        }
        let d = solve_symmetric(a[v], b[v]).unwrap_or([0.0; 3]);
        out.push([
            (positions[v][0] + d[0]) as f32,
            (positions[v][1] + d[1]) as f32,
            (positions[v][2] + d[2]) as f32,
        ]);
    }
    let result = boolean::crease_mesh(&out, &tris);
    let volume = fillet::signed_volume(&result);
    if !(volume.is_finite() && volume > 0.0) {
        return Err(Error::Invalid(format!(
            "offsetting by {distance} mm turned the solid inside out (hint: the magnitude is \
             larger than the thinnest feature)"
        )));
    }
    Ok(result)
}

/// Draft a world-space closed solid about a neutral plane.
pub fn draft(
    mesh: &Mesh,
    angle_deg: f64,
    origin: Vec3,
    pull: Vec3,
) -> Result<Mesh, Error> {
    if !angle_deg.is_finite() || angle_deg.abs() < 1e-12 {
        return Err(Error::Invalid("draft angle must be a non-zero number of degrees".into()));
    }
    if angle_deg.abs() >= 89.0 {
        return Err(Error::Invalid("draft angle must be smaller than 89 degrees".into()));
    }
    let axis = normalize(pull);
    if dot(axis, axis) < 0.5 {
        return Err(Error::Invalid("draft pull direction must be non-zero".into()));
    }
    let (positions, tris) = edges::weld(mesh)
        .map_err(|e| Error::Invalid(format!("draft needs a closed solid: {e}")))?;
    let count = tris.len() / 3;
    let mut side_sum = vec![[0.0f64; 3]; positions.len()];
    for t in 0..count {
        let i = &tris[t * 3..t * 3 + 3];
        let p0 = positions[i[0] as usize];
        let p1 = positions[i[1] as usize];
        let p2 = positions[i[2] as usize];
        let n = normalize(cross(sub(p1, p0), sub(p2, p0)));
        if dot(n, n) < 0.5 {
            continue;
        }
        let n_axis = dot(n, axis);
        if n_axis.abs() > 0.9 {
            // Faces perpendicular to the pull direction do not draft.
            continue;
        }
        let nh = sub(n, [axis[0] * n_axis, axis[1] * n_axis, axis[2] * n_axis]);
        for &v in i {
            let v = v as usize;
            for r in 0..3 {
                side_sum[v][r] += nh[r];
            }
        }
    }
    let tan = angle_deg.to_radians().tan();
    let mut out: Vec<[f32; 3]> = Vec::with_capacity(positions.len());
    for v in 0..positions.len() {
        let nh = normalize(side_sum[v]);
        let h = dot(sub(positions[v], origin), axis);
        let s = if dot(nh, nh) < 0.5 { 0.0 } else { h * tan };
        out.push([
            (positions[v][0] + nh[0] * s) as f32,
            (positions[v][1] + nh[1] * s) as f32,
            (positions[v][2] + nh[2] * s) as f32,
        ]);
    }
    let result = boolean::crease_mesh(&out, &tris);
    let volume = fillet::signed_volume(&result);
    if !(volume.is_finite() && volume > 0.0) {
        return Err(Error::Invalid(
            "draft collapsed the solid (hint: reduce the angle or move the neutral plane)".into(),
        ));
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo;

    #[test]
    fn offsetting_a_box_grows_every_side() {
        let body = geo::box_mesh([40.0, 20.0, 10.0]);
        let out = offset(&body, 2.0).unwrap();
        let v = fillet::signed_volume(&out);
        let expected = 44.0 * 24.0 * 14.0;
        assert!((v - expected).abs() / expected < 0.02, "volume {v}");
        let check = crate::validate::check_solid(&out);
        assert!(check.watertight && check.non_manifold_edges == 0, "{check:?}");
    }

    #[test]
    fn negative_offset_shrinks() {
        let body = geo::box_mesh([40.0, 20.0, 10.0]);
        let out = offset(&body, -2.0).unwrap();
        let v = fillet::signed_volume(&out);
        let expected = 36.0 * 16.0 * 6.0;
        assert!((v - expected).abs() / expected < 0.03, "volume {v}");
    }

    #[test]
    fn draft_tapers_the_top_of_a_box() {
        let body = geo::box_mesh([40.0, 20.0, 10.0]);
        let out = draft(&body, -10.0, [0.0, 0.0, -5.0], [0.0, 0.0, 1.0]).unwrap();
        let v = fillet::signed_volume(&out);
        assert!(v < fillet::signed_volume(&body), "negative draft should shrink the top: {v}");
        let check = crate::validate::check_solid(&out);
        assert!(check.watertight && check.non_manifold_edges == 0, "{check:?}");
    }
}
