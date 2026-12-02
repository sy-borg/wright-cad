//! One vector layer for the geometry modules.
//!
//! These are the plain `Vec3` (f64 `[x, y, z]`) operations that used to be
//! copy-pasted into `assembly`, `hole`, `loft`, `pattern`, `plane`, `shell`,
//! `sweep`, `thread`, `pick`, `render`, `mat4` and friends. They are small on
//! purpose: no operators, no traits, no allocation.
//!
//! `normalize` keeps the historical default of treating a length below
//! `1e-12` as "no direction" and returning the zero vector. Callers that need
//! a different threshold or a `None`/NaN sentinel use [`try_normalize`] or
//! keep their own wrapper, so the deliberate tolerance differences between
//! modules survive the consolidation.

use wright_protocol::Vec3;

/// Component-wise sum.
pub fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

/// `a - b`.
pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// Uniform scale.
pub fn mul(v: Vec3, s: f64) -> Vec3 {
    [v[0] * s, v[1] * s, v[2] * s]
}

/// Historical name for [`mul`], kept because the mesh queries use it.
pub fn scale(v: Vec3, s: f64) -> Vec3 {
    mul(v, s)
}

/// Dot product.
pub fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Right-handed cross product.
pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Euclidean length.
pub fn length(v: Vec3) -> f64 {
    dot(v, v).sqrt()
}

/// Squared length, for comparisons that do not need the root.
pub fn length2(v: Vec3) -> f64 {
    dot(v, v)
}

/// Unit vector, or the zero vector when the input is shorter than `1e-12`.
pub fn normalize(v: Vec3) -> Vec3 {
    let len = length(v);
    if len < 1e-12 {
        [0.0; 3]
    } else {
        [v[0] / len, v[1] / len, v[2] / len]
    }
}

/// Unit vector, or the zero vector when the length is non-finite or below
/// `1e-12`. The drawing sheet's camera frames use this stricter form because a
/// NaN from a degenerate view direction must not poison a projection.
pub fn normalize_finite(v: Vec3) -> Vec3 {
    let len = length(v);
    if !len.is_finite() || len < 1e-12 {
        [0.0; 3]
    } else {
        [v[0] / len, v[1] / len, v[2] / len]
    }
}

/// Unit vector, or `None` when the length is non-finite or at most `eps`.
///
/// `eps` is explicit because the modules disagree on purpose: assembly wants a
/// real direction (`1e-12`), while a mesh normal only needs to avoid a zero
/// division (`0.0`).
pub fn try_normalize(v: Vec3, eps: f64) -> Option<Vec3> {
    let len = length(v);
    if !len.is_finite() || len <= eps {
        None
    } else {
        Some([v[0] / len, v[1] / len, v[2] / len])
    }
}

/// Midpoint of two points.
pub fn midpoint(a: Vec3, b: Vec3) -> Vec3 {
    mul(add(a, b), 0.5)
}

/// Normalize degrees into `[0, 360)`.
pub fn norm360(mut a: f64) -> f64 {
    a %= 360.0;
    if a < 0.0 {
        a += 360.0;
    }
    a
}

/// True when every component is finite.
pub fn is_finite(v: Vec3) -> bool {
    v.iter().all(|x| x.is_finite())
}

/// Arithmetic mean of a point list (`[0, 0, 0]` for an empty slice).
pub fn centroid(points: &[Vec3]) -> Vec3 {
    let mut c = [0.0; 3];
    for p in points {
        for i in 0..3 {
            c[i] += p[i];
        }
    }
    mul(c, 1.0 / points.len().max(1) as f64)
}
