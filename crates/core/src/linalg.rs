//! Small deterministic dense linear-algebra helpers shared by the sketch and
//! assembly solvers.
//!
//! Everything here is plain `f64` and order-independent: no pivoting ties are
//! broken by hashing, and the same matrix always produces the same rank and
//! solution. Both solvers are Levenberg–Marquardt-flavoured Gauss–Newton, so
//! they need the same four pieces: a finite-difference Jacobian, the normal
//! equations, a dense solve and a numerical rank for diagnostics.

use wright_protocol::Vec3;

/// Forward-difference Jacobian with a caller-chosen step: rows = residuals,
/// columns = variables.
pub(crate) fn numeric_jacobian(
    f: impl Fn(&[f64]) -> Vec<f64>,
    x: &[f64],
    n: usize,
    h: f64,
) -> Vec<Vec<f64>> {
    let r0 = f(x);
    let mut j = vec![vec![0.0; n]; r0.len()];
    for k in 0..n {
        let mut xp = x.to_vec();
        xp[k] += h;
        let rp = f(&xp);
        for i in 0..r0.len() {
            j[i][k] = (rp.get(i).copied().unwrap_or(0.0) - r0.get(i).copied().unwrap_or(0.0)) / h;
        }
    }
    j
}

/// Numerical rank by Gaussian elimination with a scale-relative threshold.
pub(crate) fn rank_of(rows: &[Vec<f64>], n: usize) -> usize {
    let mut m: Vec<Vec<f64>> = rows.to_vec();
    if m.is_empty() || n == 0 {
        return 0;
    }
    let scale = m
        .iter()
        .flat_map(|r| r.iter())
        .fold(0.0f64, |s, v| s.max(v.abs()))
        .max(1.0);
    let threshold = 1e-8 * scale;
    let mut rank = 0usize;
    let mut col = 0usize;
    while rank < m.len() && col < n {
        let (piv, val) = (rank..m.len()).fold((rank, 0.0f64), |best, r| {
            let v = m[r][col].abs();
            if v > best.1 { (r, v) } else { best }
        });
        if val <= threshold {
            col += 1;
            continue;
        }
        m.swap(rank, piv);
        let pv = m[rank][col];
        for r in 0..m.len() {
            if r == rank {
                continue;
            }
            let f = m[r][col] / pv;
            if f != 0.0 {
                for k in col..n {
                    m[r][k] -= f * m[rank][k];
                }
            }
        }
        rank += 1;
        col += 1;
    }
    rank
}

/// JᵀJ for a residuals×vars Jacobian.
pub(crate) fn mat_mul_t(j: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let n = j.first().map_or(0, |r| r.len());
    let mut a = vec![vec![0.0; n]; n];
    for row in j {
        for i in 0..n {
            for k in i..n {
                a[i][k] += row[i] * row[k];
            }
        }
    }
    for i in 0..n {
        for k in 0..i {
            a[i][k] = a[k][i];
        }
    }
    a
}

/// Jᵀr for a residuals×vars Jacobian and a residual vector.
pub(crate) fn mat_t_vec(j: &[Vec<f64>], r: &[f64]) -> Vec<f64> {
    let n = j.first().map_or(0, |row| row.len());
    let mut g = vec![0.0; n];
    for (row, &ri) in j.iter().zip(r) {
        for (gk, &rv) in g.iter_mut().zip(row) {
            *gk += rv * ri;
        }
    }
    g
}

/// Dense linear solve, Gaussian elimination with partial pivoting.
/// `a` is n×n, `b` length n; both are consumed. Returns None if singular.
pub(crate) fn solve_linear(a: &mut [Vec<f64>], b: &mut [f64]) -> Option<Vec<f64>> {
    let n = b.len();
    for col in 0..n {
        // Pivot: largest |a[row][col]| at or below the diagonal.
        let (piv, _) = (col..n).fold((col, a[col][col].abs()), |best, row| {
            let v = a[row][col].abs();
            if v > best.1 { (row, v) } else { best }
        });
        if a[piv][col].abs() < 1e-14 {
            return None;
        }
        a.swap(piv, col);
        b.swap(piv, col);

        let inv = 1.0 / a[col][col];
        for row in (col + 1)..n {
            let f = a[row][col] * inv;
            if f == 0.0 {
                continue;
            }
            for k in col..n {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }

    let mut out = vec![0.0; n];
    for row in (0..n).rev() {
        let s: f64 = a[row][row + 1..n].iter().zip(&out[row + 1..n]).map(|(av, xv)| av * xv).sum();
        out[row] = (b[row] - s) / a[row][row];
    }
    Some(out)
}

/// Solve a symmetric 3x3 system by the closed-form adjugate. `None` when the
/// matrix is singular (an isolated vertex, with no usable face directions).
pub(crate) fn solve_symmetric(a: [[f64; 3]; 3], b: Vec3) -> Option<Vec3> {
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
