//! Text as sketch profiles.
//!
//! A tiny built-in single-stroke font (cap height 6, advance 5, baseline 0)
//! is thickened into closed rectangles. The result is ordinary line loops, so
//! `extrude`, `loft`, `sketch_boolean` and the exporters treat text exactly
//! like authored geometry. Uppercase is the primary alphabet; lowercase maps
//! to it because this is a drawing font, not a typesetting face.
//!
//! The data is deliberately compact and deterministic: no font file, no
//! platform APIs, identical bytes on every machine.

/// Advance between glyph origins, in font units (cap height = 6).
const ADVANCE: f64 = 5.0;
/// Cap height in font units.
const CAP: f64 = 6.0;

/// Stroke polylines for one glyph, in font units (baseline y = 0).
fn glyph(ch: char) -> Vec<Vec<[f64; 2]>> {
    let u = ch.to_ascii_uppercase();
    let p = |pts: &[(f64, f64)]| pts.iter().map(|&(x, y)| [x, y]).collect::<Vec<_>>();
    match u {
        'A' => vec![p(&[(0.0, 0.0), (0.0, 4.0), (2.0, 6.0), (4.0, 4.0), (4.0, 0.0)]), p(&[(0.0, 2.5), (4.0, 2.5)])],
        'B' => vec![
            p(&[(0.0, 0.0), (0.0, 6.0), (3.0, 6.0), (4.0, 5.0), (4.0, 3.5), (3.0, 3.0), (0.0, 3.0)]),
            p(&[(3.0, 3.0), (4.0, 2.5), (4.0, 1.0), (3.0, 0.0), (0.0, 0.0)]),
        ],
        'C' => vec![p(&[(4.0, 6.0), (2.0, 6.0), (0.0, 4.0), (0.0, 2.0), (2.0, 0.0), (4.0, 0.0)])],
        'D' => vec![p(&[(0.0, 0.0), (0.0, 6.0), (2.0, 6.0), (4.0, 4.0), (4.0, 2.0), (2.0, 0.0), (0.0, 0.0)])],
        'E' => vec![p(&[(4.0, 6.0), (0.0, 6.0), (0.0, 0.0), (4.0, 0.0)]), p(&[(0.0, 3.0), (3.0, 3.0)])],
        'F' => vec![p(&[(4.0, 6.0), (0.0, 6.0), (0.0, 0.0)]), p(&[(0.0, 3.0), (3.0, 3.0)])],
        'G' => vec![p(&[(4.0, 6.0), (2.0, 6.0), (0.0, 4.0), (0.0, 2.0), (2.0, 0.0), (4.0, 0.0), (4.0, 3.0), (2.5, 3.0)])],
        'H' => vec![p(&[(0.0, 0.0), (0.0, 6.0)]), p(&[(4.0, 0.0), (4.0, 6.0)]), p(&[(0.0, 3.0), (4.0, 3.0)])],
        'I' => vec![p(&[(0.0, 6.0), (4.0, 6.0)]), p(&[(2.0, 6.0), (2.0, 0.0)]), p(&[(0.0, 0.0), (4.0, 0.0)])],
        'J' => vec![p(&[(4.0, 6.0), (4.0, 1.0), (3.0, 0.0), (1.0, 0.0), (0.0, 1.0)])],
        'K' => vec![p(&[(0.0, 0.0), (0.0, 6.0)]), p(&[(4.0, 6.0), (0.0, 2.5)]), p(&[(1.5, 3.5), (4.0, 0.0)])],
        'L' => vec![p(&[(0.0, 6.0), (0.0, 0.0), (4.0, 0.0)])],
        'M' => vec![p(&[(0.0, 0.0), (0.0, 6.0), (2.0, 3.5), (4.0, 6.0), (4.0, 0.0)])],
        'N' => vec![p(&[(0.0, 0.0), (0.0, 6.0), (4.0, 0.0), (4.0, 6.0)])],
        'O' => vec![p(&[(0.0, 2.0), (0.0, 4.0), (2.0, 6.0), (4.0, 4.0), (4.0, 2.0), (2.0, 0.0), (0.0, 2.0)])],
        'P' => vec![p(&[(0.0, 0.0), (0.0, 6.0), (3.0, 6.0), (4.0, 5.0), (4.0, 3.5), (3.0, 2.5), (0.0, 2.5)])],
        'Q' => vec![
            p(&[(0.0, 2.0), (0.0, 4.0), (2.0, 6.0), (4.0, 4.0), (4.0, 2.0), (2.0, 0.0), (0.0, 2.0)]),
            p(&[(2.5, 1.5), (4.0, 0.0)]),
        ],
        'R' => vec![
            p(&[(0.0, 0.0), (0.0, 6.0), (3.0, 6.0), (4.0, 5.0), (4.0, 3.5), (3.0, 2.5), (0.0, 2.5)]),
            p(&[(2.0, 2.5), (4.0, 0.0)]),
        ],
        'S' => vec![p(&[(4.0, 6.0), (1.0, 6.0), (0.0, 5.0), (0.0, 3.5), (1.0, 3.0), (3.0, 3.0), (4.0, 2.5), (4.0, 1.0), (3.0, 0.0), (0.0, 0.0)])],
        'T' => vec![p(&[(0.0, 6.0), (4.0, 6.0)]), p(&[(2.0, 6.0), (2.0, 0.0)])],
        'U' => vec![p(&[(0.0, 6.0), (0.0, 1.0), (1.0, 0.0), (3.0, 0.0), (4.0, 1.0), (4.0, 6.0)])],
        'V' => vec![p(&[(0.0, 6.0), (2.0, 0.0), (4.0, 6.0)])],
        'W' => vec![p(&[(0.0, 6.0), (1.0, 0.0), (2.0, 3.0), (3.0, 0.0), (4.0, 6.0)])],
        'X' => vec![p(&[(0.0, 0.0), (4.0, 6.0)]), p(&[(0.0, 6.0), (4.0, 0.0)])],
        'Y' => vec![p(&[(0.0, 6.0), (2.0, 3.0), (4.0, 6.0)]), p(&[(2.0, 3.0), (2.0, 0.0)])],
        'Z' => vec![p(&[(0.0, 6.0), (4.0, 6.0), (0.0, 0.0), (4.0, 0.0)])],
        '0' => vec![p(&[(0.0, 2.0), (0.0, 4.0), (2.0, 6.0), (4.0, 4.0), (4.0, 2.0), (2.0, 0.0), (0.0, 2.0)]), p(&[(1.0, 1.0), (3.0, 5.0)])],
        '1' => vec![p(&[(1.0, 5.0), (2.0, 6.0), (2.0, 0.0)]), p(&[(1.0, 0.0), (3.0, 0.0)])],
        '2' => vec![p(&[(0.0, 5.0), (1.0, 6.0), (3.0, 6.0), (4.0, 5.0), (4.0, 3.5), (0.0, 0.0), (4.0, 0.0)])],
        '3' => vec![
            p(&[(0.0, 6.0), (3.0, 6.0), (4.0, 5.0), (4.0, 3.5), (3.0, 3.0), (1.5, 3.0)]),
            p(&[(3.0, 3.0), (4.0, 2.5), (4.0, 1.0), (3.0, 0.0), (0.0, 0.0)]),
        ],
        '4' => vec![p(&[(3.0, 0.0), (3.0, 6.0), (0.0, 2.0), (4.0, 2.0)])],
        '5' => vec![p(&[(4.0, 6.0), (0.0, 6.0), (0.0, 3.5), (3.0, 3.5), (4.0, 2.5), (4.0, 1.0), (3.0, 0.0), (0.0, 0.0)])],
        '6' => vec![p(&[(4.0, 6.0), (2.0, 6.0), (0.0, 4.0), (0.0, 1.0), (1.0, 0.0), (3.0, 0.0), (4.0, 1.0), (4.0, 2.5), (3.0, 3.5), (0.0, 3.5)])],
        '7' => vec![p(&[(0.0, 6.0), (4.0, 6.0), (1.5, 0.0)])],
        '8' => vec![p(&[
            (1.0, 3.0), (0.0, 4.0), (0.0, 5.0), (1.0, 6.0), (3.0, 6.0), (4.0, 5.0), (4.0, 4.0),
            (3.0, 3.0), (1.0, 3.0), (0.0, 2.0), (0.0, 1.0), (1.0, 0.0), (3.0, 0.0), (4.0, 1.0),
            (4.0, 2.0), (3.0, 3.0),
        ])],
        '9' => vec![p(&[(0.0, 0.0), (2.0, 0.0), (4.0, 2.0), (4.0, 4.0), (2.0, 6.0), (1.0, 6.0), (0.0, 5.0), (0.0, 3.5), (1.0, 2.5), (4.0, 2.5)])],
        '.' => vec![p(&[(1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0), (1.0, 0.0)])],
        ',' => vec![p(&[(2.0, 1.0), (1.0, -1.0)])],
        ':' => vec![
            p(&[(1.0, 1.5), (2.0, 1.5), (2.0, 2.5), (1.0, 2.5), (1.0, 1.5)]),
            p(&[(1.0, 4.0), (2.0, 4.0), (2.0, 5.0), (1.0, 5.0), (1.0, 4.0)]),
        ],
        ';' => vec![
            p(&[(1.0, 1.5), (2.0, 1.5), (2.0, 2.5), (1.0, 2.5), (1.0, 1.5)]),
            p(&[(2.0, 4.5), (1.0, 2.5)]),
        ],
        '-' => vec![p(&[(0.5, 3.0), (3.5, 3.0)])],
        '+' => vec![p(&[(0.5, 3.0), (3.5, 3.0)]), p(&[(2.0, 1.5), (2.0, 4.5)])],
        '/' => vec![p(&[(0.0, 0.0), (4.0, 6.0)])],
        '\\' => vec![p(&[(0.0, 6.0), (4.0, 0.0)])],
        '!' => vec![p(&[(2.0, 6.0), (2.0, 2.0)]), p(&[(2.0, 0.0), (2.0, 0.8)])],
        '?' => vec![p(&[(0.0, 5.0), (1.0, 6.0), (3.0, 6.0), (4.0, 5.0), (4.0, 4.0), (2.0, 2.5), (2.0, 1.5)]), p(&[(2.0, 0.0), (2.0, 0.8)])],
        '(' => vec![p(&[(3.0, 6.0), (1.0, 4.0), (1.0, 2.0), (3.0, 0.0)])],
        ')' => vec![p(&[(1.0, 6.0), (3.0, 4.0), (3.0, 2.0), (1.0, 0.0)])],
        '#' => vec![
            p(&[(1.0, 0.0), (1.5, 6.0)]),
            p(&[(2.5, 0.0), (3.0, 6.0)]),
            p(&[(0.0, 2.0), (4.0, 2.0)]),
            p(&[(0.0, 4.0), (4.0, 4.0)]),
        ],
        ' ' => Vec::new(),
        _ => glyph('?'),
    }
}

/// Build closed loops for `text` at the given cap height and stroke width.
/// The loops are already rotated and translated to `origin`.
pub fn text_loops(
    text: &str,
    height: f64,
    stroke: f64,
    origin: [f64; 2],
    rotation_deg: f64,
) -> Result<Vec<Vec<[f64; 2]>>, String> {
    if !(height.is_finite() && height > 0.0) {
        return Err(format!("text height must be positive (got {height})"));
    }
    if !(stroke.is_finite() && stroke > 0.0) {
        return Err(format!("text stroke width must be positive (got {stroke})"));
    }
    if text.chars().count() > 500 {
        return Err("text is limited to 500 characters per command".into());
    }
    let scale = height / CAP;
    let half = stroke * 0.5;
    let (s, c) = rotation_deg.to_radians().sin_cos();
    let place = |p: [f64; 2]| -> [f64; 2] {
        let x = p[0] * scale;
        let y = p[1] * scale;
        [origin[0] + x * c - y * s, origin[1] + x * s + y * c]
    };

    let mut loops = Vec::new();
    let mut advance = 0.0;
    for ch in text.chars() {
        for stroke_pts in glyph(ch) {
            for w in stroke_pts.windows(2) {
                let a = w[0];
                let b = w[1];
                let d = [b[0] - a[0], b[1] - a[1]];
                let len = (d[0] * d[0] + d[1] * d[1]).sqrt();
                if len <= 1e-12 {
                    continue;
                }
                let n = [d[1] / len * half / scale, -d[0] / len * half / scale];
                let a0 = [a[0] + n[0] + advance, a[1] + n[1]];
                let b0 = [b[0] + n[0] + advance, b[1] + n[1]];
                let b1 = [b[0] - n[0] + advance, b[1] - n[1]];
                let a1 = [a[0] - n[0] + advance, a[1] - n[1]];
                loops.push(vec![place(a0), place(b0), place(b1), place(a1)]);
            }
        }
        advance += ADVANCE;
    }
    if loops.is_empty() {
        return Err("text contains no printable glyphs".into());
    }
    // Stroke rectangles overlap at joints and crossings. Union them with a
    // non-zero fill so those overlaps do not become even-odd holes when the
    // profile is extruded.
    use clipper2_rust::{union_subjects_d, FillRule, PathD, PathsD, Point};
    let paths: PathsD = loops
        .iter()
        .map(|lp| lp.iter().map(|p| Point::new(p[0], p[1])).collect::<PathD>())
        .collect();
    let merged = union_subjects_d(&paths, FillRule::NonZero, 8);
    let out: Vec<Vec<[f64; 2]>> = merged
        .iter()
        .filter(|p| p.len() >= 3)
        .map(|p| p.iter().map(|q| [q.x, q.y]).collect())
        .collect();
    if out.is_empty() {
        return Err("text contains no printable glyphs".into());
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn letters_become_closed_thick_loops() {
        let loops = text_loops("AB", 10.0, 1.0, [0.0, 0.0], 0.0).unwrap();
        assert!(!loops.is_empty());
        for lp in &loops {
            assert!(lp.len() >= 3, "{lp:?}");
        }
        let text = text_loops("HI", 10.0, 1.0, [0.0, 0.0], 0.0).unwrap();
        let max_x = text.iter().flatten().map(|p| p[0]).fold(f64::MIN, f64::max);
        assert!(max_x > 7.0, "second letter advances: {max_x}");
    }

    #[test]
    fn rotation_moves_the_baseline() {
        let loops = text_loops("I", 6.0, 1.0, [0.0, 0.0], 90.0).unwrap();
        let max_y = loops.iter().flatten().map(|p| p[1]).fold(f64::MIN, f64::max);
        assert!(max_y > 3.0, "rotated text rises in +Y: {max_y}");
    }
}
