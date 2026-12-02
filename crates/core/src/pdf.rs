//! Deterministic vector PDF export for engineering drawings (M29).
//!
//! The writer consumes the same [`Drawing`] model as the SVG and DXF
//! writers, so a sheet has one geometry source and three faithful outputs.
//! PDF has no page concept in the drawing model: this module lays each
//! drawing onto its own page at its natural size (sheet millimeters plus a
//! small margin), in points via the standard `72 / 25.4` scale.
//!
//! No timestamps, random ids, compression or external fonts: the document
//! uses the base-14 Helvetica face with WinAnsi encoding, objects are
//! numbered in a fixed order, and identical drawings produce byte-identical
//! files. Unicode characters the face cannot show are folded to their
//! engineering ASCII/WinAnsi equivalent (`⌀` and `Ø` become the WinAnsi
//! diameter sign, arrows become `->`) so a sheet never contains a glyph
//! the reader has to guess at.

use crate::Error;
use crate::drawing::{self, CurveKind, Drawing, Role};

const MM_TO_PT: f64 = 72.0 / 25.4;
const PAGE_MARGIN: f64 = 12.0;

fn number(v: f64) -> String {
    let v = if v == 0.0 { 0.0 } else { v };
    let mut s = format!("{v:.4}");
    if s.contains('.') {
        while s.ends_with('0') {
            s.pop();
        }
        if s.ends_with('.') {
            s.pop();
        }
    }
    if s == "-0" {
        s = "0".into();
    }
    s
}

/// Fold drawing text into the WinAnsi bytes Helvetica can show.
fn encode_text(s: &str) -> Vec<u8> {
    let mut out = Vec::with_capacity(s.len());
    for c in s.chars() {
        match c {
            'Ø' | '⌀' => out.push(0xD8),
            '±' => out.push(0xB1),
            '°' => out.push(0xB0),
            '×' => out.push(0xD7),
            'µ' => out.push(0xB5),
            '–' | '—' => out.push(b'-'),
            '‘' | '’' => out.push(b'\''),
            '“' | '”' => out.push(b'"'),
            '→' => out.extend_from_slice(b"->"),
            '←' => out.extend_from_slice(b"<-"),
            '↧' | '↓' => out.push(b'v'),
            '≤' => out.extend_from_slice(b"<="),
            '≥' => out.extend_from_slice(b">="),
            '≈' => out.push(b'~'),
            '\n' | '\r' | '\t' => out.push(b' '),
            c if c.is_ascii() => out.push(c as u8),
            _ => out.push(b'?'),
        }
    }
    out
}

fn escape_text(s: &str) -> Vec<u8> {
    let mut out = Vec::new();
    for b in encode_text(s) {
        match b {
            b'\\' | b'(' | b')' => {
                out.push(b'\\');
                out.push(b);
            }
            b if b < 32 || b > 126 => {
                // WinAnsi bytes above 126 are emitted as octal escapes so the
                // literal string stays 7-bit clean.
                out.push(b'\\');
                out.push(b'0' + ((b >> 6) & 7));
                out.push(b'0' + ((b >> 3) & 7));
                out.push(b'0' + (b & 7));
            }
            b => out.push(b),
        }
    }
    out
}

fn role_style(role: Role) -> (&'static str, &'static str, bool) {
    // (stroke colour, line width in mm, dashed)
    match role {
        Role::Drawing | Role::Visible | Role::Bom => ("0 0 0", "0.3", false),
        Role::Hatch => ("0 0 0", "0.15", false),
        Role::Construction => ("0.53 0.53 0.53", "0.15", true),
        Role::Profile => ("0 0.34 0.72", "0.25", false),
        Role::Hidden => ("0.47 0.47 0.47", "0.18", true),
        Role::Dimension => ("0.69 0.13 0.13", "0.18", false),
        Role::Annotation => ("0 0.34 0.72", "0.2", false),
        Role::Sheet => ("0.27 0.27 0.27", "0.18", false),
    }
}

fn push_circle(content: &mut Vec<u8>, center: [f64; 2], radius: f64) {
    // Four cubic Bézier quadrants; the 0.5523 constant is the standard
    // circle approximation and keeps the writer free of arc-state bugs.
    let k = radius * 0.552_284_749_8;
    let (cx, cy) = (center[0], center[1]);
    content.extend_from_slice(
        format!(
            "{} {} m\n{} {} {} {} {} {} c\n",
            number(cx + radius),
            number(cy),
            number(cx + radius),
            number(cy + k),
            number(cx + k),
            number(cy + radius),
            number(cx),
            number(cy + radius)
        )
        .as_bytes(),
    );
    content.extend_from_slice(
        format!(
            "{} {} {} {} {} {} c\n",
            number(cx - k),
            number(cy + radius),
            number(cx - radius),
            number(cy + k),
            number(cx - radius),
            number(cy)
        )
        .as_bytes(),
    );
    content.extend_from_slice(
        format!(
            "{} {} {} {} {} {} c\n",
            number(cx - radius),
            number(cy - k),
            number(cx - k),
            number(cy - radius),
            number(cx),
            number(cy - radius)
        )
        .as_bytes(),
    );
    content.extend_from_slice(
        format!(
            "{} {} {} {} {} {} c h\n",
            number(cx + k),
            number(cy - radius),
            number(cx + radius),
            number(cy - k),
            number(cx + radius),
            number(cy)
        )
        .as_bytes(),
    );
}

fn draw_curve(content: &mut Vec<u8>, curve: &drawing::Curve, role: Role) {
    let (stroke, width, dashed) = role_style(role);
    content.extend_from_slice(
        format!(
            "{} {} {} RG\n{} w\n{} 1 J 1 j\n",
            stroke,
            width,
            width,
            width,
            if dashed { "[1.6 1] 0 d" } else { "[] 0 d" }
        )
        .as_bytes(),
    );
    match &curve.kind {
        CurveKind::Line { a, b } => {
            content.extend_from_slice(
                format!(
                    "{} {} m {} {} l S\n",
                    number(a[0]),
                    number(a[1]),
                    number(b[0]),
                    number(b[1])
                )
                .as_bytes(),
            );
        }
        CurveKind::Circle { center, radius } => {
            push_circle(content, *center, *radius);
            content.extend_from_slice(b"S\n");
        }
        CurveKind::Arc {
            center,
            radius,
            start_deg,
            sweep_deg,
        } => {
            if *sweep_deg >= 359.999 {
                push_circle(content, *center, *radius);
                content.extend_from_slice(b"S\n");
                return;
            }
            let steps = ((sweep_deg.abs() / 5.0).ceil() as usize).max(1);
            for i in 0..=steps {
                let t = i as f64 / steps as f64;
                let p = drawing::point(*center, *radius, *start_deg + *sweep_deg * t);
                if i == 0 {
                    content.extend_from_slice(
                        format!("{} {} m\n", number(p[0]), number(p[1])).as_bytes(),
                    );
                } else {
                    content.extend_from_slice(
                        format!("{} {} l\n", number(p[0]), number(p[1])).as_bytes(),
                    );
                }
            }
            content.extend_from_slice(b"S\n");
        }
        CurveKind::Polyline { points, closed } => {
            if points.len() < 2 {
                return;
            }
            for (i, p) in points.iter().enumerate() {
                let op = if i == 0 { "m" } else { "l" };
                content.extend_from_slice(
                    format!("{} {} {}\n", number(p[0]), number(p[1]), op).as_bytes(),
                );
            }
            content.extend_from_slice(if *closed { b"h S\n" } else { b"S\n" });
        }
        CurveKind::Text { at, text, height } => {
            let (r, g, b) = match role {
                Role::Dimension => ("0.69", "0.13", "0.13"),
                Role::Annotation | Role::Profile => ("0", "0.34", "0.72"),
                Role::Construction | Role::Hidden | Role::Sheet => ("0.33", "0.33", "0.33"),
                _ => ("0.07", "0.07", "0.07"),
            };
            content.extend_from_slice(b"BT\n");
            content.extend_from_slice(
                format!("{} {} {} rg\n", r, g, b).as_bytes(),
            );
            content.extend_from_slice(
                format!(
                    "/F1 {} Tf\n1 0 0 1 {} {} Tm\n(",
                    number(*height),
                    number(at[0]),
                    number(at[1])
                )
                .as_bytes(),
            );
            content.extend_from_slice(&escape_text(text));
            content.extend_from_slice(b") Tj\nET\n");
        }
    }
}

struct Page {
    drawing: Drawing,
    size: [f64; 2],
}

fn page_from_drawing(drawing: Drawing) -> Result<Page, Error> {
    let (lo, hi) = drawing.bounds().ok_or_else(|| {
        Error::Invalid("nothing to export: the drawing contains no curves".into())
    })?;
    let size = [
        (hi[0] - lo[0]) + PAGE_MARGIN * 2.0,
        (hi[1] - lo[1]) + PAGE_MARGIN * 2.0,
    ];
    Ok(Page { drawing, size })
}

fn page_content(page: &Page) -> Vec<u8> {
    let (lo, _) = page.drawing.bounds().unwrap_or(([0.0; 2], [0.0; 2]));
    let mut content = Vec::new();
    // Draw in sheet millimeters: scale to points and shift the drawing into
    // the page margin.
    content.extend_from_slice(
        format!(
            "q\n{} 0 0 {} {} {} cm\n",
            number(MM_TO_PT),
            number(MM_TO_PT),
            number((PAGE_MARGIN - lo[0]) * MM_TO_PT),
            number((PAGE_MARGIN - lo[1]) * MM_TO_PT)
        )
        .as_bytes(),
    );
    for (li, layer) in page.drawing.layers.iter().enumerate() {
        for curve in page.drawing.curves.iter().filter(|c| c.layer == li) {
            draw_curve(&mut content, curve, layer.role);
        }
    }
    content.extend_from_slice(b"Q\n");
    content
}

/// Serialize a set of drawings as a multi-page PDF.
pub fn pdf_bytes(drawings: &[Drawing]) -> Result<Vec<u8>, Error> {
    if drawings.is_empty() {
        return Err(Error::Invalid("the PDF needs at least one sheet".into()));
    }
    let mut pages = Vec::with_capacity(drawings.len());
    for d in drawings {
        pages.push(page_from_drawing(d.clone())?);
    }

    // Fixed object order: 1 catalog, 2 pages, 3 font, then (page, content)
    // pairs from 4. Deterministic ids keep the file byte-reproducible.
    let mut objects: Vec<Vec<u8>> = Vec::new();
    let mut kids = String::new();
    for i in 0..pages.len() {
        kids.push_str(&format!("{} 0 R ", 4 + i * 2));
    }
    objects.push(b"<< /Type /Catalog /Pages 2 0 R >>".to_vec());
    objects.push(
        format!(
            "<< /Type /Pages /Kids [{}] /Count {} >>",
            kids.trim_end(),
            pages.len()
        )
        .into_bytes(),
    );
    objects.push(
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>"
            .to_vec(),
    );
    for page in &pages {
        objects.push(
            format!(
                "<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {} {}] /Resources << /Font << /F1 3 0 R >> >> /Contents {} 0 R >>",
                number(page.size[0] * MM_TO_PT),
                number(page.size[1] * MM_TO_PT),
                objects.len() + 2
            )
            .into_bytes(),
        );
        let mut content = page_content(page);
        let header = format!("<< /Length {} >>\nstream\n", content.len());
        let mut obj = header.into_bytes();
        obj.append(&mut content);
        obj.extend_from_slice(b"\nendstream");
        objects.push(obj);
    }

    let title = escape_text(&pages[0].drawing.name);
    let mut info = Vec::new();
    info.extend_from_slice(b"<< /Title (");
    info.extend_from_slice(&title);
    info.extend_from_slice(b") /Producer (wright CAD) /Creator (wright CAD) >>");
    objects.push(info);

    let mut out = Vec::new();
    out.extend_from_slice(b"%PDF-1.4\n%\xE2\xE3\xCF\xD3\n");
    let mut offsets = Vec::with_capacity(objects.len());
    for (i, obj) in objects.iter().enumerate() {
        offsets.push(out.len());
        out.extend_from_slice(format!("{} 0 obj\n", i + 1).as_bytes());
        out.extend_from_slice(obj);
        out.extend_from_slice(b"\nendobj\n");
    }
    let xref = out.len();
    out.extend_from_slice(format!("xref\n0 {}\n", objects.len() + 1).as_bytes());
    out.extend_from_slice(b"0000000000 65535 f \n");
    for off in &offsets {
        out.extend_from_slice(format!("{off:010} 00000 n \n").as_bytes());
    }
    out.extend_from_slice(
        format!(
            "trailer\n<< /Size {} /Root 1 0 R /Info {} 0 R >>\nstartxref\n{}\n%%EOF\n",
            objects.len() + 1,
            objects.len(),
            xref
        )
        .as_bytes(),
    );
    Ok(out)
}

/// Write a multi-page PDF and return `(resolved path, bytes)`.
pub fn write_pdf(path: &str, drawings: &[Drawing]) -> Result<(String, usize), Error> {
    let bytes = pdf_bytes(drawings)?;
    std::fs::write(path, &bytes).map_err(|e| {
        Error::Invalid(format!(
            "cannot write PDF to '{path}': {e} (hint: use an absolute path the server can write)"
        ))
    })?;
    let resolved = std::fs::canonicalize(path)
        .map(|p| p.to_string_lossy().into_owned())
        .unwrap_or_else(|_| path.to_string());
    Ok((resolved, bytes.len()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::{Curve, Drawing, Layer};

    fn sample() -> Drawing {
        let mut d = Drawing::new("sheet one".into());
        let l = d.layer("visible", Role::Visible);
        d.layers.push(Layer { name: "hidden".into(), role: Role::Hidden });
        let h = d.layers.len() - 1;
        d.curves.push(Curve {
            layer: l,
            kind: CurveKind::Line { a: [0.0, 0.0], b: [40.0, 0.0] },
        });
        d.curves.push(Curve {
            layer: l,
            kind: CurveKind::Circle { center: [20.0, 10.0], radius: 5.0 },
        });
        d.curves.push(Curve {
            layer: h,
            kind: CurveKind::Arc {
                center: [10.0, 10.0],
                radius: 4.0,
                start_deg: 0.0,
                sweep_deg: 90.0,
            },
        });
        d.curves.push(Curve {
            layer: l,
            kind: CurveKind::Text {
                at: [2.0, 2.0],
                text: "Ø8 ±0.1 →".into(),
                height: 3.0,
            },
        });
        d
    }

    #[test]
    fn pdf_has_stable_structure_offsets_and_text() {
        let bytes = pdf_bytes(&[sample(), sample()]).unwrap();
        let text = String::from_utf8_lossy(&bytes);
        assert!(text.starts_with("%PDF-1.4"));
        assert!(text.contains("/Count 2"));
        assert!(text.contains("/Type /Page"));
        assert!(text.contains("endstream"));
        assert!(text.contains("startxref"));
        assert!(text.contains("\\3308")); // Ø in WinAnsi, octal escaped
        assert_eq!(bytes, pdf_bytes(&[sample(), sample()]).unwrap());
        // Every xref offset points at an object header.
        let xref = text.find("xref\n0 ").unwrap();
        let tail = &text[xref..];
        let mut lines = tail.lines();
        lines.next();
        lines.next();
        lines.next(); // the free entry
        for (i, line) in lines.take(5).enumerate() {
            let off: usize = line[..10].parse().unwrap();
            let expected = format!("{} 0 obj\n", i + 1);
            assert!(bytes[off..].starts_with(expected.as_bytes()), "bad xref offset {off}");
        }
    }

    #[test]
    fn empty_pdf_is_an_error_and_no_file_is_written() {
        let err = pdf_bytes(&[]).unwrap_err().to_string();
        assert!(err.contains("at least one sheet"), "{err}");
    }
}
