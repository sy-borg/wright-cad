//! Deterministic hashing primitives shared by signatures and geometry keys.
//!
//! `Fnv` is the 64-bit FNV-1a implementation used by stable references and
//! scene signatures. `Sink` is the small write surface both `Fnv` and the
//! 128-bit rebuild `Hasher` implement, so sketch content is serialized in one
//! place instead of being copied into every consumer that needs a fingerprint.

use wright_protocol::SketchElement;

/// 64-bit FNV-1a. Strings are NUL-terminated so a concatenation boundary is
/// never ambiguous.
pub(crate) struct Fnv(u64);

impl Fnv {
    pub(crate) fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }

    pub(crate) fn bytes(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 ^= u64::from(b);
            self.0 = self.0.wrapping_mul(0x0000_0100_0000_01b3);
        }
    }

    pub(crate) fn str(&mut self, s: &str) {
        self.bytes(s.as_bytes());
        self.bytes(&[0]);
    }

    pub(crate) fn u64(&mut self, v: u64) {
        self.bytes(&v.to_le_bytes());
    }

    pub(crate) fn u32(&mut self, v: u32) {
        self.bytes(&v.to_le_bytes());
    }

    pub(crate) fn f32(&mut self, v: f32) {
        self.u32(v.to_bits());
    }

    pub(crate) fn f64(&mut self, v: f64) {
        self.u64(v.to_bits());
    }

    pub(crate) fn vec3(&mut self, v: [f64; 3]) {
        for x in v {
            self.f64(x);
        }
    }

    pub(crate) fn vec3f(&mut self, v: [f32; 3]) {
        for x in v {
            self.f32(x);
        }
    }

    pub(crate) fn xy(&mut self, v: [f64; 2]) {
        self.f64(v[0]);
        self.f64(v[1]);
    }

    pub(crate) fn finish(self) -> String {
        format!("{:016x}", self.0)
    }
}

/// The write surface shared by the 64-bit signature hasher and the 128-bit
/// geometry-key hasher.
pub(crate) trait Sink {
    fn str(&mut self, s: &str);
    fn u64(&mut self, v: u64);
    fn f64(&mut self, v: f64);
    fn xy(&mut self, v: [f64; 2]);
}

impl Sink for Fnv {
    fn str(&mut self, s: &str) {
        Fnv::str(self, s);
    }

    fn u64(&mut self, v: u64) {
        Fnv::u64(self, v);
    }

    fn f64(&mut self, v: f64) {
        Fnv::f64(self, v);
    }

    fn xy(&mut self, v: [f64; 2]) {
        Fnv::xy(self, v);
    }
}

/// Serialize the elements of a sketch, including ids and the construction
/// flag. Callers add their own leading tag; the element count comes first here.
pub(crate) fn sketch_elements<S: Sink>(h: &mut S, elements: &[SketchElement]) {
    h.u64(elements.len() as u64);
    for element in elements {
        match element {
            SketchElement::Line { id, p1, p2, construction } => {
                h.str("line");
                h.u64(*id);
                h.u64(u64::from(*construction));
                h.xy(*p1);
                h.xy(*p2);
            },
            SketchElement::Circle { id, center, radius, construction } => {
                h.str("circle");
                h.u64(*id);
                h.u64(u64::from(*construction));
                h.xy(*center);
                h.f64(*radius);
            },
            SketchElement::Arc { id, center, radius, start_deg, end_deg, construction } => {
                h.str("arc");
                h.u64(*id);
                h.u64(u64::from(*construction));
                h.xy(*center);
                h.f64(*radius);
                h.f64(*start_deg);
                h.f64(*end_deg);
            },
            SketchElement::Spline { id, points, closed, construction } => {
                h.str("spline");
                h.u64(*id);
                h.u64(u64::from(*construction));
                h.u64(u64::from(*closed));
                h.u64(points.len() as u64);
                for p in points {
                    h.xy(*p);
                }
            },
            SketchElement::Ellipse {
                id,
                center,
                rx,
                ry,
                rotation_deg,
                start_deg,
                end_deg,
                construction,
            } => {
                h.str("ellipse");
                h.u64(*id);
                h.u64(u64::from(*construction));
                h.xy(*center);
                h.f64(*rx);
                h.f64(*ry);
                h.f64(*rotation_deg);
                h.f64(start_deg.unwrap_or(0.0));
                h.f64(end_deg.unwrap_or(360.0));
            },
            SketchElement::Point { id, point, construction } => {
                h.str("point");
                h.u64(*id);
                h.u64(u64::from(*construction));
                h.xy(*point);
            },
        }
    }
}
