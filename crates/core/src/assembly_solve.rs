//! The assembly mate system (M28): registered constraints, a deterministic
//! solver, and DOF/conflict reporting.
//!
//! The sequential [`crate::assembly::mate`] command is a single rigid motion of
//! B. This module is the other mode: [`register`] stores a constraint and
//! [`solve`] fits the whole set at once. Each participating instance gets six
//! variables (a translation delta and an axis-angle rotation increment);
//! grounded instances get none. A Levenberg–Marquardt Gauss–Newton loop then
//! drives the constraint residuals to zero. The Jacobian also gives the
//! remaining degrees of freedom, and a mate whose residual stays above
//! tolerance is reported as a conflict instead of silently winning or losing.
//!
//! Determinism: bodies are processed in instance-id order, the variable vector
//! is laid out in that order, the numeric Jacobian uses a fixed step, and the
//! dense solve pivots on the first largest value. Same program + same printing
//! state → the same placements, bit for bit.

use std::collections::{BTreeMap, BTreeSet};

use wright_protocol::{
    CommandResult, DocId, InstanceDof, InstanceMove, MateInfo, MateKind, MateRef, MateSystemReport,
    Scalar, Vec3,
};

use crate::vecmath::{add, cross, dot, length, mul, normalize, sub, try_normalize};
use crate::{assembly, Document, Error, Result};

/// Solve-iteration constants shared with the sketch solver's style: a tight
/// tolerance, a fixed finite-difference step and a Levenberg damping window.
const H: f64 = 1e-6;
const MAX_ITERS: usize = 200;
const LAMBDA_MIN: f64 = 1e-12;
const LAMBDA_MAX: f64 = 1e12;
/// Weak pull toward the starting pose so an under-constrained body does not
/// wander. It only breaks ties; it never fights a real constraint.
const MU: f64 = 1e-9;
const DEFAULT_TOL_MM: f64 = 1e-4;
const DEFAULT_TOL_DEG: f64 = 1e-3;

/// A unit quaternion used to keep the solver in `f64` without Euler singular
/// bookkeeping. `q.rotate(v)` applies the rotation; `Quat::from_euler_xyz_deg`
/// matches [`crate::mat4::rotation_xyz_deg`] (`Rz · Ry · Rx`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Quat {
    pub(crate) w: f64,
    pub(crate) x: f64,
    pub(crate) y: f64,
    pub(crate) z: f64,
}

impl Quat {
    pub(crate) fn identity() -> Self {
        Self { w: 1.0, x: 0.0, y: 0.0, z: 0.0 }
    }

    fn from_axis_angle(axis: Vec3, radians: f64) -> Self {
        let (s, c) = (radians * 0.5).sin_cos();
        Self { w: c, x: axis[0] * s, y: axis[1] * s, z: axis[2] * s }
    }

    /// The rotation vector `w` (axis × angle in radians) as a quaternion.
    fn from_rotvec(w: Vec3) -> Self {
        let angle = length(w);
        match try_normalize(w, 1e-15) {
            Some(axis) if angle > 1e-15 => Self::from_axis_angle(axis, angle),
            _ => Self::identity(),
        }
    }

    fn from_euler_xyz_deg(deg: [f64; 3]) -> Self {
        let x = Self::from_axis_angle([1.0, 0.0, 0.0], deg[0].to_radians());
        let y = Self::from_axis_angle([0.0, 1.0, 0.0], deg[1].to_radians());
        let z = Self::from_axis_angle([0.0, 0.0, 1.0], deg[2].to_radians());
        z.mul(y).mul(x)
    }

    fn mul(self, other: Self) -> Self {
        Self {
            w: self.w * other.w - self.x * other.x - self.y * other.y - self.z * other.z,
            x: self.w * other.x + self.x * other.w + self.y * other.z - self.z * other.y,
            y: self.w * other.y - self.x * other.z + self.y * other.w + self.z * other.x,
            z: self.w * other.z + self.x * other.y - self.y * other.x + self.z * other.w,
        }
    }

    fn conj(self) -> Self {
        Self { w: self.w, x: -self.x, y: -self.y, z: -self.z }
    }

    fn rotate(self, v: Vec3) -> Vec3 {
        // v' = v + 2w(q × v) + 2q × (q × v), with q the vector part.
        let q = [self.x, self.y, self.z];
        let t = mul(cross(q, v), 2.0);
        add(add(v, mul(t, self.w)), cross(q, t))
    }

    fn matrix(self) -> [[f64; 3]; 3] {
        let (w, x, y, z) = (self.w, self.x, self.y, self.z);
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ]
    }

    /// Extrinsic XYZ degrees, the inverse of [`Self::from_euler_xyz_deg`] and
    /// the same branch choice as [`crate::mat4::euler_xyz_deg`].
    fn to_euler_xyz_deg(self) -> [f64; 3] {
        let clean = |v: f64| if v.abs() < 1e-12 { 0.0 } else { v };
        let m = self.matrix();
        let sy = (-m[2][0]).clamp(-1.0, 1.0);
        let cy = (1.0 - sy * sy).sqrt();
        if cy > 1e-7 {
            [
                clean(m[2][1].atan2(m[2][2]).to_degrees()),
                clean(sy.asin().to_degrees()),
                clean(m[1][0].atan2(m[0][0]).to_degrees()),
            ]
        } else {
            [
                0.0,
                clean(sy.asin().to_degrees()),
                clean((-m[0][1]).atan2(m[1][1]).to_degrees()),
            ]
        }
    }

    /// Signed rotation about `axis` (world), measured from `reference`.
    ///
    /// `delta = current × reference⁻¹` is the body's rotation since the mate
    /// was registered. Projecting its axis-angle onto `axis` gives the angle
    /// that a gear/rack/cam transmission actually uses; a pure spin about the
    /// connector axis is exact.
    fn angle_since(self, reference: Self, axis: Vec3) -> f64 {
        let delta = self.mul(reference.conj());
        let s = dot([delta.x, delta.y, delta.z], axis);
        let angle = 2.0 * s.atan2(delta.w);
        // atan2 returns (-π, π], so the double angle is (-2π, 2π].
        if angle > std::f64::consts::PI {
            angle - std::f64::consts::TAU
        } else if angle <= -std::f64::consts::PI {
            angle + std::f64::consts::TAU
        } else {
            angle
        }
    }
}

/// A registered system mate, with its connectors resolved at registration.
#[derive(Debug, Clone)]
pub(crate) struct MateConstraint {
    pub(crate) kind: MateKind,
    pub(crate) a: MateRef,
    pub(crate) b: MateRef,
    pub(crate) offset: f64,
    /// Gear: B's rotation per A's rotation.
    pub(crate) ratio: f64,
    pub(crate) pitch_radius: Option<f64>,
    pub(crate) profile: Vec<[f64; 2]>,
    /// `a` is a datum: `a_point`/`a_axis` are world-space.
    pub(crate) a_is_datum: bool,
    pub(crate) a_point: Vec3,
    pub(crate) a_axis: Option<Vec3>,
    pub(crate) b_point: Vec3,
    pub(crate) b_axis: Option<Vec3>,
    /// Instance orientations when the mate was registered; drive mates measure
    /// rotation from here.
    pub(crate) ref_a_rot: Quat,
    pub(crate) ref_b_rot: Quat,
    /// World-space B connector point at registration (rack/cam displacement
    /// baseline).
    pub(crate) ref_b_point: Vec3,
    pub(crate) label_a: String,
    pub(crate) label_b: String,
}

/// Register one system mate, then solve the whole set. Returns the report.
#[allow(clippy::too_many_arguments)]
pub(crate) fn register(
    d: &mut Document,
    doc: DocId,
    kind: MateKind,
    a: &MateRef,
    b: &MateRef,
    offset: Option<&Scalar>,
    ratio: Option<&Scalar>,
    pitch_radius: Option<&Scalar>,
    profile: Option<&Vec<[f64; 2]>>,
) -> Result<CommandResult> {
    if a.datum.is_none() && a.instance == b.instance {
        return Err(Error::Invalid(
            "a mate needs two different instances (hint: use `mate` for two connectors on one \
             instance, or give `a` a datum)"
                .into(),
        ));
    }
    if b.datum.is_some() {
        return Err(Error::Invalid(
            "a named datum can only be the fixed side of a mate (`a`); `b` is the instance that \
             moves"
                .into(),
        ));
    }
    if kind.is_drive() && a.datum.is_some() {
        return Err(Error::Invalid(format!(
            "a {kind} mate couples two instances; `a` must be an instance connector with an axis"
        )));
    }

    let offset = match offset {
        Some(v) => d.resolve(v)?,
        None => 0.0,
    };
    if !offset.is_finite() {
        return Err(Error::Invalid("mate offset must be finite".into()));
    }

    let (a_is_datum, a_point, a_axis, ref_a_rot, label_a) = match &a.datum {
        Some(name) => {
            let (point, axis) = d.resolve_datum_reference(name)?;
            (true, point, axis, Quat::identity(), name.clone())
        },
        None => {
            let inst = d.instances().get(&a.instance).cloned().ok_or_else(|| {
                Error::Invalid(format!(
                    "unknown instance {} (hint: add_instance returns the id)",
                    a.instance
                ))
            })?;
            let connector = inst.connectors.get(&a.connector).ok_or_else(|| {
                Error::Invalid(format!(
                    "instance '{}' has no connector '{}' (defined: {})",
                    inst.name,
                    a.connector,
                    connector_list(&inst)
                ))
            })?;
            (
                false,
                connector.point,
                connector.axis,
                Quat::from_euler_xyz_deg(inst.rotation_deg),
                format!("{}.{}", inst.name, a.connector),
            )
        },
    };

    let inst_b = d.instances().get(&b.instance).cloned().ok_or_else(|| {
        Error::Invalid(format!(
            "unknown instance {} (hint: add_instance returns the id)",
            b.instance
        ))
    })?;
    let connector_b = inst_b.connectors.get(&b.connector).ok_or_else(|| {
        Error::Invalid(format!(
            "instance '{}' has no connector '{}' (defined: {})",
            inst_b.name,
            b.connector,
            connector_list(&inst_b)
        ))
    })?;
    let b_point = connector_b.point;
    let b_axis = connector_b.axis;
    let ref_b_rot = Quat::from_euler_xyz_deg(inst_b.rotation_deg);
    let ref_b_point = inst_b.point(b_point);
    let label_b = format!("{}.{}", inst_b.name, b.connector);

    let ratio = match ratio {
        Some(v) => d.resolve(v)?,
        None => -1.0,
    };
    if kind == MateKind::Gear && (!ratio.is_finite() || ratio == 0.0) {
        return Err(Error::Invalid(
            "a gear mate needs a finite, non-zero `ratio` (B's rotation per A's rotation; \
             negative meshes externally)"
                .into(),
        ));
    }
    let pitch_radius = match pitch_radius {
        Some(v) => Some(d.resolve(v)?),
        None => None,
    };
    if let Some(r) = pitch_radius {
        if !r.is_finite() || r <= 0.0 {
            return Err(Error::Invalid("rack pitch_radius must be > 0 mm".into()));
        }
    }    let profile = profile.cloned().unwrap_or_default();
    validate_profile(&profile)?;

    match kind {
        MateKind::Distance if a_axis.is_none() => {
            return Err(Error::Invalid(format!(
                "distance mate needs an axis on '{label_a}'"
            )));
        },
        MateKind::Parallel | MateKind::Angle => {
            if a_axis.is_none() {
                return Err(Error::Invalid(format!(
                    "{} mate needs an axis on '{label_a}'",
                    kind.as_str()
                )));
            }
            if b_axis.is_none() {
                return Err(Error::Invalid(format!(
                    "{} mate needs an axis on '{label_b}'",
                    kind.as_str()
                )));
            }
        },
        MateKind::Gear => {
            if a_axis.is_none() || b_axis.is_none() {
                return Err(Error::Invalid(
                    "a gear mate needs an axis on both connectors (the gear rotation axes)".into(),
                ));
            }
        },
        MateKind::Rack => {
            if a_axis.is_none() || b_axis.is_none() {
                return Err(Error::Invalid(
                    "a rack mate needs an axis on both connectors (pinion axis and rack travel)"
                        .into(),
                ));
            }
            if pitch_radius.is_none() {
                return Err(Error::Invalid(
                    "a rack mate needs `pitch_radius` in mm (rack travel = radius × angle)".into(),
                ));
            }
        },
        MateKind::Cam => {
            if a_axis.is_none() || b_axis.is_none() {
                return Err(Error::Invalid(
                    "a cam mate needs an axis on both connectors (cam axis and follower travel)"
                        .into(),
                ));
            }
            if profile.len() < 2 {
                return Err(Error::Invalid(
                    "a cam mate needs a `profile` of at least two [angle_deg, lift_mm] rows".into(),
                ));
            }
        },
        _ => {},
    }

    let mate = MateConstraint {
        kind,
        a: a.clone(),
        b: b.clone(),
        offset,
        ratio,
        pitch_radius,
        profile,
        a_is_datum,
        a_point,
        a_axis,
        b_point,
        b_axis,
        ref_a_rot,
        ref_b_rot,
        ref_b_point,
        label_a,
        label_b,
    };
    d.mates_mut().push(mate);
    solve(d, doc, None, None, None)
}

fn connector_list(inst: &assembly::Instance) -> String {
    let names: Vec<&str> = inst.connectors.keys().map(String::as_str).collect();
    if names.is_empty() {
        "none".to_string()
    } else {
        names.join(", ")
    }
}

fn validate_profile(profile: &[[f64; 2]]) -> Result<()> {
    if profile.is_empty() {
        return Ok(());
    }
    if profile.len() < 2 {
        return Err(Error::Invalid(
            "a cam profile needs at least two [angle_deg, lift_mm] rows".into(),
        ));
    }
    for (i, row) in profile.iter().enumerate() {
        if !row[0].is_finite() || !row[1].is_finite() {
            return Err(Error::Invalid(
                "cam profile rows must be finite [angle_deg, lift_mm] pairs".into(),
            ));
        }
        if i > 0 && row[0] <= profile[i - 1][0] {
            return Err(Error::Invalid(
                "cam profile angles must be strictly ascending".into(),
            ));
        }
    }
    let span = profile[profile.len() - 1][0] - profile[0][0];
    if span > 360.0 + 1e-9 {
        return Err(Error::Invalid(
            "a cam profile may span at most 360 degrees (the table wraps)".into(),
        ));
    }
    Ok(())
}

/// Linear, periodic cam lift lookup: `angle_deg` wraps into the table.
fn cam_lift(profile: &[[f64; 2]], angle_deg: f64) -> f64 {
    if profile.len() < 2 {
        return 0.0;
    }
    let a = angle_deg.rem_euclid(360.0);
    let first = profile[0];
    let last = profile[profile.len() - 1];
    let between = |p: [f64; 2], q: [f64; 2], t: f64| p[1] + (q[1] - p[1]) * t;
    if a < first[0] {
        let start = [last[0] - 360.0, last[1]];
        let t = (a - start[0]) / (first[0] - start[0]);
        return between(start, first, t);
    }
    if a > last[0] {
        let end = [first[0] + 360.0, first[1]];
        let t = (a - last[0]) / (end[0] - last[0]);
        return between(last, end, t);
    }
    for pair in profile.windows(2) {
        let (p, q) = (pair[0], pair[1]);
        if a >= p[0] && a <= q[0] {
            let span = q[0] - p[0];
            let t = if span <= 0.0 { 0.0 } else { (a - p[0]) / span };
            return between(p, q, t);
        }
    }
    last[1]
}

/// One instance in the solve: its starting pose and where its six variables
/// live. `base == usize::MAX` for a grounded body.
struct Body {
    instance: u64,
    name: String,
    t0: Vec3,
    q0: Quat,
    scale: f64,
    grounded: bool,
    base: usize,
}

struct System {
    bodies: Vec<Body>,
    mates: Vec<MateConstraint>,
    /// Participating instances not grounded.
    variables: usize,
    free_names: Vec<String>,
    grounded_names: Vec<String>,
}

fn system(d: &Document) -> Result<System> {
    let mates: Vec<MateConstraint> = d.mates().to_vec();
    let mut participants: BTreeSet<u64> = BTreeSet::new();
    let mut appears_as_a: BTreeSet<u64> = BTreeSet::new();
    let mut appears_as_b: BTreeSet<u64> = BTreeSet::new();
    let mut has_datum = false;
    for m in &mates {
        if m.a_is_datum {
            has_datum = true;
        } else {
            participants.insert(m.a.instance);
            appears_as_a.insert(m.a.instance);
        }
        participants.insert(m.b.instance);
        appears_as_b.insert(m.b.instance);
    }

    // Ground: an explicit `ground_instance` wins; otherwise an instance used
    // as the fixed side but never as the moving side is the base. With no
    // datum to anchor the set, ground the lowest instance id as a last resort
    // so the system cannot float (and cannot spin freely).
    let mut grounded: BTreeMap<u64, bool> = BTreeMap::new();
    for id in &participants {
        let inst = d.instances().get(id).ok_or_else(|| {
            Error::Invalid(format!(
                "mate references unknown instance {id} (hint: add_instance returns the id)"
            ))
        })?;
        let implicit = appears_as_a.contains(id) && !appears_as_b.contains(id);
        grounded.insert(*id, inst.ground_override.unwrap_or(implicit));
    }
    if !has_datum && !grounded.values().any(|g| *g) {
        if let Some(first) = participants.iter().next() {
            grounded.insert(*first, true);
        }
    }

    let mut bodies = Vec::with_capacity(participants.len());
    let mut variables = 0usize;
    for id in &participants {
        let inst = d.instances().get(id).ok_or_else(|| {
            Error::Invalid(format!(
                "mate references unknown instance {id} (hint: add_instance returns the id)"
            ))
        })?;
        let is_grounded = grounded.get(id).copied().unwrap_or(false);
        let base = if is_grounded {
            usize::MAX
        } else {
            let b = variables;
            variables += 6;
            b
        };
        bodies.push(Body {
            instance: *id,
            name: inst.name.clone(),
            t0: inst.translation,
            q0: Quat::from_euler_xyz_deg(inst.rotation_deg),
            scale: inst.scale,
            grounded: is_grounded,
            base,
        });
    }

    let mut free_names: Vec<String> = d
        .instances()
        .values()
        .filter(|i| !participants.contains(&i.id))
        .map(|i| i.name.clone())
        .collect();
    free_names.sort();
    let mut grounded_names: Vec<String> = bodies
        .iter()
        .filter(|b| b.grounded)
        .map(|b| b.name.clone())
        .collect();
    grounded_names.sort();

    Ok(System { bodies, mates, variables, free_names, grounded_names })
}

fn pose(body: &Body, x: &[f64]) -> (Vec3, Quat) {
    if body.grounded || body.base == usize::MAX {
        return (body.t0, body.q0);
    }
    let o = body.base;
    let t = [body.t0[0] + x[o], body.t0[1] + x[o + 1], body.t0[2] + x[o + 2]];
    let q = Quat::from_rotvec([x[o + 3], x[o + 4], x[o + 5]]).mul(body.q0);
    (t, q)
}

fn world_point(body: &Body, local: Vec3, q: Quat, t: Vec3) -> Vec3 {
    add(t, q.rotate(mul(local, body.scale)))
}

fn residuals(system: &System, x: &[f64]) -> Vec<f64> {
    let mut r = Vec::new();
    for m in &system.mates {
        let body_b = &system.bodies[system
            .bodies
            .iter()
            .position(|b| b.instance == m.b.instance)
            .expect("participant body exists")];
        let (tb, qb) = pose(body_b, x);
        let pb = world_point(body_b, m.b_point, qb, tb);
        let nb = m.b_axis.map(|a| normalize(qb.rotate(a)));

        let (pa, na) = if m.a_is_datum {
            (m.a_point, m.a_axis.map(normalize))
        } else {
            let body_a = &system.bodies[system
                .bodies
                .iter()
                .position(|b| b.instance == m.a.instance)
                .expect("participant body exists")];
            let (ta, qa) = pose(body_a, x);
            (
                world_point(body_a, m.a_point, qa, ta),
                m.a_axis.map(|a| normalize(qa.rotate(a))),
            )
        };

        match m.kind {
            MateKind::Coincident => {
                for k in 0..3 {
                    r.push(pb[k] - pa[k]);
                }
                if let (Some(na), Some(nb)) = (na, nb) {
                    for k in 0..3 {
                        r.push(na[k] + nb[k]);
                    }
                }
            },
            MateKind::Distance => {
                let axis = na.expect("distance needs a's axis");
                for k in 0..3 {
                    r.push(pb[k] - (pa[k] + axis[k] * m.offset));
                }
                if let Some(nb) = nb {
                    for k in 0..3 {
                        r.push(axis[k] + nb[k]);
                    }
                }
            },
            MateKind::Parallel => {
                let (na, nb) = (na.expect("parallel needs a's axis"), nb.expect("parallel needs b's axis"));
                let c = cross(na, nb);
                r.extend_from_slice(&c);
            },
            MateKind::Angle => {
                let (na, nb) = (na.expect("angle needs a's axis"), nb.expect("angle needs b's axis"));
                r.push(dot(na, nb) - m.offset.to_radians().cos());
            },
            MateKind::Gear => {
                let (na, nb) = (na.expect("gear needs a's axis"), nb.expect("gear needs b's axis"));
                let c = cross(na, nb);
                r.extend_from_slice(&c);
                let angle_a = q_a_angle(system, m, x, na);
                let angle_b = q_b_angle(system, m, x, nb);
                r.push(angle_b - m.ratio * angle_a);
            },
            MateKind::Rack => {
                let (na, nb) = (na.expect("rack needs a's axis"), nb.expect("rack needs b's axis"));
                r.push(dot(na, nb));
                push_orientation_residual(m, qb, &mut r);
                let angle_a = q_a_angle(system, m, x, na);
                let displacement = dot(sub(pb, m.ref_b_point), nb);
                r.push(displacement - m.pitch_radius.unwrap_or(0.0) * angle_a);
            },
            MateKind::Cam => {
                let (na, nb) = (na.expect("cam needs a's axis"), nb.expect("cam needs b's axis"));
                r.push(dot(na, nb));
                push_orientation_residual(m, qb, &mut r);
                let angle_a = q_a_angle(system, m, x, na).to_degrees();
                let lift = cam_lift(&m.profile, angle_a);
                let displacement = dot(sub(pb, m.ref_b_point), nb);
                r.push(displacement - (m.offset + lift));
            },
        }
    }
    r
}

fn q_a_angle(system: &System, m: &MateConstraint, x: &[f64], axis: Vec3) -> f64 {
    let body = &system.bodies[system
        .bodies
        .iter()
        .position(|b| b.instance == m.a.instance)
        .expect("participant body exists")];
    pose(body, x).1.angle_since(m.ref_a_rot, axis)
}

fn q_b_angle(system: &System, m: &MateConstraint, x: &[f64], axis: Vec3) -> f64 {
    let body = &system.bodies[system
        .bodies
        .iter()
        .position(|b| b.instance == m.b.instance)
        .expect("participant body exists")];
    pose(body, x).1.angle_since(m.ref_b_rot, axis)
}

/// Magnitude of the orientation change since the reference pose, in degrees.
/// Rack and cam followers are held to their registration orientation; this is
/// the reporting form of that residual.
fn orientation_error_deg(q: Quat, reference: Quat) -> f64 {
    q.mul(reference.conj())
        .to_euler_xyz_deg()
        .iter()
        .fold(0.0f64, |m, v| m.max(v.abs()))
}

/// Keep a rack/cam follower's orientation fixed: a rotating follower would
/// contaminate its own travel measurement, and a rack is a translating body.
fn push_orientation_residual(m: &MateConstraint, qb: Quat, r: &mut Vec<f64>) {
    let delta = qb.mul(m.ref_b_rot.conj());
    r.extend_from_slice(&[delta.x, delta.y, delta.z]);
}

/// Fit the system. Returns the report; `get_mates` uses [`report`] instead.
pub(crate) fn solve(
    d: &mut Document,
    doc: DocId,
    max_iterations: Option<usize>,
    tolerance_mm: Option<f64>,
    tolerance_deg: Option<f64>,
) -> Result<CommandResult> {
    let tol_mm = tolerance_mm.unwrap_or(DEFAULT_TOL_MM);
    let tol_deg = tolerance_deg.unwrap_or(DEFAULT_TOL_DEG);
    if !tol_mm.is_finite() || tol_mm <= 0.0 {
        return Err(Error::Invalid("tolerance_mm must be > 0".into()));
    }
    if !tol_deg.is_finite() || tol_deg <= 0.0 {
        return Err(Error::Invalid("tolerance_deg must be > 0".into()));
    }
    let max_iters = max_iterations.unwrap_or(MAX_ITERS);
    if max_iters == 0 {
        return Err(Error::Invalid("max_iterations must be > 0".into()));
    }

    let system = system(d)?;
    let mut x = vec![0.0; system.variables];
    let mut iterations = 0usize;

    if system.variables > 0 && !system.mates.is_empty() {
        // Solve tolerance in the mixed residual units: the tighter of the
        // position tolerance and the angular tolerance (radians).
        let tol = tol_mm.min(tol_deg.to_radians());
        let merit = |x: &[f64]| -> f64 {
            let r = residuals(&system, x);
            let rr: f64 = r.iter().map(|v| v * v).sum();
            let dd: f64 = x.iter().map(|v| v * v).sum();
            rr + MU * dd
        };
        let mut lambda = 1e-9f64;
        for _ in 0..max_iters {
            iterations += 1;
            let r = residuals(&system, &x);
            let norm = r.iter().fold(0.0f64, |m, v| m.max(v.abs()));
            if norm < tol {
                break;
            }
            let j = crate::linalg::numeric_jacobian(
                |v| residuals(&system, v),
                &x,
                system.variables,
                H,
            );
            let jtj = crate::linalg::mat_mul_t(&j);
            let jtr = crate::linalg::mat_t_vec(&j, &r);
            let m0 = merit(&x);
            let mut accepted = false;
            while lambda <= LAMBDA_MAX {
                let mut a = jtj.clone();
                let mut b: Vec<f64> = (0..system.variables).map(|i| -jtr[i] - MU * x[i]).collect();
                for i in 0..system.variables {
                    a[i][i] += lambda * jtj[i][i].abs().max(1e-12) + MU;
                }
                if let Some(delta) = crate::linalg::solve_linear(&mut a, &mut b) {
                    let trial: Vec<f64> = x.iter().zip(&delta).map(|(xi, d)| xi + d).collect();
                    let m1 = merit(&trial);
                    if m1.is_finite() && m1 < m0 {
                        x = trial;
                        lambda = (lambda / 3.0).max(LAMBDA_MIN);
                        accepted = true;
                        break;
                    }
                }
                lambda *= 10.0;
            }
            if !accepted {
                break;
            }
        }
    }

    // Write the solved poses back to the instances. A body whose pose did not
    // change keeps its exact stored placement (no Euler round-trip churn).
    let mut moves = Vec::new();
    for body in &system.bodies {
        if body.grounded {
            continue;
        }
        let (t, q) = pose(body, &x);
        let rotation = q.to_euler_xyz_deg();
        let changed = length(sub(t, body.t0)) > 1e-9
            || (q.mul(body.q0.conj())).w.abs() < 1.0 - 1e-12;
        if !changed {
            continue;
        }
        if let Some(inst) = d.instances_mut().get_mut(&body.instance) {
            inst.translation = t;
            inst.rotation_deg = rotation;
        }
        moves.push(InstanceMove {
            instance: body.instance,
            name: body.name.clone(),
            from: body.t0,
            to: t,
            from_rotation_deg: body.q0.to_euler_xyz_deg(),
            to_rotation_deg: rotation,
        });
        assembly::place_instance(d, body.instance)?;
    }

    let report = build_report(d, doc, &system, Some(&x), iterations, tol_mm, tol_deg, moves)?;
    Ok(CommandResult::MatesReported(report))
}

/// Inspect the mate set without moving anything.
pub(crate) fn report(d: &Document, doc: DocId) -> Result<CommandResult> {
    let system = system(d)?;
    let x = vec![0.0; system.variables];
    let report = build_report(
        d,
        doc,
        &system,
        Some(&x),
        0,
        DEFAULT_TOL_MM,
        DEFAULT_TOL_DEG,
        Vec::new(),
    )?;
    Ok(CommandResult::MatesReported(report))
}

/// Errors for one mate at the given final poses, in their natural units.
fn mate_errors(
    system: &System,
    m: &MateConstraint,
    bodies: &[(Vec3, Quat)],
) -> (f64, f64) {
    let pos_of = |instance: u64| {
        system
            .bodies
            .iter()
            .position(|b| b.instance == instance)
            .map(|i| (i, bodies[i]))
            .expect("participant body exists")
    };
    let (bi, (tb, qb)) = pos_of(m.b.instance);
    let body_b = &system.bodies[bi];
    let pb = world_point(body_b, m.b_point, qb, tb);
    let nb = m.b_axis.map(|a| normalize(qb.rotate(a)));
    let (pa, na) = if m.a_is_datum {
        (m.a_point, m.a_axis.map(normalize))
    } else {
        let (ai, (ta, qa)) = pos_of(m.a.instance);
        (
            world_point(&system.bodies[ai], m.a_point, qa, ta),
            m.a_axis.map(|a| normalize(qa.rotate(a))),
        )
    };
    let angle_between = |a: Vec3, b: Vec3| {
        dot(a, b).clamp(-1.0, 1.0).acos().to_degrees()
    };
    let mut position = 0.0f64;
    let mut angle = 0.0f64;
    match m.kind {
        MateKind::Coincident => {
            position = length(sub(pb, pa));
            if let (Some(na), Some(nb)) = (na, nb) {
                angle = angle_between(nb, mul(na, -1.0));
            }
        },
        MateKind::Distance => {
            let axis = na.expect("distance axis");
            position = length(sub(pb, add(pa, mul(axis, m.offset))));
            if let Some(nb) = nb {
                angle = angle_between(nb, mul(axis, -1.0));
            }
        },
        MateKind::Parallel => {
            if let (Some(na), Some(nb)) = (na, nb) {
                let a = angle_between(na, nb);
                angle = a.min(180.0 - a);
            }
        },
        MateKind::Angle => {
            if let (Some(na), Some(nb)) = (na, nb) {
                angle = (angle_between(na, nb) - m.offset).abs();
            }
        },
        MateKind::Gear => {
            if let (Some(na), Some(nb)) = (na, nb) {
                let a = angle_between(na, nb);
                angle = a.min(180.0 - a);
                let angle_a = bodies[system
                    .bodies
                    .iter()
                    .position(|b| b.instance == m.a.instance)
                    .expect("participant body exists")]
                .1
                .angle_since(m.ref_a_rot, na);
                let angle_b = qb.angle_since(m.ref_b_rot, nb);
                angle = angle.max((angle_b - m.ratio * angle_a).to_degrees().abs());
            }
        },
        MateKind::Rack => {
            if let (Some(na), Some(nb)) = (na, nb) {
                angle = (90.0 - angle_between(na, nb))
                    .abs()
                    .max(orientation_error_deg(qb, m.ref_b_rot));
                let angle_a = bodies[system
                    .bodies
                    .iter()
                    .position(|b| b.instance == m.a.instance)
                    .expect("participant body exists")]
                .1
                .angle_since(m.ref_a_rot, na);
                let displacement = dot(sub(pb, m.ref_b_point), nb);
                position = (displacement - m.pitch_radius.unwrap_or(0.0) * angle_a).abs();
            }
        },
        MateKind::Cam => {
            if let (Some(na), Some(nb)) = (na, nb) {
                angle = (90.0 - angle_between(na, nb))
                    .abs()
                    .max(orientation_error_deg(qb, m.ref_b_rot));
                let angle_a = bodies[system
                    .bodies
                    .iter()
                    .position(|b| b.instance == m.a.instance)
                    .expect("participant body exists")]
                .1
                .angle_since(m.ref_a_rot, na)
                .to_degrees();
                let displacement = dot(sub(pb, m.ref_b_point), nb);
                position = (displacement - (m.offset + cam_lift(&m.profile, angle_a))).abs();
            }
        },
    }
    (position, angle)
}

#[allow(clippy::too_many_arguments)]
fn build_report(
    d: &Document,
    doc: DocId,
    system: &System,
    x: Option<&[f64]>,
    iterations: usize,
    tol_mm: f64,
    tol_deg: f64,
    moves: Vec<InstanceMove>,
) -> Result<MateSystemReport> {
    // Errors are measured from the actual instance poses after a solve (and
    // from the current poses for `get_mates`), so the report is truthful even
    // if Euler extraction rounds the written-back rotation.
    let bodies: Vec<(Vec3, Quat)> = system
        .bodies
        .iter()
        .map(|b| {
            d.instances()
                .get(&b.instance)
                .map(|i| (i.translation, Quat::from_euler_xyz_deg(i.rotation_deg)))
                .unwrap_or((b.t0, b.q0))
        })
        .collect();

    let mut mates = Vec::with_capacity(system.mates.len());
    let mut conflicts = Vec::new();
    for (index, m) in system.mates.iter().enumerate() {
        let (position_error_mm, angle_error_deg) = mate_errors(system, m, &bodies);
        let satisfied = position_error_mm <= tol_mm && angle_error_deg <= tol_deg;
        if !satisfied {
            conflicts.push(index);
        }
        mates.push(MateInfo {
            index,
            kind: m.kind,
            a: m.label_a.clone(),
            b: m.label_b.clone(),
            a_instance: if m.a_is_datum { None } else { Some(m.a.instance) },
            b_instance: m.b.instance,
            offset: m.offset,
            ratio: if m.kind == MateKind::Gear { Some(m.ratio) } else { None },
            pitch_radius: m.pitch_radius,
            profile: if m.kind == MateKind::Cam { m.profile.clone() } else { Vec::new() },
            position_error_mm,
            angle_error_deg,
            satisfied,
        });
    }

    // Rank from the Jacobian at the final point. With no variables (all
    // grounded) every participating instance is pinned.
    let equations = residuals(system, &vec![0.0; system.variables]).len();
    let mut instances = Vec::new();
    let mut dof = 0i64;
    if system.variables == 0 {
        for b in &system.bodies {
            instances.push(InstanceDof {
                instance: b.instance,
                name: b.name.clone(),
                dof: 0,
                grounded: true,
            });
        }
    } else {
        let x0 = vec![0.0; system.variables];
        let at = x.unwrap_or(&x0);
        let j = crate::linalg::numeric_jacobian(
            |v| residuals(system, v),
            at,
            system.variables,
            H,
        );
        let rank = crate::linalg::rank_of(&j, system.variables);
        dof = system.variables as i64 - rank as i64;
        for b in &system.bodies {
            // Per-instance freedom is the local column rank: how many of the
            // body's six freedoms no equation constrains. The report's total
            // `dof` is the global rank answer above.
            let local = if b.grounded {
                0
            } else {
                let cols: Vec<Vec<f64>> = j
                    .iter()
                    .map(|row| row[b.base..b.base + 6].to_vec())
                    .collect();
                6 - crate::linalg::rank_of(&cols, 6) as i64
            };
            instances.push(InstanceDof {
                instance: b.instance,
                name: b.name.clone(),
                dof: local,
                grounded: b.grounded,
            });
        }
    }

    Ok(MateSystemReport {
        doc,
        solved: conflicts.is_empty(),
        dof,
        equations,
        iterations,
        tolerance_mm: tol_mm,
        tolerance_deg: tol_deg,
        grounded: system.grounded_names.clone(),
        instances,
        free: system.free_names.clone(),
        mates,
        conflicts,
        moves,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quaternion_euler_round_trips_and_matches_mat4() {
        for angles in [
            [0.0, 0.0, 0.0],
            [30.0, 0.0, 0.0],
            [0.0, 45.0, 0.0],
            [0.0, 0.0, -80.0],
            [12.0, -35.0, 70.0],
            [-170.0, 20.0, 130.0],
        ] {
            let q = Quat::from_euler_xyz_deg(angles);
            let back = q.to_euler_xyz_deg();
            let again = Quat::from_euler_xyz_deg(back);
            let m1 = q.matrix();
            let m2 = again.matrix();
            for i in 0..3 {
                for j in 0..3 {
                    assert!((m1[i][j] - m2[i][j]).abs() < 1e-9, "{angles:?} -> {back:?}");
                }
            }
            let r = crate::mat4::rotation_xyz_deg(angles);
            for i in 0..3 {
                for j in 0..3 {
                    assert!(
                        (m1[i][j] as f32 - r[j][i]).abs() < 1e-5,
                        "matrix mismatch at {angles:?} [{i}][{j}]"
                    );
                }
            }
        }
    }

    #[test]
    fn cam_lift_interpolates_and_wraps() {
        let profile = vec![[0.0, 0.0], [90.0, 5.0], [270.0, 5.0], [360.0, 0.0]];
        assert!((cam_lift(&profile, 45.0) - 2.5).abs() < 1e-9);
        assert!((cam_lift(&profile, 180.0) - 5.0).abs() < 1e-9);
        assert!((cam_lift(&profile, 315.0) - 2.5).abs() < 1e-9);
        assert!((cam_lift(&profile, 0.0)).abs() < 1e-9);
    }
}
