// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::face_surface` has in this crate, besides all that the crates below have under this name.


use crate::error::{Result, SolidError};
use crate::eval::form;
use crate::eval::sphere;
use crate::eval::Curve as RecordCurve;
use crate::eval::Surface as Record;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::surface::ball_patch::BallPatch;
use crate::surface::from_parameters::square_plane_axis;
use crate::surface::implicit::SupportKind;

pub const OP: &str = "surface::face_surface::face_surface";

/// The kinds a revolution may be, in the order they are tried.
pub const REVOLVED: [SupportKind; 5] = [
    SupportKind::Plane,
    SupportKind::Cylinder,
    SupportKind::Cone,
    SupportKind::Sphere,
    SupportKind::Torus,
];

/// Whether a rational spline is an extruded curve: one direction of degree 1 on two rows (the
/// structure of an extruded circle; the kernel's derivation decides whether it is one).
pub fn extruded(s: &BSplineSurface) -> bool {
    let Some(n) = s.gw_nurb() else { return false };
    let (p, q) = n.degrees();
    let (nu, nv) = (n.rows().count(), n.rows().next().map_or(0, <[_]>::len));
    (q == 1 && nv == 2 && p >= 2) || (p == 1 && nu == 2 && q >= 2)
}

pub const OP_BACK: &str = "surface::face_surface::record_face";

/// A kernel face's surface as the record holds it.
#[derive(Debug, Clone, PartialEq)]
pub struct RecordFace {
    /// What the face is: an analytic or ball-patch label, or the spline itself.
    pub surface: Record,
    /// The NURBS form the face's parameters are on, when it differs from `surface`'s own.
    pub nurbs: Option<Record>,
    /// The face's parameter box in the record's parameters.
    pub domain: [[f64; 2]; 2],
    /// The record's (u, v) of the kernel's: `[su u, sv v]` (a plane's distances along its unit
    /// axes; `[1, 1]` elsewhere, where the record's parameters are the kernel's NURBS's).
    pub scale: [f64; 2],
    /// The record's natural normal (∂S/∂u × ∂S/∂v of the record's parameters) is the
    /// kernel's, the side the face's loops are kept relative to; false where it is the
    /// other side (a plane whose scales have opposite signs), so the loops turn over.
    pub agrees: bool,
}

/// An interior point and unit natural normal of `eval` over `domain`.
pub fn interior_point_and_normal(
    eval: &crate::eval::SurfaceEval,
    domain: [[f64; 2]; 2],
) -> Option<(Vec3, Vec3)> {
    let ([u0, u1], [v0, v1]) = (domain[0], domain[1]);
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite() && u0 < u1 && v0 < v1)
    {
        return None;
    }
    for (fu, fv) in [(0.5, 0.5), (0.37, 0.43), (0.63, 0.57), (0.25, 0.75)] {
        let u = u0 + (u1 - u0) * fu;
        let v = v0 + (v1 - v0) * fv;
        if let Some((pt, su, sv)) = eval.derivs(u, v) {
            if pt.x.is_finite() && pt.y.is_finite() && pt.z.is_finite() {
                if let Ok(n) = su.cross(sv).unitize() {
                    return Some((pt, n));
                }
            }
        }
    }
    None
}

/// Revolution frame with its origin beside the profile, its axis oriented deterministically,
/// and its meridian rotated into a deterministic half-plane fixed solely by the axis.
pub fn canonical_revolution(
    raw_origin: Vec3,
    raw_axis: Vec3,
    profile: &RecordCurve,
) -> Option<(Vec3, Vec3, RecordCurve)> {
    let mut axis = raw_axis.unitize().ok()?;
    for c in [axis.x, axis.y, axis.z] {
        if c.abs() > 1e-9 {
            if c < 0.0 {
                axis = -axis;
            }
            break;
        }
    }
    // Keep the axis origin beside the profile. Moving it towards the world origin
    // makes the radial subtraction cancel two large axial vectors for a small,
    // distant part. Translation along an axis does not change its revolution.
    let origin = raw_origin;
    let seed = if axis.x.abs() < 0.9 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let x_ref = (seed - axis * seed.dot(axis)).unitize().ok()?;
    let meridian = meridian_direction(origin, axis, profile)?;
    let y_m = axis.cross(meridian);
    let y_ref = axis.cross(x_ref);
    let rot_vec = |v: Vec3| x_ref * v.dot(meridian) + y_ref * v.dot(y_m) + axis * v.dot(axis);
    let rot_pt = |p: Vec3| origin + rot_vec(p - origin);
    let canonical = transform_record_curve(profile, &rot_pt, &rot_vec)?;
    Some((origin, axis, canonical))
}

/// Unit radial direction of `profile`'s meridian plane about `(origin, axis)`.
#[allow(clippy::neg_cmp_op_on_partial_ord)] // NaN-refusing guards
pub fn meridian_direction(origin: Vec3, axis: Vec3, profile: &RecordCurve) -> Option<Vec3> {
    let mut best = Vec3::new(0.0, 0.0, 0.0);
    let mut best_sq = 0.0_f64;
    let mut offer = |p: [f64; 3]| {
        let d = Vec3::new(p[0], p[1], p[2]) - origin;
        let r = d - axis * d.dot(axis);
        let sq = r.length_squared();
        if sq.is_finite() && sq > best_sq {
            best = r;
            best_sq = sq;
        }
    };
    match profile {
        RecordCurve::Line { start, end } => {
            offer(*start);
            offer(*end);
        }
        RecordCurve::Circle { frame, radius } => {
            offer(frame.origin);
            let o = Vec3::new(frame.origin[0], frame.origin[1], frame.origin[2]);
            let x = Vec3::new(frame.x_axis[0], frame.x_axis[1], frame.x_axis[2]);
            let y = Vec3::new(frame.y_axis[0], frame.y_axis[1], frame.y_axis[2]);
            for q in [
                o + x * *radius,
                o - x * *radius,
                o + y * *radius,
                o - y * *radius,
            ] {
                offer([q.x, q.y, q.z]);
            }
        }
        RecordCurve::Ellipse { frame, radii } => {
            offer(frame.origin);
            let o = Vec3::new(frame.origin[0], frame.origin[1], frame.origin[2]);
            let x = Vec3::new(frame.x_axis[0], frame.x_axis[1], frame.x_axis[2]);
            let y = Vec3::new(frame.y_axis[0], frame.y_axis[1], frame.y_axis[2]);
            for q in [
                o + x * radii[0],
                o - x * radii[0],
                o + y * radii[1],
                o - y * radii[1],
            ] {
                offer([q.x, q.y, q.z]);
            }
        }
        RecordCurve::Polyline { points } | RecordCurve::Spline { points, .. } => {
            for &p in points {
                offer(p);
            }
        }
        RecordCurve::RationalSpline { homogeneous, .. } => {
            for &h in homogeneous {
                if !(h[3].is_finite() && h[3] > 0.0) {
                    return None;
                }
                offer([h[0] / h[3], h[1] / h[3], h[2] / h[3]]);
            }
        }
        RecordCurve::SurfaceIntersection { .. } => return None,
    }
    if !(best_sq > 1e-18) {
        return None;
    }
    best.unitize().ok()
}

/// Apply a rigid point/vector map to a record curve.
pub fn transform_record_curve(
    curve: &RecordCurve,
    map_pt: &impl Fn(Vec3) -> Vec3,
    map_vec: &impl Fn(Vec3) -> Vec3,
) -> Option<RecordCurve> {
    let pt = |a: [f64; 3]| -> [f64; 3] {
        let p = map_pt(Vec3::new(a[0], a[1], a[2]));
        [p.x, p.y, p.z]
    };
    let vec = |a: [f64; 3]| -> [f64; 3] {
        let v = map_vec(Vec3::new(a[0], a[1], a[2]));
        [v.x, v.y, v.z]
    };
    let frame = |f: &crate::eval::Frame| crate::eval::Frame {
        origin: pt(f.origin),
        x_axis: vec(f.x_axis),
        y_axis: vec(f.y_axis),
    };
    Some(match curve {
        RecordCurve::Line { start, end } => RecordCurve::Line {
            start: pt(*start),
            end: pt(*end),
        },
        RecordCurve::Circle { frame: f, radius } => RecordCurve::Circle {
            frame: frame(f),
            radius: *radius,
        },
        RecordCurve::Ellipse { frame: f, radii } => RecordCurve::Ellipse {
            frame: frame(f),
            radii: *radii,
        },
        RecordCurve::Polyline { points } => RecordCurve::Polyline {
            points: points.iter().map(|&p| pt(p)).collect(),
        },
        RecordCurve::Spline { knots, points } => RecordCurve::Spline {
            knots: knots.clone(),
            points: points.iter().map(|&p| pt(p)).collect(),
        },
        RecordCurve::RationalSpline { knots, homogeneous } => {
            let out = homogeneous
                .iter()
                .map(|&h| {
                    let w = h[3];
                    (w.is_finite() && w > 0.0).then(|| {
                        let p = map_pt(Vec3::new(h[0] / w, h[1] / w, h[2] / w));
                        [p.x * w, p.y * w, p.z * w, w]
                    })
                })
                .collect::<Option<Vec<[f64; 4]>>>()?;
            RecordCurve::RationalSpline {
                knots: knots.clone(),
                homogeneous: out,
            }
        }
        RecordCurve::SurfaceIntersection { .. } => return None,
    })
}

/// The most knot spans along u of one piece of a form that winds ([`wound_label`]): the four
/// quarters of a turn, which [`form::wound_surface`] gives one span each.
pub const TURN_SPANS: usize = 4;

fn knot_runs(knots: &[f64]) -> Vec<(usize, usize)> {
    let mut runs: Vec<(usize, usize)> = Vec::new();
    for (i, t) in knots.iter().enumerate() {
        match (runs.last_mut(), i.checked_sub(1).and_then(|j| knots.get(j))) {
            (Some((_, n)), Some(before)) if before == t => *n += 1,
            _ => runs.push((i, 1)),
        }
    }
    runs
}

#[allow(clippy::neg_cmp_op_on_partial_ord)] // NaN-refusing guards
pub fn continuous_knots(knots: &[f64], n_ctrl: usize) -> bool {
    let Some(degree) = knots
        .len()
        .checked_sub(n_ctrl)
        .and_then(|d| d.checked_sub(1))
    else {
        return false;
    };
    if degree == 0
        || knots.iter().any(|k| !k.is_finite())
        || knots
            .iter()
            .zip(knots.iter().skip(1))
            .any(|(a, b)| !(a <= b))
    {
        return false;
    }
    let runs = knot_runs(knots);
    if runs.len() < 2 {
        return false;
    }
    let last_run = runs.len().saturating_sub(1);
    runs.get(1..last_run)
        .is_some_and(|mid| mid.iter().all(|(_, n)| *n <= degree))
}

pub fn transpose_rational_spline(nurbs: &Record) -> Option<Record> {
    let Record::RationalSpline {
        u_knots,
        v_knots,
        homogeneous,
    } = nurbs
    else {
        return None;
    };
    let nu = homogeneous.len();
    let nv = homogeneous.first()?.len();
    if nu == 0 || nv == 0 || homogeneous.iter().any(|r| r.len() != nv) {
        return None;
    }
    let mut transposed = Vec::new();
    for j in 0..nv {
        let mut row = Vec::new();
        for r in homogeneous {
            row.push(*r.get(j)?);
        }
        transposed.push(row);
    }
    Some(Record::RationalSpline {
        u_knots: v_knots.clone(),
        v_knots: u_knots.clone(),
        homogeneous: transposed,
    })
}

fn u_slice_piece(
    u_knots: &[f64],
    v_knots: &[f64],
    homogeneous: &[Vec<[f64; 4]>],
    runs: &[(usize, usize)],
    degree: usize,
    from: usize,
    to: usize,
    v: [f64; 2],
) -> Option<(Record, [[f64; 2]; 2])> {
    let (&(i0, n0), &(i1, n1)) = (runs.get(from)?, runs.get(to)?);
    if n0 < degree || n1 < degree {
        return None;
    }
    let (t0, t1) = (*u_knots.get(i0)?, *u_knots.get(i1)?);
    let inner = u_knots.get(i0 + n0 - degree..i1 + degree)?;
    let mut knots = Vec::new();
    knots.push(t0);
    knots.extend_from_slice(inner);
    knots.push(t1);
    let rows = homogeneous.get(i0 + n0 - degree - 1..i1)?;
    Some((
        Record::RationalSpline {
            u_knots: knots,
            v_knots: v_knots.to_vec(),
            homogeneous: rows.to_vec(),
        },
        [[t0, t1], v],
    ))
}

pub fn u_prefix_piece(
    nurbs: &Record,
    v: [f64; 2],
    max_spans: usize,
) -> Option<(Record, [[f64; 2]; 2])> {
    let Record::RationalSpline {
        u_knots,
        v_knots,
        homogeneous,
    } = nurbs
    else {
        return None;
    };
    let degree = u_knots
        .len()
        .checked_sub(homogeneous.len())?
        .checked_sub(1)?;
    if degree == 0 {
        return None;
    }
    let runs = knot_runs(u_knots);
    let spans = runs.len().checked_sub(1)?;
    let clamped = |r: Option<&(usize, usize)>| r.is_some_and(|(_, n)| *n == degree + 1);
    if spans == 0 || !clamped(runs.first()) || !clamped(runs.last()) {
        return None;
    }
    let to = max_spans.min(spans);
    u_slice_piece(u_knots, v_knots, homogeneous, &runs, degree, 0, to, v)
}

/// The pieces of a spline record cut along u after every [`TURN_SPANS`] knot spans, each with
/// its box (`v` as given): `None` for a record that is not a clamped rational spline, for one
/// of [`TURN_SPANS`] spans or fewer, and where a cut falls on a knot the form is smooth across
/// (a knot of fewer than its degree). At a knot of the degree's multiplicity the form is two
/// forms that share one row of control points, so a piece is a slice of the knots and of the
/// rows: nothing is computed, and every piece is the form itself over its spans.
pub fn turn_pieces(nurbs: &Record, v: [f64; 2]) -> Option<Vec<(Record, [[f64; 2]; 2])>> {
    let Record::RationalSpline {
        u_knots,
        v_knots,
        homogeneous,
    } = nurbs
    else {
        return None;
    };
    let degree = u_knots
        .len()
        .checked_sub(homogeneous.len())?
        .checked_sub(1)?;
    if degree == 0 {
        return None;
    }
    let runs = knot_runs(u_knots);
    let spans = runs.len().checked_sub(1)?;
    let clamped = |r: Option<&(usize, usize)>| r.is_some_and(|(_, n)| *n == degree + 1);
    if spans <= TURN_SPANS || !clamped(runs.first()) || !clamped(runs.last()) {
        return None;
    }
    let mut pieces = Vec::new();
    let mut from = 0;
    while from < spans {
        let to = (from + TURN_SPANS).min(spans);
        pieces.push(u_slice_piece(
            u_knots,
            v_knots,
            homogeneous,
            &runs,
            degree,
            from,
            to,
            v,
        )?);
        from = to;
    }
    Some(pieces)
}

/// A B-spline surface's NURBS as the record's spline (every weight 1) or rational spline
/// (homogeneous points copied as NLib holds them), rows along u.
///
/// # Errors
///
/// `InvalidInput` for a B-spline surface without its NURB.
pub fn spline_record(s: &BSplineSurface) -> Result<Record> {
    use crate::nurbs::math::NOW;
    let nurb = s
        .gw_nurb()
        .ok_or_else(|| SolidError::invalid_input(OP_BACK, "a B-spline without its NURB"))?;
    let (u_knots, v_knots) = (nurb.u_knots().to_vec(), nurb.v_knots().to_vec());
    let polynomial = nurb.rows().flatten().all(|p| p.w == NOW || p.w == 1.0);
    Ok(if polynomial {
        Record::Spline {
            u_knots,
            v_knots,
            points: nurb
                .rows()
                .map(|r| r.iter().map(|p| [p.x, p.y, p.z]).collect())
                .collect(),
        }
    } else {
        Record::RationalSpline {
            u_knots,
            v_knots,
            homogeneous: nurb
                .rows()
                .map(|r| {
                    r.iter()
                        .map(|p| [p.x, p.y, p.z, if p.w == NOW { 1.0 } else { p.w }])
                        .collect()
                })
                .collect(),
        }
    })
}
