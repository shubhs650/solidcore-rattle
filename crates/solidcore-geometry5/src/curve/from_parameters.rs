// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::from_parameters` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

 // NaN-refusing tests

use crate::math::det;
use std::borrow::Cow;
use crate::curve::ellipse::p2::foot_angle;
use crate::curve::ellipse::EllipseOptions;
use crate::curve::line::Line;
use crate::error::{Result, SolidError};
use crate::eval::{Curve as Record, Curve2 as Record2, Frame};
use crate::geom::axis2_placement::{axes_are_orthonormal, Axis2Placement};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::tol::scaled_zero2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::nurbs_crv::drop_empty_basis;
#[cfg(feature = "test-support")]
use crate::surface::implicit::curve_on_quadrics;
use crate::surface::implicit::{conic_turn, curve_on_quadrics_with_constants, QuadricEquation};

pub const OP: &str = "curve::from_parameters::from_parameters";
pub const OP_TRIM: &str = "curve::from_parameters::uv_trim";
pub const OP_BACK: &str = "curve::from_parameters::record_of";

/// A conic's angle within this many degrees of a quarter turn is that quarter turn
/// (`SnapSMLibAngularBoundaryDeg`): the kernel's conics and their faces meet on the quarter
/// grid, and a record's radians converted to degrees round off it.
const QUARTER_SNAP_DEG: f64 = 1.0e-9;

/// The largest edge or vertex tolerance a body may carry, mm (the flat B-rep import's limit).
pub const MAX_TOLERANCE: f64 = 1.0;

/// The kernel's zone tolerance of an entity whose intersection tolerance is `tolerance`: half
/// of it (`XSectTol3d / 2`, as `SmBrepData` holds it).
#[must_use]
pub fn zone_tolerance(tolerance: f64) -> f64 {
    tolerance / 2.0
}

/// The kernel's approximation tolerance of a body whose intersection tolerance is
/// `tolerance`: a quarter of it.
#[must_use]
pub fn approx_tolerance(tolerance: f64) -> f64 {
    tolerance / 4.0
}

/// The record's parameter of the kernel's parameter `t` on the curve [`from_parameters`] makes
/// of `record` over `interval`, where `at` is the kernel curve's point at `t`: the inverse of its
/// map. On a circle or ellipse the kernel's conic is a rational quadratic, whose parameter in
/// degrees is not the angle, so the record's parameter is the angle of `at` on the record's frame
/// (on a circle `atan2(y / r, x / r)`, the angle the record evaluates `at` at; on an ellipse the
/// angle of `at`'s nearest point, [`foot_angle`], which is that angle for a point of the curve
/// and does not move it along the curve for a point a rounding off it), taken in the turn of the
/// interval: the whole turn nearest `t` in radians, moved back by the turns [`from_parameters`]
/// moved the interval by (the two differ by less than a quarter turn). On the other kinds `t`
/// itself.
#[must_use]
pub fn record_parameter(record: &Record, interval: [f64; 2], t: f64, at: Point3) -> f64 {
    use core::f64::consts::TAU;
    let (frame, rx, ry) = match record {
        Record::Circle { frame, radius } => (frame, *radius, *radius),
        Record::Ellipse { frame, radii } => (frame, radii[0], radii[1]),
        _ => return t,
    };
    let [lo, _] = interval;
    let [moved, _] = turned(interval);
    let near = t.to_radians() + (lo - moved);
    let d = at - p3(frame.origin);
    let (dx, dy) = (d.dot(p3(frame.x_axis)), d.dot(p3(frame.y_axis)));
    let angle = foot_angle(dx, dy, rx, ry, det::atan2(dy / ry, dx / rx));
    angle + TAU * ((near - angle) / TAU).round()
}

/// The record parameter `t` on `interval`, as the kernel classifies a parameter against an
/// interval (`SmExtent1d::ClassifyPoint` at its default tolerance, `EFF_ZERO`): inside as it is,
/// on an end moved onto that end (a solve's rounding past it), outside `None`.
#[must_use]
pub fn on_interval(interval: [f64; 2], t: f64) -> Option<f64> {
    match Extent1d::from_min_max(interval[0], interval[1]).classify_point(t, EFF_ZERO) {
        ExtentPointType::Start | ExtentPointType::Both => Some(interval[0]),
        ExtentPointType::End => Some(interval[1]),
        ExtentPointType::Inside => Some(t),
        ExtentPointType::Outside | ExtentPointType::Unknown => None,
    }
}

/// The intersection tolerance of an entity whose zone tolerance is `zone`: twice it, the
/// inverse of [`zone_tolerance`].
#[must_use]
pub fn intersection_tolerance(zone: f64) -> f64 {
    2.0 * zone
}

/// An edge's curve as the record holds it: what it is (`curve`), the NURBS form its parameter
/// is on when that differs from `curve`'s own (`nurbs`), and the edge's interval in the
/// record's parameter.
#[derive(Debug, Clone, PartialEq)]
pub struct RecordCurve {
    /// What the edge is: a line, circle or ellipse label, or the spline itself.
    pub curve: Record,
    /// The NURBS form of a circle or ellipse, the parameter `interval` and the pcurves are on.
    pub nurbs: Option<Record>,
    /// The edge's interval in the record's parameter.
    pub interval: [f64; 2],
}

/// A B-spline curve's NURBS as the record's spline (every weight 1) or rational spline
/// (homogeneous points copied as NLib holds them), without the control points whose basis
/// function has no support ([`drop_empty_basis`]): the kernel's knot fix-up can leave a knot
/// more than degree + 1 times, which no B-spline has and the record refuses; the curve is
/// the same on its domain.
pub fn spline_record(c: &BSplineCurve) -> Result<Record> {
    let mut nurb = c
        .gw_nurb()
        .ok_or_else(|| SolidError::invalid_input(OP_BACK, "a B-spline without its NURB"))?
        .clone();
    drop_empty_basis(&mut nurb);
    let knots = nurb.knots().to_vec();
    let polynomial = nurb.cpts().iter().all(|p| p.w == NOW || p.w == 1.0);
    Ok(if polynomial {
        Record::Spline {
            knots,
            points: nurb.cpts().iter().map(|p| [p.x, p.y, p.z]).collect(),
        }
    } else {
        Record::RationalSpline {
            knots,
            homogeneous: nurb
                .cpts()
                .iter()
                .map(|p| {
                    let w = if p.w == NOW { 1.0 } else { p.w };
                    [p.x, p.y, p.z, w]
                })
                .collect(),
        }
    })
}

pub fn p3(a: [f64; 3]) -> Point3 {
    Point3::new(a[0], a[1], a[2])
}

/// A record frame's origin and axes, the axes checked unit and square to rounding.
pub fn axes(f: &Frame) -> Result<(Point3, Vec3, Vec3)> {
    let (x, y) = (p3(f.x_axis), p3(f.y_axis));
    if !axes_are_orthonormal(x, y) {
        return Err(SolidError::invalid_input(
            OP,
            "the frame's axes are not unit and square",
        ));
    }
    Ok((p3(f.origin), x, y))
}

/// Whether `nurbs` lies on the plane and the sphere or elliptic cylinder of a conic
/// ([`quadrics`]), to the rounding of checking it ([`curve_on_quadrics_with_constants`]). Each
/// quadric's constant counts at the size of the terms it is computed from (`|n_i o_i|` summed;
/// `|o|^2 + r^2`, or `|o_i a_ij o_j|` summed and 1): the constant cancels to far below that
/// rounding, and that of the form's points built from the centre, when the conic passes near
/// the world origin (#3384).
///
/// # Errors
///
/// Those of [`curve_on_quadrics_with_constants`].
pub fn on_conic(
    nurbs: &BSplineCurve,
    o: Point3,
    x: Vec3,
    y: Vec3,
    rx: f64,
    ry: f64,
    circle: bool,
) -> Result<bool> {
    let q = quadrics(o, x, y, rx, ry, circle);
    let oa = [o.x, o.y, o.z];
    let plane = q[0]
        .1
        .iter()
        .zip(oa)
        .map(|(b, p)| 2.0 * (b * p).abs())
        .sum::<f64>();
    let (a, _, _) = q[1];
    let form = a
        .iter()
        .zip(oa)
        .map(|(row, p)| {
            row.iter()
                .zip(oa)
                .map(|(aij, q)| (p * aij * q).abs())
                .sum::<f64>()
        })
        .sum::<f64>();
    let shape = form + if circle { rx * rx } else { 1.0 };
    curve_on_quadrics_with_constants(nurbs, &q, [plane, shape])
}

/// The plane of a conic and its sphere (a circle) or elliptic cylinder (an ellipse), as
/// quadrics `X.A.X + 2 b.X + c = 0`.
pub fn quadrics(o: Point3, x: Vec3, y: Vec3, rx: f64, ry: f64, circle: bool) -> [QuadricEquation; 2] {
    let n = x.cross(y);
    let oa = [o.x, o.y, o.z];
    let plane: QuadricEquation = ([[0.0; 3]; 3], [0.5 * n.x, 0.5 * n.y, 0.5 * n.z], -n.dot(o));
    if circle {
        let a = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let c = o.dot(o) - rx * rx;
        return [plane, (a, [-o.x, -o.y, -o.z], c)];
    }
    let (xa, ya) = ([x.x, x.y, x.z], [y.x, y.y, y.z]);
    let (sx, sy) = (1.0 / (rx * rx), 1.0 / (ry * ry));
    let mut a = [[0.0; 3]; 3];
    for ((row, xi), yi) in a.iter_mut().zip(xa).zip(ya) {
        for ((aij, xj), yj) in row.iter_mut().zip(xa).zip(ya) {
            *aij = sx * xi * xj + sy * yi * yj;
        }
    }
    let ao = a.map(|row| row.iter().zip(oa).map(|(p, q)| p * q).sum::<f64>());
    let c = oa.iter().zip(ao).map(|(p, q)| p * q).sum::<f64>() - 1.0;
    [plane, (a, [-ao[0], -ao[1], -ao[2]], c)]
}

/// The angles, degrees, of a conic's NURBS form from its start to its end about the frame's z
/// (`ConicDomainOfNurbs`): its start's angle and the angle it turns, certified anticlockwise
/// segment by segment from its Bernstein coefficients ([`conic_turn`]). The start is its nearest
/// point's angle ([`foot_angle`]); the turn is read in the affine frame, so on a very eccentric
/// ellipse the end keeps that reading's rounding along the curve (`Ellipse::new` re-derives the
/// ends from the form). A form turning back
/// anywhere, or more than a whole turn (past [`QUARTER_SNAP_DEG`]), is `None`; a form turning
/// a whole turn to that snap is the whole turn.
///
/// # Errors
///
/// Those of [`conic_turn`] and of evaluating the form's start.
pub fn form_angles(
    nurbs: &BSplineCurve,
    o: Point3,
    x: Vec3,
    y: Vec3,
    rx: f64,
    ry: f64,
) -> Result<Option<Extent1d>> {
    let d = nurbs.evaluate_point(nurbs.natural_interval().min())? - o;
    let (dx, dy) = (d.dot(x), d.dot(y));
    let a0 = foot_angle(dx, dy, rx, ry, det::atan2(dy / ry, dx / rx)).to_degrees();
    let Some(mut sweep) = conic_turn(nurbs, o, x, y, rx, ry)? else {
        return Ok(None);
    };
    if (sweep - 360.0).abs() <= QUARTER_SNAP_DEG {
        sweep = 360.0;
    }
    if !(sweep > 0.0 && sweep <= 360.0) {
        return Ok(None);
    }
    Ok(Some(if a0 + sweep > 360.0 {
        Extent1d::from_raw(a0 - 360.0, a0 - 360.0 + sweep)
    } else {
        Extent1d::from_raw(a0, a0 + sweep)
    }))
}

/// Radians to the kernel's degrees, snapped onto a quarter turn within [`QUARTER_SNAP_DEG`].
pub fn degrees(radians: f64) -> f64 {
    let d = radians.to_degrees();
    for quarter in -4..=4 {
        let boundary = 90.0 * f64::from(quarter);
        if (d - boundary).abs() <= QUARTER_SNAP_DEG {
            return boundary;
        }
    }
    d
}

/// An arc's interval (radians) a whole number of turns moved into `[-2 pi, 2 pi]`.
pub fn turned([lo, hi]: [f64; 2]) -> [f64; 2] {
    use core::f64::consts::TAU;
    let shift = if hi > TAU {
        -TAU * ((hi - TAU) / TAU).ceil()
    } else if lo < -TAU {
        TAU * ((-TAU - lo) / TAU).ceil()
    } else {
        0.0
    };
    [lo + shift, hi + shift]
}

/// A B-spline of `dim` 2 or 3 from its knots and homogeneous rows `(w x, w y, w z, w)` (`z`
/// [`NOZ`] in 2D): polynomial (`w = NOW`, matching `BSplineCurve::create_canonical`) when
/// `rational` is `false`, rational with the given weights when `true`. Filled directly when its
/// knots are clamped, else clamped to its domain by the kernel's canonical constructor.
pub fn spline(
    knots: &[f64],
    rows: &[[f64; 4]],
    dim: u64,
    rational: bool,
    op: &'static str,
) -> Result<BSplineCurve> {
    let bad = |reason: &'static str| SolidError::invalid_input(op, reason);
    let n = rows.len();
    let degree = knots
        .len()
        .checked_sub(n + 1)
        .filter(|d| *d >= 1)
        .ok_or_else(|| bad("the knots do not fit the points"))?;
    if rows.iter().any(|&[x, y, z, w]| {
        !(x.is_finite() && y.is_finite() && (z.is_finite() || z == NOZ) && w.is_finite() && w > 0.0)
    }) {
        return Err(bad("a point is not finite or a weight not positive"));
    }
    if !knots.iter().all(|t| t.is_finite()) {
        return Err(bad("a knot is not finite"));
    }
    if is_clamped(knots, degree) {
        let pw: Vec<CPoint> = rows
            .iter()
            .map(|&[x, y, z, w]| CPoint::new(x, y, z, if rational { w } else { NOW }))
            .collect();
        let nurb = NurbCurve::new(pw, degree, knots.to_vec())?;
        let mut c = BSplineCurve::new(dim);
        c.set_from_gw_nurb(Some(&nurb))?;
        return Ok(c);
    }
    let (unique, mults) = compress_knots(knots);
    let points: Vec<Point3> = rows
        .iter()
        .map(|&[x, y, z, w]| {
            if dim == 3 {
                Point3::new(x / w, y / w, z / w)
            } else {
                Point3::new(x / w, y / w, 0.0)
            }
        })
        .collect();
    let weights: Vec<f64> = rows.iter().map(|r| r[3]).collect();
    let data = CanonicalData {
        dim,
        degree,
        control_points: &points,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &mults,
        knots: &unique,
        knot_type: KnotType::Unspecified,
        weights: rational.then_some(weights.as_slice()),
        trim: None,
    };
    BSplineCurve::create_canonical(&data)
}

/// The first and last knots each repeat `degree + 1` times.
fn is_clamped(knots: &[f64], degree: usize) -> bool {
    let n = knots.len();
    let (Some(&first), Some(&last)) = (knots.first(), knots.last()) else {
        return false;
    };
    n >= 2 * (degree + 1)
        && (1..=degree).all(|i| {
            knots.get(i) == Some(&first)
                && n.checked_sub(1 + i).and_then(|j| knots.get(j)) == Some(&last)
        })
}

/// The distinct knots and their multiplicities.
fn compress_knots(knots: &[f64]) -> (Vec<f64>, Vec<usize>) {
    let (mut unique, mut mults): (Vec<f64>, Vec<usize>) = (Vec::new(), Vec::new());
    for &t in knots {
        match (unique.last(), mults.last_mut()) {
            (Some(&u), Some(m)) if u == t => *m += 1,
            _ => {
                unique.push(t);
                mults.push(1);
            }
        }
    }
    (unique, mults)
}
