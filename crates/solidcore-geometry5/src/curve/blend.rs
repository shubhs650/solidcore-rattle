// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::blend` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]


use crate::error::{Result, SolidError};
use crate::geom::geom_utility::p2::{evaluate_curve_continuity, ContinuityType, CurveEval};
use crate::geom::tol::{ANG_TOL_DEG, ZONE_TOL_3D};
use crate::math::{Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};

pub const OP: &str = "curve::blend::blend_curve";

/// Which end of a curve a blend meets: the start or the end of its natural interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    /// The start of the curve's natural interval.
    Start,
    /// The end of the curve's natural interval.
    End,
}

/// How a blend meets a curve's end.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Contact {
    /// In position.
    G0,
    /// In position and tangent direction.
    G1,
    /// In position, tangent direction and curvature (its value and its plane).
    G2,
}

impl Contact {
    /// The contact's order: 0, 1 or 2.
    #[must_use]
    pub const fn order(self) -> usize {
        match self {
            Contact::G0 => 0,
            Contact::G1 => 1,
            Contact::G2 => 2,
        }
    }
}

/// A curve's end and its first two derivatives there, taken leaving the curve: at its start
/// the first derivative turned round.
pub struct Jet {
    pub point: Point3,
    pub first: Vec3,
    pub second: Vec3,
}

pub fn finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// The control points an end fixes, from the end inward: the end itself, at G1 the point
/// `h` along the unit tangent, at G2 the point that gives the blend the curve's second
/// derivative under the change of parameter (the module's formula), `n` the degree.
pub fn inner(jet: &Jet, contact: Contact, shape: f64, chord: f64, n: usize) -> Result<Vec<Point3>> {
    let mut points = vec![jet.point];
    if contact == Contact::G0 {
        return Ok(points);
    }
    let speed = jet.first.length();
    if !(speed > EFF_ZERO) {
        return Err(SolidError::invalid_input(
            OP,
            "a zero-length tangent at an end met at G1 or G2",
        ));
    }
    let h = shape * chord;
    let p1 = jet.point + jet.first * (h / speed);
    points.push(p1);
    if contact == Contact::G2 {
        let nf = n as f64;
        let lambda = nf * h / speed;
        let p2 = jet.second * (lambda * lambda / (nf * (nf - 1.0))) + p1 * 2.0 - jet.point;
        points.push(p2);
    }
    Ok(points)
}

/// The order a measured continuity reaches: `None` for a gap.
pub fn reached(c: ContinuityType) -> Option<usize> {
    match c {
        ContinuityType::Undefined | ContinuityType::Discontinuous => None,
        ContinuityType::C0 => Some(0),
        ContinuityType::G1 | ContinuityType::G1R | ContinuityType::C1 => Some(1),
        ContinuityType::G1G2
        | ContinuityType::G1G2G3
        | ContinuityType::C1G2
        | ContinuityType::C1G2G3
        | ContinuityType::C1C2
        | ContinuityType::C1C2G3
        | ContinuityType::C1C2C3
        | ContinuityType::CInfinity => Some(2),
    }
}

/// The continuity where the curve of `jet` runs into the blend: the curve arriving at its end
/// (along the leaving derivative), the blend leaving from `d` (point and derivatives, the first
/// already pointing away from the end).
pub fn measure(jet: &Jet, d: [Vec3; 3]) -> Result<ContinuityType> {
    let [position, first, second] = d;
    evaluate_curve_continuity(
        &CurveEval {
            position: jet.point,
            first: jet.first,
            second: jet.second,
            third: None,
        },
        &CurveEval {
            position,
            first,
            second,
            third: None,
        },
        ANG_TOL_DEG,
    )
}
