// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::profile` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_base::prism::profile::*;
pub(crate) use ::solidcore_geometry2::prism::profile::*;
pub(crate) use ::solidcore_geometry3::prism::profile::*;
pub(crate) use ::solidcore_geometry4::prism::profile::*;
pub(crate) use ::solidcore_geometry5::prism::profile::*;
 // NaN-refusing tests, kept as written

pub(crate) mod line_family {
    pub(crate) use ::solidcore_geometry2::prism::profile::line_family::*;
    pub(crate) use ::solidcore_geometry3::prism::profile::line_family::*;
    pub(crate) use ::solidcore_geometry4::prism::profile::line_family::*;
    pub(crate) use ::solidcore_geometry5::prism::profile::line_family::*;
}

use crate::math::det;
use std::f64::consts::{FRAC_PI_2, TAU};
use std::fmt;

use crate::curve::curve::Curve;
use crate::curve::ellipse::Ellipse;
use crate::curve::line::Line;
use crate::error::{Result, SolidError};
use crate::eval::Frame;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::Bounded;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec2};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::crv_basic::CONIC_ANGLE_TOL_DEG;
use crate::nurbs::crv_common::DEFAULT_ANGLE_TOL;

pub(crate) use crossing::{loop_crosses, loops_meet, near_miss};
pub(crate) use crossing::{on_arc, on_seg};

/// `gamma_k = k u / (1 - k u)` (Higham §3.1): the kernel's one copy.
pub(crate) use crate::nurbs::math::gamma;

/// The B-spline curve of the knot vector `knots` (with its repeats) and the homogeneous control
/// points `[x w, y w, z w, w]` (all weights one: polynomial), by the kernel's canonical
/// constructor.
///
/// # Errors
///
/// `InvalidInput` for knots that do not fit the points or do not increase, a weight not
/// positive or numbers not finite; those of the constructor (a knot repeated past the degree).
pub fn rational_curve(knots: &[f64], homogeneous: &[[f64; 4]]) -> Result<Curve> {
    let bad = |reason: &'static str| SolidError::invalid_input(OP_CURVE, reason);
    let degree = knots
        .len()
        .checked_sub(
            homogeneous
                .len()
                .checked_add(1)
                .ok_or_else(|| bad("too many points"))?,
        )
        .ok_or_else(|| bad("the knots do not fit the points"))?;
    let mut unique: Vec<f64> = Vec::new();
    let mut mult: Vec<usize> = Vec::new();
    for &u in knots {
        if !u.is_finite() {
            return Err(bad("a knot is not finite"));
        }
        match (unique.last(), mult.last_mut()) {
            (Some(&prev), Some(m)) if u == prev => *m += 1,
            (Some(&prev), _) if u < prev => return Err(bad("the knots decrease")),
            _ => {
                unique.push(u);
                mult.push(1);
            }
        }
    }
    // a knot repeated past the degree inside the curve is a jump: refused, never repaired (the
    // canonical constructor would remove it and move the points)
    if mult.iter().skip(1).rev().skip(1).any(|m| *m > degree) {
        return Err(bad("an interior knot repeated past the degree"));
    }
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for h in homogeneous {
        let [x, y, z, w] = *h;
        if !(w > 0.0 && w.is_finite() && x.is_finite() && y.is_finite() && z.is_finite()) {
            return Err(bad(
                "a control point is not finite or its weight not positive",
            ));
        }
        points.push(Point3::new(x / w, y / w, z / w));
        weights.push(w);
    }
    let rational = weights.iter().any(|w| *w != 1.0);
    let data = CanonicalData {
        dim: 3,
        degree,
        control_points: &points,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &mult,
        knots: &unique,
        knot_type: KnotType::Unspecified,
        weights: rational.then_some(weights.as_slice()),
        trim: None,
    };
    Ok(Curve::from(BSplineCurve::create_canonical(&data)?))
}
