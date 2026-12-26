// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::from_parameters` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_geometry5::curve::from_parameters::*;
 // NaN-refusing tests

use crate::math::det;
use std::borrow::Cow;

use crate::curve::curve::Curve;
use crate::curve::ellipse::p2::foot_angle;
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::Line;
use crate::error::{Result, SolidError};
use crate::eval::{Curve as Record, Curve2 as Record2, Frame};
use crate::geom::axis2_placement::{axes_are_orthonormal, Axis2Placement};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::tol::scaled_zero2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::nurbs_crv::drop_empty_basis;
#[cfg(feature = "test-support")]
use crate::surface::implicit::curve_on_quadrics;
use crate::surface::implicit::{conic_turn, curve_on_quadrics_with_constants, QuadricEquation};

/// An edge's curve in the kernel and its interval in the kernel's parameter.
#[derive(Debug, Clone)]
pub struct EdgeCurve {
    /// The kernel's curve.
    pub curve: Curve,
    /// The edge's interval in the kernel's parameter (degrees on a circle or ellipse).
    pub interval: Extent1d,
}

/// Rebuild a pcurve while mapping the record edge parameter to the kernel edge
/// parameter. The pcurve's own support may extend beyond either edge endpoint.
///
/// # Errors
/// Refuses invalid edge intervals or malformed UV spline data.
pub fn uv_trim_on_edge(
    c: &Record2,
    source: [f64; 2],
    interval: &Extent1d,
    scale: [f64; 2],
) -> Result<Curve> {
    let bad = |reason: &'static str| SolidError::invalid_input(OP_TRIM, reason);
    let [su, sv] = scale;
    let same = su == 1.0 && sv == 1.0;
    let at = |x: f64, y: f64| if same { (x, y) } else { (su * x, sv * y) };
    let (knots, rows, rational): (&[f64], Vec<[f64; 4]>, bool) = match c {
        Record2::Spline { knots, points } => (
            knots,
            points
                .iter()
                .map(|p| {
                    let (x, y) = at(p[0], p[1]);
                    [x, y, NOZ, 1.0]
                })
                .collect(),
            false,
        ),
        Record2::RationalSpline { knots, homogeneous } => (
            knots,
            homogeneous
                .iter()
                .map(|h| {
                    let (x, y) = at(h[0], h[1]);
                    [x, y, NOZ, h[2]]
                })
                .collect(),
            true,
        ),
    };
    let n = rows.len();
    let degree = knots
        .len()
        .checked_sub(n + 1)
        .ok_or_else(|| bad("too few knots"))?;
    let (Some(&s_lo), Some(&s_hi)) = (knots.get(degree), knots.get(n)) else {
        return Err(bad("too few knots"));
    };
    let (lo, hi) = (interval.min(), interval.max());
    let [from_lo, from_hi] = source;
    if !(s_lo.is_finite()
        && s_hi.is_finite()
        && s_hi > s_lo
        && from_lo.is_finite()
        && from_hi.is_finite()
        && from_hi > from_lo
        && lo.is_finite()
        && hi.is_finite()
        && hi > lo)
    {
        return Err(bad("the pcurve's domain has no length"));
    }
    let mapped: Vec<f64> = if (from_lo, from_hi) == (lo, hi) {
        knots.to_vec()
    } else {
        let by = (hi - lo) / (from_hi - from_lo);
        knots
            .iter()
            .map(|s| {
                if *s == from_lo {
                    lo
                } else if *s == from_hi {
                    hi
                } else {
                    lo + (s - from_lo) * by
                }
            })
            .collect()
    };
    Ok(Curve::from(spline(&mapped, &rows, 2, rational, OP_TRIM)?))
}

/// Check an ellipse's attached rational form against its analytic support using
/// the same exact-class certificate as record construction. Public curve
/// parameters remain the attached form's parameters.
pub(crate) fn ellipse_form_is_exact(e: &Ellipse) -> Result<bool> {
    let placement = e.position();
    let (o, x, y) = (placement.origin(), placement.x_axis(), placement.y_axis());
    let (rx, ry) = (e.x_radius(), e.y_radius());
    if !(rx > 0.0
        && ry > 0.0
        && rx.is_finite()
        && ry.is_finite()
        && [o.x, o.y, o.z].iter().all(|x| x.is_finite())
        && axes_are_orthonormal(x, y))
    {
        return Ok(false);
    }
    let mut form = e.base().clone_exact();
    for point in form.get_or_create_gw_nurb()?.cpts_mut() {
        if point.z == NOZ {
            point.z = 0.0;
        }
    }
    on_conic(&form, o, x, y, rx, ry, false)
}
