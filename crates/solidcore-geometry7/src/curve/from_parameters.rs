// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::from_parameters` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_geometry5::curve::from_parameters::*;
pub(crate) use ::solidcore_geometry6::curve::from_parameters::*;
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

/// Map a pcurve's entire natural support onto `interval` and scale its UV
/// coordinates. This is for callers that intend to remap the whole support.
/// A B-rep edge may occupy only part of that support: its importer must use
/// [`uv_trim_on_edge`] with the record edge's actual interval instead.
///
/// # Errors
///
/// `InvalidInput` for a spline whose knots do not fit its points or a pcurve or interval of no
/// length; those of the constructors.
pub fn uv_trim(c: &Record2, interval: &Extent1d, scale: [f64; 2]) -> Result<Curve> {
    let source = c
        .interval()
        .ok_or_else(|| SolidError::invalid_input(OP_TRIM, "invalid pcurve interval"))?;
    uv_trim_on_edge(c, source, interval, scale)
}
