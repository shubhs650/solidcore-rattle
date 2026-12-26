// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::from_parameters` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub use ::solidcore_geometry5::curve::from_parameters::*;
pub use ::solidcore_geometry6::curve::from_parameters::*;
pub use ::solidcore_geometry7::curve::from_parameters::*;
pub use ::solidcore_geometry10::curve::from_parameters::*;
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
#[cfg(test)]
use crate::surface::implicit::curve_on_quadrics;
use crate::surface::implicit::{conic_turn, curve_on_quadrics_with_constants, QuadricEquation};

#[cfg(test)]
pub mod tests;
