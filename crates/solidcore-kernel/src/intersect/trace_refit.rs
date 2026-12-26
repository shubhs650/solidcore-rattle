// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::trace_refit` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::intersect::trace_refit::*;
pub use ::solidcore_geometry5::intersect::trace_refit::*;
pub use ::solidcore_geometry6::intersect::trace_refit::*;
pub use ::solidcore_geometry8::intersect::trace_refit::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_drop_lib::boundary_moves::{MoveBound, SpeedRefusal};
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::crv_fit::shared::{fit_shared_knots_spaced, HeldKnot};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::surface::surface::Surface;

#[cfg(test)]
#[path = "trace_refit_tests.rs"]
pub mod tests;
