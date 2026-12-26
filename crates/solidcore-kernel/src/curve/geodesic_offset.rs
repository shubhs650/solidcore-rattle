// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::geodesic_offset` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry5::curve::geodesic_offset::*;
pub use ::solidcore_geometry7::curve::geodesic_offset::*;
pub use ::solidcore_geometry9::curve::geodesic_offset::*;
pub use ::solidcore_geometry10::curve::geodesic_offset::*;

use crate::curve::curve::Curve;
use crate::error::SolidError;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;

#[cfg(test)]
pub mod tests;
