// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::offset` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::surface::implicit::canal_of_radius;

pub const OP: &str = "surface::procedural_blend::offset";

/// The new radius `r + tau d`, or `None` where the round collapses (at most `tol`).
pub fn moved_radius(r: f64, tau: f64, distance: f64, tol: f64) -> Option<f64> {
    let moved = r + tau * distance;
    (moved > tol).then_some(moved)
}
