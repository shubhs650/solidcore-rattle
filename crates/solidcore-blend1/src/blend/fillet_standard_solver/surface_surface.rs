// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_standard_solver::surface_surface` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::p1::FilletSolverType;
use super::p2::SurfaceSurfaceStart;
use crate::blend::fillet_classification::FilletClassObject;
use crate::blend::fillet_custom_solver::{InitialValues, JacobianLoad, OffsetSurface, SurfaceId};
use crate::blend::fillet_standard_solver::p1::BoundaryTrimmingType;
use crate::curve::curve::Curve;
use crate::error::blend::TraceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::matrix::Matrix;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::Surface;
use crate::topology::{edge, edgeuse::p1 as eu, Brep, FaceId};

pub const OP: &str = "blend::fillet_standard_solver::surface_surface";

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// The B-reps of the two base faces (`pBaseFace->GetBrep()` of each rail): the
/// target, and the second surface's B-rep when its face is not in the target.
#[derive(Debug)]
pub struct BaseBodies<'a> {
    /// The first surface's B-rep (and the second's when `second` is `None`).
    pub target: &'a mut Brep,
    /// The second surface's B-rep when it is not `target`.
    pub second: Option<&'a mut Brep>,
}
