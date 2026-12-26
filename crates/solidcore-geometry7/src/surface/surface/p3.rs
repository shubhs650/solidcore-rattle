// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p3::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p3::*;

use crate::curve::curve::p5::CurveMemoKey;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::labels;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::{Extent2d, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::{
    BoundaryHandler, EvalNFunctions, LocalSolveNd, TerminationReason,
};
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::{approx_tol3d, approx_tol_3d, SmallTopoType};
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::kernel::Kernel;
use crate::math::{
    max2, max3, min2, rad_to_deg, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ,
    EFF_ZERO_SQRT,
};
use crate::nurbs::b_spline_surface::LocationType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::plane::Plane;
use std::sync::Mutex;

use super::fold_certificate::{FoldCertificate, NotProvedReason};
use super::p1::evaluate_normal_section as smsurf_evaluate_normal_section;
use super::p1::SurfaceSolveContext;
use super::p1::MAX_STEP_RATIO;
use super::p2::evaluate_geometric as smsurf_evaluate_geometric;
use super::p2::GeometricProperties;
use super::p4::NoObject;
use super::{Surface, SurfaceKind};

/// Whether `point` lies so far from the whole of `surface`, a plane, cylinder, sphere or
/// torus, that no foot of it on any part of the surface is within `tol`
/// ([`Surface::cover_coincident_surface_deferring_trims`]'s middle drop decided in closed
/// form): its distance to the unbounded analytic surface
/// ([`crate::surface::implicit::Implicit::distance`]) is above a thousand times `tol` and
/// ten times the kernel's zone tolerance. Any other surface (a cone, whose implicit form
/// also holds the other nappe, a B-spline) is never far: its drop decides.
pub fn analytic_far_from(k: &Kernel, surface: &Surface, point: Point3, tol: f64) -> bool {
    use crate::surface::implicit::AnalyticSupport;
    let Some(
        support @ (AnalyticSupport::Plane { .. }
        | AnalyticSupport::Cylinder { .. }
        | AnalyticSupport::Sphere { .. }
        | AnalyticSupport::Torus { .. }),
    ) = AnalyticSupport::of(surface)
    else {
        return false;
    };
    let distance = support.implicit().distance(point);
    let far = (1.0e3 * tol).max(10.0 * k.tolerances.zone_tol_3d);
    distance.is_finite() && far.is_finite() && distance > far
}
