// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_tracer` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_tracer::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_tracer::*;
pub(crate) use ::solidcore_geometry8::intersect::surface_tracer::*;

use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p5::make_curve_cache;
use crate::curve::curve::Curve;
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    Branch, GlobalSolve, GlobalSolver, SolutionRequested, SolveRequest, SolverOperation,
};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::is_zero;
use crate::geom::tree::{NodeData, SurfaceAux, Tree};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::surface_cache;
use crate::surface::surface::Surface;
use crate::surface::surface_cache::SurfaceCache;

/// `SmSurfaceTracer_TYPE` (`SOLV_BASE_TYPE + 56`).
pub const TYPE: i64 = 19_056;
/// `SmGlobalSolver_TYPE` (`SOLV_BASE_TYPE + 4`).
pub const GLOBAL_SOLVER_TYPE: i64 = 19_004;
/// `"SmSurfaceTracer_TYPE"`.
pub const TYPE_STRING: &str = "SmSurfaceTracer_TYPE";

/// `SmSurfaceTracer::IsKindOf`: the tracer type or `SmGlobalSolver_TYPE`
/// (`SmGlobalSolver::IsKindOf`, `SM_COMMON_BASE`).
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    t == TYPE || t == GLOBAL_SOLVER_TYPE
}
