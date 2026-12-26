// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_drop_curve::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_curve::*;
pub(crate) use ::solidcore_geometry7::intersect::surface_drop_curve::*;
pub(crate) use ::solidcore_geometry8::intersect::surface_drop_curve::*;
pub(crate) use ::solidcore_geometry9::intersect::surface_drop_curve::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::knots_ignoring_status;
use crate::curve::curve::p5::make_curve_cache;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::p9::CurveSolveOptions;
use crate::curve::curve::Curve;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::line::Line;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::tol::is_zero;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_drop_lib::p3::{DropSolveContext, TraceOptions};
use crate::intersect::surface_tracer::{
    flush_curve_in, trace_curve_base, NextPoint, SurfaceTrace, SurfaceTracer, TraceOutput,
    TracePoint, TracePointId, TracePointType,
};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::drop_vectors;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_cache::SurfaceCache;
use crate::surface::surface_point_solve::p3::EmptyAnswer;

/// `SmSurfaceDropCurve_TYPE` (`SOLV_BASE_TYPE + 60`).
pub const TYPE: i64 = 19_060;
/// `"SmSurfaceDropCurve_TYPE"`.
pub const TYPE_STRING: &str = "SmSurfaceDropCurve_TYPE";

/// `SmSurfaceDropCurve::IsKindOf`: the drop curve type or a base type
/// (`SmSurfaceTracer::IsKindOf`).
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    t == TYPE || crate::intersect::surface_tracer::is_kind_of(t)
}
