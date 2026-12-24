// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p5` has in this crate, besides all that the crates below have under this name.


use crate::error::curve::{CurveFailure, FunctionGap, PropertyOption};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::a_object::{CacheId, ObjectCacheType};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    circle_center_from_3_points, circle_coplanar_circle_intersect, line_coplanar_circle_intersect,
    line_point_distance, plane_drop_point, plane_evaluate_point, plane_point_distance,
    CircleCircle,
};
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d, SolverAlgorithm};
use crate::geom::matrix::Matrix;
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::tol::are_same;
use crate::geom::vector3d::{acos, sqrt, Point3, Vec3};
use crate::math::det;
use crate::math::{max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::SurfParamType;
use std::sync::{Arc, Mutex, OnceLock};
const OP_CACHE: &str = "curve::curve::p5::validate_curve_cache";

// ---- CacheMakeOrValidate ----------------------------------------------------------------

/// `SmCurve::CacheMakeOrValidate` without building: `SM_ERR` for a cache type other
/// than [`ObjectCacheType::Curve`], else the existing cache `old`; `None` when a new
/// cache must be built ([`make_curve_cache`], which needs the curve).
///
/// # Errors
///
/// `SM_ERR` ([`SolidError::Upstream`]) for a cache type other than `SM_OC_CURVE`.
pub fn validate_curve_cache(
    cache_type: ObjectCacheType,
    old: Option<CacheId>,
) -> Result<Option<CacheId>> {
    // when requested ObjectCache Type is not Curve return NULL
    if cache_type != ObjectCacheType::Curve {
        return Err(SolidError::curve(OP_CACHE, CurveFailure::CacheTypeNotCurve));
    }
    // low work - use OldCache when its given
    Ok(old)
}
