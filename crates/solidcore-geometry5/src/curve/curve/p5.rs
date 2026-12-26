// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::curve::curve::p5::*;
pub(crate) use ::solidcore_geometry3::curve::curve::p5::*;
pub(crate) use ::solidcore_geometry4::curve::curve::p5::*;

use crate::curve::curve::p2::convert_to_parameter_delta;
use crate::curve::curve::p2::unitize_tangent;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve_cache::CurveCacheOptions;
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
use crate::nurbs::b_spline_curve::p2::ArcData;
use crate::nurbs::b_spline_curve::speed::SpanSpeed;
use crate::nurbs::b_spline_curve::{BSplineCurve, GapFix};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use std::sync::{Arc, Mutex, OnceLock};

/// The kernel and curve state [`make_curve_cache`]'s build reads besides the curve's
/// geometry (not upstream): the tolerances, the context's scalar state and the upstream fixes. A memo
/// entry is valid for a later build only when its key is equal (the context scalars
/// bit for bit).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveMemoKey {
    pub tolerances: crate::kernel::Tolerances,
    pub context_bits: [u64; 3],
    pub context_flags: [bool; 1],
    pub fixes: crate::kernel::UpstreamFixes,
    /// The bits of the owner zone tolerance the build was given
    /// ([`make_curve_cache_with_zone_tol`]).
    pub owner_zone_tol_bits: Option<u64>,
}

impl CurveMemoKey {

    /// This key with the owner zone tolerance `zone_tol_3d` a build was given.
    pub fn with_owner_zone_tol(self, zone_tol_3d: Option<f64>) -> Self {
        Self {
            owner_zone_tol_bits: zone_tol_3d.map(f64::to_bits),
            ..self
        }
    }
}

/// What the tessellation of a UV trim curve in a trimmed surface cache's tree build
/// reads besides the curve (not upstream, T-5008): the kernel key with the owner zone
/// tolerance, and the off-axis tolerance the cache's domain gives
/// ([`crate::surface::trim_srf_cache`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrimTessellationKey {
    pub kernel: CurveMemoKey,
    pub off_axis_tolerance_bits: u64,
}
