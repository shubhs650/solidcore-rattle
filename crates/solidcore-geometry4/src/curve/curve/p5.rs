// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::curve::curve::p5::*;
pub(crate) use ::solidcore_geometry3::curve::curve::p5::*;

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

pub const OP_CLEANUP: &str = "curve::curve::p5::crvs_cleanup";
pub const OP_LPA: &str = "curve::curve::p5::local_property_analysis";
pub const OP_CCI: &str = "curve::curve::p5::CcIntersectEnfo::evaluate_equations";
pub const OP_NORMAL: &str = "curve::curve::p5::FindCcNormalEnfo::evaluate_equations";

/// Result of [`Curve::is_linear`] (`SmCurve::IsLinear`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Linearity {
    /// The return value: the curve lies on a line (within the tolerance).
    pub linear: bool,
    /// `*pOptLinePoint`: a point on the line, written only when [`Self::linear`]
    /// ([`Vec3::UNDEF`] otherwise).
    pub line_point: Point3,
    /// `*pOptLineTangent`: the unit line direction, written only when
    /// [`Self::linear`] ([`Vec3::UNDEF`] otherwise).
    pub line_tangent: Vec3,
    /// `*pOptActualDeviation`: the largest sample distance from the line (`0` unless
    /// the deviation was asked for and the samples were reached).
    pub deviation: f64,
}

/// Result of [`crvs_cleanup`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CleanedCurves {
    /// The return value: the number of tiny curves removed.
    pub removed: u64,
    /// The input index of every remaining curve (not reported upstream).
    pub origin: Vec<usize>,
}

/// `!(value > limit)`: false only when `value` is above `limit` (a NaN passes, as
/// upstream's `if (value > limit) flag = FALSE`).
pub fn not_above(value: f64, limit: f64) -> bool {
    value.partial_cmp(&limit) != Some(core::cmp::Ordering::Greater)
}

/// The number of equal steps `projected_maximum_from_samples` cuts an interval into.
/// Its Newton polish is confined to one of them, well within the local solver's own
/// step limit of 8 percent of an interval.
pub const PROJECTED_MAXIMUM_STEPS: usize = 16;

/// A place `projected_maximum_from_samples` can take its maximum from: an interior
/// sample that is a root with a positive derivative, or a step bracketing a root.
pub enum Candidate {
    Sample(usize),
    Step(usize),
}
