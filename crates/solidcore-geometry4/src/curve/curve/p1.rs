// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p1` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::knots_ignoring_status;
use crate::curve::curve::p2::add_to_curve;
use crate::curve::curve::p2::find_test_params;
use crate::curve::curve::p2::flush_crv;
use crate::curve::curve::p2::output;
use crate::curve::curve::p2::pop_stack;
use crate::curve::curve::p2::proj_signed_angle;
use crate::curve::curve::p2::push_point;
use crate::curve::curve::p2::stack_look;
use crate::curve::curve::p2::test_step;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p2::TessStepResult;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::line::TessellationRequest;
use crate::error::curve::{CurveFailure, FastDropBlock};
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::segment_point_angle_deg_to_perp;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::ObjectZoneTol;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolveRequest;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{
    OperandObject, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::{are_same, is_zero, is_zero_to_tol};
use crate::geom::tree::{NodeData, Tree};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{
    max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, Tessellation};

pub const OP_REFINE: &str = "curve::curve::p1::refine_cc_solutions";
pub const OP_APPROX: &str = "curve::curve::p1::Curve::approximate_curve";

/// Most Hermite spans [`Curve::approximate_curve`] appends before it gives up (not
/// upstream). Upstream grows its control polygon without limit, so a curve whose
/// spans pass the accuracy test only when tiny (coordinates near `1e10` and beyond,
/// e.g. a break at `1e300`) runs until memory is exhausted. Upstream fixtures need
/// hundreds of spans at most; 2^20 spans are about 75 MB of control points.
pub const MAX_APPROX_SPANS: usize = 1 << 20;
pub const OP_LOCAL: &str = "curve::curve::p1::CpGlobalSolver::local_solve_branch";
pub const OP_GLOBAL: &str = "curve::curve::p1::Curve::global_point_solve";

/// `SM_CONTINUITY_ANGLE` (`SM_ANG_TOL_DEG`, degrees): `EvaluateContinuity`'s default.
pub const CONTINUITY_ANGLE: f64 = 0.5;

/// Maximum adaptive Hermite subdivisions in one approximation (see deviations).
pub const MAX_APPROXIMATION_SUBDIVISIONS: usize = 8192;

/// Why a curve cache this module solves on has a tree: the crate-private slot is filled
/// only by `make_curve_cache` (here, or earlier from the curve's memo of the same build),
/// whose build sets the tree (with its top node) whenever it succeeds.
pub const BUILT_CACHE_HAS_TREE: &str = "the curve's cache, filled only by make_curve_cache, \
     has a tree: the build sets it whenever it succeeds";

/// Entry `i` of a three-slot sample array (`d` past its end).
pub fn at3<T: Copy>(a: &[T; 3], i: usize, d: T) -> T {
    a.get(i).copied().unwrap_or(d)
}

/// Sets entry `i` of a three-slot sample array.
pub fn put3<T>(a: &mut [T; 3], i: usize, v: T) {
    if let Some(x) = a.get_mut(i) {
        *x = v;
    }
}

/// The first `N` derivatives of an evaluation (missing entries stay `UNDEF`).
pub fn first_n<const N: usize>(v: &[Vec3]) -> [Vec3; N] {
    let mut out = [Vec3::UNDEF; N];
    for (d, s) in out.iter_mut().zip(v) {
        *d = *s;
    }
    out
}

/// The `SmStatus` value of an error a `double` function returns as its value
/// (`sm_GetProjDist`'s `SER`).
pub fn status_value(e: &SolidError) -> f64 {
    if let Some(code) = e.upstream_status() {
        return f64::from(code);
    }
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        _ => 1001.0,
    }
}

// ---- sm_TestSpanAccuracy ------------------------------------------------------------

/// Result of [`test_span_accuracy`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpanAccuracy {
    /// `rbSpanPassesTest`: the Hermite span is within the tolerance (or very short).
    pub passes: bool,
    /// `rdMaxDistToCrv`: the largest sampled distance (up to the first failing
    /// sample when the span fails).
    pub max_dist: f64,
}

// ---- ApproximateCurve ---------------------------------------------------------------

/// The flags of [`Curve::approximate_curve`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ApproximateCurveOptions {
    /// `bOptCreateAnalytics` (default `true`): make an exact arc when the
    /// approximation lies on a circle.
    pub create_analytics: bool,
    /// `bOptMatchParameterization` (default `false`): measure the error at equal
    /// parameters instead of to the closest point.
    pub match_parameterization: bool,
    /// `bJustCopyBSplines` (default `false`): copy B-spline curves instead of
    /// approximating them.
    pub just_copy_bsplines: bool,
}

impl Default for ApproximateCurveOptions {
    fn default() -> Self {
        Self {
            create_analytics: true,
            match_parameterization: false,
            just_copy_bsplines: false,
        }
    }
}

// ---- ClassifyIntersectingRangeSolution ------------------------------------------------

/// The tangent intersection point of
/// [`Curve::classify_intersecting_range_solution`] (the fields of `rSolPoint` it
/// writes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TangentPoint {
    /// `m_dSolutionValue`: the deviation at the better range end.
    pub solution_value: f64,
    /// `m_adParameters[0..2]`: the parameters of that end on this and the other curve.
    pub parameters: [f64; 2],
}

// ---- SmCPGlobalSolver::LocalSolve -------------------------------------------------------

/// Merges a [`Curve::local_point_solve`] result into the persistent solution of
/// `LocalSolve` the way upstream writes its `rSolution`.
pub fn merge_point_solution<O: Copy>(
    dst: &mut Solution<O>,
    found: bool,
    src: &Solution<O>,
    op: SolverOperation,
) {
    if !found {
        return;
    }
    if op == SolverOperation::Rayfire || op == SolverOperation::Signed3dDirectedMinimize {
        *dst = *src;
        return;
    }
    dst.solution_type = src.solution_type;
    dst.start.solution_value = src.start.solution_value;
    dst.start.parameters[0] = src.start.parameters[0];
}

// ---- GlobalPointSolve -----------------------------------------------------------------

/// The optional inputs of [`Curve::global_point_solve`].
#[derive(Debug, Clone, Copy)]
pub struct GlobalPointSolveOptions<'a, O> {
    /// `cpdOptTargetDistance`: the target distance of
    /// [`SolverOperation::AtDistance`] (required there), or the distance limit of the
    /// minimising and maximising operations.
    pub target_distance: Option<f64>,
    /// `cpOptVectors`: the vectors of the ray, directed and projected operations.
    pub opt_vectors: Option<&'a [Vec3]>,
    /// The handle of this curve, named by its solutions. With this and
    /// [`GlobalPointSolveOptions::analytic_handle`] both `None` the solutions name no
    /// object, but are merged as upstream's (which name the curve).
    pub handle: Option<O>,
    /// The handle of the curve cache's analytic replacement (an `SmLine` the cache
    /// makes of a straight B-spline), named by its fast drop's solutions.
    pub analytic_handle: Option<O>,
    /// `SmTol::GetZoneTol3d(const SmObject*)` of the handles, which a
    /// [`SolverOperation::Rayfire`] solve reads (`GetObjectTolerance`); `None` when
    /// the caller cannot resolve them (that solve then returns
    /// [`SolidError::Unported`]).
    pub zone_tol_3d: Option<ObjectZoneTol<'a, O>>,
}

impl<O> Default for GlobalPointSolveOptions<'_, O> {
    fn default() -> Self {
        Self {
            target_distance: None,
            opt_vectors: None,
            handle: None,
            analytic_handle: None,
            zone_tol_3d: None,
        }
    }
}

/// Whether an end of the interval is where the projected distance from `test_point` to the
/// curve is smallest (`ProjectedMinimize`) or largest (`ProjectedMaximize`) near that end:
/// `end` is the curve point there, `outward` its tangent pointing out of the interval and
/// `normal` the projection direction. The distance must change at the end, by more than
/// the angular zero: an end where it is stationary, or where the point projects onto the
/// end, or with no tangent in the projection plane, is `false` (#13658).
pub fn end_is_projected_extremum(
    end: Point3,
    outward: Vec3,
    test_point: Point3,
    normal: Vec3,
    op: SolverOperation,
) -> bool {
    let offset = normal.cross(end - test_point).cross(normal);
    let outward = normal.cross(outward).cross(normal);
    let scale = offset.length() * outward.length();
    if !scale.is_finite() || offset.length() < EFF_ZERO || outward.length() < EFF_ZERO {
        return false;
    }
    // the cosine between the offset and the outward tangent: negative when the distance
    // grows into the interval, positive when it shrinks
    let cosine = offset.dot(outward) / scale;
    if op == SolverOperation::ProjectedMaximize {
        cosine > EFF_ZERO_RAD
    } else {
        cosine < -EFF_ZERO_RAD
    }
}

/// How the distance from a point to a curve changes at a parameter ([`distance_bend`]).
pub struct DistanceBend {
    /// The cosine between the tangent and the offset from the point: zero where the
    /// distance is stationary.
    pub slope: f64,
    /// The second derivative of half the squared distance, over its largest possible
    /// size: positive where the distance bends up (a minimum when stationary), negative
    /// where it bends down, between -1 and 1. `None` where the tangent is too short
    /// beside the other term to say.
    pub second: Option<f64>,
}
