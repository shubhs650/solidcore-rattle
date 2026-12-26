// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p9` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p9::*;

use crate::curve::curve::p2::proj_signed_angle;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p2::LINE_TYPE;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p6::is_measurable_box;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::p8::{operand_handles, CurveIntersectOptions};
use crate::curve::curve_cache::CurveCache;
use crate::curve::projected_curve::{OwnsCurve, ProjectedCurve};
use crate::error::curve::CurveFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_line_closest_point, point_project_to_plane, segment_point_angle_deg_to_perp,
};
use crate::geom::geom_utility::p2::{
    line_line_at_distance, segment_segment_closest_point, segment_segment_perspective_intersect,
    segment_segment_projected_intersect, ContinuityType, PerspectivePlane,
};
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolveRequest;
use crate::geom::global_solver::SolverOperation;
use crate::geom::pseudo_box::{Projection, PseudoBox};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::are_same;
use crate::geom::tree::{NodeData, Tree};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, OnPlane, ProjectionType};

// ---- sm_SolveMinSignedAngle -----------------------------------------------------------

/// The curves, intervals and caches of a signed angle solve.
pub struct AngleOperands<'a, O> {
    pub curve: &'a Curve,
    pub interval: &'a Extent1d,
    pub other: &'a Curve,
    pub other_interval: &'a Extent1d,
    /// `pCC1->GetContinuitiesArray()`.
    pub conts1: &'a [ContinuityType],
    /// `pCC2->GetContinuitiesArray()`.
    pub conts2: &'a [ContinuityType],
    pub handles: [Option<O>; 2],
}

/// The cache tree (`GetTree`, `NER`). Every cache here comes from [`build_cache`], whose
/// build sets the tree whenever it succeeds, so a cache without one is the kernel's
/// defect.
pub fn cache_tree<O: SolutionObject>(cache: &CurveCache<O>) -> Result<&Tree<O>> {
    cache.tree().ok_or_else(|| {
        Failure::new(
            OP_GCS,
            CurveFailure::Defect {
                why: "the curve's cache, built by build_cache, has a tree: the build sets \
                      it whenever it succeeds",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })
}
