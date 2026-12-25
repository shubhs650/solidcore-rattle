// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p9` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2::proj_signed_angle;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p2::LINE_TYPE;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p6::is_measurable_box;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::projected_curve::OwnsCurve;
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
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, OnPlane, ProjectionType};

pub const OP_LOCAL: &str = "curve::curve::p9::CcGlobalSolver::local_solve_branch";
pub const OP_MSA: &str = "curve::curve::p9::solve_min_signed_angle";
pub const OP_GCS: &str = "curve::curve::p9::Curve::global_curve_solve";
pub const OP_POS: &str = "curve::curve::p9::Curve::is_on_positive_side_of_planes";

/// `SM_NUM_PARAM_GUESS`: most guess pairs `LocalSolve` collects.
pub const NUM_PARAM_GUESS: usize = 40;

// ---- helpers ----------------------------------------------------------------------------

/// The handle of a curve inside this unit's own solves (upstream `this`): a curve with
/// its natural interval.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveHandle(pub Extent1d);

impl SolutionObject for CurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}

/// The ordinal of a continuity (`SmContinuityType` compares as an integer).
pub const fn ord(c: ContinuityType) -> i32 {
    c as i32
}

/// Sets parameter `i` of a solution end (`m_vStart[i] = v`).
pub fn set_param(end: &mut SolutionEnd, i: usize, v: f64) -> Result<()> {
    *end.param_mut(i)? = v;
    Ok(())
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

/// Merges a [`Curve::local_point_solve`] result into the persistent point solution
/// of `LocalSolve` the way upstream writes its `rSolution`.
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

/// Whether a curve tree node has data (`m_pData != NULL`).
pub const fn has_data<O>(node: &crate::geom::tree::TreeNode<O>) -> bool {
    !matches!(node.data, NodeData::None)
}

// ---- GlobalCurveSolve -----------------------------------------------------------------

/// The optional inputs of [`Curve::global_curve_solve`].
#[derive(Debug, Clone, Copy)]
pub struct CurveSolveOptions<'a, O> {
    /// `cpdOptTargetDistance`: the target distance of [`SolverOperation::AtDistance`]
    /// (required there), else the limit a minimum must be below (a maximum above).
    pub target_distance: Option<f64>,
    /// `cpOptVectors` (`None` = null): see [`SolverOperation`] for their meaning per
    /// operation.
    pub opt_vectors: Option<&'a [Vec3]>,
    /// The handles of this curve and the other curve: the owners of their cache
    /// trees, named by the solutions (upstream `this`, `&crOtherCurve`). With both
    /// `None` the solutions name no objects, but are merged as upstream's (which
    /// always name the curves).
    pub handles: [Option<O>; 2],
}

impl<O> Default for CurveSolveOptions<'_, O> {
    fn default() -> Self {
        Self {
            target_distance: None,
            opt_vectors: None,
            handles: [None, None],
        }
    }
}
