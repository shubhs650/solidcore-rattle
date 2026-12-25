// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p7` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2::at;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p3::set_param;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve_cache::BezierSpan;
use crate::curve::projected_curve::OwnsCurve;
use crate::error::curve::CurveFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_line_closest_point, plane_drop_point, plane_evaluate_point,
};
use crate::geom::geom_utility::p2::{frenet_from_derivatives, ContinuityType};
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolveRequest;
use crate::geom::global_solver::SolverOperation;
use crate::geom::pseudo_box::{Projection, PseudoBox};
use crate::geom::solution_array::{
    OperandObject, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::{are_same, is_zero, ANG_TOL_DEG};
use crate::geom::tree::{NodeData, Tree, TreeNode};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{max2, min2, rad_to_deg, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::ProjectionType;

pub const OP_CCI: &str = "curve::curve::p7::CciGlobalSolver::local_solve_branch";
pub const OP_GPA: &str = "curve::curve::p7::Curve::global_property_analysis";

/// Number of comb samples of `GlobalPropertyAnalysis`.
pub const COMB_COUNT: usize = 150;

/// `pBox->ProjectToPlane(*pBox, ...)`: the box projected in place (status ignored;
/// a failed projection leaves what it wrote). The status is returned, as the fork
/// (`SER`, tangency-labs/smlib 8311f8e).
pub fn project_in_place(b: &mut PseudoBox, proj: &Projection) -> Result<()> {
    let mut out = *b;
    let r = b.project_to_plane_into(proj, &mut out);
    *b = out;
    r?;
    Ok(())
}

/// `SmExtent1d::operator==`: both ends the same within the scaled zero.
pub fn same_interval(a: &Extent1d, b: &Extent1d) -> bool {
    are_same(a.min(), b.min()) && are_same(a.max(), b.max())
}

/// Whether a continuity is at most `limit` (`<=` on the upstream enum values).
pub fn at_most(c: ContinuityType, limit: ContinuityType) -> bool {
    (c as i32) <= (limit as i32)
}

// ---- SmCCIGlobalSolver::LocalSolve --------------------------------------------------------

/// The leaf span of `node` in `tree` (`(SmBezierSpan*)pNode->m_pData`, `NER`).
pub fn leaf_span<O: Copy + PartialEq>(tree: &Tree<O>, node: &TreeNode<O>) -> Result<BezierSpan> {
    if matches!(node.data, NodeData::None) {
        return Err(SolidError::curve(
            OP_CCI,
            CurveFailure::CurveNodeWithoutData,
        ));
    }
    Ok(*tree.curve_span(node)?)
}

/// The optional inputs and outputs of [`Curve::global_property_analysis`].
#[derive(Debug, Clone, Copy)]
pub struct PropertyAnalysisOptions<'a, O> {
    /// `cpdPropertyValue`: the value some properties need (`None` = null).
    pub property_value: Option<f64>,
    /// `cpOptVectors`: the points and vectors some properties need.
    pub opt_vectors: &'a [Vec3],
    /// Whether to build the check comb (`pOptCombPoints` and `pOptCombVecs` not
    /// null).
    pub want_comb: bool,
    /// The curve's handle in the caller's object space, named by the solutions.
    /// With `None` the solutions name no object, but are merged as upstream's
    /// (which name the curve).
    pub handle: Option<O>,
}

impl<O> Default for PropertyAnalysisOptions<'_, O> {
    fn default() -> Self {
        Self {
            property_value: None,
            opt_vectors: &[],
            want_comb: false,
            handle: None,
        }
    }
}

/// Result of [`Curve::global_property_analysis`].
#[derive(Debug, Clone)]
pub struct PropertyAnalysis<O> {
    /// `rSolutions`: the solutions found.
    pub solutions: SolutionArray<O>,
    /// `*pOptCombPoints`: the comb's curve sample points (empty without a comb).
    pub comb_points: Vec<Point3>,
    /// `*pOptCombVecs`: the comb's tines, proportional to the property being zeroed
    /// (empty without a comb).
    pub comb_vecs: Vec<Vec3>,
}
