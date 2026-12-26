// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p1::*;
pub(crate) use ::solidcore_geometry6::curve::curve::p1::*;
pub(crate) use ::solidcore_geometry8::curve::curve::p1::*;
use crate::methods::*;

use crate::curve::curve::knots_ignoring_status;
use crate::curve::curve::p2::{
    add_to_curve, evaluate_continuity, find_test_params, flush_crv, output, pop_stack,
    proj_signed_angle, push_point, stack_look, test_step, CpGlobalSolver, Curve, CurveKind,
    CurvePropertyType, TessStepResult, BSPLINE_CURVE_TYPE, CRV_ON_SURF_TYPE,
};
use crate::curve::curve::p3::{
    charge_query_work, eval_n, local_curve_intersect, PointSolveOptions,
};
use crate::curve::curve::p4::proj_dist;
use crate::curve::curve::p5::{local_property_analysis, make_curve_cache};
use crate::curve::curve_cache::CurveCache;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::line::TessellationRequest;
use crate::error::curve::{CurveFailure, FastDropBlock};
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::segment_point_angle_deg_to_perp;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    Branch, GlobalSolve, ObjectZoneTol, SolutionRequested, SolveRequest, SolverOperation,
};
use crate::geom::solution_array::{
    OperandObject, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::{are_same, is_zero, is_zero_to_tol};
use crate::geom::tree::{NodeData, Tree};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{
    max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, Tessellation};

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part2: Sized {
    fn global_point_solve_unnamed_cached<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        op: SolverOperation,
        test_point: Point3,
        dist_tol: f64,
        requested: SolutionRequested,
        target_distance: Option<f64>,
        cache: &mut Option<CurveCache<OperandObject>>,
    ) -> Result<SolutionArray<O>>;
}

impl CurveInGeometry9Part2 for Curve {
    /// [`Curve::global_point_solve`] for a caller that names no handles, keeping the
    /// curve's cache in `cache` across calls as [`Curve::global_point_solve_cached`]
    /// does. The cache names the stand-in handle of the unnamed solve (the curve with its
    /// natural interval), so the slot must belong to this curve, unchanged since the
    /// cache was built.
    ///
    /// # Errors
    ///
    /// As [`Curve::global_point_solve`].
    fn global_point_solve_unnamed_cached<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        op: SolverOperation,
        test_point: Point3,
        dist_tol: f64,
        requested: SolutionRequested,
        target_distance: Option<f64>,
        cache: &mut Option<CurveCache<OperandObject>>,
    ) -> Result<SolutionArray<O>> {
        let ivl = self.natural_interval();
        let inner = GlobalPointSolveOptions {
            target_distance,
            opt_vectors: None,
            handle: Some(OperandObject::Curve(0, ivl)),
            analytic_handle: Some(OperandObject::Curve(2, ivl)),
            zone_tol_3d: None,
        };
        Ok(self
            .global_point_solve_cached(
                k, interval, op, test_point, dist_tol, requested, &inner, cache,
            )?
            .without_objects())
    }
}
