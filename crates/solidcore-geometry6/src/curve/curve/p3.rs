// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p3::*;

use crate::curve::curve::p2::proj_signed_angle;
use crate::curve::curve::p2::property_angle;
use crate::curve::curve::p2::unitize_tangent;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p4::ChainedCurves;
use crate::curve::projected_curve::{OwnsCurve, ProjectedCurve};
use crate::error::curve::{CurveFailure, PointSolveOption};
use crate::error::{ignored, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d, TerminationReason};
use crate::geom::local_solve_nd::{BoundaryHandler, EvalNFunctions, LocalSolveNd};
use crate::geom::matrix::Matrix;
use crate::geom::solution_array::{Solution, SolutionEnd, SolutionObject, SolutionType, SortKey};
use crate::geom::tol::{are_same, are_same_to_tol};
use crate::geom::tree::NodeData;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{ControlPointForm, ProjectionType};

/// Debits only private query work; a zero amount checks sticky exhaustion before
/// an existing soft-error fallback. Ordinary geometry has no attached owner.
pub fn charge_query_work(
    k: &Kernel,
    amount: Option<u64>,
    operation: &'static str,
) -> Result<()> {
    if let Some(work) = k.context.proof_work() {
        if !work.charge(amount) {
            return Err(work.stopped(operation));
        }
    }
    Ok(())
}

/// Reserves the default Newton solver's scalar/queue work, without charging
/// native evaluations again. The same helper serves `PointInversion`'s local solve.
pub fn charge_local_scalar_work(k: &Kernel, operation: &'static str) -> Result<()> {
    // Queue8*32+24, <=360*8 oscillation visits,360 Newton steps,50 fallback
    // steps, and three fixed512 record envelopes (solver/EFO/solution).
    charge_query_work(k, Some(280 + 2880 + 360 + 50 + 3 * 512), operation)
}

// ---- CrvsFixGaps ------------------------------------------------------------------------

/// Result of [`crvs_fix_gaps`].
#[derive(Debug, Clone)]
pub struct FixedGaps {
    /// The return value: the number of end points moved.
    pub fixed: u64,
    /// The curves chained by [`fix_chain_curves_list`], with the moved end points.
    pub chained: ChainedCurves,
}

/// Moves the last control point of the B-spline `curve` to `point`
/// (`SetControlPoint(SM_CP_NON_RATIONAL, n - 1, point, 1.0)`, status ignored).
/// `false` when the point cannot be set: the fork does not count that gap as closed
/// (tangency-labs/smlib 8311f8e).
pub fn move_end_point(curve: &mut Curve, point: Point3) -> Result<bool> {
    let n = curve.number_control_points()?;
    let CurveKind::BSpline(c) = curve.kind_mut() else {
        return Err(SolidError::invalid_input(
            OP_GAPS,
            "end point of a curve that is not a B-spline",
        ));
    };
    let set =
        ignored(c.set_control_point(ControlPointForm::NonRational, n.wrapping_sub(1), point, 1.0))?;
    Ok(set.is_some())
}
