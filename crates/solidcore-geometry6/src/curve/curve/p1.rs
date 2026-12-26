// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p1::*;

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
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p2::TessStepResult;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::p3::charge_query_work;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve_cache::CurveCache;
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
use crate::kernel::Kernel;
use crate::math::{
    max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, Tessellation};

/// Result of [`Curve::approximate_curve`].
#[derive(Debug, Clone)]
pub struct CurveApproximation {
    /// `rpNewBSplineCurve`: the approximation (a B-spline or a copy of this curve).
    pub curve: Curve,
    /// `rdAchievedTol`: the largest sampled distance; `None` where upstream does not
    /// write it (a degenerate curve).
    pub achieved_tol: Option<f64>,
}

pub fn reserve_fast_result_array(k: &Kernel, count: usize, fresh: bool) -> Result<()> {
    if let Some(work) = k.context.proof_work() {
        if count > 1 {
            work.disable();
            return Err(work.stopped(OP_GLOBAL));
        }
    }
    // Primary capacity4S plus one copiedS; fresh header is not paid twice.
    charge_query_work(k, Some(5 * 512 + if fresh { 64 } else { 0 }), OP_GLOBAL)
}

impl Curve {

    /// Whether the curve is a tangent field, or a projected, offset, in-volume or
    /// on-surface curve whose defining curve is one (through any number of them).
    pub fn rests_on_tangent_field(&self) -> bool {
        // far above any nesting a caller builds; a deeper chain is not searched further
        const MAX_WRAPPERS: usize = 64;
        let mut curve = self;
        for _ in 0..MAX_WRAPPERS {
            curve = match curve.kind() {
                CurveKind::TangentField(_) => return true,
                CurveKind::Projected(c) => c.curve(),
                CurveKind::CrvInVolume(c) => c.curve(),
                CurveKind::CrvOnSurf(c) => c.uv_curve(),
                CurveKind::Offset(c) => match c.base_curve() {
                    Some(base) => base,
                    None => return false,
                },
                _ => return false,
            };
        }
        false
    }
}
