// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmCurve`, part 3: the normal of a planar curve loop, closing small gaps in a
//! curve chain, stepping a given arc length along a curve, the local (Newton)
//! solvers of the curve (point, curve/curve, curve intersection) and the local solve
//! of the curve property global solver, with their evaluator objects
//! (`SmFindPCExtremaEFO`, `SmBestLineFitENFO`).
//!
//! Upstream: `source/SMLib/src/SmCurve.cpp`, `source/SMLib/inc/SmCurve.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`compute_crvs_normal`]                           | `SmCurve::ComputeCrvsNormal` (static)            |
//! | [`crvs_fix_gaps`], [`FixedGaps`]                  | `SmCurve::CrvsFixGaps` (static)                  |
//! | [`Curve::find_parameter_at_arc_length`], [`ArcLengthParameter`] | `SmCurve::FindParameterAtArcLength` |
//! | [`Curve::find_parameter_at_arc_length_within`] (a caller's accuracy, with its bound) | (none: solidcore) |
//! | `Curve::find_parameter_at_arc_length_with_zone_tol` (crate helper) | `SmCurve::FindParameterAtArcLength` (edge-owned curve) |
//! | [`Curve::local_point_solve`], [`PointSolveOptions`] | `SmCurve::LocalPointSolve`                     |
//! | [`Curve::local_curve_solve`], [`local_curve_solve`] | `SmCurve::LocalCurveSolve`                     |
//! | [`local_curve_intersect`], [`CurveIntersection`]  | `SmCurve::LocalCurveIntersect`                   |
//! | [`CurvePropertyGs::local_solve_branch_with_note`], [`CurvePropertyNote`] | `SmCurvePropertyGS::LocalSolve` |
//! | [`CurvePropertyGs::local_solve_branch`] ([`GlobalSolve::local_solve`] of [`CurvePropertyGs`]) | `SER(LocalSolve(...))` in `SmGlobalSolver::SolveIt` |
//! | `EvalFunction for` [`FindPcExtremaEfo`]           | `SmFindPCExtremaEFO::Evaluate`                   |
//! | [`BestLineFitEnfo`]                               | `SmBestLineFitENFO` (class, constructor, `HasIntervals`, `SetIntervals`, `Evaluate`) |
//! | `EvalNFunctions for` [`CcTangentIntEnfo`]         | `SmCCTangentIntENFO::Evaluate` (co-ported, unit `curve.curve_p5`) |
//!
//! Deviations:
//! - **Loop normal.** `ComputeCrvsNormal` sums the sampled polygon's area vector
//!   instead of upstream's weighted turns, so reflex corners cannot reverse a planar
//!   loop's normal (WR-587). An open chain closes by its chord. As the fork's change
//!   (tangency-labs/smlib be45e8d, unchanged to eaa998a), a failed point evaluation
//!   returns its status and a zero area is `SM_ERR_INVALID_INPUT` (`SER(Unitize)`),
//!   except that an open chain whose chord-closed area has no certain direction but
//!   which spans a plane answers that plane's normal (on the area's side, or its turns'
//!   when that is uncertain), and an area within its own rounding of zero is
//!   `SM_ERR_INVALID_INPUT` too. A sample that is not finite is `SM_ERR_INVALID_INPUT`
//!   (upstream would unitize a NaN); samples whose sums overflow are scaled by a power
//!   of two first (upstream would unitize an infinity). The sampling (5 chords per curve, 1 for a
//!   two-point curve) is upstream's.
//! - **Curve kinds.** `ComputeCrvsNormal` and `CrvsFixGaps` cast every curve to
//!   `SmBSplineCurve`. `ComputeCrvsNormal` only calls virtual members and the
//!   non-virtual `SmCurve::IsLinear`, so it takes any [`Curve`]. `CrvsFixGaps` calls
//!   the non-virtual `SmBSplineCurve::SetControlPoint`: moving an end point of any
//!   kind but [`CurveKind::BSpline`] is `InvalidInput` (upstream writes through the
//!   bad cast). Its curve list is reordered by [`fix_chain_curves_list`] (with
//!   duplicate deletion, as upstream) and returned with the count.
//! - **Out-params.** `FindParameterAtArcLength` returns [`ArcLengthParameter`]:
//!   `SM_ERR_NOT_CONVERGING` (returned upstream *with* the end parameter) is
//!   [`ArcLengthParameter::converged`] `false`. The local solvers return whether an
//!   answer was found with the [`Solution`] they filled in (a fresh
//!   [`Solution::new`] stands for the caller's; fields upstream does not write keep
//!   its values); the solution objects are the caller's handles. A start parameter
//!   below the first knot when stepping backwards (an out of bounds read upstream) is
//!   `InvalidInput`; a failed `SetMinMax` keeps the previous interval, as upstream.
//! - **Owner tolerance.** The crate-private arc-length entry point carries the
//!   owning edge's resolved zone tolerance through every length cache. This is
//!   independent of Newton's integration accuracy; the public entry point keeps
//!   the ordinary unresolved-owner behavior.
//! - **Generic operands.** [`local_curve_solve`] and [`local_curve_intersect`] are
//!   generic over [`CurveEvaluate`] (so the ellipse and B-spline callers can use
//!   them). The `SM_SO_3D_SIGNED_DIRECTED_MINIMIZE` operation builds
//!   `SmProjectedCurve`s of both curves and needs [`Curve`] operands: it is
//!   [`Curve::local_curve_solve`]; the generic function returns `InvalidInput` for it.
//!   Option vectors and values an operation dereferences without a `NULL` check are
//!   `InvalidInput` when missing; upstream's `NER` checks stay `SM_ERR_NULL_POINTER` (a ray
//!   solve's missing options are [`CurveFailure::PointSolveOptionMissing`]: that status, the
//!   caller's error, not a defect).
//! - **Property solver.** `SmCurvePropertyGS::LocalSolve` reads the curve back from
//!   the tree node's owner object; here the solver carries it
//!   ([`CurvePropertyGs::curve`], `InvalidInput` when not set) and the solution
//!   objects are the tree's owner handle. `return TRUE` from the `SmStatus` function
//!   (a projected corner at the rotation origin) is not an error: the local solve
//!   returns [`CurvePropertyNote::CornerOnViewAxis`] with its result, and the solver's
//!   step ([`CurvePropertyGs::local_solve_branch`]) stops on it as `SolveIt`'s `SER`
//!   does (a curve failure whose comparison status is `1`). A node without data is `InvalidInput`
//!   with status `SM_ERR_NULL_POINTER` (`NER`; a cache's tree has data at every node); a node whose data is not a leaf span is `InvalidInput` (upstream casts
//!   whatever `m_pData` holds).
//! - **`SmFindPCExtremaEFO::Evaluate`** is implemented for [`Curve`] (it calls the
//!   virtual `IsDegenerate`). An infinite evaluated tangent returns `SM_ERR`
//!   instead of looping forever while dividing infinity by ten; finite tangents
//!   retain upstream's exact scaling operations and order. For the minimisation that
//!   decides an intersection, `F` and `F'` are divided by `|C'|` where it is below 1
//!   (not upstream, #17735): the step is unchanged, and the `|F| < SM_EFF_ZERO` stop,
//!   which left the gap's component along a short curve's tangent up to
//!   `SM_EFF_ZERO / |C'|` from a point on it (beyond the intersection's tolerance), leaves
//!   it below `SM_EFF_ZERO` (the residual stop; the gap and angle tests stop as before). A
//!   stop ends the iteration only; the intersection is decided by the foot's distance
//!   against its tolerance. The
//!   separate [`MAX_PC_SCALE_STEPS`] cap is retained as a backstop and returns
//!   [`SolidError::InvalidInput`] after 400 divisions (a finite tangent needs at
//!   most 310). Upstream loops forever on the infinite rational B-spline tangent
//!   in fuzz `curve.curve_p9` fuzz01222.
//! - **`SmBestLineFitENFO`** keeps the solver's intervals as copies; its
//!   `m_dSolutionSize` / `m_dScaledZero` are fields read through
//!   [`EvalNFunctions::solution_size`] / [`EvalNFunctions::scaled_zero`]. The status
//!   of the tangent branch's `StaticEvaluate` is ignored, as upstream.
//! - **Ignored statuses.** Where upstream ignores a status (the evaluations of
//!   `ComputeCrvsNormal`, `CrvsFixGaps` and `LocalPointSolve`'s final point, the
//!   first span lengths of `FindParameterAtArcLength`, `GetKnots`, `SetControlPoint`,
//!   `SetCanonical`) the error is ignored and the previous value kept, except
//!   [`SolidError::Unported`], which is always propagated.
//! - **Callees of unit `curve.curve_p5`** (`SmCurve::Length`,
//!   `SmCurve::LocalPropertyAnalysis`, `sm_FindAdditionalCpGuess`, `SmCurve::IsPeriodic`
//!   and the `Evaluate` members of `SmCCIntersectENFO` and `SmFindCCNormalENFO`) are
//!   wired. `FindParameterAtArcLength` takes the kernel for `Length` (its curve cache
//!   reads the kernel's tolerances); `Length` of curved spans reaches `SmIntegrator`
//!   (the ported unit `mass.integrator`).
//! - **Statuses passed on (WR-663).** The statuses SMLib drops are passed on, as the
//!   fork (tangency-labs/smlib 8311f8e):`ComputeCrvsNormal` (a zero normal is the status),
//!   `FindParameterAtArcLength`, `LocalPointSolve`'s found point, the tangent-intersection
//!   evaluators and the projected `LocalCurveSolve`'s check; `CrvsFixGaps` leaves a gap
//!   that cannot be measured or closed open (not counted).
pub(crate) use ::solidcore_geometry4::curve::curve::p3::*;
pub(crate) use ::solidcore_geometry6::curve::curve::p3::*;
use crate::methods::*;

use crate::curve::curve::p2::{
    proj_signed_angle, property_angle, unitize_tangent, Curve, CurveEvaluate, CurveKind,
    CurvePropertyGs, CurvePropertyType,
};
use crate::curve::curve::p4::proj_dist;
use crate::curve::curve::p4::CcIntersectEnfo;
use crate::curve::curve::p4::CcTangentIntEnfo;
use crate::curve::curve::p4::ChainedCurves;
use crate::curve::curve::p4::FindCcNormalEnfo;
use crate::curve::curve::p4::FindPcExtremaEfo;
use crate::curve::curve::p5::{find_additional_cp_guess, is_periodic, local_property_analysis};
use crate::curve::projected_curve::{OwnsCurve, ProjectedCurve};
use crate::error::curve::{CurveFailure, PointSolveOption};
use crate::error::{ignored, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{Branch, GlobalSolve, SolverOperation};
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

/// `Evaluate` (from the left) into an `N`-entry array; entries not written stay
/// [`Vec3::UNDEF`].
pub fn eval_n<const N: usize, C: CurveEvaluate + ?Sized>(
    k: &Kernel,
    curve: &C,
    t: f64,
    num_derivs: usize,
    from_left: bool,
    non_zero_tangents: bool,
) -> Result<[Vec3; N]> {
    let mut out = [Vec3::UNDEF; N];
    if curve.try_evaluate_into(k, t, num_derivs, &mut out)? {
        return Ok(out);
    }
    let v = curve.evaluate(k, t, num_derivs, from_left, non_zero_tangents)?;
    for (d, s) in out.iter_mut().zip(v) {
        *d = s;
    }
    Ok(out)
}

impl<C1: CurveEvaluate + ?Sized, C2: CurveEvaluate + ?Sized> EvalNFunctions
    for CcIntersectEnfo<'_, C1, C2>
{
    fn has_intervals(&self) -> bool {
        CcIntersectEnfo::has_intervals(self)
    }

    fn set_intervals(
        &mut self,
        intervals: Option<&ExtentNd>,
        periodicities: Option<&[bool]>,
    ) -> Result<()> {
        CcIntersectEnfo::set_intervals(self, intervals, periodicities);
        Ok(())
    }

    fn solution_size(&self) -> f64 {
        self.solution_size
    }

    fn scaled_zero(&self) -> f64 {
        self.scaled_zero
    }

    /// `SmCCIntersectENFO::Evaluate` ([`CcIntersectEnfo::evaluate_equations`]).
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let k = self.kernel;
        self.evaluate_equations(k, x, f, jacobian)
    }
}

impl<C1: CurveEvaluate + ?Sized, C2: CurveEvaluate + ?Sized> EvalNFunctions
    for FindCcNormalEnfo<'_, C1, C2>
{
    /// `SmFindCCNormalENFO::Evaluate` ([`FindCcNormalEnfo::evaluate_equations`]).
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let k = self.kernel;
        self.evaluate_equations(k, x, f, jacobian)
    }
}

impl<C1: CurveEvaluate + ?Sized, C2: CurveEvaluate + ?Sized> EvalNFunctions
    for CcTangentIntEnfo<'_, C1, C2>
{
    /// `SmCCTangentIntENFO::Evaluate`: passes the call along to
    /// [`CcTangentIntEnfo::static_evaluate`] (co-ported from unit `curve.curve_p5`).
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let k = self.kernel;
        // pass the call along
        CcTangentIntEnfo::static_evaluate(k, self.curve1, self.curve2, x, f, jacobian)
    }
}

// ---- SmFindPCExtremaEFO -----------------------------------------------------------------

impl EvalFunction for FindPcExtremaEfo<'_, Curve> {
    /// `SmFindPCExtremaEFO::Evaluate`: `F = (C(t) - P) . C'(t)` and
    /// `F' = C'.C' + (C - P).C''` (the second order term limited to `-0.95 C'.C'`,
    /// negated for [`SolverOperation::Maximize`]), all scaled by the power of ten
    /// picked at the first call to keep `|C'|^2 <= 1e4`; when intersecting, both divided
    /// by `|C'|` where it is below 1 (not upstream, #17735). Found when the gap or its
    /// squared angle from the normal plane is below the squared tolerance. A zero
    /// tangent is a solution on a degenerate curve and `SM_ERR` otherwise; a zero gap
    /// is `SM_ERR` when maximising.
    fn evaluate(&mut self, t: f64, out: &mut FunctionValue, _signal_errors: bool) -> Result<()> {
        let k = self.kernel;
        // One actual EFO call: native D2 is separately debited by dispatch.
        charge_query_work(k, MAX_PC_SCALE_STEPS.checked_add(32), OP_PC)?;
        // init output
        out.f = 0.0;
        out.f_prime = 0.0;
        out.found_answer = false;

        // curve point
        let side = t < self.domain.mid();
        let mut pv: [Vec3; 3] = eval_n(k, self.curve, t, 2, side, true)?; // nonZeroTangent values

        // gap: sV = CurvePoint - TestPoint
        let mut sv = pv[0] - self.test_point;

        // Scale the problem down to a reasonable size (0-10000)
        if self.have_scale {
            let mut scale = 1.0;
            for _kk in 0..self.num_scale {
                scale *= 10.0;
            }
            if scale > 1.0 {
                sv = div(sv, scale);
                pv[0] = div(pv[0], scale);
                pv[1] = div(pv[1], scale);
                pv[2] = div(pv[2], scale);
            }
        } else {
            while pv[1].length_squared() > 1.0e4 {
                if pv[1].x.is_infinite() || pv[1].y.is_infinite() || pv[1].z.is_infinite() {
                    return Err(SolidError::curve(
                        OP_PC,
                        CurveFailure::InfiniteTangent { t },
                    ));
                }
                // (not upstream) an infinite tangent never scales down: see
                // MAX_PC_SCALE_STEPS
                if self.num_scale >= MAX_PC_SCALE_STEPS {
                    return Err(SolidError::invalid_input(
                        OP_PC,
                        "tangent too large to scale (upstream loops forever)",
                    ));
                }
                self.num_scale += 1;
                sv = div(sv, 10.0);
                pv[0] = div(pv[0], 10.0);
                pv[1] = div(pv[1], 10.0);
                pv[2] = div(pv[2], 10.0);
            }
            self.have_scale = true;
        }

        // Check for a zero length tangent.
        // If it's because of a degenerate curve, then we're already at a solution.
        // If not degenerate, we're at a singularity and can't do much.
        let tan_dot_tan = pv[1].dot(pv[1]);
        if tan_dot_tan < EFF_ZERO_SQ {
            // degenerate curve?  Just return that we are perp, where we are.
            if self.curve.is_degenerate(k, EFF_ZERO, None)? {
                out.f = 0.0;
                out.found_answer = true;
                return Ok(());
            }
            return Err(SolidError::curve(OP_PC, CurveFailure::ZeroTangent { t }));
        } // end zero tangent check

        let v_dot_v = sv.dot(sv);
        let v_dot_tan = sv.dot(pv[1]);
        let mut v_dot_2nd = sv.dot(pv[2]);

        // Evaluate Func = (C(t) - P) * C'(t)
        out.f = v_dot_tan;

        // 1st Deriv = C'(t) * C'(t) + (C(t) - P) * C"(t), the second order term
        // limited so that it cannot change the sign of the step. [B52]
        let lim_2d_deriv = 0.95; // Smaller values can slow down convergence.

        // Not upstream (WR-740, #2546): upstream holds F' at 0.05 C'.C' wherever the second
        // order term is below -0.95 C'.C'. Near a centre of curvature the true F' is
        // C'.C' (rho / R) for a point rho from the centre of a circle of radius R, so every
        // step there was (rho / R) / 0.05 of Newton's and the solve ran out of iterations
        // from within about R / 100 of the centre: no closest point on an arc from near its
        // centre. When minimising, where the full F' is positive (a minimum's side of the
        // centre of curvature) and the gap is within the limit's own angle of the normal
        // (|cos(gap, C')| below 0.05), F' is the full one, bounded below by
        // |cos(gap, C')| C'.C' so that a step never moves the foot along the curve farther
        // than the gap is long. Everywhere else it is upstream's: near the answer the step
        // is Newton's, far from it (where a full step would overshoot) upstream's damping.
        let full = tan_dot_tan + v_dot_2nd;
        let limit = 1.0 - lim_2d_deriv;
        let cos_sq = if v_dot_v > 0.0 {
            (v_dot_tan * v_dot_tan) / (v_dot_v * tan_dot_tan)
        } else {
            0.0
        };
        out.f_prime = if self.solver_operation == SolverOperation::Minimize
            && full > 0.0
            && cos_sq < limit * limit
        {
            full.max(cos_sq.sqrt() * tan_dot_tan)
        } else {
            if v_dot_2nd < -tan_dot_tan * lim_2d_deriv {
                v_dot_2nd = -tan_dot_tan * lim_2d_deriv;
            }
            tan_dot_tan + v_dot_2nd
        };

        // Set sign of 1st Derive for maximize
        if self.solver_operation == SolverOperation::Maximize {
            // Let - sign of FofT rule
            out.f_prime = -out.f_prime;
        }

        // (not upstream, #17735) For an intersection, along a tangent shorter than 1, F
        // and F' are divided by |C'|: F is then the gap's component along the unit
        // tangent and the Newton step -F/F' is unchanged. The solve stops at
        // |F| < SM_EFF_ZERO, and F = (C - P) . C' is that component times |C'|: undivided,
        // a short tangent stopped it with the component up to SM_EFF_ZERO / |C'|, so a
        // point on a 0.03 mm cubic was found 2e-11 off it and its intersection within the
        // scaled zero (1.5e-11) reported no point. Divided, the residual stop leaves the
        // component below SM_EFF_ZERO whatever the tangent (|C'| >= 1 already did). The
        // angular test below, unchanged, stops with the gap within SM_EFF_ZERO of square
        // to the tangent, a component below SM_EFF_ZERO times the gap. Neither bounds the
        // distance (a stationary point that is not the point stops it too, as it did
        // before): a stop only ends the iteration, and the intersection keeps the foot
        // only when its distance |C - P| is within the tolerance
        // (`CpGlobalSolver::local_solve_branch`). The tangent is not zero here (the test
        // above).
        if self.intersecting && tan_dot_tan < 1.0 {
            let tan_len = tan_dot_tan.sqrt();
            out.f /= tan_len;
            out.f_prime /= tan_len;
        }

        // Done when GapSize goes to zero
        if v_dot_v < self.squared_tolerance {
            // for SM_SO_MINIMIZE = SUCCESS
            //     SM_SO_MAXIMIZE = FAILURE
            if self.solver_operation == SolverOperation::Maximize {
                return Err(SolidError::curve(
                    OP_PC,
                    CurveFailure::PointOnCurveWhenMaximising { t },
                ));
            }
            out.found_answer = true;
            return Ok(());
        }

        // Find gap/CurveTangent angle from perpendicular squared
        // Test this to see if we satisfy our tolerance
        let gap_tan_angle_from_perp_squared = (v_dot_tan * v_dot_tan) / (v_dot_v * tan_dot_tan);
        if gap_tan_angle_from_perp_squared < self.squared_tolerance {
            out.found_answer = true;
            return Ok(());
        }

        // all done
        Ok(())
    }
}

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry8Part7: Sized {
    fn local_point_solve<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        op: SolverOperation,
        test_point: Point3,
        opts: &PointSolveOptions<'_>,
        guess: f64,
    ) -> Result<(bool, Solution<O>)>;
    fn local_point_solve_held<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        op: SolverOperation,
        test_point: Point3,
        opts: &PointSolveOptions<'_>,
        guess: f64,
        intersecting: bool,
    ) -> Result<(bool, Solution<O>)>;
}

impl CurveInGeometry8Part7 for Curve {
    /// The parameter in `interval` near `guess` solving `op` for `test_point`
    /// (`SmCurve::LocalPointSolve`): the closest / farthest point or a normal foot
    /// ([`SolverOperation::Minimize`], `Maximize`, `Normalize`, `Intersect`) by
    /// Newton's method on [`FindPcExtremaEfo`] (a solution clamped to the interval
    /// counts, except when normalising), a point at the target distance
    /// ([`SolverOperation::AtDistance`], by [`crate::curve::curve::p4::CpDistAtEnfo`]),
    /// or the curve point closest to a ray ([`SolverOperation::Rayfire`],
    /// `Signed3dDirectedMinimize`, through `LocalPropertyAnalysis`). Returns whether
    /// an answer was found and the solution (type, value and first parameter; the
    /// whole `LocalPropertyAnalysis` solution for a ray).
    ///
    /// # Errors
    ///
    /// [`CurveFailure::PointSolveOptionMissing`] (status `SM_ERR_NULL_POINTER`, kind
    /// `InvalidInput`) for a ray without distance tolerance or vectors; `InvalidInput` for an empty vector array or a missing target distance;
    /// `SM_ERR` when the at-distance solver fails; those of the evaluations and of
    /// `LocalPropertyAnalysis`. A failing Newton iteration of the other operations is no
    /// answer, as upstream.
    fn local_point_solve<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        op: SolverOperation,
        test_point: Point3,
        opts: &PointSolveOptions<'_>,
        guess: f64,
    ) -> Result<(bool, Solution<O>)> {
        self.local_point_solve_held(k, interval, op, test_point, opts, guess, false)
    }

    /// [`Curve::local_point_solve`] for a minimisation that decides an intersection
    /// when `intersecting` (not upstream, #17735): the Newton solve's residual stop
    /// (`|F| < SM_EFF_ZERO`) then leaves the gap's component along the tangent below
    /// `SM_EFF_ZERO` ([`FindPcExtremaEfo::intersecting`]). The solve also stops on
    /// [`FindPcExtremaEfo`]'s own tests, a gap below `SM_EFF_ZERO` or within an angle of
    /// `SM_EFF_ZERO` of square to the tangent, which bounds that component only relative to
    /// the gap. Whichever stop ends it, the solution's value is the foot's distance from the
    /// point, which the intersection compares with its tolerance.
    ///
    /// # Errors
    ///
    /// As [`Curve::local_point_solve`].
    fn local_point_solve_held<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        op: SolverOperation,
        test_point: Point3,
        opts: &PointSolveOptions<'_>,
        guess: f64,
        intersecting: bool,
    ) -> Result<(bool, Solution<O>)> {
        if let Some(work) = k.context.proof_work() {
            if op != SolverOperation::Minimize {
                work.disable();
                return Err(work.stopped(OP_POINT));
            }
        }
        charge_local_scalar_work(k, OP_POINT)?;
        let mut solution = Solution::new();

        // Final solution will be within the interval.
        let guess = interval.clamp_value(guess);

        // for RAYFIRE and SIGNED_MINIMIZE
        if op == SolverOperation::Rayfire || op == SolverOperation::Signed3dDirectedMinimize {
            // check inputs
            let dist_tol = opts
                .distance_tolerance
                .ok_or_else(|| missing_ray_option(PointSolveOption::DistanceTolerance))?;
            let vectors = opts
                .vectors
                .ok_or_else(|| missing_ray_option(PointSolveOption::Vectors))?;
            let vec0 = *vectors
                .first()
                .ok_or(SolidError::invalid_input(OP_POINT, "empty option vectors"))?;

            // locals
            let mut sol = Solution::new();
            let vecs = [test_point, vec0];

            // Find point on curve with closest projection to [testPoint, OptVec[0]] plane
            let found = local_property_analysis(
                k,
                self,
                interval,
                CurvePropertyType::ProjectedPointMinimize,
                guess,
                Some(dist_tol),
                &vecs,
                &mut sol,
            )?;

            // quit when no answer was found
            if !found {
                return Ok((false, solution));
            }

            // get Curve solution point
            let pnt = self.evaluate_point(k, sol.start.param(0)?)?;

            // Project CurvePoint to [testPoint, OptVec[0]] line
            let param = line_closest_point(vecs[0], vecs[1], pnt);
            let pnt_on_vec = vecs[0] + param * vecs[1];

            // when Ray/Curve gap is less than optDistTol
            if pnt_on_vec.distance(pnt) < dist_tol {
                // output the solution
                sol.start.solution_value = param;
                return Ok((true, sol));
            }

            return Ok((false, solution));
        } // end SolverOperation == RAYFIRE or SIGNED_DIRECTED_MINIMIZE check

        if op == SolverOperation::AtDistance {
            let target = opts.target_distance.ok_or(SolidError::invalid_input(
                OP_POINT,
                "missing target distance",
            ))?;
            let mut intervals = ExtentNd::new(4);
            let unbounded = Extent1d::from_raw(-BIG_DOUBLE, BIG_DOUBLE);
            for (i, ivl) in [*interval, unbounded, unbounded, unbounded]
                .into_iter()
                .enumerate()
            {
                if let Some(slot) = intervals.get_mut(i) {
                    *slot = ivl;
                }
            }
            // Otherwise it will stop at ends.
            let periodicities = [false; 4];

            let mut eval = crate::curve::curve::p4::CpDistAtEnfo::new(
                k,
                self,
                test_point,
                target,      // Desired GapSizeSq
                EFF_ZERO_SQ, // currently not used
            );
            let mut ls = LocalSolveNd::new(&mut eval, Some(&intervals), Some(&periodicities));

            let guess_t = [guess, 0.1, 0.1, 0.1];
            let r = match ls.solve_it(&guess_t, EFF_ZERO) {
                Ok(r) => r,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                // some sort of error in solver
                Err(e) => {
                    return Err(Failure::new(OP_POINT, CurveFailure::LocalSolveFailed)
                        .caused_by(e)
                        .into_error());
                }
            };
            if r.found {
                let t0 = r.x.first().copied().unwrap_or(0.0);
                solution.solution_type = SolutionType::SingleValue;
                set_param(&mut solution.start, 0, t0)?;
                let eval_pnt = self.evaluate_point(k, t0)?;
                solution.start.solution_value = eval_pnt.distance(test_point);
                return Ok((true, solution));
            }
            return Ok((false, solution));
        } // end eSolverOperation == SM_SO_AT_DISTANCE check

        // For all other operation cases - Use Newton-Raphson to solve
        let mut efo = FindPcExtremaEfo::new(
            k,
            self,
            test_point,
            *interval,
            EFF_ZERO_SQ, // NR iter stops when gapSize or Angle from Perp gets smaller than SM_EFF_ZERO
            op,
        );
        efo.intersecting = intersecting;
        let mut ls = LocalSolve1d::with_interval(*interval, false);
        // acceptable accuracy when Func(t) < tolerance
        let solved = ls.solve_it(&mut efo, guess, 1.0e-8);
        charge_query_work(k, Some(0), OP_POINT)?;
        let r = match solved {
            Ok(r) => r,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            // some solver error - return without answer
            Err(_) => return Ok((false, solution)),
        };

        // when SolveIt failed to converge
        if !r.found {
            // Don't report failures to converge due to hitting bounds
            // (except for operation = SM_SO_NORMALIZE) because these
            // failures are really successful bounded value solutions
            // reported in dFoundT.
            if ls.termination_reason() != TerminationReason::OutOfBounds
                || op == SolverOperation::Normalize
            {
                // when normalizing must be within bounds
                return Ok((false, solution));
            }
        } // end no solution branch

        // else when SolveIt did converge or found a bounded value
        //   let solutionValue = dist(TestPoint,SolutionPoint)
        // (status ignored upstream; passed on as the fork, tangency-labs/smlib 8311f8e)
        let found_pnt = self.evaluate_point(k, r.t)?;

        solution.solution_type = SolutionType::SingleValue;
        solution.start.solution_value = found_pnt.distance(test_point);
        set_param(&mut solution.start, 0, r.t)?;

        // all done
        Ok((true, solution))
    }
}

pub fn projected_minimum_stationary<C: CurveEvaluate + ?Sized>(
    k: &Kernel,
    curve: &C,
    t: f64,
    interval: &Extent1d,
    gap: Vec3,
    normal: Vec3,
    tol: f64,
) -> Result<bool> {
    if !t.is_finite() || t < interval.min() || t > interval.max() {
        return Ok(false);
    }
    // At an interior knot the two one-sided derivatives can differ. Test
    // each feasible direction, without replacing a zero tangent.
    for from_left in [true, false] {
        if (from_left && t == interval.min()) || (!from_left && t == interval.max()) {
            continue;
        }
        let values = eval_n::<2, _>(k, curve, t, 1, from_left, false)?;
        let tangent = normal.cross(values[1]).cross(normal);
        if !projected_minimum_slope_ok(t, interval, gap, tangent, tol, from_left) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The local curve/curve solve of every operation but
/// [`SolverOperation::Signed3dDirectedMinimize`] (see [`local_curve_solve`]).
pub fn curve_solve_newton<O: Copy, C1, C2>(
    k: &Kernel,
    this: &C1,
    interval: &Extent1d,
    other: &C2,
    other_interval: &Extent1d,
    op: SolverOperation,
    dist_tol_3d: f64,
    target_distance: Option<f64>,
    opt_vectors: Option<&[Vec3]>,
    guesses: [f64; 2],
    objects: [Option<O>; 2],
    rejected_feasible_distance: Option<&mut f64>,
) -> Result<(bool, Solution<O>)>
where
    C1: CurveEvaluate + ?Sized,
    C2: CurveEvaluate + ?Sized,
{
    let mut solution = Solution::new();

    let mut intervals = ExtentNd::new(2);
    for (i, ivl) in [*interval, *other_interval].into_iter().enumerate() {
        if let Some(slot) = intervals.get_mut(i) {
            *slot = ivl;
        }
    }

    // Local solvers should not jump across seams:
    let periodicities = [false, false];

    let mut at_dist_sq = 0.0;
    if let Some(d) = target_distance {
        at_dist_sq = d * d;
    }

    let mut eval = FindCcNormalEnfo::new(
        k,
        this,
        other,
        EFF_ZERO * EFF_ZERO,
        at_dist_sq,
        op,
        opt_vectors,
    );
    let mut ls = LocalSolveNd::new(&mut eval, Some(&intervals), Some(&periodicities));

    ls.set_boundary_handler(BoundaryHandler::TotalBoundaryHits, 8);

    if op == SolverOperation::AtDistance {
        ls.set_maximum_iterations(300); // This one tends to have slower convergance
    }
    let r = ls.solve_it(&guesses, dist_tol_3d)?;
    let sol0 = r.x.first().copied().unwrap_or(0.0);
    let sol1 = r.x.get(1).copied().unwrap_or(0.0);

    // Fill in rSolution in any event.  It might be a better solution than
    // the input guesses, and the caller can check for that if desired.
    solution.solution_type = SolutionType::SingleValue;
    solution.num_objects = 2;
    solution.objects[0] = objects[0];
    solution.objects[1] = objects[1];
    let pnt1 = this.evaluate_point(k, sol0)?;
    let pnt2 = other.evaluate_point(k, sol1)?;
    solution.start.solution_value = pnt1.distance(pnt2);

    // Note that for projected operations we only have one vector and that
    // is the normal.  For directed operations the direction vector is also
    // available.
    if matches!(
        op,
        SolverOperation::ProjectedMinimize
            | SolverOperation::ProjectedMaximize
            | SolverOperation::SignedDirectedMinimize
            | SolverOperation::DirectedMinimize
            | SolverOperation::DirectedMaximize
            | SolverOperation::SignedPivotMinimize
    ) {
        let vec = |i: usize| -> Result<Vec3> {
            opt_vectors
                .and_then(|v| v.get(i))
                .copied()
                .ok_or(SolidError::invalid_input(OP_CURVE, "missing option vector"))
        };
        let normal = vec(0)?;
        let mut direction = vec(0)?;
        if matches!(
            op,
            SolverOperation::SignedDirectedMinimize
                | SolverOperation::DirectedMinimize
                | SolverOperation::DirectedMaximize
        ) {
            direction = vec(1)?;
        }

        if op == SolverOperation::SignedPivotMinimize {
            direction = vec(2)?;
            let sol_pt = other.evaluate_point(k, sol1)?;
            solution.start.solution_value =
                proj_signed_angle(pnt1, sol_pt, vec(1)?, normal, direction)?;
        } else {
            solution.start.solution_value =
                proj_dist(k, other, sol1, pnt1, normal, true, direction, op)?;
        }
    }

    let mut found = true;

    // Solution value in this case is not the distance.
    if op == SolverOperation::SurfaceProjectedIntersect {
        let mut obj_fcns = [0.0; 2];
        // (status ignored upstream; Not used by Evaluate; passed on as the fork,
        // tangency-labs/smlib 8311f8e)
        ls.evaluator().evaluate(&r.x, &mut obj_fcns, None)?;
        solution.start.solution_value = obj_fcns[0].abs() + obj_fcns[1].abs();

        // For a legitimate crossing, this should be extremely precise.
        // Check for spurious solutions caused by hitting cache boundaries.
        if solution.start.solution_value > 1000.0 * EFF_ZERO {
            if let Some(ivls) = ls.intervals() {
                let on = |i: usize, v: f64| {
                    ivls.get(i)
                        .is_some_and(|ivl| ivl.is_value_on_boundary(v, EFF_ZERO).0)
                };
                if on(0, sol0) {
                    found = false;
                }
                if on(1, sol1) {
                    found = false;
                }
            }

            if !found {
                return Ok((false, solution));
            }
        }
    }

    set_param(&mut solution.start, 0, sol0)?;
    set_param(&mut solution.start, 1, sol1)?;

    if !r.found {
        // If we terminate because of hitting bounds that
        // is ok in the closest point problem.  We have
        // returned the bound hit in dFoundT.
        // When normalizing must be within bounds.
        // Also for tangency. [Unit tests]
        if ls.termination_reason() != TerminationReason::OutOfBounds
            || matches!(
                op,
                SolverOperation::Normalize
                    | SolverOperation::AtDistance
                    | SolverOperation::ProjectedTangency
                    | SolverOperation::SurfaceProjectedIntersect
            )
        {
            return Ok((false, solution));
        }
    }

    // An unsuccessful Newton solve that hits a bound is not evidence that
    // the other parameter has stopped descending (#14238). Keep the candidate
    // in the result, but do not promote it when a feasible descent remains.
    if !r.found && op == SolverOperation::ProjectedMinimize {
        let normal = opt_vectors
            .and_then(|v| v.first())
            .copied()
            .ok_or(SolidError::invalid_input(OP_CURVE, "missing option vector"))?;
        let gap = normal.cross(pnt1 - pnt2).cross(normal);
        if !projected_minimum_stationary(k, this, sol0, interval, gap, normal, dist_tol_3d)?
            || !projected_minimum_stationary(
                k,
                other,
                sol1,
                other_interval,
                -gap,
                normal,
                dist_tol_3d,
            )?
        {
            found = false;
            // A nonstationary pair is not a minimum, but its evaluated distance
            // still bounds the minimum from above when both parameters are feasible.
            let distance = solution.start.solution_value;
            if let Some(best) = rejected_feasible_distance {
                if interval.contains_value(sol0, 0.0)
                    && other_interval.contains_value(sol1, 0.0)
                    && distance.is_finite()
                    && distance >= 0.0
                {
                    *best = best.min(distance);
                }
            }
        }
    }

    Ok((found, solution))
}

/// The local solution of `op` between `this` over `interval` and `other` over
/// `other_interval` from the parameters `guesses` (`SmCurve::LocalCurveSolve`):
/// Newton's method on the curve/curve normal equations (`SmFindCCNormalENFO`). The
/// solution (filled in even when none is accepted) has both parameters, the objects
/// `objects` and the distance (the projected distance or signed pivot angle for the
/// projected, directed and pivot operations; `|F0| + |F1|` for
/// [`SolverOperation::SurfaceProjectedIntersect`], rejected when large on an
/// interval bound). A solution stopped out of bounds counts except when normalising,
/// at distance, for tangency and the surface projected intersection.
///
/// # Errors
///
/// `InvalidInput` for [`SolverOperation::Signed3dDirectedMinimize`] (see
/// [`Curve::local_curve_solve`]) or a missing option vector; those of the solver
/// and evaluations.
pub fn local_curve_solve<O: Copy, C1, C2>(
    k: &Kernel,
    this: &C1,
    interval: &Extent1d,
    other: &C2,
    other_interval: &Extent1d,
    op: SolverOperation,
    dist_tol_3d: f64,
    target_distance: Option<f64>,
    opt_vectors: Option<&[Vec3]>,
    guesses: [f64; 2],
    objects: [Option<O>; 2],
) -> Result<(bool, Solution<O>)>
where
    C1: CurveEvaluate + ?Sized,
    C2: CurveEvaluate + ?Sized,
{
    if op == SolverOperation::Signed3dDirectedMinimize {
        return Err(SolidError::invalid_input(
            OP_CURVE,
            "the 3D signed directed minimum needs Curve operands",
        ));
    }
    curve_solve_newton(
        k,
        this,
        interval,
        other,
        other_interval,
        op,
        dist_tol_3d,
        target_distance,
        opt_vectors,
        guesses,
        objects,
        None,
    )
}

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry8Part8: Sized {
    fn local_curve_solve<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        op: SolverOperation,
        dist_tol_3d: f64,
        target_distance: Option<f64>,
        opt_vectors: Option<&[Vec3]>,
        guesses: [f64; 2],
        objects: [Option<O>; 2],
    ) -> Result<(bool, Solution<O>)>;
}

impl CurveInGeometry8Part8 for Curve {
    /// [`local_curve_solve`] of this curve with `other`, including
    /// [`SolverOperation::Signed3dDirectedMinimize`]: the curves projected along the
    /// first option vector are intersected ([`local_curve_intersect`]) and the
    /// signed 3D distance between the intersection points is the solution value
    /// (signed by the first option vector); when they do not intersect, nearly
    /// coplanar curves are solved as [`SolverOperation::SignedDirectedMinimize`] and
    /// accepted when the gap is within 1 degree of the vector.
    ///
    /// # Errors
    ///
    /// As [`local_curve_solve`]; `InvalidInput` for the 3D signed operation without
    /// option vectors.
    fn local_curve_solve<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        op: SolverOperation,
        dist_tol_3d: f64,
        target_distance: Option<f64>,
        opt_vectors: Option<&[Vec3]>,
        guesses: [f64; 2],
        objects: [Option<O>; 2],
    ) -> Result<(bool, Solution<O>)> {
        if op != SolverOperation::Signed3dDirectedMinimize {
            return curve_solve_newton(
                k,
                self,
                interval,
                other,
                other_interval,
                op,
                dist_tol_3d,
                target_distance,
                opt_vectors,
                guesses,
                objects,
                None,
            );
        }

        // Do intersection and then compute 3D distance
        let mut solution = Solution::new();
        let vectors = opt_vectors.ok_or(SolidError::invalid_input(
            OP_CURVE,
            "missing option vectors",
        ))?;
        let vec0 = *vectors
            .first()
            .ok_or(SolidError::invalid_input(OP_CURVE, "missing option vector"))?;
        let origin = Vec3::new(0.0, 0.0, 0.0);
        let aux_data = Vec3::new(0.0, 0.0, 0.0);
        let proj1 = Self::from(ProjectedCurve::new(
            self.clone(),
            Some(origin),
            Some(vec0),
            Some(aux_data),
            ProjectionType::Parallel,
            OwnsCurve::No,
        )?);
        let proj2 = Self::from(ProjectedCurve::new(
            other.clone(),
            Some(origin),
            Some(vec0),
            Some(aux_data),
            ProjectionType::Parallel,
            OwnsCurve::No,
        )?);

        // find projected curve intersections
        let isect = local_curve_intersect(
            k,
            &proj1,
            interval,
            &proj2,
            other_interval,
            dist_tol_3d,
            guesses[0],
            guesses[1],
        )?;
        let Some(isect) = isect else {
            // Check for coplanarity case and use separate solver

            // curve values at guess parameters
            let pv1: [Vec3; 2] = eval_n(k, self, guesses[0], 1, true, true)?; // nonZeroTangent values
            let pv2: [Vec3; 2] = eval_n(k, other, guesses[1], 1, true, true)?; // nonZeroTangent values

            let norm = pv1[1].cross(vec0);
            if norm.length_squared() < EFF_ZERO_SQ {
                return Ok((false, solution));
            }
            let norm = norm.unitize()?;
            let d = -norm.dot(pv1[0]);
            let dist = norm.dot(pv2[0]) + d;
            let tol = EFF_ZERO_SQRT * (1.0 + pv2[0].max_dimension());
            if dist.abs() > tol {
                return Ok((false, solution));
            }
            if norm.dot(pv2[1]) > EFF_ZERO_SQRT {
                return Ok((false, solution));
            }
            // If make it here then we are likely to have a coplanar curves case
            // use a different solver to fix the problem.
            let vecs = [norm, vec0];
            let (found, sol) = self.local_curve_solve(
                k,
                interval,
                other,
                other_interval,
                SolverOperation::SignedDirectedMinimize,
                dist_tol_3d,
                target_distance,
                Some(&vecs),
                guesses,
                objects,
            )?;
            if !found {
                return Ok((false, solution));
            }

            // Make sure resulting points lie parallel to the vector
            let p1 = self.evaluate_point(k, sol.start.param(0)?)?;
            let p2 = other.evaluate_point(k, sol.start.param(1)?)?;
            let vec = p2 - p1;
            if vec.length_squared() < EFF_ZERO_SQ {
                return Ok((false, solution));
            }
            let mut angle = vec.angle_between(vec0)?;
            if angle > PI / 2.0 {
                angle = PI - angle;
            }
            if angle > 1.0 * PI / 180.0 {
                return Ok((false, solution));
            }

            solution = sol;
            solution.num_objects = 2;
            solution.objects[0] = objects[0];
            solution.objects[1] = objects[1];
            return Ok((true, solution));
        };

        let p1 = self.evaluate_point(k, isect.my_param)?;
        let p2 = other.evaluate_point(k, isect.other_param)?;
        let vec = p2 - p1;
        let mut dist = vec.length();
        if vec.dot(vec0) < 0.0 {
            dist = -dist;
        }
        solution.solution_type = SolutionType::SingleValue;
        solution.num_variables = 2;
        solution.start.solution_value = dist;
        set_param(&mut solution.start, 0, isect.my_param)?;
        set_param(&mut solution.start, 1, isect.other_param)?;
        solution.num_objects = 2;
        solution.objects[0] = objects[0];
        solution.objects[1] = objects[1];
        Ok((true, solution))
    }
}

/// Distance between `this` at `t1` and `other` at `t2` (positions of nonZeroTangent
/// evaluations) and both evaluations.
fn deviation_at<C1, C2>(
    k: &Kernel,
    this: &C1,
    other: &C2,
    t1: f64,
    t2: f64,
) -> Result<(f64, [Vec3; 2], [Vec3; 2])>
where
    C1: CurveEvaluate + ?Sized,
    C2: CurveEvaluate + ?Sized,
{
    let pv1: [Vec3; 2] = eval_n(k, this, t1, 1, true, true)?; // nonZeroTangent values
    let pv2: [Vec3; 2] = eval_n(k, other, t2, 1, true, true)?; // nonZeroTangent values
    Ok((pv1[0].distance(pv2[0]), pv1, pv2))
}

/// The intersection of `this` over `interval` and `other` over `other_interval`
/// near the guesses (`SmCurve::LocalCurveIntersect`): Newton's method on the
/// curve/curve intersection equations (`SmCCIntersectENFO`, accuracy
/// `SM_EFF_ZERO / 10`, acceptable `2 dist_tol`); a result within `dist_tol` is
/// polished by a second solve from it, then by the closest approach of the curves
/// ([`local_curve_solve`], [`SolverOperation::Minimize`]) and, for nearly parallel
/// tangents, by the tangent intersection equations. `None` when no intersection is
/// found near the guesses.
///
/// # Errors
///
/// Those of the solvers and evaluations.
pub fn local_curve_intersect<C1, C2>(
    k: &Kernel,
    this: &C1,
    interval: &Extent1d,
    other: &C2,
    other_interval: &Extent1d,
    dist_tol: f64,
    my_guess: f64,
    other_guess: f64,
) -> Result<Option<CurveIntersection>>
where
    C1: CurveEvaluate + ?Sized,
    C2: CurveEvaluate + ?Sized,
{
    // locals
    let mut intervals = ExtentNd::new(2);
    for (i, ivl) in [*interval, *other_interval].into_iter().enumerate() {
        if let Some(slot) = intervals.get_mut(i) {
            *slot = ivl;
        }
    }
    // Do not utilize periodicities in local solver -- local solvers
    // should not jump across seams.
    let periodicities = [false, false];

    let guess_t = [my_guess, other_guess];

    // create a newton raphson solver object containing a curve/curve evaluator.
    let mut eval = CcIntersectEnfo::new(k, this, other, EFF_ZERO * EFF_ZERO / 10000.0);
    let mut ls = LocalSolveNd::new(&mut eval, Some(&intervals), Some(&periodicities));

    // Pick up close solutions and then test them
    ls.set_desired_accuracy(EFF_ZERO / 10.0);
    ls.set_boundary_handler(BoundaryHandler::HitsAllBoundaries, 3);

    // look for a newton raphson solution
    let r = ls.solve_it(&guess_t, dist_tol * 2.0)?;
    let mut sol = [
        r.x.first().copied().unwrap_or(0.0),
        r.x.get(1).copied().unwrap_or(0.0),
    ];

    // when a solution was found
    if !r.found {
        // arrive here when no answer is found
        return Ok(None);
    }

    // get solution deviation
    let (mut deviation, mut pv1, mut pv2) = deviation_at(k, this, other, sol[0], sol[1])?;

    // Be happy with a result within the really tight tolerance:
    if deviation < EFF_ZERO_SQ {
        return Ok(Some(CurveIntersection {
            my_param: sol[0],
            other_param: sol[1],
            deviation,
        }));
    }

    // when deviation is within the loose tolerance
    if deviation >= dist_tol {
        return Ok(None);
    }

    // If it's not real tight,
    // see if we can improve it by starting again at the solution.
    // [my_shell_demo iter: 2]
    if deviation > EFF_ZERO {
        // save current solutions
        let old_sol = sol;
        let old_guess = guess_t;

        // However, if the solution didn't move,
        // no sense trying again.
        if !are_same_to_tol(old_sol[0], old_guess[0], EFF_ZERO_SQRT)
            || !are_same_to_tol(old_sol[1], old_guess[1], EFF_ZERO_SQRT)
        {
            // create a second NewtonRaphson Solver
            let mut eval2 = CcIntersectEnfo::new(k, this, other, EFF_ZERO * EFF_ZERO / 10000.0);
            let mut ls2 = LocalSolveNd::new(&mut eval2, Some(&intervals), Some(&periodicities));

            // Pick up close solutions and then test them
            ls2.set_desired_accuracy(EFF_ZERO / 10.0);
            ls2.set_boundary_handler(BoundaryHandler::HitsAllBoundaries, 3);

            // use current solutions as next guesses (the old guess is restored
            // afterwards upstream)
            let guess2 = sol;

            // solve starting at previous solution
            let r2 = ls2.solve_it(&guess2, dist_tol * 2.0)?;
            sol = [
                r2.x.first().copied().unwrap_or(0.0),
                r2.x.get(1).copied().unwrap_or(0.0),
            ];

            // when a better solution was found - store it
            if r2.found {
                // get new deviation
                let (new_deviation, npv1, npv2) = deviation_at(k, this, other, sol[0], sol[1])?;
                pv1 = npv1;
                pv2 = npv2;

                // when new deviation is better than last, store it
                if new_deviation < deviation {
                    deviation = new_deviation;
                } else {
                    // restore old solution
                    sol = old_sol;
                }
            } else {
                // didn't find a solution, restore old one
                sol = old_sol;
            }
        } // end first solution uv not the same as guess uv branch
    } // end deviation larger than zero check

    // If we did not converge to an exact intersection (with nonZero length intervals)
    //  then try finding minimum distance between spans using intersection as start point.
    if deviation > EFF_ZERO
        && !are_same(interval.min(), interval.max())
        && !are_same(other_interval.min(), other_interval.max())
    {
        // Find minimum distance between spans as best possible answer
        let (found, s) = local_curve_solve::<(), C1, C2>(
            k,
            this,
            interval,
            other,
            other_interval,
            SolverOperation::Minimize,
            dist_tol,
            None,
            None,
            sol,
            [None, None],
        )?;

        // when a better solution was found
        if found && s.start.solution_value < deviation {
            deviation = s.start.solution_value;
            sol = [s.start.param(0)?, s.start.param(1)?];
        } // end found a better solution check
    } // end did not converge to an exact solution check

    // If the curves are nearly parallel,
    // an SmCCTangentIntENFO can often do better.
    if deviation > EFF_ZERO && pv1[1].is_parallel_to(pv2[1], 2.0) {
        let mut eval2 = CcTangentIntEnfo::new(k, this, other, EFF_ZERO * EFF_ZERO);
        let periodicities2 = [
            is_periodic(k, this, interval)?,
            is_periodic(k, other, other_interval)?,
        ];

        let guess_t2 = sol;

        let mut ls2 = LocalSolveNd::new(&mut eval2, Some(&intervals), Some(&periodicities2));

        // Pick up close solutions and then test them
        ls2.set_desired_accuracy(EFF_ZERO_SQ); // very tight
                                               // See if answer is better than one we found
        let r2 = ls2.solve_it(&guess_t2, dist_tol * 2.0)?;
        let sol2 = [
            r2.x.first().copied().unwrap_or(0.0),
            r2.x.get(1).copied().unwrap_or(0.0),
        ];
        let (new_deviation, _, _) = deviation_at(k, this, other, sol2[0], sol2[1])?;
        if new_deviation < deviation {
            return Ok(Some(CurveIntersection {
                my_param: sol2[0],
                other_param: sol2[1],
                deviation: new_deviation,
            }));
        }
    } // end tangent processor check

    // store the output and quit
    Ok(Some(CurveIntersection {
        my_param: sol[0],
        other_param: sol[1],
        deviation,
    }))
}

impl<'t, O: SolutionObject + 't> CurvePropertyGs<'t, O> {
    /// `SmCurvePropertyGS::LocalSolve` on the curve leaf `branch[0]` (always returns
    /// `rbNeedsMoreSubdivision` false): for the angle properties the span is skipped
    /// when no pseudo box corner beats the best answer; the span interval is limited
    /// to the solver's; for the angle and plane intersection properties a span end
    /// at a less than G1 continuity is a candidate solution (a plane intersection
    /// span lying in the plane is a range solution); then `LocalPropertyAnalysis`
    /// from the span middle (and its ends and quarters for the other properties) adds
    /// the solutions found, a span with three exact guesses becoming a range.
    ///
    /// This is the solver's step ([`GlobalSolve::local_solve`]), which stops on the
    /// note of [`CurvePropertyGs::local_solve_branch_with_note`] as upstream's
    /// `SmGlobalSolver::SolveIt` stops on the status `1` (`SER`): the note's error
    /// ([`CurvePropertyNote::into_error`]).
    ///
    /// # Errors
    ///
    /// Those of [`CurvePropertyGs::local_solve_branch_with_note`], and its note's error.
    pub fn local_solve_branch(&mut self, k: &Kernel, branch: &Branch) -> Result<bool> {
        match self.local_solve_branch_with_note(k, branch)? {
            (_, Some(note)) => Err(note.into_error()),
            (needs_more_subdivision, None) => Ok(needs_more_subdivision),
        }
    }

    /// [`CurvePropertyGs::local_solve_branch`] with its note on the success path: for
    /// the angle properties, a pseudo box corner that projects onto the view origin ends
    /// the local solve at once with [`CurvePropertyNote::CornerOnViewAxis`] (upstream
    /// `return TRUE` from the `SmStatus` function), with no more subdivision.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a node without data (status `SM_ERR_NULL_POINTER`) or a
    /// missing branch node, curve, option vector or value or a node that is not a curve
    /// leaf; those of the evaluations, `LocalPropertyAnalysis` and
    /// `sm_FindAdditionalCpGuess`.
    pub fn local_solve_branch_with_note(
        &mut self,
        k: &Kernel,
        branch: &Branch,
    ) -> Result<(bool, Option<CurvePropertyNote>)> {
        // init output
        let needs_more_subdivision = false;

        // locals
        let curve_node_id = branch[0].ok_or(SolidError::invalid_input(OP_GS, "null curve node"))?;
        let tree = self.base.tree(0)?;
        let curve_node = tree.node(curve_node_id)?;
        if matches!(curve_node.data, NodeData::None) {
            return Err(SolidError::curve(OP_GS, CurveFailure::CurveNodeWithoutData));
        }
        let bez_span = *tree.curve_span(curve_node)?;
        let owner = tree.owner_object()?;

        let curve = self
            .curve
            .ok_or(SolidError::invalid_input(OP_GS, "solver without curve"))?;
        let mut ivl = *bez_span.interval();
        let prop = self.property;

        if matches!(
            prop,
            CurvePropertyType::MinimizeAngleToPlane
                | CurvePropertyType::MinimizeDirectedAngle
                | CurvePropertyType::MinimizeCcwAngle
        ) {
            // Check the minimum angle made by the pseudo box to see if
            // we can eliminate having to process this node.
            let corners = bez_span.pseudo_box().corners();
            let (o0, o1, o2) = (self.opt(0)?, self.opt(1)?, self.opt(2)?);
            let mut min_cos_theta = BIG_DOUBLE;
            for c in corners {
                let mut vec = c - o0;
                vec = o1.cross(vec).cross(o1); // Project to view plane
                if vec.length_squared() < EFF_ZERO {
                    // (`return TRUE` from an SmStatus function)
                    return Ok((
                        needs_more_subdivision,
                        Some(CurvePropertyNote::CornerOnViewAxis),
                    ));
                }
                let vec = vec.unitize()?;
                let cos_theta = property_angle(prop, o1, o2, vec)?;

                if cos_theta < min_cos_theta {
                    min_cos_theta = cos_theta;
                }
            }

            // If we have no angles which are small enough than just return
            if (min_cos_theta * min_cos_theta.abs()) + EFF_ZERO_SQRT
                > self.base.best_answer_so_far_sq
            {
                return Ok((needs_more_subdivision, None));
            }
        } // end angle cases

        // Do interval tests and reject if disjoint or adjust
        // if sIvl is not completely inside of m_crInterval
        let mut conts = bez_span.aux.conts;
        if ivl.are_disjoint(&self.interval, 0.0) {
            return Ok((needs_more_subdivision, None));
        }

        if ivl.min() <= self.interval.min() {
            conts[0] = ContinuityType::Discontinuous;
        }

        if ivl.max() >= self.interval.max() {
            conts[1] = ContinuityType::Discontinuous;
        }

        if !ivl.is_contained_by(&self.interval, EFF_ZERO) {
            ivl = ivl.intersect(&self.interval)?;
            // Check for zero length intervals
            if are_same(ivl.max(), ivl.min()) {
                return Ok((needs_more_subdivision, None));
            }
        }

        // locals
        let mut sol: Solution<O> = Solution::new();

        // Process discontinuity points when appropriate
        if matches!(
            prop,
            CurvePropertyType::MinimizeAngleToPlane
                | CurvePropertyType::MinimizeDirectedAngle
                | CurvePropertyType::MinimizeCcwAngle
                | CurvePropertyType::PlaneIntersection
        ) {
            for (jj, cont) in conts.iter().enumerate() {
                let mut param = if jj == 0 { ivl.min() } else { ivl.max() };
                if (*cont as i32) < (ContinuityType::G1 as i32) {
                    let pnt = curve.evaluate_point(k, param)?;

                    // for minimize angle cases
                    if prop != CurvePropertyType::PlaneIntersection {
                        let (o0, o1, o2) = (self.opt(0)?, self.opt(1)?, self.opt(2)?);
                        let mut vec = pnt - o0;
                        vec = o1.cross(vec).cross(o1);

                        // If the point is at the origin of rotation just ignore it
                        if vec.length_squared() > EFF_ZERO_SQ {
                            let vec = vec.unitize()?;
                            let cos_theta = property_angle(prop, o1, o2, vec)?;

                            // save solution
                            sol.solution_type = SolutionType::SingleValue;
                            sol.nodes[0] = branch[0]; // Point node
                            sol.nodes[1] = branch[1]; // Curve node
                            sol.num_objects = 1;
                            sol.objects[0] = owner;
                            sol.num_variables = 1;
                            set_param(&mut sol.start, 0, param)?;
                            sol.start.solution_value = cos_theta;
                            self.add_sorted_solution(&sol, SortKey::ByValueWithParameter, true)?;
                        }
                    } // end minimize angle cases

                    if prop == CurvePropertyType::PlaneIntersection {
                        let abc = self.opt(0)?;
                        let value = self.value()?;
                        let val = pnt.dot(abc) + value;

                        // points within tolerance
                        if val.abs() < self.base.tolerance_3d {
                            sol.solution_type = SolutionType::SingleValue;
                            sol.nodes[0] = branch[0]; // Point node
                            sol.nodes[1] = branch[1]; // Curve node
                            sol.num_objects = 1;
                            sol.objects[0] = owner;
                            sol.num_variables = 1;
                            set_param(&mut sol.start, 0, param)?;
                            sol.start.solution_value = val.abs();

                            if jj == 0 {
                                param = ivl.max();
                                let pnt2 = curve.evaluate_point(k, param)?;
                                let val2 = pnt2.dot(abc) + value;
                                let pnt3 = curve.evaluate_point(k, ivl.evaluate(0.4567))?;
                                let val3 = pnt3.dot(abc) + value;
                                if val2.abs() < self.base.tolerance_3d
                                    && val3.abs() < self.base.tolerance_3d
                                {
                                    sol.solution_type = SolutionType::RangeOfValues;
                                    set_param(&mut sol.end, 0, param)?;
                                    sol.end.solution_value = val.abs();
                                    self.add_sorted_solution(
                                        &sol,
                                        SortKey::ByFirstParameter,
                                        true,
                                    )?;
                                    return Ok((needs_more_subdivision, None));
                                }
                            } // end max interval value value check

                            // inform the public
                            self.add_sorted_solution(&sol, SortKey::ByFirstParameter, true)?;
                        } // end points within tolerance check
                    } // end plane intersection branch
                } // end aeConts[jj] < SM_CT_G1 check
            } // end iter over interval min and max
        } // end discontinuity cases

        let mut guess_t: Vec<f64> = if matches!(
            prop,
            CurvePropertyType::MinimizeAngleToPlane
                | CurvePropertyType::MinimizeDirectedAngle
                | CurvePropertyType::MinimizeCcwAngle
                | CurvePropertyType::ParallelToVector
        ) {
            // There are possible optimizations here that we could use to
            // check the angle of the curve relative to the point.
            vec![ivl.evaluate(0.5)]
        } else {
            // Just take 5 guesses
            vec![
                ivl.evaluate(0.5),
                ivl.evaluate(0.0),
                ivl.evaluate(1.0),
                ivl.evaluate(0.25),
                ivl.evaluate(0.75),
            ]
        };

        let num_original_guess = guess_t.len();

        // If we have three zeroes in this little span, assume it's a zero function
        // and create a Range solution.  [B500. before other fix]
        let mut num_serendipities: u64 = 0;

        // each guess
        let mut ii = 0;
        while ii < guess_t.len() {
            let guess = *guess_t
                .get(ii)
                .ok_or(SolidError::invalid_input(OP_GS, "guess index"))?;
            let this_ii = ii;
            ii += 1;
            let mut found = match local_property_analysis(
                k,
                curve,
                &ivl,
                prop,
                guess,
                self.property_value,
                &self.opt_vectors,
                &mut sol,
            ) {
                Ok(f) => f,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                // Had an error just try a different starting point - perhaps some
                // higher derivative was zero.
                Err(_) => continue,
            };

            if found && prop == CurvePropertyType::ParallelToVector {
                // nonZeroTangent values
                let pv: [Vec3; 2] = eval_n(k, curve, sol.start.param(0)?, 1, true, true)?;
                let mut angle = self.opt(0)?.angle_between(pv[1])?;
                if angle > PI / 2.0 {
                    angle = PI - angle;
                }
                if angle > self.base.tolerance_3d {
                    found = false;
                }
            }

            // If we did not find a solution the first time then stop
            if this_ii == 0 && !found {
                return Ok((needs_more_subdivision, None));
            }
            if !found {
                continue; // If fail don't save answer
            }

            // Have a solution.
            // Was the guess point a solution?
            if are_same_to_tol(guess, sol.start.param(0)?, EFF_ZERO) {
                num_serendipities += 1;
            }

            if prop == CurvePropertyType::PlaneIntersection {
                // This returns signed solution values.  AddSortedSolution() requires
                // absolute values.
                sol.start.solution_value = sol.start.solution_value.abs();
                if sol.solution_type == SolutionType::RangeOfValues {
                    sol.end.solution_value = sol.end.solution_value.abs();
                }

                // Also, look for a nearby guess: if nearly tangent,
                // make a circle at the solution and intersect with plane.
                if this_ii < num_original_guess {
                    if let Some(new_guess) =
                        find_additional_cp_guess(k, curve, &ivl, self.opt(0)?, sol.start.param(0)?)?
                    {
                        guess_t.push(new_guess);
                    }
                }
            }

            sol.nodes[0] = branch[0]; // Curve node
            sol.num_variables = 1;
            sol.num_objects = 1;
            sol.objects[0] = owner;

            // Check for a Range solution.
            if num_serendipities >= 3 {
                // Make a Range solution and we're done.
                sol.solution_type = SolutionType::RangeOfValues;
                set_param(&mut sol.start, 0, ivl.min())?;
                set_param(&mut sol.end, 0, ivl.max())?;
                sol.end.solution_value = sol.start.solution_value;
                self.add_sorted_solution(&sol, SortKey::ByFirstParameter, true)?;
                return Ok((needs_more_subdivision, None));
            }

            if matches!(
                prop,
                CurvePropertyType::MinimizeFirstDerivative
                    | CurvePropertyType::MaximizeFirstDerivative
                    | CurvePropertyType::MinimizeRadiusOfCurvature
                    | CurvePropertyType::MaximizeRadiusOfCurvature
                    | CurvePropertyType::MinimizeCcwAngle
                    | CurvePropertyType::MinimizeAngleToPlane
                    | CurvePropertyType::MinimizeDirectedAngle
                    | CurvePropertyType::ProjectedPointMaximize
                    | CurvePropertyType::ProjectedPointMinimize
            ) {
                self.add_sorted_solution(&sol, SortKey::ByValueWithParameter, true)?;
            } else {
                self.add_sorted_solution(&sol, SortKey::ByFirstParameter, true)?;
            }
        } // end iter every guess point

        // all done
        Ok((needs_more_subdivision, None))
    }
}
