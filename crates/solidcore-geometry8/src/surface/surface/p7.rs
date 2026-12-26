// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmSurface`, part 7: the unit normal (with its fall-backs at poles, singular and
//! degenerate points), closure and planarity tests, first-derivative based helpers
//! (approximate derivative lengths, higher-order directional derivatives, the inward
//! vector, dropping points and vectors into the tangent plane), the global point,
//! curve and surface solves and the local curve solve, the degenerate-boundary
//! direction search, flat corners, the parallel projection of a curve, and the
//! file-static helpers of `SmSurface.cpp` owned by this unit.
//!
//! Upstream: `source/SMLib/src/SmSurface.cpp`, `source/SMLib/inc/SmSurface.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`Surface::evaluate_normal`], [`base_evaluate_normal`] | `EvaluateNormal` (virtual: the `SmPlane` and `SmCurveBoundedSurface` overrides; the `SmSurface` body) |
//! | `SurfaceEvaluate::evaluate_normal` (trait method in `p2`) | `EvaluateNormal` for code generic over the surface type (default: the `SmSurface` body; [`Surface`] dispatches) |
//! | [`Surface::is_closed`], [`base_is_closed`]        | `IsClosed` (virtual: the `SmPlane` override; the `SmSurface` body) |
//! | [`Surface::is_planar`]                            | `IsPlanar` (virtual: the `SmPlane` override; the `SmSurface` body) |
//! | [`b_spline_is_planar`]                            | `SmSurface::IsPlanar` of an `SmBSplineSurface` (over its `CalculateBoundingBox` override) |
//! | [`Surface::brep`]                                 | `GetBrep`                                        |
//! | [`Surface::flat_corners`], [`FlatCorners`]        | `GetFlatCorners`                                 |
//! | [`approx_derivative_lengths`]                     | `ApproxDerivativeLengths`                        |
//! | [`compute_higher_order_derivs`], [`HigherOrderDerivs`] | `ComputeHigherOrderDerivs`                  |
//! | [`compute_inward_vector`]                         | `ComputeInwardVector`                            |
//! | [`drop_points_to_tangent_plane`]                  | `DropPointsToTangentPlane`                       |
//! | [`drop_vectors_at`]                               | `DropVectors`                                    |
//! | [`Surface::find_degen_param_for_direction`], [`DegenParam`] | `FindDegenParamForDirection`           |
//! | [`Surface::global_point_solve_0`]                 | `GlobalPointSolve_0`                             |
//! | [`Surface::global_curve_solve`], [`Surface::global_curve_solve_with_context`] | `GlobalCurveSolve`        |
//! | [`Surface::global_surface_solve`]                 | `GlobalSurfaceSolve`                             |
//! | [`Surface::local_curve_solve`], [`CurveSurfaceSolution`] | `LocalCurveSolve`                         |
//! | [`Surface::create_parallel_projection_curves`]    | `CreateParallelProjectionCurves`                 |
//! | [`SpGlobalSolver`]                                | `SmSPGlobalSolver` (`BranchMayContainAnswers`)   |
//! | [`SsGlobalSolver`]                                | `SmSSGlobalSolver` (`BranchMayContainAnswers`)   |
//! | [`load_guesses`]                                  | `sm_LoadGuesses` (static)                        |
//! | [`pass_sc_convergence_test`]                      | `sm_PassSCConvergenceTest` (static)              |
//! | [`pass_ss_convergence_test`]                      | `sm_PassSSConvergenceTest` (static)              |
//! | [`check_seam_drop`]                               | `sm_CheckSeamDrop` (static)                      |
//! | [`good_drop_result`]                              | `sm_GoodDropResult` (static)                     |
//!
//! Deviations:
//! - **Generic bodies.** The `SmSurface` bodies that only call the evaluation virtuals
//!   (`Evaluate`, `EvaluatePoint`, `GetNaturalUVDomain`) are generic over
//!   [`SurfaceEvaluate`], so a caller holding a bare [`BSplineSurface`] (which does not
//!   override them) runs the same code as one holding a [`Surface`].
//! - **Evaluation wrappers.** `Evaluate1stDerivatives`, `Evaluate2ndDerivatives` and
//!   `EvaluateDirectionalDerivs` (first co-ported here) are
//!   [`crate::surface::surface::p1`]'s generic functions.
//! - **Ignored statuses.** Where upstream ignores an evaluation's status, its
//!   outputs keep their previous values, initially those of the default constructors
//!   ([`Vec3::UNDEF`], [`Vec2::UNDEF`]); the port does the same, and still propagates
//!   [`SolidError::Unported`].
//! - **Out-params** become return values: `IsClosed` returns the continuity only when
//!   asked ([`Surface::is_closed`]'s `want_continuity`), `IsPlanar` returns the whole
//!   [`Planar`] record, `FindDegenParamForDirection` returns the moved `uv` with a
//!   `converged` flag ([`DegenParam`]: upstream moves `rUV` and still returns `SM_ERR`
//!   when the Newton solve fails), `LocalCurveSolve` returns `None` for "no answer".
//!   `sm_LoadGuesses` returns its one guess, and takes the surface (upstream's
//!   `pSurfaceNode->GetOwnerObject()`) instead of the node and the unused patch.
//!   `LocalCurveSolve`'s `cpdOptTargetDistance` (`NotUsed` upstream) and
//!   `CreateParallelProjectionCurves`' context are dropped.
//! - **Recursion bound.** The degenerate-direction search's certified evaluator looks
//!   through nested curve-bounded bases at most `BASIS_DEPTH` (16) layers deep; past
//!   that the search proves no sign, as for a kind with no certified evaluator.
//! - **A blend's net for averages (#2510).** `ApproxDerivativeLengths`, an average that
//!   scales tolerances, evaluates a procedural blend as its certified net
//!   ([`crate::surface::procedural_blend::NetScope::new`]).
//! - **Debug-only work** compiled out of the release build (drawing, dumps, the
//!   `SM_ASSERT`s, `EvaluateNormal`'s static list of bad surfaces) is not ported, nor
//!   is `FindDegenParamForDirection`'s angle bookkeeping (`dBestRad`,
//!   `dNearBestRad`: computed in release builds but never read).
//! - **Good drop result (WR-56).** `sm_GoodDropResult` takes a result as the foot only
//!   when its gap's components along the unit tangents sum under the local solve's
//!   tight tolerance (upstream: under 1e-4), and refuses an interior result more than
//!   that tight tolerance off along either unit tangent (upstream: 1e-3) (the fork's
//!   tangency-labs/smlib@eaa998a); its last test takes only a result at the guess
//!   itself, where upstream compares the guess and result distances with swapped names
//!   (taking a result farther than its guess, refusing one nearer): a result the local
//!   solve moved to, nearer or not, goes to the global solve (#17773).
//! - **Flat corners (WR-384).** `GetFlatCorners` tests each corner bit while filling
//!   the corner points; upstream masks its return value with `&=` there, so it returns
//!   at most the first corner's flag and point.
//! - **Upstream quirks kept:** `SmSSGlobalSolver::BranchMayContainAnswers` returns
//!   `SM_SUCCESS` (that is, `FALSE`) for a node outside its face and `NER`'s status
//!   (non-zero: `TRUE`) for a missing patch.
//! - **Degenerate-parameter guesses (WR-57).** `FindDegenParamForDirection` measures
//!   each guess at its pulled-in sample `sample_domain.evaluate(f)`, but upstream breaks
//!   near-ties by comparing the `[0, 1]` fraction `f` with the parameter `dS`, and starts
//!   the Newton solve (and returns its unconverged answer) at `sSIvl.Evaluate(f)`, which
//!   for `f = 0` or `1` is the domain boundary, possibly a collapsed corner. The port
//!   compares, starts at and returns the sampled parameter itself, and takes the input
//!   parameter `dS` as the first near-best guess when it is in the interval and its
//!   tangent is defined (the guess nearest the input; where the alignment is the same
//!   over a stretch, the solve stays at its start, so a sample would replace an input
//!   that is already an answer). An answer counts as converged only where it is a
//!   local maximum of the alignment on the closed interval, checked at the answer
//!   with the solve's own `F` and `F'`: an end where the alignment grows outward, a
//!   stationary point with curvature not positive (polished by one Newton step), or a
//!   knot where the one-sided slopes change from `+` to `-` (a kink); on a direction
//!   closed across the seam an end counts only at a crease, otherwise the solve
//!   restarts at the other end. A maximum less
//!   aligned than the best sample is not the largest: then the best sample's solve,
//!   and the end where the best sample is an end sample, are tried too, and the most
//!   aligned maximum is kept. Upstream accepts any answer the solve reports found (a
//!   minimum, or a point beside a kink). At a corner collapsed to a pole, where the
//!   tangent has no value, an end is a maximum by the certified limit of the slope from
//!   inside (an exact pole); where the tangent is not enclosed away from zero otherwise,
//!   the solve's own stationary answer is accepted as upstream accepts it.
//! - **Projection curve class.** `CreateParallelProjectionCurves` takes a [`Curve`] for
//!   upstream's `const SmBSplineCurve&`; a curve outside the `SmBSplineCurve` classes
//!   (B-spline, line, ellipse, hyperbola, parabola), which upstream's type rules out,
//!   is `SM_ERR_INVALID_INPUT` before the sweep.
//! - **Projection approximation tolerance (HANG-32).** The public
//!   `CreateParallelProjectionCurves` refuses a supplied approximation tolerance that
//!   is not finite, positive and normal before preparing the cache or geometry. The
//!   C++ reference is reported to run for more than 15 minutes on the smallest
//!   subnormal (the looping routine was not located), and the FFI already refuses such
//!   inputs. `None` and every finite positive normal value are accepted, with no upper
//!   cap. This is a deterministic early public-API contract, not a claim that the Rust
//!   solver would otherwise fail to terminate: its global solves are bounded
//!   ([`crate::geom::global_solver::MAX_SOLVE_DEPTH`] /
//!   [`crate::geom::global_solver::MAX_SOLVE_BRANCHES`]).
//! - **`GlobalPointSolve_0`** takes the kernel and the surface's handle `surface: O`
//!   (the cache's owner object and the solutions' object), as `GlobalLineIntersect`
//!   does; it and `SmSPGlobalSolver::BranchMayContainAnswers` (which reads the cache
//!   through the solver's `surface_cache`) run the solver whose leaf solve is
//!   [`SpGlobalSolver::local_solve_branch`] (`surface.surface_p8`). Not upstream
//!   (#23057): [`SpGlobalSolver::leaves_solved`] counts the leaves no enclosure
//!   excluded, so [`Surface::global_point_solve_0_answer_in`] can say whether an
//!   empty answer is a proof by the boxes' distances.
//! - **Unported callees** (return [`SolidError::Unported`]): the surface cache and its
//!   tree (`smsurf_GetSurfaceCache` through `SmSurface::CacheMakeOrValidate`, unit
//!   `surface.surface_p1`; `SmSurfaceCache::GetTree` is
//!   [`crate::surface::surface_cache::SurfaceCache::get_tree`] once a cache handle
//!   resolves) for the global solves and the
//!   parallel projection; the solver constructors, `SmCSNormalizeENFO`,
//!   `SmFindSingularParamWithGivenTangentDirEFO`, `sm_IsNodeValid`, `IsFlatCorner`,
//!   `EvaluateSTEP`, `GetFace` and the base `CalculateBoundingBox`
//!   (`surface.surface_p1`; the solver constructors also hand over the caches holding
//!   the patch data of tree nodes).
//! - **No evidence (WR-663).** `IsClosed` is `false` when an end has no position or the
//!   short-arc filter's Frenet frame cannot be evaluated (the fork,
//!   tangency-labs/smlib 21dcf69); where only the derivatives (end, continuity or mid)
//!   cannot be evaluated, as through a cone apex, the end positions (as the evaluation
//!   writes them, [`SurfaceEvaluate::evaluate_point_written`]) decide closure and
//!   the continuity is Discontinuous, the rule `SmCPGlobalSolver::Solve` follows for a
//!   closed curve. The base `IsPlanar` is `false` without its box. The other
//!   statuses this file's functions drop are passed on and their soft answers given
//!   (the convergence tests, `sm_GoodDropResult`, `ApproxDerivativeLengths`,
//!   `FindDegenParamForDirection`, `sm_CheckSeamDrop`, `sm_LoadGuesses`), as in the
//!   other `surface::surface` files
//!   (`WR-663`).
pub(crate) use ::solidcore_geometry4::surface::surface::p7::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p7::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::eval::collapse::certified_partials;
use crate::eval::spline::EvalSurface;
use crate::geom::certified;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent1d::ExtentNd;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::{
    evaluate_curve_continuity, frenet_from_derivatives, ContinuityType, CurveEval,
};
use crate::geom::global_solver::{
    Branch, GlobalSolve, GlobalSolver, PreferredSolution, SolutionPairType, SolutionRequested,
    SolveRequest, SolverOperation,
};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::{Planar, PseudoBox};
use crate::geom::solution_array::{Solution, SolutionArray, SolutionEnd, SolutionObject};
use crate::geom::tol::scaled_zero;
use crate::geom::tree::{AuxDataType, Tree};
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::kernel::Kernel;
use crate::math::{
    max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, BoundingBoxRequest, LocationType, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface_cache::{SolveModes, SurfaceCache};
use crate::topology::BrepId;

use super::p1::{
    evaluate_1st_derivatives, evaluate_2nd_derivatives, evaluate_directional_derivs, is_node_valid,
    CsNormalizeEnfo, OperandDomain, SolveOperands, SurfaceSolveContext,
};
use super::p2::{derivative_limit, drop_vectors, normal_limit, SurfaceEvaluate};
use super::{Surface, SurfaceKind};

/// `Evaluate1stDerivatives` whose status upstream ignores: the outputs are
/// updated only on success.
pub fn eval_1st_keep<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
    u_side: Side,
    v_side: Side,
    out: &mut (Point3, Vec3, Vec3),
) -> Result<bool> {
    match ignored(evaluate_1st_derivatives(k, surface, uv, u_side, v_side))? {
        Some(v) => {
            *out = v;
            Ok(true)
        }
        None => Ok(false),
    }
}

// ---- EvaluateNormal ----------------------------------------------------------------------

/// The unit normal `Unitized(S_u x S_v)` at `uv` (the `SmSurface::EvaluateNormal`
/// body): the plain cross product, else that of unit first derivatives, else (for
/// parallel non-zero derivatives) a two-point extrapolation from step-offs towards the
/// domain's inside, else a cross product with a second derivative in place of a zero
/// first one, else the first good normal at small diagonal step-offs; the zero
/// vector when every trick fails. Upstream always returns `SM_SUCCESS`.
///
/// # Errors
///
/// Only [`SolidError::Unported`] from the surface's evaluation.
pub fn base_evaluate_normal<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
    u_side: Side,
    v_side: Side,
) -> Result<Vec3> {
    // locals
    let mut d1 = (Vec3::UNDEF, Vec3::UNDEF, Vec3::UNDEF);

    // evaluate 1st derivatives at uv
    let first_ok = eval_1st_keep(k, surface, uv, u_side, v_side, &mut d1)?;
    let (pnt, mut su, mut sv) = d1;

    let deriv_lim = derivative_limit(pnt);
    let norm_lim = normal_limit();

    if first_ok {
        // First just try the simple cross product.
        let mut normal = su.cross(sv);
        let norm_len = normal.length();
        if norm_len > norm_lim {
            normal /= norm_len;
            return Ok(normal);
        }

        // Check for sSu and sSv both being small
        let mut l_u = su.length();
        let mut l_v = sv.length();
        if l_u > deriv_lim {
            su /= l_u;
            l_u = 1.0;
        }
        if l_v > deriv_lim {
            sv /= l_v;
            l_v = 1.0;
        }

        // when Su and Sv were large enough to unitize - check their cross product
        if l_u > deriv_lim && l_v > deriv_lim {
            normal = su.cross(sv);
            let norm_len = normal.length();
            if norm_len > norm_lim {
                normal /= norm_len;
                return Ok(normal);
            }
        }
    }

    let uv_domain = surface.natural_uv_domain_with_nurb(k)?;
    let mut step = 1.0e-8;

    // First check for the parallel-derivatives case (the lengths of the
    // zero-corrected, possibly unitized, first derivatives).
    let mut len_su = su.length();
    let mut len_sv = sv.length();

    if len_su >= deriv_lim && len_sv >= deriv_lim {
        // Pick one direction, step until answer, then one more eval farther away and
        // do linear extrapolation back.
        let mut step_uv = Vec2::new(0.0, 0.0);
        let size = uv_domain.size();

        // If it's near an end of the domain, point it away from that end.
        if uv.x < uv_domain.min().x + size.x / 20.0 {
            step_uv.x = size.x;
        } else if uv.x > uv_domain.max().x - size.x / 20.0 {
            step_uv.x = -size.x;
        }

        if uv.y < uv_domain.min().y + size.y / 20.0 {
            step_uv.y = size.y;
        } else if uv.y > uv_domain.max().y - size.y / 20.0 {
            step_uv.y = -size.y;
        }

        // If not close to any domain boundary, just move towards center.
        if step_uv.length_squared() < EFF_ZERO {
            let mid = uv_domain.mid();
            step_uv.x = if uv.x < mid.x { size.x } else { -size.x };
            step_uv.y = if uv.y < mid.y { size.y } else { -size.y };
        }

        // Starting with a small step, try stepoffs until we get a good one.
        while step < 0.1 {
            let suv = uv + step * step_uv;

            // 1st derivatives at step point -- zero-corrected.
            let mut d = (pnt, su, sv);
            if !eval_1st_keep(k, surface, suv, u_side, v_side, &mut d)? {
                step *= 10.0;
                continue;
            }
            (_, su, sv) = d;

            // Unitize these first derivs: won't change the result.
            len_su = su.length();
            len_sv = sv.length();
            if len_su > deriv_lim {
                su /= len_su;
            }
            if len_sv > deriv_lim {
                sv /= len_sv;
            }

            // If cross product is 'big enough', go with it.
            let mut normal = su.cross(sv);
            let norm_length = normal.length();
            if norm_length > norm_lim {
                normal /= norm_length; // Unitize

                // Step off twice the distance, and do linear extrapolation back.
                let suv2 = uv + 2.0 * step * step_uv;

                let mut d2 = (pnt, su, sv);
                if !eval_1st_keep(k, surface, suv2, u_side, v_side, &mut d2)? {
                    // If the double-stepoff didn't work, just return the stepoff that did.
                    return Ok(normal);
                }
                let (_, mut su2, mut sv2) = d2;

                // Both evals worked.  Do the two-point extrapolation.
                let norm1 = normal;

                let l_u = su2.length();
                let l_v = sv2.length();
                if l_u > deriv_lim {
                    su2 /= l_u;
                }
                if l_v > deriv_lim {
                    sv2 /= l_v;
                }

                let mut norm2 = su2.cross(sv2);
                let len = norm2.length();
                if len > norm_lim {
                    // They both produced non-zero normals.
                    norm2 /= len;
                    normal = 2.0 * norm1 - norm2; // Linear extrapolation.
                                                  // (passed on as the fork does, WR-663, tangency-labs/smlib 21dcf69)
                    normal = normal.unitize()?;
                }

                return Ok(normal);
            }

            step *= 10.0; // Try again with a bigger stepoff.
        }
    }

    // Use higher-order derivatives to see how the zero-derivative is changing.
    // Don't have it try to correct zero derivatives.
    if let Some(m) = ignored(surface.evaluate(k, uv, 2, 2, flags(u_side, v_side, false)))? {
        // If we were able to get a good first deriv in the first call, use that.
        if len_su < 0.9 {
            su = at(&m, 1, 0)?;
        }
        if len_sv < 0.9 {
            sv = at(&m, 0, 1)?;
        }
        let mut suu = at(&m, 2, 0)?;
        let mut suv = at(&m, 1, 1)?;
        let mut svv = at(&m, 0, 2)?;

        // If the uv point is at the top of the domain, then its direction just inside
        // the domain would be the opposite of how it is changing.
        let flip_u = if uv.x > uv_domain.u_interval().mid() {
            -1.0
        } else {
            1.0
        };
        let flip_v = if uv.y > uv_domain.v_interval().mid() {
            -1.0
        } else {
            1.0
        };

        // Note, here we're looking for macroscopic results, so use a bigger tolerance.
        let tol2 = norm_lim * 1000.0;

        // 1. Try sSuv for sSu:
        let len_suv = suv.length();
        if len_suv > deriv_lim {
            suv /= len_suv;
        }

        let mut normal = suv.cross(sv);
        let norm_len = normal.length();
        if norm_len > tol2 {
            normal *= flip_v / norm_len;
            return Ok(normal);
        }

        // 2. Try sSuv for sSv:
        normal = su.cross(suv);
        let norm_len = normal.length();
        if norm_len > tol2 {
            normal *= flip_u / norm_len;
            return Ok(normal);
        }

        // 3. Try sSuu for sSu:
        let len_suu = suu.length();
        if len_suu > deriv_lim {
            suu /= len_suu;
        }
        normal = suu.cross(sv);
        let norm_len = normal.length();
        if norm_len > tol2 {
            normal *= flip_u / norm_len;
            return Ok(normal);
        }

        // 4. Try sSvv for sSv:
        let len_svv = svv.length();
        if len_svv > deriv_lim {
            svv /= len_svv;
        }
        normal = su.cross(svv);
        let norm_len = normal.length();
        if norm_len > tol2 {
            normal *= flip_v / norm_len;
            return Ok(normal);
        }

        // 5. Try sSuu for sSu and Suv for Sv:
        normal = suu.cross(suv);
        let norm_len = normal.length();
        if norm_len > tol2 {
            normal *= flip_u * flip_u / norm_len;
            return Ok(normal);
        }

        // 6. Try sSuv for sSu and Svv for Sv:
        normal = suv.cross(svv);
        let norm_len = normal.length();
        if norm_len > tol2 {
            normal *= flip_v * flip_v / norm_len;
            return Ok(normal);
        }

        // 7. Try sSuu for sSu and Svv for Sv:
        normal = suu.cross(svv);
        let norm_len = normal.length();
        if norm_len > tol2 {
            normal *= flip_u * flip_v / norm_len;
            return Ok(normal);
        }
    }

    // Step around a little and see if we can get a good answer: return the first
    // normal found by taking small diagonal uv steps, growing in size from 1.0E-8 to
    // .1 of the domain size, from the target parameter point.
    step = 1.0e-8;
    let u_size = uv_domain.u_interval().length();
    let v_size = uv_domain.v_interval().length();

    // until a large enough step size is taken to get a good normal value
    while step < 0.1 {
        let u_step = step * u_size;
        let v_step = step * v_size;

        // candidate best small step from the input eval point, then all diagonals
        let uvs = [
            Point2::new(
                if u_side == Side::Left {
                    uv.x + u_step
                } else {
                    uv.x - u_step
                },
                if v_side == Side::Left {
                    uv.y + v_step
                } else {
                    uv.y - v_step
                },
            ),
            Point2::new(uv.x + u_step, uv.y + v_step),
            Point2::new(uv.x - u_step, uv.y - v_step),
            Point2::new(uv.x - u_step, uv.y + v_step),
            Point2::new(uv.x + u_step, uv.y - v_step),
        ];

        // for every candidate small step point - get Normal from 1st derivatives
        for &suv in &uvs {
            let mut d = (pnt, su, sv);
            if !eval_1st_keep(k, surface, suv, u_side, v_side, &mut d)? {
                continue;
            }
            (_, su, sv) = d;

            // Unitize these first derivs: won't change the result.
            len_su = su.length();
            len_sv = sv.length();
            if len_su > deriv_lim {
                su /= len_su;
            }
            if len_sv > deriv_lim {
                sv /= len_sv;
            }

            // check cross product - when it's nonZero return that value
            let normal = su.cross(sv);
            if normal.length() > norm_lim {
                return Ok(normal.unitize_or_z());
            }
        }

        // increase step size and try again.
        step *= 10.0;
    }

    // arrive here for undefined surface normal - set output to zero vector
    Ok(Vec3::new(0.0, 0.0, 0.0))
}

// ---- IsClosed ----------------------------------------------------------------------------

/// The C0 closure (and optionally the continuity across the seam) of a surface over
/// `uv_domain` in direction `param` (the `SmSurface::IsClosed` body): six points along
/// the domain diagonal must match their partners on the opposite boundary within
/// `opt_tol` (default `1000 * SM_EFF_ZERO * (1 + |P|)`), and the iso-curve through each
/// pair must not be a short, large-radius arc. A `param` other than `U` and `Both`
/// tests `V`, as upstream.
///
/// # Errors
///
/// [`SolidError::Unported`] from the surface's evaluation; those of
/// `smgu_EvaluateCurveContinuity` (see the module docs; its G2 test is geometric, WR-380).
pub fn base_is_closed<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv_domain: &Extent2d,
    param: SurfParamType,
    opt_tol: Option<f64>,
    want_continuity: bool,
) -> Result<(bool, Option<ContinuityType>)> {
    let discontinuous = want_continuity.then_some(ContinuityType::Discontinuous);
    // a surface whose end positions cannot be evaluated is not shown closed
    // (tangency-labs/smlib 21dcf69)

    // locals
    let count = if param == SurfParamType::Both { 2 } else { 1 };
    let mut min_continuity = ContinuityType::CInfinity;
    let mut p_mid: Vec<Vec3> = vec![Vec3::UNDEF; 4];
    let mut g_mid: Vec<Vec3> = vec![Vec3::UNDEF; 4];
    let mut uv_min = Vec2::UNDEF;
    let mut uv_max = Vec2::UNDEF;
    let mut uv_mid = Vec2::UNDEF;

    // for every param direction to be checked
    for ii in 0..count {
        let this_param = if param == SurfParamType::Both && ii == 0 {
            SurfParamType::U
        } else if param == SurfParamType::Both && ii == 1 {
            SurfParamType::V
        } else {
            param
        };
        let uv_dir = if this_param == SurfParamType::U {
            Vec2::new(1.0, 0.0)
        } else {
            Vec2::new(0.0, 1.0)
        };

        // for every sample point
        for jj in 0..=NUM_TEST_POINTS {
            // get next UVPoint on UVDomain diagonal - avoid endPoints
            let f = (jj as f64 + 1.0) / (2.0 + NUM_TEST_POINTS as f64);
            let uv = uv_domain.evaluate(f, f);

            // set uv_min/uv_max to be requested isoParameters lines endPoints
            if this_param == SurfParamType::U {
                uv_min.x = uv_domain.min().x;
                uv_max.x = uv_domain.max().x;
                uv_mid.x = (uv_min.x + uv_max.x) / 2.0;
                uv_min.y = uv.y;
                uv_max.y = uv.y;
                uv_mid.y = uv.y;
            } else {
                uv_min.y = uv_domain.min().y;
                uv_max.y = uv_domain.max().y;
                uv_mid.y = (uv_min.y + uv_max.y) / 2.0;
                uv_min.x = uv.x;
                uv_max.x = uv.x;
                uv_mid.x = uv.x;
            }

            // evaluate isoParameter endPoints (the second derivatives only when the
            // continuity is wanted). Closure is decided from the end positions alone:
            // where the derivatives cannot be evaluated (a pole such as a cone apex) the
            // positions still decide it and the continuity is Discontinuous, as
            // `SmCPGlobalSolver::Solve` does for a closed curve. The position is the
            // one the evaluation writes even when its status fails (a cone's NURB
            // position at the apex); only an end with no position leaves the surface
            // not shown closed (tangency-labs/smlib 21dcf69, WR-663).
            let d2 = if want_continuity {
                match (
                    ignored(evaluate_2nd_derivatives(
                        k,
                        surface,
                        uv_min,
                        Side::Left,
                        Side::Left,
                    ))?,
                    ignored(evaluate_2nd_derivatives(
                        k,
                        surface,
                        uv_max,
                        Side::Left,
                        Side::Left,
                    ))?,
                ) {
                    (Some(d2_min), Some(d2_max)) => Some((d2_min, d2_max)),
                    _ => None,
                }
            } else {
                None
            };
            let (p_min, p_max) = if let Some((d2_min, d2_max)) = d2 {
                (d2_min.point, d2_max.point)
            } else {
                let Some(p_min) = surface.evaluate_point_written(k, uv_min)? else {
                    return Ok((false, discontinuous));
                };
                let Some(p_max) = surface.evaluate_point_written(k, uv_max)? else {
                    return Ok((false, discontinuous));
                };
                if want_continuity {
                    min_continuity = ContinuityType::Discontinuous;
                }
                (p_min, p_max)
            };

            // pick a tolerance
            let scaled_zero = EFF_ZERO * 1000.0 * (1.0 + p_max.max_dimension());
            let tol = opt_tol.unwrap_or(scaled_zero);

            // when the startPoint/endPoint gap is too big - not closed
            let vec_diff = p_min - p_max;
            if vec_diff.length_squared() > tol * tol {
                return Ok((false, discontinuous));
            }

            // when asked - compute and save the lowest continuity across the boundary
            if let Some((d2_min, d2_max)) = d2 {
                let (first_min, second_min, first_max, second_max) =
                    if this_param == SurfParamType::U {
                        (d2_min.du, d2_min.duu, d2_max.du, d2_max.duu)
                    } else {
                        (d2_min.dv, d2_min.dvv, d2_max.dv, d2_max.dvv)
                    };
                let curve_continuity = match evaluate_curve_continuity(
                    &CurveEval {
                        position: p_min,
                        first: first_min,
                        second: second_min,
                        third: None,
                    },
                    &CurveEval {
                        position: p_max,
                        first: first_max,
                        second: second_max,
                        third: None,
                    },
                    CONTINUITY_ANGLE,
                ) {
                    // a continuity that cannot be evaluated is not shown: Discontinuous
                    Err(e) if !e.is_unported_or_cancelled() => ContinuityType::Discontinuous,
                    r => r?,
                };

                // save lowest found continuity
                if (min_continuity as i32) > (curve_continuity as i32) {
                    min_continuity = curve_continuity;
                }
            }

            // extra test
            if (min_continuity as i32) > (ContinuityType::Discontinuous as i32) {
                // filter out very short curve passing as closed curves
                // (no derivatives through the middle, an iso line through a pole: the
                // end positions decide closure, the seam is not shown smooth)
                let Some(d) = ignored(evaluate_directional_derivs(
                    k,
                    surface,
                    uv_mid,
                    uv_dir,
                    2,
                    Side::Left,
                    Side::Left,
                ))?
                else {
                    min_continuity = ContinuityType::Discontinuous;
                    continue;
                };
                for (dst, src) in p_mid.iter_mut().zip(d) {
                    *dst = src;
                }

                let p_mid0 = p_mid.first().copied().unwrap_or(Vec3::UNDEF);
                let gap1_sq = (p_mid0 - p_min).length_squared();
                let gap2_sq = (p_mid0 - p_max).length_squared();
                let mid_gap_sq = max2(gap1_sq, gap2_sq);

                // cheesy one point test for a short curve
                if mid_gap_sq < 4.0 * tol * tol {
                    // but some short curves can be very small circles - watch for those
                    // (status ignored upstream, which then reads what the failed call
                    // wrote; the fork shows nothing closed)
                    let Some(g) = ignored(frenet_from_derivatives(&p_mid, 2))? else {
                        return Ok((false, discontinuous));
                    };
                    for (dst, src) in g_mid.iter_mut().zip(g) {
                        *dst = src;
                    }

                    // get curvature and radius of curvature
                    let mid_curv_sq = g_mid
                        .get(2)
                        .copied()
                        .unwrap_or(Vec3::UNDEF)
                        .length_squared();
                    let mid_radius = if mid_curv_sq > EFF_ZERO_SQ {
                        1.0 / sm_sqrt(mid_curv_sq)
                    } else {
                        BIG_DOUBLE
                    };

                    // small circles can be closed - but short large radius arcs can't be
                    if mid_radius > tol {
                        return Ok((false, discontinuous));
                    }
                }
            }
        }
    }

    // when all test endPoint gaps pass tolerance test - surface is closed
    Ok((true, want_continuity.then_some(min_continuity)))
}

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry8Part13: Sized {
    fn evaluate_normal_itself(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<Vec3>;
    fn is_closed(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        param: SurfParamType,
        opt_tol: Option<f64>,
        want_continuity: bool,
    ) -> Result<(bool, Option<ContinuityType>)>;
    fn find_degen_param_for_direction(
        &self,
        k: &Kernel,
        uv: Point2,
        dir: Vec3,
        dir_from_pole: bool,
        singular_dir: SurfParamType,
        tol: f64,
    ) -> Result<DegenParam>;
    #[allow(clippy::too_many_arguments)]
    fn degen_param_search(
        &self,
        k: &Kernel,
        uv: Point2,
        dir: Vec3,
        dir_from_pole: bool,
        singular_dir: SurfParamType,
        tol: f64,
        with_roots: bool,
    ) -> Result<(DegenParam, Vec<f64>)>;
    #[allow(clippy::too_many_arguments)]
    fn global_point_solve_0_in<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface: O,
        cache: Option<&SurfaceCache<O>>,
        context: Option<&'c mut (dyn SurfaceSolveContext<O> + 'c)>,
        point_test_off: bool,
        uv_domain: &Extent2d,
        op: SolverOperation,
        test_point: Point3,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    fn global_point_solve_0_answer_in<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface: O,
        cache: Option<&SurfaceCache<O>>,
        context: Option<&'c mut (dyn SurfaceSolveContext<O> + 'c)>,
        point_test_off: bool,
        uv_domain: &Extent2d,
        op: SolverOperation,
        test_point: Point3,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<(SolutionArray<O>, bool)>;
    fn local_curve_solve(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_vectors: &[Vec3],
        uv_guess: Point2,
        t_guess: f64,
    ) -> Result<Option<CurveSurfaceSolution>>;
    fn local_curve_minimize_point(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
        uv_guess: Point2,
        t_guess: f64,
    ) -> Result<(bool, Vec<f64>)>;
    fn curve_surface_solution_at(
        &self,
        k: &Kernel,
        curve: &Curve,
        signed: bool,
        opt_vectors: &[Vec3],
        solution: &[f64],
    ) -> Result<CurveSurfaceSolution>;
}

impl SurfaceInGeometry8Part13 for Surface {
    /// The unit normal at `uv` (`EvaluateNormal`, virtual): the plane's axis for a
    /// plane, the basis surface's normal for a curve-bounded surface, the offset
    /// surface's override, the [`base_evaluate_normal`] body otherwise.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`]; those of
    /// [`OffsetSurface::evaluate_normal`](crate::surface::offset_surface::OffsetSurface::evaluate_normal).
    fn evaluate_normal_itself(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<Vec3> {
        match self.kind_with_nurb(k)? {
            // SmSphere::EvaluateNormal (the side flags are not used)
            SurfaceKind::Sphere(s) => s.evaluate_normal(uv),
            SurfaceKind::Cone(_)
            | SurfaceKind::Torus(_)
            | SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::Step(_) => base_evaluate_normal(k, self, uv, u_side, v_side),
            SurfaceKind::CurveBounded(s) => s.evaluate_normal(k, uv, u_side, v_side),
            SurfaceKind::SrfInVolume(s) => s.evaluate_normal(k, uv, u_side, v_side),
            SurfaceKind::Plane(p) => Ok(p.evaluate_normal()),
            SurfaceKind::OffsetSurface(s) => s.evaluate_normal(k, uv, u_side, v_side),
        }
    }

    /// Whether the surface is closed over `uv_domain` in direction `param`, and the
    /// continuity across the seam when `want_continuity` (`IsClosed`, virtual: a plane
    /// is never closed, a sphere runs its override; the others run [`base_is_closed`]).
    /// Not upstream: a B-spline, cone or torus keeps its answers in the surface's closure
    /// memo (`ClosedMemo`), so the same question on the same value is answered once.
    ///
    /// # Errors
    ///
    /// Those of [`base_is_closed`].
    fn is_closed(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        param: SurfParamType,
        opt_tol: Option<f64>,
        want_continuity: bool,
    ) -> Result<(bool, Option<ContinuityType>)> {
        match self.kind() {
            SurfaceKind::Plane(p) => {
                let (closed, continuity) = p.is_closed();
                Ok((closed, want_continuity.then_some(continuity)))
            }
            // SmSphere::IsClosed (the tolerance is not used)
            SurfaceKind::Sphere(s) => {
                let (closed, continuity) = s.is_closed(uv_domain, param);
                Ok((closed, want_continuity.then_some(continuity)))
            }

            SurfaceKind::Cone(_) | SurfaceKind::Torus(_) | SurfaceKind::BSpline(_) => {
                let key =
                    super::p6::closed_memo_key(k, self, uv_domain, param, opt_tol, want_continuity);
                let memo = self.continuity_memo().closed();
                if let Some(answer) = key.as_ref().and_then(|key| memo.get(key)) {
                    return Ok(answer);
                }
                let answer = base_is_closed(k, self, uv_domain, param, opt_tol, want_continuity)?;
                if let Some(key) = key {
                    memo.put(key, answer);
                }
                Ok(answer)
            }
            SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => {
                base_is_closed(k, self, uv_domain, param, opt_tol, want_continuity)
            }
        }
    }

    /// Slides `uv` along a degenerate boundary (singular in `singular_dir`) to where
    /// the non-singular tangent best matches `dir` (`FindDegenParamForDirection`):
    /// samples ten parameters, then runs a Newton solve from the best one.
    ///
    /// Each guess is a parameter where its alignment was measured, the input parameter
    /// (when it is in the interval and its tangent is defined) first, then the samples:
    /// the near-equal tie-break compares those parameters with the input's, and the
    /// Newton solve starts at the chosen guess. An answer has converged only where it is
    /// a local maximum of the alignment on the closed interval (an end where the
    /// alignment grows outward, unless the direction is closed across the seam and the
    /// alignment does not also grow toward it at the other end, a stationary point whose
    /// curvature is not positive, or a knot where the slope changes from `+` to `-`).
    /// The answer is the most aligned of the maxima the solve reaches from the chosen
    /// guess and from the best sample and of the interval's ends (the first on a tie
    /// within rounding); when that is less aligned than the best sample the solve also
    /// starts at every sample and at upstream's ten starts, and then on each bracket
    /// between neighbouring ends, starts, samples and knots whose one-sided slopes are
    /// `+` then `-` (a peak narrower than the starts' spacing). A maximum less aligned than
    /// the best sample is not the largest: then the most aligned of it, the best sample
    /// and upstream's return is returned, unconverged. Upstream has no input guess,
    /// compares the `[0, 1]` sample fractions with the input parameter, starts at (and
    /// returns unconverged) the fraction mapped onto the whole interval and accepts any
    /// answer the solve reports found (WR-57).
    ///
    /// # Errors
    ///
    /// The status of `Unitize` for a zero `dir`; `SM_ERR` when every sampled tangent
    /// points away from `dir`; those of `Evaluate`; [`SolidError::Unported`] for the
    /// Newton solve (`SmFindSingularParamWithGivenTangentDirEFO`,
    /// `surface.surface_p1`).
    fn find_degen_param_for_direction(
        &self,
        k: &Kernel,
        uv: Point2,
        dir: Vec3,
        dir_from_pole: bool,
        singular_dir: SurfParamType,
        tol: f64,
    ) -> Result<DegenParam> {
        Ok(self
            .degen_param_search(k, uv, dir, dir_from_pole, singular_dir, tol, false)?
            .0)
    }

    /// [`Surface::find_degen_param_for_direction`], and with `with_roots` also the
    /// singular parameters where its Newton solve reports found from each of upstream's
    /// ten starts (the `[0, 1]` sample fractions mapped onto the whole interval), in
    /// start order: every answer upstream's search can give converged is among them
    /// (WR-57). [`Surface::invert_point_near_singularity`] drops onto the iso curve at
    /// each.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::find_degen_param_for_direction`]; [`SolidError::Unported`]
    /// from the extra solves (their failing statuses only drop that start).
    #[allow(clippy::too_many_arguments)]
    fn degen_param_search(
        &self,
        k: &Kernel,
        uv: Point2,
        dir: Vec3,
        dir_from_pole: bool,
        singular_dir: SurfParamType,
        tol: f64,
        with_roots: bool,
    ) -> Result<(DegenParam, Vec<f64>)> {
        // copy and unitize direction to match
        let mut s_dir = dir.unitize()?;

        // locals
        let domain = self.natural_uv_domain_with_nurb(k)?;
        let uv_min = domain.min();
        let uv_max = domain.max();
        let mut s_ivl = Extent1d::new();
        let mut t_ivl = Extent1d::new();
        let singular_u = singular_dir == SurfParamType::U;
        // (the statuses SMLib drops here are passed on, as the fork does, WR-663,
        // tangency-labs/smlib 21dcf69)
        let (ds, dt) = if singular_u {
            s_ivl.set_min_max(uv_min.x, uv_max.x)?;
            t_ivl.set_min_max(uv_min.y, uv_max.y)?;
            (uv.x, uv.y)
        } else {
            s_ivl.set_min_max(uv_min.y, uv_max.y)?;
            t_ivl.set_min_max(uv_min.x, uv_max.x)?;
            (uv.y, uv.x)
        };

        // domain tolerances
        let f_tol = 2.0 / 50.0;

        // Check whether we're looking for parallel or anti-parallel derivative.
        if (dt > t_ivl.mid() && dir_from_pole) || (dt <= t_ivl.mid() && !dir_from_pole) {
            s_dir = -s_dir;
        }

        // iteration locals
        let num_guesses = 10usize;
        let mut test_uv = uv;
        let mut best_f = -1.0;
        let mut best_param = 0.5;

        // Don't sample right to the boundaries of the domain, pull the sampling
        // domain in a bit.
        let mut sample_domain = s_ivl;
        sample_domain.expand_relative(-0.025);

        // WR-57: the alignment of the unit non-singular tangent with the direction at
        // a singular parameter, `None` where the tangent is zero (undefined).
        let alignment_at = |s: f64| -> Result<Option<f64>> {
            let mut q = uv;
            if singular_u {
                q.x = s;
            } else {
                q.y = s;
            }
            let Some(m) = ignored(self.evaluate(k, q, 1, 1, flags(Side::Left, Side::Left, true)))?
            else {
                return Ok(None);
            };
            let surf_dt = if singular_u {
                at(&m, 0, 1)?
            } else {
                at(&m, 1, 0)?
            };
            Ok(if surf_dt.length_squared() < EFF_ZERO_SQ {
                None
            } else {
                Some(surf_dt.unitize()?.dot(s_dir))
            })
        };

        // WR-57: the guesses are parameters, not upstream's [0, 1] fractions. The
        // input parameter is the first near-best candidate when it is in the interval
        // and its tangent is defined: of nearly equal guesses the one nearest the
        // input is kept, and the input is nearest itself. (Where the alignment is the
        // same over a stretch of parameters, the Newton solve does not move from its
        // start, so a sample there would be returned instead of the input.)
        let mut near_best_f = -1.0;
        let mut near_best_s = sample_domain.evaluate(0.5);
        if s_ivl.contains_value(ds, 0.0) {
            if let Some(f) = alignment_at(ds)? {
                near_best_f = f;
                near_best_s = ds;
            }
        }

        // for every sample point - find biggest ( sSurf_dt(si,v) dot Dir) value
        for ii in 0..num_guesses {
            let this_param = ii as f64 / (num_guesses - 1) as f64;

            // vary the singular param
            if singular_u {
                test_uv.x = sample_domain.evaluate(this_param);
            } else {
                test_uv.y = sample_domain.evaluate(this_param);
            }

            // Evaluate target pos and tangents
            let m = self.evaluate(k, test_uv, 1, 1, flags(Side::Left, Side::Left, true))?;

            // save the nonSingular Unitized tangent
            let surf_dt = if singular_u {
                at(&m, 0, 1)?
            } else {
                at(&m, 1, 0)?
            };
            let surf_dt = surf_dt.unitize()?;

            // measure how closely test point dir is to target dir
            let this_f = surf_dt.dot(s_dir);
            // (upstream's `AngleBetween` is for debugging only; its status is passed on
            // as the fork does)
            surf_dt.angle_between(s_dir)?;

            // save the best sample point
            if this_f > best_f {
                best_f = this_f;
                best_param = this_param;
            }

            // for nearly equal starting guesses - save the one nearest the input value
            let cand_s = sample_domain.evaluate(this_param);
            if this_f > near_best_f - f_tol
                && (this_f > near_best_f + f_tol || (cand_s - ds).abs() < (near_best_s - ds).abs())
            {
                near_best_f = this_f;
                near_best_s = cand_s;
            }
        }

        // No solution: all sample tangents point away from the given dir.
        if near_best_f < 0.0 && best_f < 0.0 {
            return Err(SolidError::surface(
                OP_DEGEN,
                SurfaceFailure::NoTangentTowardDirection,
            ));
        }

        // WR-57: an answer is a local maximum of the alignment `A(s)` on the closed
        // interval `s_ivl`, checked at the answer with the solve's own function
        // (`F = A'`, `F' = A''`, the solve's evaluation): an end where `A` grows
        // outward (`F < 0` at the minimum, `F > 0` at the maximum), or a stationary
        // point to the solve's accuracy (`|F| < tol`) whose curvature is not positive
        // (`F' <= SM_EFF_ZERO`, the solve's own zero for `F'`), or a knot where the
        // one-sided slopes are `+` on the left and `-` on the right. The solve finds where
        // `F` vanishes or changes sign, so it may end at a minimum, on a shoulder or
        // beside a kink; upstream accepts any answer it reports found. A stationary
        // answer takes one more Newton step when that step is still a maximum and
        // does not grow `|F|`: the solve stops at `|F| < SM_EFF_ZERO`, which bounds
        // the parameter only through `F'` (on a sphere in degrees, to `3.3e-9`). Each
        // sign is charged its rounding ([`slope_charges`], from the certified partials
        // of the surface's net): an end's and a kink's slopes must be proven, and a
        // stationary point's curvature counts as not positive unless it is proven
        // above `SM_EFF_ZERO`. Where the net has a certified evaluator but a charge
        // cannot be bounded (`|w|` not above its error near a collapsed corner, the
        // partials failing, a charge not finite) the charges are infinite: no sign is
        // proven there, so no end or kink is a maximum by these charges, and no
        // stationary point either (its curvature has no bound), except at a collapsed
        // corner (below: an exact pole's end by its limit slope, and upstream's
        // stationary test where the tangent is not defined to the rounding). The kinds
        // without a certified evaluator (they evaluate their own way) prove no end or
        // kink either (`F`'s
        // charge infinite), and keep the stationary test on the solve's own `F'`
        // (its charge zero): what they accept is upstream's stationary answer only.
        let certified = certified_alignment_evaluator(k, self)?;
        // A search asks for the certified slopes at the same parameters more than once (the
        // interval's ends, its chosen guess, the samples it re-examines as it brackets); they
        // are kept for the rest of this search ([`KeptSlopes`]) and reused: the same numbers,
        // the same answers, fewer evaluations.
        let kept = KeptSlopes::default();
        let charges_at = |t: f64, f: f64, f_prime: f64| -> (f64, f64, f64) {
            charges_or_unproven(
                certified.as_ref(),
                &kept,
                uv,
                s_dir,
                singular_dir,
                t,
                f,
                f_prime,
            )
        };
        let charges = |t: f64, f: f64, f_prime: f64| -> (f64, f64) {
            let (cf, cfp, _) = charges_at(t, f, f_prime);
            (cf, cfp)
        };
        let efo = super::p1::FindSingularParamWithGivenTangentDir::new(
            k,
            self,
            uv,
            s_dir,
            singular_dir,
            EFF_ZERO,
        );
        // (`F`, `F'` and their charges)
        let slope = |t: f64| -> Result<Option<(f64, f64, f64, f64)>> {
            Ok(ignored(efo.evaluate(t))?.map(|(f, f_prime, _)| {
                let (cf, cfp) = charges(t, f, f_prime);
                (f, f_prime, cf, cfp)
            }))
        };
        // WR-57: where the surface is closed in the singular direction the interval's
        // ends meet at the seam, so an end where `A` grows outward is not a maximum:
        // `A` keeps growing past the seam, from the other end. (The continuity is
        // asked for so that `IsClosed` also runs its test for short, large-radius
        // iso-curves, which are not closed.)
        let closed =
            ignored(self.is_closed(k, &domain, singular_dir, None, true))?.is_some_and(|(c, _)| c);
        let grows_outward =
            |t: f64, f: f64, cf: f64| (t <= s_ivl.min() && f < -cf) || (t >= s_ivl.max() && f > cf);
        // WR-57: at an end where the surface is exactly collapsed (a pole) `w` is zero, so
        // `A` and its slopes have no value there and no charge bounds them; `A` is then
        // taken at its limit from inside, and the end is a maximum where the limit of `F`
        // is proven to grow outward ([`collapsed_end_slope`])
        let [collapsed_min, collapsed_max] = [
            collapsed_end_slope(k, self, uv, s_dir, singular_dir, s_ivl.min(), true)?
                .is_some_and(|(f, e)| f < -e),
            collapsed_end_slope(k, self, uv, s_dir, singular_dir, s_ivl.max(), false)?
                .is_some_and(|(f, e)| f > e),
        ];
        let collapsed_grows_outward =
            |t: f64| (t <= s_ivl.min() && collapsed_min) || (t >= s_ivl.max() && collapsed_max);
        // WR-57: where `w` is not enclosed away from zero (a corner collapsed to the
        // rounding, where the tangent and `A` are not defined to it and no bound on `F'`
        // exists), the solve's own stationary answer is accepted as upstream accepts it
        let undefined_tangent = |t: f64| {
            certified
                .as_ref()
                .is_some_and(|e| tangent_not_enclosed(e, uv, singular_dir, t))
        };
        let is_local_max = |t: f64, (f, f_prime, cf, cfp): (f64, f64, f64, f64)| -> bool {
            (!closed && (grows_outward(t, f, cf) || collapsed_grows_outward(t)))
                || (f.abs() < tol
                    && if cfp.is_finite() {
                        f_prime - cfp <= scaled_zero()
                    } else {
                        undefined_tangent(t)
                    })
        };
        // the interior knots in the singular direction: where `A'` may jump (a kink)
        let knots: Vec<f64> = ignored(self.knots_with_nurb(k, singular_dir, Some(&s_ivl)))?
            .map(|(kv, _)| kv)
            .unwrap_or_default()
            .into_iter()
            .filter(|&x| x > s_ivl.min() && x < s_ivl.max())
            .collect();
        // (a one-sided slope's sign where it is proven: `Some(true)` for `+`,
        // `Some(false)` for `-`; its charge's gap term holds the side's difference)
        let side_sign = |s: f64, side: Side| -> Result<Option<bool>> {
            let Some(f) = ignored(alignment_slope(k, self, uv, s_dir, singular_dir, s, side))?
            else {
                return Ok(None);
            };
            // (the certified evaluator takes a knot's own span, so a one-sided slope is
            // charged at the neighbouring double on its side, plus the slope's drift
            // over that ulp, `|F'|` bounded there)
            let at = if side == Side::Right {
                certified::next_down(s)
            } else {
                certified::next_up(s)
            };
            let (cf, _, curvature) = charges_at(at, f, 0.0);
            let cf = (cf + 2.0 * curvature * (at - s).abs()) * (1.0 + gamma(4));
            Ok(if f > cf {
                Some(true)
            } else if f < -cf {
                Some(false)
            } else {
                None
            })
        };
        let interior_max = |t: f64| -> Result<Option<f64>> {
            let Some(at_t) = slope(t)? else {
                return Ok(None);
            };
            let (f, f_prime, _, _) = at_t;
            if !is_local_max(t, at_t) {
                // a kink: `A` rises from `t` (`F(t)`, the slope on `t`'s right, gives
                // the side) to the first knot that way, where its one-sided slopes are
                // `+` on the left and `-` on the right; the solve's bisection stops
                // beside it
                let kink = if f > 0.0 {
                    knots.iter().copied().find(|&x| x > t)
                } else if f < 0.0 {
                    knots.iter().rev().copied().find(|&x| x <= t)
                } else {
                    None
                };
                if let Some(x) = kink {
                    // (`Side::Right` is the span `(x_prev, x]`: the limit from the left)
                    let left = side_sign(x, Side::Right)?;
                    let right = side_sign(x, Side::Left)?;
                    if left == Some(true) && right == Some(false) {
                        return Ok(Some(x));
                    }
                }
                return Ok(None);
            }
            if f.abs() < tol && f_prime < -scaled_zero() {
                let polished = s_ivl.clamp_value(t - f / f_prime);
                if let Some(at_p) = slope(polished)? {
                    if at_p.0.abs() <= f.abs() && is_local_max(polished, at_p) {
                        return Ok(Some(polished));
                    }
                }
            }
            Ok(Some(t))
        };
        // WR-57: on a closed direction an answer at an end where `A` grows outward
        // continues across the seam: the seam is a maximum where `A` also grows toward
        // it at the other end (a crease), otherwise the solve restarts at the other
        // end and its answer is checked as any other
        let local_max = |t: f64| -> Result<Option<f64>> {
            if closed {
                if let Some((f, _, cf, _)) = slope(t)? {
                    if grows_outward(t, f, cf) {
                        let other = if t <= s_ivl.min() {
                            s_ivl.max()
                        } else {
                            s_ivl.min()
                        };
                        if let Some((of, _, ocf, _)) = slope(other)? {
                            if grows_outward(other, of, ocf) {
                                return Ok(Some(t));
                            }
                        }
                        let restart = singular_param_solve(
                            k,
                            self,
                            uv,
                            s_dir,
                            singular_dir,
                            &s_ivl,
                            other,
                            tol,
                        );
                        return match ignored(restart)? {
                            Some((_, t2)) => interior_max(t2),
                            None => Ok(None),
                        };
                    }
                }
            }
            interior_max(t)
        };

        // solve with NewtonRaphson iteration starting at the near best guess, then
        // the best sample (WR-57: the parameters where the alignment was measured;
        // upstream starts at `s_ivl.evaluate` of the fraction, which for 0 or 1 is the
        // domain boundary, possibly a collapsed corner)
        let first =
            singular_param_solve(k, self, uv, s_dir, singular_dir, &s_ivl, near_best_s, tol);
        let (stat_ok, first_max) = match ignored(first)? {
            Some((_, t)) => (true, local_max(t)?),
            None => (false, None),
        };
        let best_s = sample_domain.evaluate(best_param);
        // WR-57: the answer is the most aligned of the maxima the solve reaches from
        // the near best guess and from the best sample, and of the interval's ends
        // where they are maxima (an end's alignment growing outward), the first on a
        // tie within rounding (`SM_EFF_ZERO`), so on a plateau the answer from the
        // input stays. Of nearly equal guesses upstream keeps the one nearest the
        // input (`f_tol`), but two maxima are not two guesses: a maximum less aligned
        // than another is not the largest. Where none is found the solve also starts
        // at each of upstream's ten starts and at each sample.
        let first_settled = match first_max {
            Some(t) => alignment_at(t)?.is_some_and(|a| a >= best_f - scaled_zero()),
            None => false,
        };
        let mut candidates: Vec<f64> = first_max.into_iter().collect();
        let second = singular_param_solve(k, self, uv, s_dir, singular_dir, &s_ivl, best_s, tol);
        // (status ignored upstream; passed on as the fork does where upstream runs this
        // solve, the first not settled)
        let second = if first_settled {
            ignored(second)?
        } else {
            Some(second?)
        };
        if let Some((_, t)) = second {
            candidates.extend(local_max(t)?);
        }
        for end in [s_ivl.min(), s_ivl.max()] {
            candidates.extend(local_max(end)?);
        }
        // the most aligned candidate, the first on a tie within rounding
        let most_aligned = |cands: &[f64]| -> Result<Option<(f64, f64)>> {
            let mut best: Option<(f64, f64)> = None;
            for &c in cands {
                if let Some(a) = alignment_at(c)? {
                    if best.is_none_or(|(_, ba)| a > ba + scaled_zero()) {
                        best = Some((c, a));
                    }
                }
            }
            Ok(best)
        };
        // a maximum less aligned than the best sample is not the largest
        let below_best_sample =
            |best: Option<(f64, f64)>| best.is_none_or(|(_, a)| a < best_f - scaled_zero());
        let full_start = |ii: usize| s_ivl.evaluate(ii as f64 / (num_guesses - 1) as f64);
        let mut best = most_aligned(&candidates)?;
        if below_best_sample(best) && stat_ok {
            for ii in 0..num_guesses {
                let starts = [
                    full_start(ii),
                    sample_domain.evaluate(ii as f64 / (num_guesses - 1) as f64),
                ];
                for start in starts {
                    let r =
                        singular_param_solve(k, self, uv, s_dir, singular_dir, &s_ivl, start, tol);
                    if let Some((_, t)) = ignored(r)? {
                        candidates.extend(local_max(t)?);
                    }
                }
            }
            // a peak narrower than the starts' spacing: between neighbouring
            // parameters of the ends, starts, samples and knots, where the slope from
            // the right of the lower is `+` and from the left of the upper `-`, a
            // maximum lies between (`A'` is continuous inside a knot span); the solve
            // runs on that bracket from its middle
            let mut points: Vec<f64> = vec![s_ivl.min(), s_ivl.max()];
            for ii in 0..num_guesses {
                points.push(full_start(ii));
                points.push(sample_domain.evaluate(ii as f64 / (num_guesses - 1) as f64));
            }
            points.extend(knots.iter().copied());
            points.retain(|x| x.is_finite());
            points.sort_by(f64::total_cmp);
            points.dedup();
            for pair in points.windows(2) {
                let [a, b] = [pair.first().copied(), pair.get(1).copied()];
                let (Some(a), Some(b)) = (a, b) else {
                    continue;
                };
                let rises = side_sign(a, Side::Left)? == Some(true);
                if !rises || side_sign(b, Side::Right)? != Some(false) {
                    continue;
                }
                let mut bracket = Extent1d::new();
                if ignored(bracket.set_min_max(a, b))?.is_none() {
                    continue;
                }
                let r = singular_param_solve(
                    k,
                    self,
                    uv,
                    s_dir,
                    singular_dir,
                    &bracket,
                    bracket.mid(),
                    tol,
                );
                if let Some((_, t)) = ignored(r)? {
                    candidates.extend(local_max(t)?);
                }
            }
            best = most_aligned(&candidates)?;
        }
        let answer = if below_best_sample(best) {
            None
        } else {
            best.map(|(t, _)| t)
        };

        // Leave our best value in the return arg (WR-57: where no maximum at least as
        // aligned as the best sample was found, the most aligned of the best maximum
        // found, the best sample and upstream's return, the best sample's fraction
        // mapped onto the whole interval)
        let found = answer.is_some();
        let value = if let Some(t) = answer {
            t
        } else {
            let mut fallback: Vec<f64> = vec![best_s, s_ivl.evaluate(best_param)];
            fallback.extend(best.map(|(t, _)| t));
            most_aligned(&fallback)?.map_or(best_s, |(t, _)| t)
        };
        let mut out = uv;
        if singular_u {
            out.x = value;
        } else {
            out.y = value;
        }

        // the roots from upstream's starts, for the inversion
        let mut roots = Vec::new();
        if with_roots {
            for ii in 0..num_guesses {
                let r = singular_param_solve(
                    k,
                    self,
                    uv,
                    s_dir,
                    singular_dir,
                    &s_ivl,
                    full_start(ii),
                    tol,
                );
                if let Some((true, t)) = ignored(r)? {
                    roots.push(t);
                }
            }
        }
        Ok((
            DegenParam {
                uv: out,
                converged: stat_ok && found,
            },
            roots,
        ))
    }

    #[allow(clippy::too_many_arguments)]
    fn global_point_solve_0_in<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface: O,
        cache: Option<&SurfaceCache<O>>,
        context: Option<&'c mut (dyn SurfaceSolveContext<O> + 'c)>,
        point_test_off: bool,
        uv_domain: &Extent2d,
        op: SolverOperation,
        test_point: Point3,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<SolutionArray<O>> {
        Ok(self
            .global_point_solve_0_answer_in(
                k,
                surface,
                cache,
                context,
                point_test_off,
                uv_domain,
                op,
                test_point,
                distance_tolerance,
                opt_target_distance,
                requested,
            )?
            .0)
    }

    /// [`Surface::global_point_solve_0_in`] with whether every leaf of the tree was
    /// excluded by its enclosure (not upstream, #23057): `true` when no leaf reached the
    /// leaf solve ([`SpGlobalSolver::leaves_solved`] is 0), so an empty answer is a
    /// proof by the boxes' distances that no point lies within the bound; `false` when
    /// any leaf was solved, whose one guess may have found nothing.
    ///
    /// # Errors
    ///
    /// As [`Surface::global_point_solve_0`].
    #[allow(clippy::too_many_arguments)]
    fn global_point_solve_0_answer_in<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface: O,
        cache: Option<&SurfaceCache<O>>,
        mut context: Option<&'c mut (dyn SurfaceSolveContext<O> + 'c)>,
        point_test_off: bool,
        uv_domain: &Extent2d,
        op: SolverOperation,
        test_point: Point3,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<(SolutionArray<O>, bool)> {
        // get surface spatial decomposition tree from Surface's cache
        let cache_from_caller = cache.is_some();
        let owned;
        let cache = if let Some(c) = cache {
            c
        } else {
            owned = match context.as_deref_mut() {
                Some(ctx) => solve_surface_cache_with(k, self, Some(surface), ctx)?,
                None => self.solve_cache(k, surface, OP_SOLVE)?,
            };
            &owned
        };
        // the solve's point testing off, the cache's boundary curve processing
        let modes = point_test_off.then(|| SolveModes {
            point_test_enabled: false,
            ..cache.solve_modes()
        });
        let surface_tree = cache.tree().ok_or_else(|| {
            if cache_from_caller {
                SolidError::surface(OP_SOLVE, SurfaceFailure::SurfaceCacheHasNoTree)
            } else {
                Failure::new(
                    OP_SOLVE,
                    SurfaceFailure::Defect {
                        why: "the cache this solve made returned only after its tree was \
                              built, so a made cache without a tree is the kernel's",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error()
            }
        })?;

        // put point into a single node PointTree
        let point_tree: Tree<O> = Tree::from_point(test_point, 0.0, false);

        // instance global Surface/Point solver
        let mut gs = SpGlobalSolver::new(k, &point_tree, surface_tree, Some(self), *uv_domain);
        gs.surface_cache = Some(cache);
        gs.modes = modes;
        if let Some(ctx) = context.as_deref() {
            gs.face_queries = ctx.face_queries();
        }

        // init solver.dBestAnswerSoFarSq to properly handle SM_SR_SINGLE requests
        let best = point_solve_best_answer_sq(op, opt_target_distance)?;
        if op == SolverOperation::AtDistance {
            if let Some(t) = opt_target_distance {
                gs.base.set_at_distance(t);
            }
        }

        // solve it
        let mut solutions = SolutionArray::new();
        gs.solve_it(
            &SolveRequest {
                operation: op,
                solution_requested: requested,
                tolerance_3d: distance_tolerance,
                best_answer_so_far_sq: best,
                opt_vectors: &[],
            },
            &mut solutions,
        )?;
        Ok((solutions, gs.leaves_solved == 0))
    }

    /// The local curve/surface solve from the guesses (`LocalCurveSolve`: minimize,
    /// maximize, normalize, or signed directed minimize along `opt_vectors[0]`);
    /// `None` when no answer was found.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`]: the evaluator `SmCSNormalizeENFO`
    /// (`surface.surface_p1`, `surface.surface_p4`); those of the evaluations;
    /// [`SolidError::InvalidInput`] for a signed directed solve without a vector
    /// (upstream dereferences `NULL`).
    fn local_curve_solve(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_vectors: &[Vec3],
        uv_guess: Point2,
        t_guess: f64,
    ) -> Result<Option<CurveSurfaceSolution>> {
        let signed = op == SolverOperation::Signed3dDirectedMinimize;
        let (intervals, guess) = local_curve_bounds(uv_domain, interval, signed, uv_guess, t_guess);

        let Some(solution) = cs_normalize_local_solve(
            k,
            self,
            curve,
            op,
            distance_tolerance,
            opt_vectors,
            &intervals,
            &guess,
        )?
        else {
            return Ok(None);
        };
        Ok(Some(self.curve_surface_solution_at(
            k,
            curve,
            signed,
            opt_vectors,
            &solution,
        )?))
    }

    /// The best `[t, u, v]` of a minimize [`Surface::local_curve_solve`] from the same
    /// guesses, and whether that solve accepted it. [`Surface::local_curve_solve`] still
    /// returns `None` when it is not accepted; the point is only a seed.
    fn local_curve_minimize_point(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
        uv_guess: Point2,
        t_guess: f64,
    ) -> Result<(bool, Vec<f64>)> {
        let (intervals, guess) = local_curve_bounds(uv_domain, interval, false, uv_guess, t_guess);
        cs_normalize_local_solve_status(
            k,
            self,
            curve,
            SolverOperation::Minimize,
            distance_tolerance,
            &[],
            &intervals,
            &guess,
        )
    }

    /// The curve/surface gap of a `[t, u, v]` solve vector: the distance
    /// [`Surface::local_curve_solve`] reports, signed the same way.
    fn curve_surface_solution_at(
        &self,
        k: &Kernel,
        curve: &Curve,
        signed: bool,
        opt_vectors: &[Vec3],
        solution: &[f64],
    ) -> Result<CurveSurfaceSolution> {
        let s0 = solution.first().copied().unwrap_or(0.0);
        let s1 = solution.get(1).copied().unwrap_or(0.0);
        let s2 = solution.get(2).copied().unwrap_or(0.0);
        let p1 = curve.evaluate_point(k, s0)?;
        let uv = Point2::new(s1, s2);
        let p2 = self.evaluate_point(k, uv)?;
        let mut dist = p1.distance(p2);
        if signed {
            // Vector going from curve to surface
            let vec = p2 - p1;
            let along = opt_vectors
                .first()
                .ok_or_else(|| SolidError::invalid_input(OP_LOCAL, "no direction vector"))?;
            if vec.dot(*along) < 0.0 {
                dist = -dist;
            }
        }
        Ok(CurveSurfaceSolution {
            distance: dist,
            t: s0,
            uv,
        })
    }
}

/// [`solve_surface_cache`] through the caller's owning-face context: the context
/// makes the cache from the surface's handle (`smsurf_GetSurfaceCache` reaching the
/// face), with the same `NER` mapping of a cache or tree that cannot be built.
pub fn solve_surface_cache_with<O: SolutionObject>(
    k: &Kernel,
    surface: &Surface,
    handle: Option<O>,
    context: &mut dyn SurfaceSolveContext<O>,
) -> Result<SurfaceCache<O>> {
    let mut cache = match context.build_surface_cache(k, surface, handle) {
        Ok(c) => c,
        Err(e)
            if e.is_unported_or_cancelled()
                || matches!(e, SolidError::PreparationRequired { .. }) =>
        {
            return Err(e);
        }
        Err(e) => return Err(chained(OP_SOLVE, SurfaceFailure::SurfaceCacheNotBuilt, e)),
    };
    match cache.get_tree(k) {
        Ok(_) => Ok(cache),
        Err(e)
            if e.is_unported_or_cancelled()
                || matches!(e, SolidError::PreparationRequired { .. }) =>
        {
            Err(e)
        }
        Err(e) => Err(chained(
            OP_SOLVE,
            SurfaceFailure::SurfaceCacheTreeNotBuilt,
            e,
        )),
    }
}

// ---- first-derivative helpers --------------------------------------------------------------

/// The average first derivative magnitudes `(|S_u|, |S_v|)` over a 4x4 grid of
/// `uv_domain` (`ApproxDerivativeLengths`), averaged over the samples that evaluate
/// (`SM_UNDEF_DOUBLE` when none does), as the fork.
///
/// # Errors
///
/// Only [`SolidError::Unported`] (upstream ignores the evaluation statuses).
pub fn approx_derivative_lengths<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv_domain: &Extent2d,
) -> Result<Vec2> {
    // Method: simple, just evaluate on a grid (4 x 4) and average.
    let samples = [0.15, 0.35, 0.65, 0.85];
    let mut mag_u = 0.0;
    let mut mag_v = 0.0;
    let mut d = (Vec3::UNDEF, Vec3::UNDEF, Vec3::UNDEF);
    // the samples that evaluate are averaged, `SM_UNDEF_DOUBLE` when none does, as the
    // fork (WR-663, tangency-labs/smlib 21dcf69)
    let mut num_evaluated: u32 = 0;
    // an average, a scale for tolerances: a procedural blend's net answers it (#2510)
    let _net = NetScope::new(k);

    for &si in &samples {
        for &sj in &samples {
            let uv = uv_domain.evaluate(si, sj);
            let evaluated = eval_1st_keep(k, surface, uv, Side::Left, Side::Left, &mut d)?;
            if !evaluated {
                continue;
            }
            mag_u += d.1.length();
            mag_v += d.2.length();
            num_evaluated += 1;
        }
    }

    if num_evaluated == 0 {
        return Ok(Vec2::new(UNDEF_DOUBLE, UNDEF_DOUBLE));
    }
    mag_u /= f64::from(num_evaluated);
    mag_v /= f64::from(num_evaluated);
    Ok(Vec2::new(mag_u, mag_v))
}

/// The parameter-space points of `points` dropped into the tangent plane at `uv`
/// (`DropPointsToTangentPlane`); every point maps to `uv` when a first derivative is
/// zero.
///
/// # Errors
///
/// Those of `Evaluate1stDerivatives`.
pub fn drop_points_to_tangent_plane<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
    u_side: Side,
    v_side: Side,
    points: &[Point3],
) -> Result<Vec<Point2>> {
    // get surface point and 1st derivs for input domain point.
    let (pnt, du, dv) = evaluate_1st_derivatives(k, surface, uv, u_side, v_side)?;

    // no work - a 1st deriv is zero - set output = input and quit
    if du.length_squared() < EFF_ZERO_SQ || dv.length_squared() < EFF_ZERO_SQ {
        return Ok(points.iter().map(|_| uv).collect());
    }

    let mut uv_step = Vec2::UNDEF;
    let mut out = Vec::new();
    for p in points {
        let diff = *p - pnt;
        // (status ignored upstream; passed on as the fork does, WR-663,
        // tangency-labs/smlib 21dcf69)
        if let Some(s) = drop_vectors(du, dv, &[diff])?.first().copied() {
            uv_step = s;
        }
        out.push(uv + uv_step);
    }
    Ok(out)
}

/// The parameter-space vectors of `vectors` at `uv` (`DropVectors`).
///
/// # Errors
///
/// Those of `Evaluate1stDerivatives` and `smsurf_DropVectors`.
pub fn drop_vectors_at<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
    u_side: Side,
    v_side: Side,
    vectors: &[Vec3],
) -> Result<Vec<Vec2>> {
    let (_, du, dv) = evaluate_1st_derivatives(k, surface, uv, u_side, v_side)?;

    // pass the call along
    drop_vectors(du, dv, vectors)
}

// ---- file-static helpers ------------------------------------------------------------------

/// A local point-solve guess for `test_pnt` on `surface` over `uv_domain`
/// (`sm_LoadGuesses`): the best of the domain midpoint, a 2x2 grid (1 sample along a
/// direction with two control points) and one clamped Newton step from each grid
/// point, "best" depending on `op` (minimize, maximize, normalize, intersect).
///
/// # Errors
///
/// Only [`SolidError::Unported`] (upstream ignores the evaluation statuses).
pub fn load_guesses(
    k: &Kernel,
    surface: &Surface,
    uv_domain: &Extent2d,
    test_pnt: Point3,
    op: SolverOperation,
) -> Result<Point2> {
    const GRID_SIZE: usize = 2;

    // set gridSize = 1 for linear geometry (an SmBSplineSurface: B-splines and planes)
    let is_bss = surface.is_kind_of(BSplineSurface::TYPE)?;
    let grid_u = if is_bss && surface.number_control_points(k, SurfParamType::U) == 2 {
        1
    } else {
        GRID_SIZE
    };
    let grid_v = if is_bss && surface.number_control_points(k, SurfParamType::V) == 2 {
        1
    } else {
        GRID_SIZE
    };

    // get UV mid-point as 1st guess
    let mut close_uv = uv_domain.evaluate(0.5, 0.5);

    // Evaluate MidPoint
    let mut pt = Vec3::UNDEF;
    let mut su = Vec3::UNDEF;
    let mut sv = Vec3::UNDEF;
    let mut ok = match ignored(evaluate_1st_derivatives(
        k,
        surface,
        close_uv,
        Side::Left,
        Side::Left,
    ))? {
        Some(d) => {
            (pt, su, sv) = d;
            true
        }
        None => false,
    };
    // (the point evaluation's status is passed on, as the fork does, WR-663,
    // tangency-labs/smlib 21dcf69)
    if !ok {
        pt = surface.evaluate_point(k, close_uv)?;
    }

    // get current distance and upcoming NewtonRaphson values
    let mut surf_to_pt = pt - test_pnt;
    let mut f = surf_to_pt.dot(su);
    let mut g = surf_to_pt.dot(sv);

    // save current values as initial best values
    let mut best_dist = surf_to_pt.length();
    let mut best_fg = if ok { f.abs() + g.abs() } else { BIG_DOUBLE };

    // Make a clamping domain that runs halfway between the outermost sample points
    // and the real domain boundary.
    let uv_ext = Extent2d::from_points(
        uv_domain.evaluate(0.5 / ((2 * grid_u) as f64), 0.5 / ((2 * grid_v) as f64)),
        uv_domain.evaluate(
            1.0 - 0.5 / ((2 * grid_u) as f64),
            1.0 - 0.5 / ((2 * grid_v) as f64),
        ),
    );

    let mut suv = Vec3::UNDEF;
    let mut suu = Vec3::UNDEF;
    let mut svv = Vec3::UNDEF;
    let better = |ok: bool, dist: f64, fg: f64, best_dist: f64, best_fg: f64| {
        (op == SolverOperation::Minimize && dist < best_dist)
            || (op == SolverOperation::Maximize && dist > best_dist)
            || (op == SolverOperation::Normalize && ok && fg < best_fg)
            || (op == SolverOperation::Intersect && dist < best_dist)
    };

    // Sample every grid point - Take 1 NewtonRaphson Step from there and keep the best
    for ii in 0..grid_u {
        let prm_u = (2 * ii + 1) as f64 / (2 * grid_u) as f64;
        for jj in 0..grid_v {
            let prm_v = (2 * jj + 1) as f64 / (2 * grid_v) as f64;

            // skip grid points that don't evaluate to 2nd derivatives
            let mut uv = uv_domain.evaluate(prm_u, prm_v);
            ok = match ignored(evaluate_2nd_derivatives(
                k,
                surface,
                uv,
                Side::Left,
                Side::Left,
            ))? {
                Some(d) => {
                    pt = d.point;
                    su = d.du;
                    sv = d.dv;
                    suv = d.duv;
                    suu = d.duu;
                    svv = d.dvv;
                    true
                }
                None => false,
            };

            // get dist and NewtonRaphson function values from SamplePoint to TestPoint
            surf_to_pt = pt - test_pnt;
            f = surf_to_pt.dot(su);
            g = surf_to_pt.dot(sv);
            let mut this_dist = surf_to_pt.length();
            let mut this_fg = if ok { f.abs() + g.abs() } else { BIG_DOUBLE };

            // Save the best grid point for the current operation
            if better(ok, this_dist, this_fg, best_dist, best_fg) {
                close_uv = uv;
                best_dist = this_dist;
                if this_fg < best_fg {
                    best_fg = this_fg;
                }
            }

            // skip sample points that failed to generate 2nd order derivative values
            if !ok {
                continue;
            }

            // Take 1 clamped Newton-Raphson step towards F=0 and G=0
            let fu = su.dot(su) + surf_to_pt.dot(suu);
            let fv = su.dot(sv) + surf_to_pt.dot(suv);
            let gu = fv;
            let gv = sv.dot(sv) + surf_to_pt.dot(svv);

            let den = fu * gv - fv * gu;
            if den.abs() < EFF_ZERO_SQ {
                continue; // just ignore if singular.
            }

            let num_u = g * fv - gv * f;
            let num_v = f * gu - g * fu;

            uv = Point2::new(uv.x + num_u / den, uv.y + num_v / den);
            uv = uv_ext.clamp_point(uv);

            // evaluate and judge the New Point
            ok = match ignored(evaluate_1st_derivatives(
                k,
                surface,
                uv,
                Side::Left,
                Side::Left,
            ))? {
                Some(d) => {
                    (pt, su, sv) = d;
                    true
                }
                None => false,
            };
            if !ok {
                pt = surface.evaluate_point(k, uv)?;
            }

            surf_to_pt = pt - test_pnt;
            f = surf_to_pt.dot(su);
            g = surf_to_pt.dot(sv);
            this_dist = surf_to_pt.length();
            this_fg = f.abs() + g.abs();

            // Save the best NewtonRaphson point for the current operation
            if better(ok, this_dist, this_fg, best_dist, best_fg) {
                close_uv = uv;
                best_dist = this_dist;
                if this_fg < best_fg {
                    best_fg = this_fg;
                }
            }
        }
    }

    Ok(close_uv)
}

/// How a local point drop from `guess_uv` (solution value `sol_value` at `sol_uv`)
/// converged (`sm_GoodDropResult`, which returns whether it is [`DropVerdict::Foot`]).
///
/// Not upstream (WR-56; the fork's tangency-labs/smlib@0b4de8c / eaa998a, fork PR #70):
/// - its last test takes only a result at the guess itself (upstream compares the
///   result's and the guess's distances with their names swapped, so it took a result
///   farther than its guess and refused one nearer; in either order a result the local
///   solve moved to can be a local minimum that is not the nearest point, #17773): any
///   other result passing every test is [`DropVerdict::MovedFoot`], for the global
///   solve to decide;
/// - a result is taken as the foot only when the gap's components along the unit
///   tangents sum under the local solve's tight tolerance `EFF_ZERO * (1 + max|P|)`
///   (upstream: under 1e-4), and an interior result with either component over it is
///   refused (upstream: over 1e-3), so a result the local solve did not converge to
///   goes to the global solve. Next to a pole a converged result can fail this test
///   (the component along the unit short tangent divides the solve's residual by that
///   tangent's length); it then goes to the global solve too, which answers the drop
///   as it does without a guess;
/// - not upstream or the fork: a result at the guess itself is taken without measuring
///   the guess again (upstream's `EvaluatePoint` can round one ulp away from the result's
///   evaluation, which then measured the result farther than itself).
///
/// # Errors
///
/// Only [`SolidError::Unported`] (upstream ignores the evaluation statuses).
pub fn drop_result_verdict<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    domain: &Extent2d,
    pt_to_drop: Point3,
    guess_uv: Point2,
    sol: &SolutionEnd,
) -> Result<DropVerdict> {
    // Check whether it's right on.
    if sol.solution_value < EFF_ZERO {
        return Ok(DropVerdict::Foot);
    }

    let result_uv = Point2::new(sol.param(0)?, sol.param(1)?);

    // If result is far from guess, it's suspicious.
    let max_step = 0.50;
    let uv_step = result_uv - guess_uv;
    if uv_step.x.abs() > max_step * domain.x_length() {
        return Ok(DropVerdict::Refused);
    }
    if uv_step.y.abs() > max_step * domain.y_length() {
        return Ok(DropVerdict::Refused);
    }

    // Evaluate the error functions: how far from the surface normal.
    // (a drop that cannot be evaluated is not shown good, as the fork, WR-663,
    // tangency-labs/smlib 21dcf69; the fork keeps the dropped `Unitize` statuses)
    let mut d = (Vec3::UNDEF, Vec3::UNDEF, Vec3::UNDEF);
    if !eval_1st_keep(k, surface, result_uv, Side::Left, Side::Left, &mut d)? {
        return Ok(DropVerdict::Refused);
    }
    let (srf_point, su, sv) = d;
    let su = su.unitize_or_z();
    let sv = sv.unitize_or_z();
    let gap = pt_to_drop - srf_point;
    let fu = gap.dot(su);
    let fv = gap.dot(sv);
    // A foot is one the local solve converged to by its own tight tolerance,
    // `LocalPointSolve_1`'s (WR-56; upstream: |Fu| + |Fv| < 1e-4).
    let tight_tol = EFF_ZERO * (1.0 + pt_to_drop.max_dimension());
    if fu.abs() + fv.abs() < tight_tol {
        return Ok(DropVerdict::Foot);
    }

    // Check u-param first.
    if result_uv.x < domain.min().x + EFF_ZERO {
        if fu > EFF_ZERO {
            return Ok(DropVerdict::Refused);
        }
    } else if result_uv.x > domain.max().x - EFF_ZERO {
        if fu < -EFF_ZERO {
            return Ok(DropVerdict::Refused);
        }
    } else if fu.abs() > tight_tol {
        return Ok(DropVerdict::Refused); // interior, bad fcn value.
    }

    // Now check v-param.
    if result_uv.y < domain.min().y + EFF_ZERO {
        if fv > EFF_ZERO {
            return Ok(DropVerdict::Refused);
        }
    } else if result_uv.y > domain.max().y - EFF_ZERO {
        if fv < -EFF_ZERO {
            return Ok(DropVerdict::Refused);
        }
    } else if fv.abs() > tight_tol {
        return Ok(DropVerdict::Refused); // interior, bad fcn value.
    }

    // One more: upstream refuses a result whose 3d point is farther than the guess's,
    // with the two distances' names swapped, so it took a result farther than its
    // guess and sent one nearer to the global solve. Not upstream (WR-56, #17773):
    // neither order shows a result the local solve moved to is the nearest point (a
    // nearer one can be a local minimum the global solve beats), so only a result at
    // the guess itself is taken here; any other goes to the global solve.
    if guess_uv != result_uv {
        return Ok(DropVerdict::MovedFoot);
    }

    Ok(DropVerdict::Foot)
}

// ---- the global solvers --------------------------------------------------------------------

/// The point/surface global solver (`SmSPGlobalSolver`): a one-node point tree and
/// the surface cache tree. Its constructor belongs to unit `surface.surface_p1`; the
/// fields are public.
#[derive(Debug, Clone)]
pub struct SpGlobalSolver<'t, 's, O> {
    /// Caller context for virtual evaluations and the leaf solve (upstream reaches
    /// the context through the surface).
    pub kernel: &'s Kernel,
    /// The `SmGlobalSolver` state.
    pub base: GlobalSolver<'t, O>,
    /// `m_pSurf`.
    pub surface: Option<&'s Surface>,
    /// `m_crUVDomain`.
    pub uv_domain: Extent2d,
    /// The cache holding the patches of the surface tree's nodes, read by the leaf
    /// solve (upstream reaches it through the node's tree owner).
    pub surface_cache: Option<&'s SurfaceCache<O>>,
    /// The modes the caller chose for this solve; `None` runs in the surface cache's
    /// built modes ([`SolveModes::of`]).
    pub modes: Option<SolveModes>,
    /// Prepared face classification shared with other caches in this operation.
    pub face_queries: Option<&'s dyn crate::surface::surface_cache::face_context::FaceQueries<O>>,
    /// Not upstream (#23057): the leaves no enclosure excluded, which the leaf solve
    /// ([`SpGlobalSolver::local_solve_branch`]) went on to solve. Its one guess may
    /// find nothing, so an empty answer proves that no point lies within the bound
    /// only when this stays 0: every leaf was then excluded by its box's distance.
    pub leaves_solved: usize,
}

impl<O: SolutionObject> SpGlobalSolver<'_, '_, O> {
    /// `BranchMayContainAnswers`: false for a surface node outside its face, and when
    /// normalizing, for a patch whose normal cone misses every direction to the point;
    /// else the default branch test.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without `surface_cache`; `InvalidInput` for a node that is
    /// not a patch node of that cache; those of the polar box build.
    pub fn may_contain_answers(&self, branch: &Branch) -> Result<bool> {
        let k = self.kernel;
        // When point testing is on and node is known to be outside of Surface->Face
        let surface_node = self.base.branch_node(branch, 1)?;
        let cache = self.surface_cache.ok_or_else(|| {
            SolidError::surface(
                OP_MAY,
                SurfaceFailure::InputNotGiven {
                    what: SolveInput::SurfaceCache,
                },
            )
        })?;
        let modes = SolveModes::of(cache, self.modes);
        if !is_node_valid(self.base.tree(1)?.owner(), cache, modes, surface_node)? {
            return Ok(false);
        }

        // If we are normalizing and have a node with a surface do the angular test
        // using the Gauss map of the normal.
        if self.base.operation == SolverOperation::Normalize {
            // When we have a child SurfacePatch node
            if surface_node.aux_type == AuxDataType::BezierSurface && surface_node.child1.is_some()
            {
                let surface_id = branch.get(1).copied().flatten().ok_or_else(|| {
                    Failure::new(
                        OP_MAY,
                        SurfaceFailure::Defect {
                            why: "the branch has no surface node, but its surface node was just read",
                        },
                    )
                    .with_status(SM_ERR_NULL_POINTER)
                    .into_error()
                })?;
                let patch = cache.patch(surface_id)?;

                // (the second sm_IsNodeValid test upstream repeats the first)

                // when the point is in the surfaceNode's pseudoBox
                let test_pnt = self.base.branch_node(branch, 0)?.bbox.min();
                if !patch.pseudo_box.contains_point(test_pnt, EFF_ZERO) {
                    // get pseudoBox's 8 corner points and build a polarBox of
                    // corner-point vectors
                    let mut tmp_polar = PolarBox::default();
                    for corner in patch.pseudo_box.corners() {
                        let vec = corner - test_pnt;
                        if vec.length_squared() > EFF_ZERO {
                            tmp_polar.add_vector(vec, None);
                        }
                    }

                    // when the polar boxes are disjoint
                    if tmp_polar.are_disjoint(&cache.polar_box_unstored(k, surface_id)?) {
                        return Ok(false); // No answer
                    }
                }
            }
        }

        // check current node using the Default Branch check
        self.base.branch_may_contain_answers(branch)
    }
}

impl<'t, O: SolutionObject + 't> GlobalSolve<'t, O> for SpGlobalSolver<'t, '_, O> {
    fn solver(&self) -> &GlobalSolver<'t, O> {
        &self.base
    }

    fn solver_mut(&mut self) -> &mut GlobalSolver<'t, O> {
        &mut self.base
    }

    fn branch_may_contain_answers(&mut self, branch: &Branch) -> Result<bool> {
        self.may_contain_answers(branch)
    }

    fn local_solve(&mut self, branch: &Branch) -> Result<bool> {
        self.local_solve_branch(branch)
    }

    fn identical_solutions(
        &self,
        sol1: &Solution<O>,
        sol2: &Solution<O>,
    ) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
        let k = self.kernel;
        self.surface_identical_solutions(k, sol1, sol2)
    }
}

/// The slope `F = A'(s)` of `FindDegenParamForDirection`'s alignment
/// `A(s) = unit(w(s)) . dir` (`w` the derivative across the singular direction) from
/// `side` of `s` (at a knot, [`Side::Left`]'s span `[s, ..)` gives the limit from the
/// right, [`Side::Right`]'s `(.., s]` the limit from the left): the solve's own function
/// ([`super::p1::FindSingularParamWithGivenTangentDir::evaluate`], which takes
/// `Side::Left`), here with either side, for the one-sided slopes at a knot (WR-57).
///
/// # Errors
///
/// Those of the evaluation; `SM_ERR` where `w` is zero (the tangent undefined).
fn alignment_slope(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    dir: Vec3,
    singular_dir: SurfParamType,
    s: f64,
    side: Side,
) -> Result<f64> {
    // (only the singular parameter's side changes; the other is the solve's, left)
    let (q, w, ws, wss, sides) = if singular_dir == SurfParamType::U {
        (
            Point2::new(s, uv.y),
            (0, 1),
            (1, 1),
            (2, 1),
            (side, Side::Left),
        )
    } else {
        (
            Point2::new(uv.x, s),
            (1, 0),
            (1, 1),
            (1, 2),
            (Side::Left, side),
        )
    };
    let m = surface.evaluate(k, q, 3, 3, flags(sides.0, sides.1, true))?;
    let derivs = at(&m, w.0, w.1)?.unitized_derivative2(at(&m, ws.0, ws.1)?, at(&m, wss.0, wss.1)?);
    let Ok([unit_t, _]) = derivs else {
        return Err(SolidError::surface(
            OP_DEGEN,
            SurfaceFailure::ZeroLengthTangent,
        ));
    };
    Ok(unit_t.dot(dir))
}

/// The certified evaluator ([`crate::eval::collapse::certified_partials`]) of the net
/// whose evaluation is `surface`'s ([`super::p8::evaluation_net`]), for the rounding
/// charged to `FindDegenParamForDirection`'s sign tests (WR-57); `None` for the kinds
/// that evaluate their own way, a power-basis form or a net that is not finite or has
/// a weight that is not positive. A curve-bounded surface evaluates on its basis
/// (`SmCurveBoundedSurface` passes every evaluation along), so its evaluator is its
/// basis's, through at most [`BASIS_DEPTH`] curve-bounded layers (`None` past them).
///
/// # Errors
///
/// Those of making the surface's NURB.
pub fn certified_alignment_evaluator(k: &Kernel, surface: &Surface) -> Result<Option<EvalSurface>> {
    Ok(alignment_net(k, surface)?
        .map(|n| EvalSurface::nurbs_closed(n.degree, n.knots, n.count, n.ctrl, [false; 2])))
}

/// [`certified_alignment_evaluator`]'s net, `None` where it has none.
fn alignment_net(k: &Kernel, surface: &Surface) -> Result<Option<AlignmentNet>> {
    let mut surface = surface;
    let mut layers = 0;
    while let SurfaceKind::CurveBounded(c) = surface.kind() {
        if layers == BASIS_DEPTH {
            return Ok(None);
        }
        layers += 1;
        surface = c.basis();
    }
    let Some(net) = super::p8::evaluation_net(k, surface)? else {
        return Ok(None);
    };
    if net.form() == BSplineSurfaceForm::Polynomial {
        return Ok(None);
    }
    let Some(nurb) = net.gw_nurb() else {
        return Ok(None);
    };
    let cp = nurb.cpts();
    let nu = cp.len();
    let nv = cp.first().map_or(0, Vec::len);
    let mut ctrl = Vec::new();
    for j in 0..nv {
        for row in &cp {
            let Some(c) = row.get(j) else {
                return Ok(None);
            };
            let w = if c.w == NOW { 1.0 } else { c.w };
            let z = if c.z == NOZ { 0.0 } else { c.z };
            let h = [c.x, c.y, z, w];
            if w <= 0.0 || h.iter().any(|x| !x.is_finite()) {
                return Ok(None);
            }
            ctrl.push(h);
        }
    }
    Ok(Some(AlignmentNet {
        degree: [nurb.p(), nurb.q()],
        knots: [nurb.u_knots().to_vec(), nurb.v_knots().to_vec()],
        count: [nu, nv],
        ctrl,
    }))
}

/// The certified limit of `FindDegenParamForDirection`'s slope `F = A'(s)` at an end `e`
/// of the singular direction's interval where the surface is exactly collapsed
/// ([`exactly_collapsed`]), with its error bound (WR-57). There `w(e) = 0`, so
/// `w(s) = (s - e) g(s)` with `g` smooth on the end's knot span and `g(e) = w_s(e)`,
/// `g'(e) = w_ss(e) / 2`; where `w_s(e)` is proven non-zero the unit tangent tends to
/// `σ g(e) / |g(e)|` (`σ = +1` from inside at the start, `-1` at the end) and `F` to
/// `σ (P w_ss(e) / 2) / |w_s(e)| . dir` (`P = I - T T^T`), the formula of
/// [`alignment_slopes`]' `F` with `(w, w')` replaced by `(w_s, w_ss / 2)`, charged the same
/// way. That limit proven negative at the start (positive at the end) makes `A`, extended
/// to `e` by its limit, strictly decrease into the interval near `e`: the end is a strict
/// local maximum. `None` where `e` is not exactly collapsed, the partials fail or
/// `|w_s(e)|` is not above its error.
pub fn collapsed_end_slope(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    dir: Vec3,
    singular_dir: SurfParamType,
    e: f64,
    at_min: bool,
) -> Result<Option<(f64, f64)>> {
    let Some(net) = alignment_net(k, surface)? else {
        return Ok(None);
    };
    if !exactly_collapsed(&net, singular_dir, e, at_min) {
        return Ok(None);
    }
    let (q, ws, wss) = if singular_dir == SurfParamType::U {
        ([e, uv.y], (1, 1), (2, 1))
    } else {
        ([uv.x, e], (1, 1), (1, 2))
    };
    let eval = EvalSurface::nurbs_closed(net.degree, net.knots, net.count, net.ctrl, [false; 2]);
    let Ok((d, err)) = certified_partials(&eval, q) else {
        return Ok(None);
    };
    let get = |(i, j): (usize, usize)| -> Option<(Vec3, f64)> {
        Some((*d.get(i)?.get(j)?, *err.get(i)?.get(j)?))
    };
    let (Some((a, ea)), Some((b2, eb2))) = (get(ws), get(wss)) else {
        return Ok(None);
    };
    // (halving is exact)
    let (b, eb) = (b2 * 0.5, eb2 * 0.5);
    let r = a.length();
    if r <= ea || r.is_nan() {
        return Ok(None);
    }
    let t = a / r;
    let t1 = (b - t * t.dot(b)) / r;
    let sigma = if at_min { 1.0 } else { -1.0 };
    let fc = sigma * t1.dot(dir);
    // (alignment_slopes' bound on `F`, and its own rounding)
    let rl = r - ea;
    let delta = 2.0 * ea / r;
    let bl = b.length();
    let tau = bl / r;
    let d1 = (eb + (2.0 + delta) * (bl + eb) * delta) / rl + tau * ea / rl;
    let own = gamma(64) * (3.0 * tau * tau + tau + 1.0);
    let error = (d1 + own) * (1.0 + gamma(16));
    Ok((fc.is_finite() && error.is_finite()).then_some((fc, error)))
}

/// The Newton solve of `FindDegenParamForDirection`
/// (`SmFindSingularParamWithGivenTangentDirEFO` with `SmLocalSolve1d::SolveIt` from
/// `start`): `(found, t)`.
fn singular_param_solve(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    dir: Vec3,
    singular_dir: SurfParamType,
    ivl: &Extent1d,
    start: f64,
    tol: f64,
) -> Result<(bool, f64)> {
    // set up NR solver (the EFO's tolerance is SM_EFF_ZERO, not used)
    let mut efo = super::p1::FindSingularParamWithGivenTangentDir::new(
        k,
        surface,
        uv,
        dir,
        singular_dir,
        EFF_ZERO,
    );
    let mut ls = crate::geom::local_solve1d::LocalSolve1d::with_interval(*ivl, false);
    let r = ls.solve_it(&mut efo, start, tol)?;
    Ok((r.found, r.t))
}

/// The `SmLocalSolveNd` solve of `LocalCurveSolve` over `SmCSNormalizeENFO`
/// (boundary handler `SM_BH_TOTAL_BOUNDARY_HITS` 5, accuracy `SM_EFF_ZERO_SQRT`,
/// evaluator tolerance `SM_EFF_ZERO^2`, no periodicity): the solution vector, `None`
/// when not found.
fn cs_normalize_local_solve(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    op: SolverOperation,
    distance_tolerance: f64,
    opt_vectors: &[Vec3],
    intervals: &[Extent1d],
    guess: &[f64],
) -> Result<Option<Vec<f64>>> {
    let (found, x) = cs_normalize_local_solve_status(
        k,
        surface,
        curve,
        op,
        distance_tolerance,
        opt_vectors,
        intervals,
        guess,
    )?;
    // No: see note in upstream [B234]: not found is not found, whatever the reason.
    Ok(found.then_some(x))
}

/// [`cs_normalize_local_solve`], keeping the best point when the acceptance test
/// refuses it: `(found, x)`.
fn cs_normalize_local_solve_status(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    op: SolverOperation,
    distance_tolerance: f64,
    opt_vectors: &[Vec3],
    intervals: &[Extent1d],
    guess: &[f64],
) -> Result<(bool, Vec<f64>)> {
    let mut bounds = ExtentNd::new(intervals.len());
    for (i, ivl) in intervals.iter().enumerate() {
        if let Some(slot) = bounds.get_mut(i) {
            *slot = *ivl;
        }
    }
    // Do not do periodicity for this function. Local solvers should not cross seams.
    let periodicities = vec![false; guess.len()];
    let mut equations = CsNormalizeEnfo::new(
        k,
        curve,
        surface,
        op,
        distance_tolerance,
        (!opt_vectors.is_empty()).then_some(opt_vectors),
        EFF_ZERO_SQ,
    );
    let mut solver = LocalSolveNd::new(&mut equations, Some(&bounds), Some(&periodicities));
    solver.set_boundary_handler(BoundaryHandler::TotalBoundaryHits, 5);
    let solution = solver.solve_it(guess, EFF_ZERO_SQRT)?;
    Ok((solution.found, solution.x))
}
