// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Surface-point solving, part 1: the problem data of a surface-point solve
//! ([`SurfacePointSolver`]), the global solver's construction, closure cache, objective
//! function, control-net guesses, seam and stride checks, local extremum and boundary
//! tests ([`SurfPtGlobalSolver`]), and the local iteration stepper's construction,
//! accessors, lazy evaluation, clamping, boundary bookkeeping and iso-curve drop
//! ([`SurfPtSolveStepper`]), with the file-static control-net helpers.
//!
//! Upstream: `source/SMLib/src/SmSurfacePointSolve.cpp`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`SurfacePointSolver`], [`SurfacePointSolver::new`] | `SmSurfacePointSolver` (constructor)           |
//! | `Clone`, `Clone::clone_from`, `Drop` (implicit)   | `SmSurfacePointSolver` copy constructor, `operator=`, destructor |
//! | [`SurfacePointSolver::surface`], [`SurfacePointSolver::test_point`], [`SurfacePointSolver::domain`], [`SurfacePointSolver::solver_op`], [`SurfacePointSolver::tight_tol`], [`SurfacePointSolver::loose_tol`] | `SurfacePtr`, `TestPoint`, `Domain`, `SolverOp`, `TightTol`, `LooseTol` |
//! | [`SurfacePointSolver::dir_vec`], [`SurfacePointSolver::b_spline`] | `m_sDirVec`, `m_pBSplSrf` (protected members) |
//! | [`SurfPtGlobalSolver`], [`SurfPtGlobalSolver::new`] | `SmSurfPtGlobalSolver` (constructor)           |
//! | [`SurfPtGlobalSolver::closed_surface`]            | `SmSurfPtGlobalSolver::ClosedSurface`            |
//! | [`SurfPtGlobalSolver::calc_func_val`]             | `SmSurfPtGlobalSolver::CalcFuncVal`              |
//! | [`SurfPtGlobalSolver::find_polygon_triangle_guess`], [`PolygonTriangleGuess`] | `SmSurfPtGlobalSolver::FindPolygonTriangleGuess` |
//! | [`SurfPtGlobalSolver::refine_guess_polygon_leg`]  | `SmSurfPtGlobalSolver::RefineGuessPolygonLeg`    |
//! | [`SurfPtGlobalSolver::check_bad_guess_stride`]    | `SmSurfPtGlobalSolver::CheckBadGuessStride`      |
//! | [`SurfPtGlobalSolver::check_guess_for_seams`]     | `SmSurfPtGlobalSolver::CheckGuessForSeams` (UV point) |
//! | [`SurfPtGlobalSolver::check_guess_for_seams_cpts`] | `SmSurfPtGlobalSolver::CheckGuessForSeams` (control points) |
//! | [`SurfPtGlobalSolver::crease_subdomains`]         | `SmSurfPtGlobalSolver::GetCreaseSubdomains`      |
//! | [`SurfPtGlobalSolver::is_local_min`], [`SurfPtGlobalSolver::is_local_max`] | `SmSurfPtGlobalSolver::IsLocalMin`, `IsLocalMax` |
//! | [`SurfPtGlobalSolver::pushing_boundary`]          | `SmSurfPtGlobalSolver::PushingBoundary`          |
//! | [`triangles_dist`]                                | `GetTrianglesDist` (static)                      |
//! | [`well_behaved_control_net`]                      | `WellBehavedControlNet` (static)                 |
//! | [`ErrorNormType`]                                 | `SmSrfPtErrorNormType`                           |
//! | [`SurfPtSolveStepper`], [`SurfPtSolveStepper::new`] | `SmSurfPtSolveStepper` (constructor)           |
//! | [`SurfPtSolveStepper::copy_of`], [`SurfPtSolveStepper::assign`], `Drop` (implicit) | copy constructor, `operator=`, destructor |
//! | [`SurfPtSolveStepper::set_uv`], [`SurfPtSolveStepper::uv`], [`SurfPtSolveStepper::max_step`] | `SetUV`, `UV`, `MaxStep` |
//! | [`SurfPtSolveStepper::pos`], [`SurfPtSolveStepper::su`], [`SurfPtSolveStepper::sv`], [`SurfPtSolveStepper::suu`], [`SurfPtSolveStepper::suv`], [`SurfPtSolveStepper::svv`], [`SurfPtSolveStepper::normal`] | `Pos`, `Su`, `Sv`, `Suu`, `Suv`, `Svv`, `Normal` |
//! | [`SurfPtSolveStepper::gap`], [`SurfPtSolveStepper::gap_u`], [`SurfPtSolveStepper::gap_v`], [`SurfPtSolveStepper::gap_length`] | `Gap`, `GapU`, `GapV`, `GapLength` |
//! | [`SurfPtSolveStepper::iter_count`], [`SurfPtSolveStepper::set_iter_count`], [`SurfPtSolveStepper::nr_step_suspect`], [`SurfPtSolveStepper::set_nr_suspect`] | `IterCount`, `SetIterCount`, `NRStepSuspect`, `SetNRSuspect` |
//! | [`SurfPtSolveStepper::bound_hits_u`], [`SurfPtSolveStepper::bound_hits_v`] | `BoundHitsU`, `BoundHitsV`  |
//! | [`SurfPtSolveStepper::eval`], [`StepperValues`]   | `SmSurfPtSolveStepper::Eval` (private)           |
//! | [`SurfPtSolveStepper::clamp`]                     | `Clamp`                                          |
//! | [`SurfPtSolveStepper::hit_bound`]                 | `HitBound`                                       |
//! | [`SurfPtSolveStepper::check_bounds`], [`BoundsCheck`] | `CheckBounds`                                |
//! | [`SurfPtSolveStepper::drop_to_iso_curve`]         | `DropToIsoCurve`                                 |
//!
//! Deviations:
//! - **Object model.** The classes are plain structs: the global solver and the
//!   stepper hold a [`SurfacePointSolver`] (`base`) instead of deriving from it. The
//!   surface is borrowed for the life of the solver (`m_pSrf`, not owned upstream
//!   either); `m_pBSplSrf` is the B-spline part of a B-spline or plane with a NURB.
//!   An `SmOffsetSurface` contributes its base's B-spline part (one level, as
//!   upstream).
//! - **Out-params** become return values: [`PolygonTriangleGuess`],
//!   [`BoundsCheck`], `(bool, SurfParamType)` from the boundary test, the new grid
//!   point of the stride check. Upstream's in/out best indices of
//!   `FindPolygonTriangleGuess` (kept when no net point qualifies) are passed in.
//!   The constructor keeps the target distance (`cpdOptTargetDistance`, `NotUsed`
//!   upstream, "cbi: do this"): the global solve bounds a minimum by it as the tree
//!   solve does (#20438; a maximise goes to the tree solve). `eSolutionRequested` stays unused (`NotUsed`
//!   upstream): the solve finds one candidate (#20438).
//! - **Ignored statuses.** Where upstream ignores an evaluation's status the outputs
//!   keep their previous values (initially undefined, [`Vec3::UNDEF`]), and an
//!   `SmSurfaceEval` accessor reads the values it holds; [`SolidError::Unported`]
//!   still propagates. A failing `CalculateBoundingBox` of the directed-maximise
//!   constructor returns its error (WR-72, #2169), where upstream leaves the box in its
//!   initial (inside-out) state and solves against a point `1.4 * SM_BIG_DOUBLE` away.
//! - **Unported callees.** The base
//!   `SmSurface::CreateIsoParametricCurve` (`surface.surface_p5`, the iso curve of a
//!   curve-bounded or STEP surface) return [`SolidError::Unported`].
//! - **`DropToIsoCurve`** passes its guess parameter by pointer and its output
//!   parameter by reference to the same variable: `SmCurve::DropPoint` zeroes the
//!   output first, so the guess is always `0`. The port passes `0` explicitly.
//! - **Control points.** An index past the control net (upstream reads past the
//!   array) returns [`SolidError::InvalidInput`].
//! - **Cell seeds.** [`SurfPtGlobalSolver::with_seed_net`] lets a trimmed blend's
//!   tight-box search read its cell's control net for guesses (#18809). The
//!   original surface still answers the objective, local solves and solution seam
//!   and closure tests.
//! - Debug-only drawing and `SM_ASSERT`s are compiled out of the release build and
//!   omitted. `Dump` has no counterpart.
pub(crate) use ::solidcore_geometry2::surface::surface_point_solve::p1::*;
pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surface_point_solve::p1::*;
pub(crate) use ::solidcore_geometry7::surface::surface_point_solve::p1::*;
use crate::methods::*;

use super::cell_index::{self, CellHit, CellIndex, Net};
use crate::curve::curve::Curve;
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_closest_point, vec_lin_comb_two_vectors};
use crate::geom::geom_utility::p2::{triangle_point_distance, ContinuityType};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::CPoint;
use crate::surface::surface::p2::SurfaceEval;
use crate::surface::surface::p7::chained;
use crate::surface::surface::{Surface, SurfaceKind};

/// Methods of [`SurfacePointSolver`] that need more than its own crate has.
pub trait SurfacePointSolverInGeometry8<'s>: Sized {
    fn new(
        k: &Kernel,
        surface: &'s Surface,
        uv_domain: &Extent2d,
        solver_op: SolverOperation,
        test_point: Point3,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        _solution_requested: SolutionRequested,
    ) -> Result<Self>;
}

impl<'s> SurfacePointSolverInGeometry8<'s> for SurfacePointSolver<'s> {
    /// The problem data (`SmSurfacePointSolver(pSurf, crUVDomain, eSolverOp,
    /// crTestPoint, dDistanceTolerance, cpdOptTargetDistance, eSolutionRequested)`).
    ///
    /// For [`SolverOperation::Signed3dDirectedMaximize`] the test point is the
    /// direction to maximise along; the stored direction is its unitised negation and
    /// the stored test point a corner of the surface's bounding box, expanded by 20%,
    /// on the far side from that direction.
    ///
    /// # Errors
    ///
    /// Any [`Surface::calculate_bounding_box`] failure for
    /// [`SolverOperation::Signed3dDirectedMaximize`] (WR-72, #2169; upstream ignores it).
    fn new(
        k: &Kernel,
        surface: &'s Surface,
        uv_domain: &Extent2d,
        solver_op: SolverOperation,
        test_point: Point3,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        _solution_requested: SolutionRequested,
    ) -> Result<Self> {
        // We need an SmBSplineSurface for some operations.
        let b_spline = b_spline_part(surface);

        let mut solver = Self {
            surface,
            domain: *uv_domain,
            test_pt: test_point,
            dir_vec: Vec3::ZERO,
            solver_op,
            b_spline,
            // Tight tolerance: tight, but it should be achievable.
            tight_tol: EFF_ZERO * (1.0 + test_point.max_dimension()),
            loose_tol: distance_tolerance,
            target_distance: opt_target_distance,
        };

        if solver_op == SolverOperation::Signed3dDirectedMaximize {
            // The direction comes in as the test point; to maximise along it we
            // minimise along its negation.
            solver.dir_vec = (-test_point).unitize_or_z();

            // A point to define a plane: a corner of the expanded bounding box. A failing
            // box is an error (WR-72, #2169): upstream leaves it inside-out and solves
            // against a point 1.4 * SM_BIG_DOUBLE away.
            let mut bbox = surface
                .calculate_bounding_box(k, &solver.domain, [true, false, false], true)?
                .normal_box
                .unwrap_or_else(Extent3d::new);
            bbox.expand_relative(0.2);

            let d = solver.dir_vec;
            solver.test_pt.x = if d.x > 0.0 {
                bbox.min().x
            } else {
                bbox.max().x
            };
            solver.test_pt.y = if d.y > 0.0 {
                bbox.min().y
            } else {
                bbox.max().y
            };
            solver.test_pt.z = if d.z > 0.0 {
                bbox.min().z
            } else {
                bbox.max().z
            };
        }
        Ok(solver)
    }
}

/// Methods of [`SurfPtGlobalSolver`] that need more than its own crate has.
pub trait SurfPtGlobalSolverInGeometry8<'s>: Sized {
    fn new(
        k: &Kernel,
        surface: &'s Surface,
        uv_domain: &Extent2d,
        solver_op: SolverOperation,
        test_point: Point3,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        solution_requested: SolutionRequested,
    ) -> Result<Self>;
    fn closed_surface(&mut self, k: &Kernel, which_dir: SurfParamType) -> Result<bool>;
    fn calc_func_val(&self, k: &Kernel, uv: Point2) -> Result<f64>;
    fn check_bad_guess_stride(
        &self,
        k: &'s Kernel,
        grid_pt0: &mut SurfaceEval<'s>,
    ) -> Result<Option<(SurfaceEval<'s>, f64)>>;
    fn check_guess_for_seams(&mut self, k: &Kernel, uv_guess: Point2) -> Result<Point2>;
    fn is_local_min(&self, surf_eval: &mut SurfaceEval<'_>, tol: f64) -> Result<bool>;
    fn is_local_max(&self, surf_eval: &mut SurfaceEval<'_>, tol: f64) -> Result<bool>;
    fn is_local_extremum(
        &self,
        surf_eval: &mut SurfaceEval<'_>,
        tol: f64,
        on_surface_result: bool,
    ) -> Result<bool>;
    fn pushing_boundary(
        &self,
        surf_eval: &mut SurfaceEval<'_>,
        tol: f64,
    ) -> Result<(bool, SurfParamType)>;
}

impl<'s> SurfPtGlobalSolverInGeometry8<'s> for SurfPtGlobalSolver<'s> {
    /// A global solver (`SmSurfPtGlobalSolver(...)`); the closure is computed on
    /// first use.
    ///
    /// # Errors
    ///
    /// Those of [`SurfacePointSolver::new`].
    fn new(
        k: &Kernel,
        surface: &'s Surface,
        uv_domain: &Extent2d,
        solver_op: SolverOperation,
        test_point: Point3,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        solution_requested: SolutionRequested,
    ) -> Result<Self> {
        Ok(Self {
            base: SurfacePointSolver::new(
                k,
                surface,
                uv_domain,
                solver_op,
                test_point,
                distance_tolerance,
                opt_target_distance,
                solution_requested,
            )?,
            closed_in_u: None,
            closed_in_v: None,
            dropped_beyond_target: false,
        })
    }

    /// Whether the surface is closed over the domain in `which_dir` (`SM_SP_U` or
    /// `SM_SP_V`; `false` for any other value), computed once (`ClosedSurface`).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::is_closed`].
    fn closed_surface(&mut self, k: &Kernel, which_dir: SurfParamType) -> Result<bool> {
        let b = &self.base;
        if which_dir == SurfParamType::U {
            if self.closed_in_u.is_none() {
                self.closed_in_u = Some(
                    b.surface
                        .is_closed(k, &b.domain, SurfParamType::U, None, false)?
                        .0,
                );
            }
            Ok(self.closed_in_u.unwrap_or(false))
        } else if which_dir == SurfParamType::V {
            if self.closed_in_v.is_none() {
                self.closed_in_v = Some(
                    b.surface
                        .is_closed(k, &b.domain, SurfParamType::V, None, false)?
                        .0,
                );
            }
            Ok(self.closed_in_v.unwrap_or(false))
        } else {
            Ok(false)
        }
    }

    /// The objective function at `uv` (`CalcFuncVal`): for normalise the sum of the
    /// gap's components along the unit tangents, else the distance (along the
    /// direction for the directed operation, negated for maximise);
    /// [`BIG_DOUBLE`] when the surface does not evaluate.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    fn calc_func_val(&self, k: &Kernel, uv: Point2) -> Result<f64> {
        let b = &self.base;
        let mut ret_val = 0.0;

        if b.solver_op == SolverOperation::Normalize {
            let (srf_pt, su, sv) = match b.surface.evaluate_1st_derivatives(k, uv, false, false) {
                Ok(r) => r,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => return Ok(BIG_DOUBLE),
            };
            if srf_pt.is_undef() {
                return Ok(BIG_DOUBLE);
            }

            let gap = srf_pt - b.test_pt;

            let su = su.unitize_or_z();
            let sv = sv.unitize_or_z();

            ret_val += gap.dot(su).abs();
            ret_val += gap.dot(sv).abs();
        } else {
            let srf_pt = match b.surface.evaluate_point(k, uv) {
                Ok(p) => p,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => return Ok(BIG_DOUBLE),
            };
            if srf_pt.is_undef() {
                return Ok(BIG_DOUBLE);
            }

            let gap = b.directed(srf_pt - b.test_pt);
            ret_val = gap.length();

            if b.solver_op == SolverOperation::Maximize {
                ret_val = -ret_val;
            }
        }

        Ok(ret_val)
    }

    /// Whether a grid point may be on the wrong side of a surface that doubles back
    /// (`CheckBadGuessStride`): takes a plane step from `grid_pt0` towards the test
    /// point (clamped to the domain) and, when that step is longer than 10% of the
    /// domain, a second one if it improves the objective. Returns `None` when the
    /// first plane step cannot be computed (the check is skipped), else the new grid
    /// point and its objective value.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluations.
    fn check_bad_guess_stride(
        &self,
        k: &'s Kernel,
        grid_pt0: &mut SurfaceEval<'s>,
    ) -> Result<Option<(SurfaceEval<'s>, f64)>> {
        let b = &self.base;
        let pos0 = eval_value(grid_pt0, 0, 0)?;
        let su0 = eval_value(grid_pt0, 1, 0)?;
        let sv0 = eval_value(grid_pt0, 0, 1)?;
        let gap = b.test_pt - pos0;
        let Ok(uv_step) = vec_lin_comb_two_vectors(su0, sv0, gap) else {
            return Ok(None); // Just forget this check.
        };

        let mut new_grid_pt = SurfaceEval::new(k, Some(b.surface));
        let mut new_uv0 = grid_pt0.uv() + uv_step;
        new_uv0 = b.domain.clamp_point(new_uv0); // ok if outside 'subdomain'.
        new_grid_pt.set_uv(new_uv0);
        let mut new_func_val = self.calc_func_val(k, new_uv0)?;

        // If the step was big, take another one.  [B51]
        let max_step_sq = 0.10 * 0.10; // 10%, squared.

        if uv_step.length_squared() > max_step_sq * b.domain.size().length_squared() {
            // watch out for failing Evaluations
            if fails_eval(&mut new_grid_pt)? {
                return Ok(Some((new_grid_pt, new_func_val))); // Just use the first result.
            }

            let gap = b.test_pt - eval_value(&mut new_grid_pt, 0, 0)?;
            let su = eval_value(&mut new_grid_pt, 1, 0)?;
            let sv = eval_value(&mut new_grid_pt, 0, 1)?;
            let Ok(uv_step) = vec_lin_comb_two_vectors(su, sv, gap) else {
                return Ok(Some((new_grid_pt, new_func_val))); // Just use the first result.
            };

            let mut uv = new_grid_pt.uv() + uv_step;
            uv = b.domain.clamp_point(uv); // ok if outside 'subdomain'.
            let temp_func_val = self.calc_func_val(k, uv)?;
            if temp_func_val < new_func_val {
                new_grid_pt.set_uv(uv);
                new_func_val = temp_func_val;
            }
        }

        Ok(Some((new_grid_pt, new_func_val)))
    }

    /// On a seam, decides which end of the domain the UV guess is better at and may
    /// flip it across (`CheckGuessForSeams`, UV point version).
    ///
    /// # Errors
    ///
    /// Those of the seam and closure tests and of [`Surface::is_on_seam`].
    fn check_guess_for_seams(&mut self, k: &Kernel, uv_guess: Point2) -> Result<Point2> {
        let mut uv = uv_guess;
        if !is_on_seam(k, self.base.surface, uv)? {
            return Ok(uv);
        }

        let mut pt = Point3::UNDEF;
        let mut su = Vec3::UNDEF;
        let mut sv = Vec3::UNDEF;

        // Check u-direction.
        let dom = self.base.domain;
        if (uv.x < dom.min().x + EFF_ZERO || uv.x > dom.max().x - EFF_ZERO)
            && self.closed_surface(k, SurfParamType::U)?
        {
            // Check whether low or high bound is better (status ignored upstream).
            eval_1st(k, self.base.surface, uv, &mut pt, &mut su, &mut sv)?;
            let gap = self.base.directed(pt - self.base.test_pt);
            uv.x = if gap.dot(su) > 0.0 {
                dom.max().x
            } else {
                dom.min().x
            };
        }

        // Check v-direction.
        if (uv.y < dom.min().y + EFF_ZERO || uv.y > dom.max().y - EFF_ZERO)
            && self.closed_surface(k, SurfParamType::V)?
        {
            eval_1st(k, self.base.surface, uv, &mut pt, &mut su, &mut sv)?;
            let gap = self.base.directed(pt - self.base.test_pt);
            uv.y = if gap.dot(sv) > 0.0 {
                dom.max().y
            } else {
                dom.min().y
            };
        }
        Ok(uv)
    }

    /// Whether the evaluated point is a local minimum of the distance to the test
    /// point (`IsLocalMin`): on the surface within `tol`, or on the surface normal
    /// and within the radius of curvature in some direction not along a boundary it
    /// sits on.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    fn is_local_min(&self, surf_eval: &mut SurfaceEval<'_>, tol: f64) -> Result<bool> {
        self.is_local_extremum(surf_eval, tol, true)
    }

    /// Whether the evaluated point is a local maximum of the distance to the test
    /// point (`IsLocalMax`): off the surface, on its normal and beyond the centre of
    /// curvature in some direction not along a boundary it sits on.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    fn is_local_max(&self, surf_eval: &mut SurfaceEval<'_>, tol: f64) -> Result<bool> {
        self.is_local_extremum(surf_eval, tol, false)
    }

    /// The common body of `IsLocalMin` (`on_surface_result = TRUE`) and `IsLocalMax`
    /// (`FALSE`): they differ only in the result for a point on the surface.
    fn is_local_extremum(
        &self,
        surf_eval: &mut SurfaceEval<'_>,
        tol: f64,
        on_surface_result: bool,
    ) -> Result<bool> {
        let b = &self.base;
        let gap = b.directed(eval_value(surf_eval, 0, 0)? - b.test_pt);
        let dist = gap.length();
        if dist <= tol {
            return Ok(on_surface_result);
        }

        // We are not right on the surface.
        let su = eval_value(surf_eval, 1, 0)?;
        let sv = eval_value(surf_eval, 0, 1)?;

        if gap.dot(su).abs() > tol {
            return Ok(false);
        }
        if gap.dot(sv).abs() > tol {
            return Ok(false);
        }

        // We are off the surface and on the surface normal: see upstream's notes on
        // the Newton and plane step denominators.
        let noise_lim = EFF_ZERO * 1000.0;

        let suu = eval_value(surf_eval, 2, 0)?;
        let svv = eval_value(surf_eval, 0, 2)?;

        let gap_u = b.directed(su);
        let gap_v = b.directed(sv);

        // If on a boundary, don't check in the direction of the boundary
        // that we're on; like being on the end of a curve [B243].
        let bdry_flags = b.domain.point_boundaries(surf_eval.uv(), EFF_ZERO);

        if !((bdry_flags & SS_UMIN) != 0 || (bdry_flags & SS_UMAX) != 0) {
            let f1 = gap_u.dot(su);
            let f2 = gap.dot(suu);

            // If flat, don't return positive: make sure f1 is not zero.
            if f1.abs() > noise_lim && f1 + f2 < -noise_lim {
                return Ok(true);
            }
        }

        if !((bdry_flags & SS_VMIN) != 0 || (bdry_flags & SS_VMAX) != 0) {
            let f1 = gap_v.dot(sv);
            let f2 = gap.dot(svv);

            if f1.abs() > noise_lim && f1 + f2 < -noise_lim {
                return Ok(true);
            }
        }

        Ok(false)
    }

    /// Whether the evaluated point is on a domain boundary (within `|tol|`) and the
    /// plane step towards the test point leaves the domain there by more than `tol`
    /// (`PushingBoundary`), and which boundary: [`SurfParamType::UMin`],
    /// [`SurfParamType::UMax`], [`SurfParamType::VMin`], [`SurfParamType::VMax`],
    /// [`SurfParamType::Both`] (a corner) or [`SurfParamType::Neither`].
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    fn pushing_boundary(
        &self,
        surf_eval: &mut SurfaceEval<'_>,
        tol: f64,
    ) -> Result<(bool, SurfParamType)> {
        let b = &self.base;
        if !b.domain.is_point_on_boundary(surf_eval.uv(), tol.abs()).0 {
            return Ok((false, SurfParamType::Neither));
        }

        let mut gap = b.test_pt - eval_value(surf_eval, 0, 0)?;
        if b.solver_op == SolverOperation::Signed3dDirectedMaximize {
            let dot = -(gap.dot(b.dir_vec));
            gap = dot * b.dir_vec;
        }

        // Method: find the uv direction that the 3d step will take us, and see
        // whether it's heading out of bounds.
        let uv = surf_eval.uv();
        let su = eval_value(surf_eval, 1, 0)?;
        let sv = eval_value(surf_eval, 0, 1)?;

        let Ok(uv_step) = vec_lin_comb_two_vectors(su, sv, gap) else {
            return Ok((false, SurfParamType::Neither));
        };

        let mut ret_val = SurfParamType::Neither;

        let bdry_tol = EFF_ZERO;
        let pushing_tol = tol;

        if uv.x < b.domain.u_interval().min() + bdry_tol && uv_step.x < -pushing_tol {
            ret_val = SurfParamType::UMin;
        } else if uv.x > b.domain.u_interval().max() - bdry_tol && uv_step.x > pushing_tol {
            ret_val = SurfParamType::UMax;
        }

        if uv.y < b.domain.v_interval().min() + bdry_tol && uv_step.y < -pushing_tol {
            ret_val = if ret_val == SurfParamType::Neither {
                SurfParamType::VMin
            } else {
                SurfParamType::Both
            };
        } else if uv.y > b.domain.v_interval().max() - bdry_tol && uv_step.y > pushing_tol {
            ret_val = if ret_val == SurfParamType::Neither {
                SurfParamType::VMax
            } else {
                SurfParamType::Both
            };
        }

        Ok((ret_val != SurfParamType::Neither, ret_val))
    }
}

/// `pSurf->IsOnSeam(crUV)` (virtual, default arguments): a plane has no seam
/// (`SmPlane::IsOnSeam` override); the other kinds run the base body.
fn is_on_seam(k: &Kernel, surface: &Surface, uv: Point2) -> Result<bool> {
    match surface.kind() {
        SurfaceKind::Plane(p) => Ok(p.is_on_seam().0),

        SurfaceKind::Cone(_)
        | SurfaceKind::Sphere(_)
        | SurfaceKind::Torus(_)
        | SurfaceKind::BSpline(_)
        | SurfaceKind::ProceduralBlend(_)
        | SurfaceKind::BallPatch(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::SurfOfRevolution(_)
        | SurfaceKind::SurfOfExtrusion(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => Ok(surface.is_on_seam(k, uv, None)?.on_seam),
    }
}

/// `Evaluate1stDerivatives(uv, FALSE, FALSE, ...)` with its status ignored: the
/// outputs keep their previous values on failure.
fn eval_1st(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    pt: &mut Point3,
    su: &mut Vec3,
    sv: &mut Vec3,
) -> Result<()> {
    match surface.evaluate_1st_derivatives(k, uv, false, false) {
        Ok((p, u, v)) => {
            *pt = p;
            *su = u;
            *sv = v;
            Ok(())
        }
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(()),
    }
}

/// `SmSurfaceEval` accessor `m_sPVV[i][j]` after `Eval()` with its status ignored: the
/// values held when the evaluation fails.
fn eval_value(ev: &mut SurfaceEval<'_>, i: usize, j: usize) -> Result<Vec3> {
    if let Err(e) = ev.eval() {
        if e.is_unported_or_cancelled() {
            return Err(e);
        }
    }
    Ok(ev
        .values()
        .get(i)
        .and_then(|r| r.get(j))
        .copied()
        .unwrap_or(Vec3::UNDEF))
}

/// `SmSurfaceEval::FailsEval(FALSE)`: evaluates and reports a failure.
fn fails_eval(ev: &mut SurfaceEval<'_>) -> Result<bool> {
    match ev.eval() {
        Ok(()) => Ok(false),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(true),
    }
}

/// One iteration guess of the local solver (`SmSurfPtSolveStepper`): the problem data,
/// the surface evaluation at the guess, iteration and boundary-hit counters, the step
/// limit, and the lazily computed gap values.
#[derive(Debug)]
pub struct SurfPtSolveStepper<'s> {
    /// The problem data (the `SmSurfacePointSolver` base).
    pub base: SurfacePointSolver<'s>,
    /// `m_sSrfEval`.
    pub srf_eval: SurfaceEval<'s>,
    /// `m_bSet`.
    pub set: bool,
    /// `m_iIter`.
    pub iter: i32,
    /// `m_iBndHitU`.
    pub bnd_hit_u: i32,
    /// `m_iBndHitV`.
    pub bnd_hit_v: i32,
    /// `m_dMaxStepFrac`.
    pub max_step_frac: f64,
    /// `m_bNRSuspect`.
    pub nr_suspect: bool,
    /// `m_sGap` ... `m_dSumCheck`.
    pub values: StepperValues,
}

impl<'s> SurfPtSolveStepper<'s> {
    /// A stepper at `uv` (`SmSurfPtSolveStepper(pSurf, crDomain, crTestPt, rUV,
    /// dTightTol, dLooseTol, eSolverOp)`): the steps are limited to 40% of the domain,
    /// or not at all for a bilinear B-spline (2 x 2 control points).
    ///
    /// # Errors
    ///
    /// Those of [`SurfacePointSolver::new`].
    pub fn new(
        k: &'s Kernel,
        surface: &'s Surface,
        domain: &Extent2d,
        test_pt: Point3,
        uv: Point2,
        tight_tol: f64,
        loose_tol: f64,
        solver_op: SolverOperation,
    ) -> Result<Self> {
        let mut base = SurfacePointSolver::new(
            k,
            surface,
            domain,
            solver_op,
            test_pt,
            loose_tol,
            None,
            SolutionRequested::Single,
        )?;
        base.tight_tol = tight_tol;

        // Maximum single step: say 40% of domain...
        let mut max_step_frac = 0.40;

        // ...unless the surface is bilinear: allow anything.
        if let Some(bspl) = base.b_spline {
            if bspl.number_control_points(SurfParamType::U) == 2
                && bspl.number_control_points(SurfParamType::V) == 2
            {
                max_step_frac = 2.00;
            }
        }

        let mut srf_eval = SurfaceEval::new(k, Some(surface));
        srf_eval.set_uv(uv);
        Ok(Self {
            base,
            srf_eval,
            set: false,
            iter: 0,
            bnd_hit_u: 0,
            bnd_hit_v: 0,
            max_step_frac,
            nr_suspect: false,
            values: StepperValues::UNSET,
        })
    }

    /// The copy constructor: the problem data, counters and step limit of `other` at
    /// its UV, not evaluated (the copy is never expected to stay at the same UV).
    #[must_use]
    pub fn copy_of(_k: &Kernel, other: &Self) -> Self {
        let mut srf_eval = SurfaceEval::new(other.srf_eval.kernel, Some(other.base.surface));
        srf_eval.set_uv(other.uv());
        Self {
            base: other.base.clone(),
            srf_eval,
            set: false, // see note above.
            iter: other.iter,
            bnd_hit_u: other.bnd_hit_u,
            bnd_hit_v: other.bnd_hit_v,
            max_step_frac: other.max_step_frac,
            nr_suspect: other.nr_suspect,
            values: StepperValues::UNSET,
        }
    }

    /// The assignment operator: everything of `other`, including its evaluation when
    /// it has one (`operator=`).
    pub fn assign(&mut self, other: &Self) {
        self.base.clone_from(&other.base);

        self.srf_eval.set_uv(other.uv());
        self.set = other.set;
        self.iter = other.iter;
        self.bnd_hit_u = other.bnd_hit_u;
        self.bnd_hit_v = other.bnd_hit_v;
        self.max_step_frac = other.max_step_frac;
        self.nr_suspect = other.nr_suspect;

        if self.set {
            self.srf_eval.clone_from(&other.srf_eval);
            self.values = other.values;
        }
    }

    /// Moves to `uv` and drops the evaluated values (`SetUV`).
    pub fn set_uv(&mut self, uv: Point2) {
        self.srf_eval.set_uv(uv);
        self.set = false;
    }

    /// The UV point (`UV`).
    #[must_use]
    pub const fn uv(&self) -> Point2 {
        self.srf_eval.uv()
    }

    /// The largest step as a fraction of the domain (`MaxStep`).
    #[must_use]
    pub const fn max_step(&self) -> f64 {
        self.max_step_frac
    }

    /// The surface point (`Pos`).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn pos(&mut self) -> Result<Point3> {
        eval_value(&mut self.srf_eval, 0, 0)
    }

    /// `Su`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn su(&mut self) -> Result<Vec3> {
        eval_value(&mut self.srf_eval, 1, 0)
    }

    /// `Sv`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn sv(&mut self) -> Result<Vec3> {
        eval_value(&mut self.srf_eval, 0, 1)
    }

    /// `Suu`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn suu(&mut self) -> Result<Vec3> {
        eval_value(&mut self.srf_eval, 2, 0)
    }

    /// `Suv`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn suv(&mut self) -> Result<Vec3> {
        eval_value(&mut self.srf_eval, 1, 1)
    }

    /// `Svv`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn svv(&mut self) -> Result<Vec3> {
        eval_value(&mut self.srf_eval, 0, 2)
    }

    /// The unit normal (`Normal`).
    ///
    /// # Errors
    ///
    /// Missing dependencies from [`SurfaceEval::normal`]. Ordinary evaluation
    /// statuses are ignored, retaining the cached value as the C++ accessor does.
    pub fn normal(&mut self, k: &Kernel) -> Result<Vec3> {
        match self.srf_eval.normal(k) {
            Ok(normal) => Ok(normal),
            Err(error) if error.is_unported_or_cancelled() => Err(error),
            Err(_) => Ok(self
                .srf_eval
                .values()
                .get(2)
                .and_then(|row| row.get(2))
                .copied()
                .unwrap_or(Vec3::UNDEF)),
        }
    }

    /// The gap `S(u, v) - TestPt` (`Gap`).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn gap(&mut self) -> Result<Vec3> {
        Ok(self.eval()?.gap)
    }

    /// `GapU`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn gap_u(&mut self) -> Result<Vec3> {
        Ok(self.eval()?.gap_u)
    }

    /// `GapV`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn gap_v(&mut self) -> Result<Vec3> {
        Ok(self.eval()?.gap_v)
    }

    /// The gap length (`GapLength`).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn gap_length(&mut self) -> Result<f64> {
        Ok(self.eval()?.gap_len)
    }

    /// The iteration count (`IterCount`).
    #[must_use]
    pub const fn iter_count(&self) -> i32 {
        self.iter
    }

    /// Whether the Newton step is not to be trusted (`NRStepSuspect`).
    #[must_use]
    pub const fn nr_step_suspect(&self) -> bool {
        self.nr_suspect
    }

    /// Sets the iteration count (`SetIterCount`).
    pub fn set_iter_count(&mut self, new_count: i32) {
        self.iter = new_count;
    }

    /// Sets whether the Newton step is not to be trusted (`SetNRSuspect`).
    pub fn set_nr_suspect(&mut self, is_suspect: bool) {
        self.nr_suspect = is_suspect;
    }

    /// The u boundary-hit count (`BoundHitsU`).
    #[must_use]
    pub const fn bound_hits_u(&self) -> i32 {
        self.bnd_hit_u
    }

    /// The v boundary-hit count (`BoundHitsV`).
    #[must_use]
    pub const fn bound_hits_v(&self) -> i32 {
        self.bnd_hit_v
    }

    /// Whether the gap values are evaluated for the current UV point (`m_bSet`).
    #[must_use]
    pub const fn is_set(&self) -> bool {
        self.set
    }

    /// The evaluation (surface) at the UV point.
    #[must_use]
    pub const fn surface_eval(&self) -> &SurfaceEval<'s> {
        &self.srf_eval
    }

    /// Evaluates the gap values unless done already (`Eval`, private upstream).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn eval(&mut self) -> Result<StepperValues> {
        if self.set {
            return Ok(self.values);
        }

        let pos = self.pos()?;
        let su = self.su()?;
        let sv = self.sv()?;
        let b = &self.base;
        let mut gap = pos - b.test_pt;
        let mut gap_u = su;
        let mut gap_v = sv;
        if b.solver_op == SolverOperation::Signed3dDirectedMaximize {
            gap = b.dir_vec * gap.dot(b.dir_vec);
            gap_u = b.dir_vec * gap_u.dot(b.dir_vec);
            gap_v = b.dir_vec * gap_v.dot(b.dir_vec);
        }

        let gap_len = gap.length();

        let f_val = gap.dot(su);
        let g_val = gap.dot(sv);

        // Convert fcn vals to cosines for convergence test.
        let mut su_len = su.length();
        let mut sv_len = sv.length();
        // Check zero-divide: near a singularity, don't make convergence impossible.
        let min_deriv_length = 0.0001;
        if su_len < min_deriv_length {
            su_len = min_deriv_length;
        }
        if sv_len < min_deriv_length {
            sv_len = min_deriv_length;
        }

        // Note: do not divide by the distance (see upstream).
        let dist = 1.0;

        let f_check = f_val / (dist * su_len);
        let g_check = g_val / (dist * sv_len);
        let sum_check = f_check.abs() + g_check.abs();

        self.values = StepperValues {
            gap,
            gap_u,
            gap_v,
            gap_len,
            f_val,
            g_val,
            f_check,
            g_check,
            sum_check,
        };
        self.set = true;

        Ok(self.values)
    }

    /// Clamps the UV point to the domain (`Clamp`).
    pub fn clamp(&mut self) {
        let uv = self.base.domain.clamp_point(self.srf_eval.uv());
        self.set_uv(uv);
    }

    /// Records a boundary hit in `which` (`SM_SP_U`, else v) (`HitBound`):
    /// `top_or_bottom` `+1` / `-1` pushes outward at the high / low end (counting up
    /// while pushing the same way), `0` resets the count when the point is strictly
    /// inside the domain in that direction.
    pub fn hit_bound(&mut self, which: SurfParamType, top_or_bottom: i32) {
        if top_or_bottom == 0 {
            if which == SurfParamType::U {
                if self.bnd_hit_u != 0
                    && self
                        .base
                        .domain
                        .u_interval()
                        .contains_value(self.srf_eval.uv().x, -EFF_ZERO)
                {
                    self.bnd_hit_u = 0;
                }
            } else if self.bnd_hit_v != 0
                && self
                    .base
                    .domain
                    .v_interval()
                    .contains_value(self.srf_eval.uv().y, -EFF_ZERO)
            {
                self.bnd_hit_v = 0;
            }
        } else if which == SurfParamType::U {
            self.bnd_hit_u = if self.bnd_hit_u.wrapping_mul(top_or_bottom) > 0 {
                self.bnd_hit_u.wrapping_add(top_or_bottom) // pushing same direction
            } else {
                top_or_bottom // no previous bound, or pushing opposite
            };
        } else {
            self.bnd_hit_v = if self.bnd_hit_v.wrapping_mul(top_or_bottom) > 0 {
                self.bnd_hit_v.wrapping_add(top_or_bottom)
            } else {
                top_or_bottom
            };
        }
    }

    /// Whether `next_uv` is outside `domain` (`CheckBounds`), with the boundaries hit,
    /// the next UV clamped to the boundary, and the step from `curr_uv` scaled to end
    /// where it leaves the domain.
    #[must_use]
    pub fn check_bounds(curr_uv: Point2, next_uv: Point2, domain: &Extent2d) -> BoundsCheck {
        let mut hits_u = 0;
        let mut hits_v = 0;

        let mut step_scale = 1.0;

        let u_min = domain.min().x;
        let v_min = domain.min().y;
        let u_max = domain.max().x;
        let v_max = domain.max().y;

        if next_uv.x < u_min {
            hits_u = -1;
            step_scale = if curr_uv.x >= u_min {
                (u_min - curr_uv.x) / (next_uv.x - curr_uv.x)
            } else {
                0.0
            };
        } else if next_uv.x > u_max {
            hits_u = 1;
            step_scale = if curr_uv.x <= u_max {
                (u_max - curr_uv.x) / (next_uv.x - curr_uv.x)
            } else {
                0.0
            };
        }

        if next_uv.y < v_min {
            hits_v = -1;
            let this_scale = if curr_uv.y >= v_min {
                (v_min - curr_uv.y) / (next_uv.y - curr_uv.y)
            } else {
                0.0
            };
            if this_scale < step_scale {
                step_scale = this_scale;
            }
        } else if next_uv.y > v_max {
            hits_v = 1;
            let this_scale = if curr_uv.y <= v_max {
                (v_max - curr_uv.y) / (next_uv.y - curr_uv.y)
            } else {
                0.0
            };
            if this_scale < step_scale {
                step_scale = this_scale;
            }
        }

        let mut out = BoundsCheck {
            out_of_bounds: false,
            hits_u,
            hits_v,
            clamped_uv: None,
            clamped_uv_scaled: None,
            step_scale,
        };

        if hits_u != 0 || hits_v != 0 {
            out.out_of_bounds = true;
            out.clamped_uv_scaled = Some(curr_uv + step_scale * (next_uv - curr_uv));

            let mut clamped = Vec2::new(next_uv.x, next_uv.y);
            if hits_u < 0 {
                clamped = Vec2::new(u_min, clamped.y);
            } else if hits_u > 0 {
                clamped = Vec2::new(u_max, clamped.y);
            }
            if hits_v < 0 {
                clamped = Vec2::new(clamped.x, v_min);
            } else if hits_v > 0 {
                clamped = Vec2::new(clamped.x, v_max);
            }
            out.clamped_uv = Some(clamped);
        }

        out
    }
}
