// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Surface coincidence, continuity knots, blends, line/curve intersection and the
//! point inversion near a singularity.
//!
//! Upstream: `source/SMLib/src/SmSurface.cpp`, `source/SMLib/inc/SmSurface.h`.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`Surface::find_knots_by_max_continuity`] | `SmSurface::FindKnotsByMaxContinuity` |
//! | [`Surface::coincidence_check`], [`Surface::base_coincidence_check`] | `SmSurface::CoincidenceCheck` (virtual; `SmPlane` overrides it) |
//! | [`Surface::create_blend_surface`] | `SmSurface::CreateBlendSurface` |
//! | [`Surface::global_curve_intersect`], [`Surface::global_curve_intersect_in`] | `SmSurface::GlobalCurveIntersect` |
//! | [`Surface::global_line_intersect`], [`Surface::global_line_intersect_in`], [`Surface::global_line_intersect_held`], [`Surface::global_line_intersect_built`], [`Surface::base_global_line_intersect`], [`Surface::base_global_line_intersect_in`] | `SmSurface::GlobalLineIntersect` (virtual; `SmPlane` overrides it) |
//! | [`SpGlobalSolver::local_solve_branch`] | `SmSPGlobalSolver::LocalSolve` |
//! | [`Surface::invert_point_near_singularity`] | `SmSurface::InvertPointNearSingularity` |
//! | [`Surface::local_line_intersect`] | `SmSurface::LocalLineIntersect` |
//! | [`extract_iso_curve`] | `sm_ExtractIsoCurve` (static) |
//! | [`intersect_srf_bndry_crv`] | `sm_IntersectSrfBndryCrv` (static) |
//!
//! Deviations (not upstream, beyond the port): `CoincidenceCheck` keeps the surfaces'
//! natural boundary curves in a memo in each surface value (`BoundaryMemo`), where
//! upstream makes them again for every check. The curves are a function of the surface
//! value, the domain and the kernel's tolerances, so a hit gives what a fresh build
//! gives; `Kernel::memoize_curve_caches` turns it off with the curve cache memo.
//! The partial coincidence check excludes isolated tangent rulings of parallel
//! extrusions (#32311) and distinguishes cones and tori by their analytic
//! definitions, including at a contact where the second-order shapes agree.
//! [`SpGlobalSolver::local_solve_branch`] counts the leaves it solves or skips without
//! an enclosure excluding them ([`SpGlobalSolver::leaves_solved`], #23057).
//!
//! Deviations: out-parameters become return values. The caller's object handles
//! (`O`, the objects named in solutions) replace the `this` and `&crCurve` pointers
//! upstream stores in them. Solvers read the patches of the surface cache they were
//! built over, which is built fresh for each call
//! ([`crate::surface::surface::p1::get_surface_cache`]); upstream shares it (one
//! cache per surface, `smsurf_GetSurfaceCache`). A caller that holds the surface's
//! cache passes it to [`Surface::global_curve_intersect_in`] /
//! [`Surface::global_line_intersect_in`], so the line and tree solves run on that
//! cache's tree as upstream's do, and so do the coincident `DropAndTrimCurve` traces
//! ([`Surface::drop_and_trim_curve_in`]; the degenerate-curve point solve and the
//! `DropCurve` fallback still fetch their own). A caller that makes many line solves
//! on one unchanged surface keeps its cache in a [`HeldSolveCache`]
//! ([`Surface::global_line_intersect_held`]), built on the first solve and reused as
//! upstream reuses the surface's cache (its coincident traces fetch their own, as
//! without a cache); a failed build is kept as well and its error returned again
//! (upstream retries the build, which fails the same way: the build is
//! deterministic). A caller that can reach the face owning the surface gives
//! [`Surface::global_line_intersect_built`] the build of upstream's cache (the trimmed
//! cache of the face, [`crate::surface::surface::p1::get_surface_cache_with_face`]),
//! run when the solve fetches its cache (`smsurf_GetSurfaceCache`), so the tree is
//! the face's and the coincident traces share it. The
//! optional `SmDerivSurfDefinition` of `CreateBlendSurface` is copied, so its caller
//! does not see the fields upstream overwrites. Where upstream ignores a status the
//! fork passes on (WR-663, tangency-labs/smlib 21dcf69: `CreateBlendSurface`'s
//! sampling and cross sections, the coincidence check's boxes and points,
//! the line intersector's normal evaluations and combination, the singularity
//! inversion's derivatives) the port returns it; a leaf outside the domain of interest
//! has no answers, and an iso curve that cannot be trimmed, reversed or
//! reparameterized is no output curve. A coincidence sample where either surface's
//! derivatives cannot be evaluated (a degenerate corner) shows no coincidence and the
//! check goes on to its other samples; the whole-surface check's seam direction test
//! at such a corner leaves the direction guess unchanged.
//! `CreateBlendSurface` of a curve that is not a B-spline kind
//! returns `InvalidInput` (upstream signals the error and casts anyway).
//! `SmSPGlobalSolver::LocalSolve` returns `InvalidInput` when the original surface of
//! the leaf node is not the surface of the cache the solver was given (upstream reads
//! the patch through the node's owner whatever it is). `GlobalPointSolve` gained the
//! out-parameter form [`Surface::global_point_solve_into`] so that a caller ignoring
//! its status keeps what was found before the failure. `CoincidenceCheck` keeps the
//! curve cache of each boundary curve for all its intersections, as upstream keeps
//! it on the curve, so each boundary curve builds one cache per check.
//! `InvertPointNearSingularity` refuses an answer proven farther from the test point
//! than its guess, the evaluations' rounding bounded from the net (upstream reports it
//! found); a maximize keeps the farthest drop, or its guess reported unconverged.
//! Solutions carry a contact upstream has none of
//! ([`crate::geom::solution_array::Contact`]): the line solve's removal of repeated
//! solutions leaves the one kept with the [`Contact::merged`] of both, a crossing for two
//! crossings only where one lies in the other's certified unique box, and its join across a
//! coincident stretch gives the range it builds or extends the [`Contact::absorbed`] of
//! both (unclassified only when both are).
//! The solutions of the line solve carry the side record of its certified pass
//! ([`crate::geom::solution_array::SideRecord`]), scaled back with them and, for a ray,
//! kept to what starts before the one solution it keeps; nothing reads it yet.
//! Unported callees return [`SolidError::Unported`], also where upstream ignores the
//! status. Recursion: none.
pub(crate) use ::solidcore_geometry4::surface::surface::p8::*;
pub(crate) use ::solidcore_geometry5::surface::surface::p8::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p8::*;
use crate::methods::*;

use super::p1::{
    get_surface_cache, is_node_valid, is_point_valid_with as is_point_valid, LentSurfaceCache,
    OperandDomain, SolveOperands, SurfaceSolveContext,
};
use super::p2::{
    original_surface, CrossSectionValues, DerivSurfDefinition, LsiGlobalSolver, Surface,
    SurfaceEval, SurfaceKind, TangencyType,
};
use super::p4::{is_point_on_normal, NoObject};
use super::p5::DropPointOptions;
use super::p6::SampleOptions;
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::p5::CurveMemoKey;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::curve_cache::CurveCache;
use crate::curve::line::Line;
use crate::error::surface::{SolverPart, SurfaceFailure};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_closest_point, line_plane_intersect_uv};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{GlobalSolve, SolutionRequested, SolveRequest, SolverOperation};
use crate::geom::interval_vector::{cross, dot};
use crate::geom::local_solve_nd::TerminationReason;
use crate::geom::polar_box::{PolarBox, PolarBoxState};
use crate::geom::solution_array::{
    Contact, OperandObject, SideRecord, Solution, SolutionArray, SolutionObject, SolutionType,
    SortKey,
};
use crate::geom::tol::are_same;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::surface::plane::Coincidence;
use crate::surface::surface::p7::SpGlobalSolver;
use crate::surface::surface_cache::p1::{SolveModes, SurfaceCache};
use crate::surface::surface_cache::BezierPatch;
use std::borrow::Cow;
use std::sync::OnceLock;

/// `SmSurface::LocalPointSolve(domain, op, pt, guess, bSuccess, sol)`:
/// success and the solution.
fn surface_local_point_solve<O: SolutionObject>(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    op: SolverOperation,
    pt: Point3,
    guess: Point2,
) -> Result<(bool, Solution<O>)> {
    let r = surface.local_point_solve::<O>(k, domain, op, pt, guess)?;
    Ok((r.found, r.solution))
}

/// `sm_SpLocalSolve(pSurfaceNode, pBezPatch, uvDomain, uConts, vConts, testPnt, tol,
/// op, bSolveForSurface, bProcessBoundaryCurves, sSolutions)`: the solutions `[u, v]`
/// of the leaf. `eval_surface` is `sm_GetSurfaceToEvaluate(node, patch surface)`, the
/// original surface of the node's cache (the patch itself is not read by the port).
fn sp_local_solve<O: SolutionObject>(
    k: &Kernel,
    _patch: &BezierPatch<O>,
    eval_surface: &Surface,
    domain: &Extent2d,
    u_conts: [ContinuityType; 2],
    v_conts: [ContinuityType; 2],
    point: Point3,
    tol_3d: f64,
    operation: SolverOperation,
    solve_for_surface: bool,
    process_boundary_curves: bool,
) -> Result<SolutionArray<O>> {
    super::p5::sp_local_solve::<O>(
        k,
        eval_surface,
        domain,
        u_conts,
        v_conts,
        point,
        tol_3d,
        operation,
        solve_for_surface,
        process_boundary_curves,
    )
}

/// `SmSurface::DropCurve(ctx, domain, curve, interval, tol, .., keepAll, NULL, FALSE)`
/// (virtual): the UV curves of the drop, the largest drop distance and the deviation.
fn surface_drop_curve<O: SolutionObject>(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    curve: &Curve,
    interval: &Extent1d,
    tol: f64,
    keep_all: bool,
    context: Option<DropSolveContext<'_, O>>,
) -> Result<(Vec<Curve>, f64, f64)> {
    let d = match context {
        Some(context) => surface.drop_curve_with_context::<O>(
            k, domain, curve, interval, tol, keep_all, None, false, context,
        )?,
        None => surface.drop_curve::<O>(k, domain, curve, interval, tol, keep_all, None, false)?,
    };
    Ok((d.uv_curves, d.max_drop_to_surf, d.max_approx_dev))
}

// ---- GlobalLineIntersect / GlobalCurveIntersect -----------------------------------------------------

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry8Part14: Sized {
    fn solve_cache<O: SolutionObject>(
        &self,
        k: &Kernel,
        handle: O,
        op: &'static str,
    ) -> Result<SurfaceCache<O>>;
    fn held_cache<'c, O: SolutionObject>(
        k: &Kernel,
        cache: &'c mut SurfaceCache<O>,
        op: &'static str,
    ) -> Result<&'c SurfaceCache<O>>;
    fn solve_cache_of<O: SolutionObject>(
        &self,
        k: &Kernel,
        handle: Option<O>,
        op: &'static str,
    ) -> Result<SurfaceCache<O>>;
    fn solve_cache_from_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        handle: Option<O>,
        op: &'static str,
        context: Option<&mut dyn SurfaceSolveContext<O>>,
    ) -> Result<SurfaceCache<O>>;
    fn lent_cache_from_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        handle: Option<O>,
        op: &'static str,
        context: Option<&mut dyn SurfaceSolveContext<O>>,
    ) -> Result<LentSurfaceCache<O>>;
    #[allow(clippy::too_many_arguments)]
    fn global_line_intersect_under<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        cache: Option<&mut SurfaceCache<O>>,
        context: Option<&'c mut (dyn SurfaceSolveContext<O> + 'c)>,
        modes: Option<SolveModes>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
        operand_interval: Option<Extent1d>,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn base_global_line_intersect_from<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        source: LineCacheSource<'_, O>,
        context: Option<&'c mut (dyn SurfaceSolveContext<O> + 'c)>,
        modes: Option<SolveModes>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
        operand_interval: Option<Extent1d>,
    ) -> Result<SolutionArray<O>>;
    fn global_curve_intersect<O: SolutionObject>(
        &self,
        k: &Kernel,
        handles: [O; 2],
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_lines)]
    fn global_curve_intersect_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        cache: Option<&mut SurfaceCache<O>>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn global_curve_intersect_from<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        cache: Option<&mut SurfaceCache<O>>,
        context: Option<&'c mut (dyn SurfaceSolveContext<O> + 'c)>,
        modes: Option<SolveModes>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    fn curve_coincidence_found<'c, O: SolutionObject>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        cache: Option<&SurfaceCache<O>>,
        context: Option<&mut (dyn SurfaceSolveContext<O> + 'c)>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
        partial_coincidence_ok: bool,
        point_test_off: bool,
    ) -> Result<bool>;
    #[allow(clippy::too_many_arguments)]
    fn coincident_drop<'b, 'c: 'b, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface_handle: Option<O>,
        cache: Option<&mut SurfaceCache<O>>,
        context: Option<&'b mut (dyn SurfaceSolveContext<O> + 'c)>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
    ) -> Result<(Vec<Curve>, f64)>;
    fn spans_in_plane<O: SolutionObject>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
    ) -> Result<Option<SpanSplit<O>>>;
}

impl SurfaceInGeometry8Part14 for Surface {
    /// The cache of this surface for a solve (`smsurf_GetSurfaceCache`, `NER`).
    fn solve_cache<O: SolutionObject>(
        &self,
        k: &Kernel,
        handle: O,
        op: &'static str,
    ) -> Result<SurfaceCache<O>> {
        self.solve_cache_of(k, Some(handle), op)
    }

    /// The caller's cache of this surface with its tree built (`GetTree`, `NER`).
    fn held_cache<'c, O: SolutionObject>(
        k: &Kernel,
        cache: &'c mut SurfaceCache<O>,
        op: &'static str,
    ) -> Result<&'c SurfaceCache<O>> {
        match cache.get_tree(k) {
            Ok(_) => Ok(cache),
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(e) => Err(Failure::new(op, SurfaceFailure::SolveCacheNotMade)
                .caused_by(e)
                .into_error()),
        }
    }

    /// [`Surface::solve_cache`] for an optional handle.
    fn solve_cache_of<O: SolutionObject>(
        &self,
        k: &Kernel,
        handle: Option<O>,
        op: &'static str,
    ) -> Result<SurfaceCache<O>> {
        let mut cache = match get_surface_cache::<O>(k, self, handle) {
            Ok(c) => c,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(e) => {
                return Err(Failure::new(op, SurfaceFailure::SolveCacheNotMade)
                    .caused_by(e)
                    .into_error())
            }
        };
        // the solves' GetTree (NER): a reused cache whose tree is not built yet
        // (the surface's cache slot) builds it now
        if cache.tree().is_none() {
            Self::held_cache(k, &mut cache, op)?;
        }
        Ok(cache)
    }

    fn solve_cache_from_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        handle: Option<O>,
        op: &'static str,
        context: Option<&mut dyn SurfaceSolveContext<O>>,
    ) -> Result<SurfaceCache<O>> {
        match context {
            None => self.solve_cache_of(k, handle, op),
            Some(context) => context.build_surface_cache(k, self, handle),
        }
    }

    /// [`Surface::solve_cache_from_context`] for a solve that only reads the cache: the
    /// context's lent cache ([`SurfaceSolveContext::lend_surface_cache`]).
    fn lent_cache_from_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        handle: Option<O>,
        op: &'static str,
        context: Option<&mut dyn SurfaceSolveContext<O>>,
    ) -> Result<LentSurfaceCache<O>> {
        match context {
            None => self
                .solve_cache_of(k, handle, op)
                .map(LentSurfaceCache::Owned),
            Some(context) => context.lend_surface_cache(k, self, handle),
        }
    }

    /// [`Surface::global_line_intersect_in`] (no `context`) or
    /// [`Surface::global_line_intersect_with_context`], the solve running in `modes`
    /// (`None`: the surface cache's own, [`SolveModes::of`]). The caller's cache keeps
    /// its flags. `operand_interval` carries the original segment ends through any
    /// clipping of `line_interval` by the plane's dispatch.
    ///
    /// # Errors
    ///
    /// Those of the kind's body.
    #[allow(clippy::too_many_arguments)]
    fn global_line_intersect_under<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        cache: Option<&mut SurfaceCache<O>>,
        context: Option<&'c mut (dyn SurfaceSolveContext<O> + 'c)>,
        modes: Option<SolveModes>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
        operand_interval: Option<Extent1d>,
    ) -> Result<SolutionArray<O>> {
        let source = match cache {
            Some(cache) => LineCacheSource::Caller(cache),
            None => LineCacheSource::Fresh,
        };
        match (self.kind(), context) {
            // (the plane's base solve runs on this surface, its face's, with the
            // caller's cache and context)
            (SurfaceKind::Plane(p), Some(context)) => p.global_line_intersect_with_base(
                uv_domain,
                line_point,
                line_vector,
                line_interval,
                fire_ray,
                distance_tolerance,
                |sub_interval| {
                    self.base_global_line_intersect_from(
                        k,
                        surface,
                        source,
                        Some(context),
                        modes,
                        uv_domain,
                        line_point,
                        line_vector,
                        Some(sub_interval),
                        fire_ray,
                        distance_tolerance,
                        operand_interval,
                    )
                },
            ),
            // (without a context, `Plane::global_line_intersect_in`: the base solve
            // runs on the bare plane)
            (SurfaceKind::Plane(p), None) => p.global_line_intersect_with_base(
                uv_domain,
                line_point,
                line_vector,
                line_interval,
                fire_ray,
                distance_tolerance,
                |sub_interval| {
                    Surface::from(p.clone()).base_global_line_intersect_from(
                        k,
                        surface,
                        source,
                        None,
                        modes,
                        uv_domain,
                        line_point,
                        line_vector,
                        Some(sub_interval),
                        fire_ray,
                        distance_tolerance,
                        operand_interval,
                    )
                },
            ),
            (_, context) => self.base_global_line_intersect_from(
                k,
                surface,
                source,
                context,
                modes,
                uv_domain,
                line_point,
                line_vector,
                line_interval,
                fire_ray,
                distance_tolerance,
                operand_interval,
            ),
        }
    }

    /// The body of [`Surface::base_global_line_intersect_in`] with the cache from
    /// `source`, the solve running in `modes` (`None`: the cache's own).
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn base_global_line_intersect_from<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        source: LineCacheSource<'_, O>,
        mut context: Option<&'c mut (dyn SurfaceSolveContext<O> + 'c)>,
        modes: Option<SolveModes>,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
        operand_interval: Option<Extent1d>,
    ) -> Result<SolutionArray<O>> {
        // check input - LineVector must be NonZero
        // (`SER(SM_ERR_INVALID_INPUT)`: the exact status, which callers may ignore)
        if line_vector.length_squared() < EFF_ZERO_SQ {
            return Err(SolidError::surface(
                OP_LINE,
                SurfaceFailure::LineDirectionZero,
            ));
        }

        // init output
        let mut sols: SolutionArray<O> = SolutionArray::new();

        // local Surface Cache
        // (`held`: the caller's cache, which the coincident traces below share)
        let mut held: Option<&mut SurfaceCache<O>> = None;
        let mut built;
        let mut owned;
        // the trimmed cache's point test (`sm_IsPointValid` -> `PointTest`)
        let mut face_cache: Option<&mut (dyn FaceSolveCache<O> + '_)> = None;
        let cache = match source {
            LineCacheSource::Face(source) => {
                owned = match source.build(k) {
                    Ok(c) => c,
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    Err(e) => {
                        return Err(Failure::new(OP_LINE, SurfaceFailure::SolveCacheNotMade)
                            .caused_by(e)
                            .into_error())
                    }
                };
                face_cache = Some(source);
                // the face's source ran the trimmed cache's own GetTree: the base
                // cache's cannot rebuild a face-owned tree
                let has_tree = owned.tree().is_some();
                let c = &mut **held.insert(&mut owned);
                if has_tree {
                    &*c
                } else {
                    Self::held_cache(k, c, OP_LINE)?
                }
            }
            LineCacheSource::Caller(c) => {
                // A caller solving through a face-aware context holds a cache that
                // context built, which already ran the owning face's virtual GetTree;
                // the bare base cache cannot rebuild a face-owned tree.
                let ready = context.is_some() && c.tree().is_some();
                let c = &mut **held.insert(c);
                if ready {
                    &*c
                } else {
                    Self::held_cache(k, c, OP_LINE)?
                }
            }
            LineCacheSource::Fresh => {
                built = self.lent_cache_from_context(
                    k,
                    surface,
                    OP_LINE,
                    context
                        .as_mut()
                        .map(|context| &mut **context as &mut dyn SurfaceSolveContext<O>),
                )?;
                // pSurfaceCache->GetTree() (NER): a cache made while a boolean operation
                // delays its tree builds it now
                // The context already performed the owning face's virtual GetTree.
                // Re-entering the bare base cache cannot rebuild a face-owned tree.
                // (only a context lends a shared cache, and with its tree)
                let ready = match &built {
                    LentSurfaceCache::Shared(_) => true,
                    LentSurfaceCache::Owned(c) => context.is_some() && c.tree().is_some(),
                };
                if ready {
                    &*built
                } else {
                    match &mut built {
                        LentSurfaceCache::Owned(c) => Self::held_cache(k, c, OP_LINE)?,
                        LentSurfaceCache::Shared(c) => &**c,
                    }
                }
            }
            LineCacheSource::Held(kept) => {
                match kept.get_or_insert_with(|| {
                    self.solve_cache_from_context(
                        k,
                        surface,
                        OP_LINE,
                        context
                            .as_mut()
                            .map(|context| &mut **context as &mut dyn SurfaceSolveContext<O>),
                    )
                }) {
                    Ok(c) => &*c,
                    Err(e) => return Err(e.clone()),
                }
            }
        };
        let face_queries = context
            .as_deref()
            .and_then(SurfaceSolveContext::face_queries);
        // (not upstream) the searches of the certified pass the operation keeps (none with
        // the memos off: every solve searches)
        let line_passes = context
            .as_deref()
            .and_then(SurfaceSolveContext::line_passes)
            .filter(|_| k.memoize_curve_caches);
        let tree = cache.tree().ok_or_else(|| {
            Failure::new(
                OP_LINE,
                SurfaceFailure::Defect {
                    why: "the surface cache has no tree, though each source gives one: \
                          GetTree builds it, or a solve context's build_surface_cache \
                          returns its cache with the tree ready",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        let top = tree.top_node().ok_or_else(|| {
            Failure::new(
                OP_LINE,
                SurfaceFailure::Defect {
                    why: "the surface cache's tree has no top node, though a successful \
                          build makes one for the surface's domain",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        let tree_box = tree.node(top)?.bbox;

        // scale LineVec so that its length is about 1 to improve solution tolerances
        let scale = max2(line_vector.length(), 0.1);
        let vec = line_vector / scale;
        let scaled_ivl = Extent1d::from_min_max(
            line_interval.map_or(0.0, |i| i.min() * scale),
            line_interval.map_or(1.0, |i| i.max() * scale),
        );
        // instance the Solver
        let mut gs = LsiGlobalSolver::new(
            k,
            tree,
            Some(cache.surface()),
            *uv_domain,
            line_point,
            vec, // preScale line: crLinePoint, crLineVector
            line_interval.map(|_| scaled_ivl),
            fire_ray,
            distance_tolerance,
        );
        gs.surface_cache = Some(cache);
        gs.modes = modes;
        gs.face_queries = face_queries;
        gs.face_cache = match face_cache.as_mut() {
            Some(f) => Some(&mut **f),
            None => None,
        };
        // (not upstream) the net the certified pass runs on, for the kinds whose net is
        // the surface; a net that cannot be made leaves the guesses alone, as upstream
        let net = match super::certified_line::LineNet::of(k, cache.surface()) {
            Ok(net) => net,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => None,
        };
        let scaled_operand =
            operand_interval.map(|i| Extent1d::from_min_max(i.min() * scale, i.max() * scale));
        let mut gs = super::p10::CertifiedLsi::new(gs, net, line_passes, scaled_operand);

        // traverse curve and surface sub-division trees
        // for each sub-division leaf pair that has intersecting boundaries
        //   call SmLSIGlobalSolver::LocalSolve()
        gs.solve_it(
            &SolveRequest {
                operation: SolverOperation::Intersect,
                solution_requested: SolutionRequested::All,
                tolerance_3d: distance_tolerance,
                best_answer_so_far_sq: BIG_DOUBLE,
                opt_vectors: &[],
            },
            &mut sols,
        )?;
        // (not upstream) the certified pass: the crossings the leaves' guesses left
        // (`surface::surface::p10`, module docs), added to the solve's solutions
        // with what it left undecided beside them, the side record
        std::mem::swap(&mut gs.solver.base.solutions, &mut sols);
        let certified = gs.certified_pass(k);
        std::mem::swap(&mut gs.solver.base.solutions, &mut sols);
        sols.set_side_record(certified?);
        // restore the original scaling to solution parameters
        for sol in sols.as_mut_slice() {
            *sol.start.param_mut(0)? /= scale;
            if sol.solution_type == SolutionType::RangeOfValues {
                *sol.end.param_mut(0)? /= scale;
            }
        }
        // (not upstream) and to the side record's
        let record = sols.take_side_record().unscaled(scale);
        sols.set_side_record(record);

        // If we are rayfiring then we need only the solution closest to the start of
        // the line.
        if fire_ray && !sols.is_empty() {
            // (not upstream) the side record keeps what starts before that solution
            let first = sols.get_at(0)?.start.param(0)?;
            let record = sols.take_side_record().before(first);
            sols.set_side_record(record);
            sols.set_size(1);
        }

        // Post process checking for coincidences over the intervals between solutions.
        // (This is generally the same code as in GlobalCurveIntersect(), encapsulated in
        // sm_GlobalCurveIntersectCombineSolutions().)

        // Remove duplicate solutions: re-execute the same solution check using the
        // line parameter length test.
        let param_tol = [
            max2(
                EFF_ZERO_SQRT * (1.0 + line_interval.map_or(1.0, Extent1d::max)).abs(),
                line_interval.map_or(1.0, Extent1d::length) * 0.0001,
            ),
            max2(
                EFF_ZERO_SQRT * (1.0 + uv_domain.max().x).abs(),
                (uv_domain.max().x - uv_domain.min().x) * 0.0001,
            ),
            max2(
                EFF_ZERO_SQRT * (1.0 + uv_domain.max().y).abs(),
                (uv_domain.max().y - uv_domain.min().y) * 0.0001,
            ),
        ];

        remove_repeated_solutions(&mut sols, &param_tol)?;
        // Now classify SolutionPoints to exclude a total coincident case.
        //  Points are not coincident when
        //   1. line tangent is not perp to surface normal,
        //   2. Surface's NormalSection curvature in direction of line is far from linear.
        let num_sols = sols.len();
        let mut might_be_coincident = num_sols > 0;
        let mut sr_eval = SurfaceEval::with_uv_and_sect_dir(k, Some(self), 0.0, 0.0, line_vector);

        // for every solution - classify solution points as Coincident/NotCoincident
        for ii in 0..num_sols {
            let sol = sols.get_at(ii)?;
            for (end, check) in [
                (&sol.start, true),
                (&sol.end, sol.solution_type == SolutionType::RangeOfValues),
            ] {
                if !check {
                    continue;
                }
                sr_eval.set_uv_coords(end.param(1)?, end.param(2)?);

                // When line tangent not perp to surfNormal - can't be coincident (the
                // fork's `SER(SetUV)` passes the evaluation's status on, WR-663,
                // tangency-labs/smlib 21dcf69)
                sr_eval.eval_normal(k)?;
                let normal = sr_eval.values()[2][2];
                if line_vector.is_perpendicular_to(normal, EFF_ZERO_RAD) {
                    // if SurfaceNormalSection curvature is far from linear - can't be
                    // coincident
                    ignore_status(sr_eval.eval_normal_section(k))?;
                    let curvature = sr_eval.stored_section().1;
                    let surf_size = 2.0 * tree_box.max_dimension();
                    if curvature.abs() > (1.0 / surf_size) {
                        might_be_coincident = false;
                    }
                } else {
                    might_be_coincident = false;
                }
            }
        }

        // when all solution points might be coincident, check for total coincidence
        if might_be_coincident {
            // Do a really fast although not extremely robust check for coincidence

            // create a SmBSplineLine segment with current line interval parameterization
            let mut line_start = line_point;
            let mut line_end = line_point + line_vector;
            let mut line_interval_used = Extent1d::from_min_max(0.0, 1.0);
            if let Some(i) = line_interval {
                line_start = line_point + i.min() * line_vector;
                line_end = line_point + i.max() * line_vector;
                line_interval_used = *i;
            }
            let Ok(mut line) = BSplineCurve::create_line_segment(3, line_start, line_end) else {
                return Ok(sols);
            };
            // (status ignored upstream; passed on as the fork does)
            line.edit_parameterization(&line_interval_used)?;
            let line = Curve::from(line);

            // Check Surface/LineSegment Coincidence (its point solve reaches the
            // surface's face through the caller's context, when there is one, else
            // through the caller holding the face: upstream's surface knows its face)
            // (its fast drop tests the face only when the solve's point testing is on)
            let found = if let Some(context) = context.as_deref_mut() {
                self.simple_coincidence_checker_from::<O>(
                    k,
                    uv_domain,
                    &line,
                    &line_interval_used,
                    distance_tolerance,
                    true, // bAllowPartialCoinc [B122]
                    [None, surface],
                    Some(cache),
                    Some(context),
                    modes.is_some_and(|m| !m.point_test_enabled),
                    None,
                )?
            } else if let Some(face) = face_cache {
                self.simple_coincidence_checker_face_tested::<O>(
                    k,
                    uv_domain,
                    &line,
                    &line_interval_used,
                    distance_tolerance,
                    true, // bAllowPartialCoinc [B122]
                    [None, surface],
                    &mut |k, uv, tol| face.fast_drop_test(k, uv, tol),
                )?
            } else {
                self.simple_coincidence_checker::<O>(
                    k,
                    uv_domain,
                    &line,
                    &line_interval_used,
                    distance_tolerance,
                    true, // bAllowPartialCoinc [B122]
                    [None, surface],
                )?
            };

            // Put the end points of the intersection into separate solutions
            if found.is_some() {
                // (not upstream) the side record outlives the reset: a pass that ran stays
                // a pass that ran. The points it added go with the guesses', as upstream
                // replaces every point by the coincident ranges (each point here has the
                // line square to the normal within EFF_ZERO_RAD, so a crossing the pass
                // certified, of a regular Jacobian, reaches here only that near tangency),
                // and what it typed was typed against those points: nothing it decided
                // stands for the ranges, so the whole line is undecided (a crossing dropped
                // is never read as absent). A pass that did not run stays not run.
                let record = match sols.take_side_record() {
                    SideRecord::NotRun => SideRecord::NotRun,
                    _ => SideRecord::undecided(Vec::new()),
                };
                sols.reset();
                sols.set_side_record(record);

                // (the drop's trace gets the surface's cache, `smsurf_GetSurfaceCache`:
                // the caller's, else the face's through a face-aware context)
                let mut from_context;
                let held = match (held, context.as_deref_mut()) {
                    (Some(c), _) => Some(c),
                    (None, Some(context)) if self.face()?.is_some() => {
                        from_context = context.build_surface_cache(k, self, surface)?;
                        Some(&mut from_context)
                    }
                    (None, _) => None,
                };
                let dropped = self.drop_and_trim_curve_in::<NoObject, O>(
                    k,
                    held,
                    uv_domain,
                    &line,
                    &line_interval_used,
                    distance_tolerance,
                    false,
                    true,
                    None,
                )?;
                let mut dist_to_surface = dropped.max_drop_to_surf;
                let mut uv_curves: Vec<Curve> = dropped.uv_curves;

                // If the curve is entirely interior to the surface, then
                // DropAndTrimCurve won't find it; in that case use DropCurve. (Its trace
                // gets the surface's cache as above: the face's through a face-aware
                // context, whose point test classifies against the face.)
                if uv_curves.is_empty() {
                    let (curves, dist, _deviation) = surface_drop_curve(
                        k,
                        self,
                        uv_domain,
                        &line,
                        &line_interval_used,
                        distance_tolerance,
                        false,
                        context.as_mut().map(|solver| DropSolveContext {
                            solver: &mut **solver,
                            handle: surface,
                        }),
                    )?;
                    uv_curves = curves;
                    dist_to_surface = dist;
                }

                // for every UVCurve - add a range solution to rSolutions array
                for uv_curve in &uv_curves {
                    let ivl = uv_curve.natural_interval();
                    let mut sol = Solution::<O>::new();
                    sol.num_variables = 3;
                    sol.solution_type = SolutionType::RangeOfValues;

                    let pnt = uv_curve.evaluate_point(k, ivl.min())?;
                    sol.start.solution_value = dist_to_surface;
                    *sol.start.param_mut(0)? = ivl.min();
                    *sol.start.param_mut(1)? = pnt.x;
                    *sol.start.param_mut(2)? = pnt.y;

                    let pnt = uv_curve.evaluate_point(k, ivl.max())?;
                    sol.end.solution_value = dist_to_surface;
                    *sol.end.param_mut(0)? = ivl.max();
                    *sol.end.param_mut(1)? = pnt.x;
                    *sol.end.param_mut(2)? = pnt.y;

                    sols.add(&sol);
                }
                return Ok(sols);
            }
        }
        // arrive here when: 1. line is not totally coincident with surface and
        //                   2. all rSolutions are ordered with increasing LineParam values.
        //    note: Repeated equal LineParam value rSolutions are expected when the
        //          curve intersects a surface seam or singularity.

        // next: Find and combine solution pairs that bracket line intervals that are
        // coincident with the surface.

        // lProcessEnd :== Index of LastSolution. Increments as solutions are processed
        let mut processed_end = 0;

        // for every unprocessed solution - see if it and LastSolution bracket a
        // coincident line interval
        let mut ii = 1;
        while ii < sols.len() {
            // part 1. Set bDoCombine for LastSolution to CurrentSolution BetweenIvl
            let mut do_combine = false;

            // LastSol locals
            let last_sol = sols.get_at(processed_end)?;
            let last_is_range = last_sol.solution_type == SolutionType::RangeOfValues;
            let last_end = if last_is_range {
                last_sol.end
            } else {
                last_sol.start
            };
            let last_uv = Point2::new(last_end.param(1)?, last_end.param(2)?);

            // When multiple sols have SameLineParam due to curve/SurfSeam or
            // curve/SurfSingularity xsects - use closest to LastEnd in SurfParam space
            let mut jj = ii + 1;
            while jj < sols.len() {
                let si = sols.get_at(ii)?;
                let sj = sols.get_at(jj)?;
                // when next solution has SameLineParam, set Closest = Sol closest to
                // LastEnd in SurfParam space
                if (si.start.param(0)? - sj.start.param(0)?).abs() < EFF_ZERO {
                    // get surfParam space distances to the LastEnd
                    let u_diff1 = (si.start.param(1)? - last_end.param(1)?).abs();
                    let v_diff1 = (si.start.param(2)? - last_end.param(2)?).abs();
                    let u_diff2 = (sj.start.param(1)? - last_end.param(1)?).abs();
                    let v_diff2 = (sj.start.param(2)? - last_end.param(2)?).abs();

                    // target the solution closest to LastEnd in SurfParam space
                    if u_diff2 + v_diff2 < u_diff1 + v_diff1 {
                        // swap solution ordering placing closest solution into ii slot
                        sols.swap(ii, jj)?;
                    }
                } else {
                    // quit at the first NotSameLineParam value sol
                    break;
                }
                jj += 1;
            }

            // Current Solution Locals
            let curr_sol = sols.get_at(ii)?;
            let curr_start = curr_sol.start;
            let curr_uv = Point2::new(curr_start.param(1)?, curr_start.param(2)?);

            // Between Last/Current Solution Locals
            let mut between_ivl = Extent1d::from_value(last_end.param(0)?);
            between_ivl.add_value(curr_start.param(0)?);
            let mut between_uv_domain = Extent2d::new();
            between_uv_domain.add_point(last_uv);
            between_uv_domain.add_point(curr_uv);

            'decide: {
                // NoCoincidentIvlTest: lastEnd LineParamValue > CurrentStart
                // LineParamValue + tol
                if last_end.param(0)? > curr_start.param(0)? + EFF_ZERO_SQRT {
                    // Have a case of range including the next solution (probably a
                    // point solution). That's ok to have a range with a closest point
                    // solution so save both. Or have a case of curve falling along seam
                    // or something nasty like that - don't combine
                    break 'decide;
                }

                // NoCoincidentIvlTest: Solutions across seams, same LineParams, very
                // different SurfParams.
                if between_ivl.length() < EFF_ZERO_SQRT
                    && ((last_uv.x - curr_uv.x).abs() > 0.99 * uv_domain.x_length()
                        || (last_uv.y - curr_uv.y).abs() > 0.99 * uv_domain.y_length())
                {
                    break 'decide;
                }

                // NoCoincidentIvlTest: BetweenUVDomain adjoint to intersection's
                // surfaceTargetUVDomain (disjoint extents return an error)
                match between_uv_domain.intersect(uv_domain) {
                    Ok(d) => between_uv_domain = d,
                    Err(_) => break 'decide,
                }

                // NoCoincidentIvlTest: Line's BetweenIvl MidPoint too far from surface
                {
                    // expand BetweenUVDomain for upcoming LocalPointSolve call.
                    let expand_dist = 1.1
                        * EFF_ZERO
                        * (1.0
                            + max2(
                                max2(last_end.param(1)?.abs(), curr_start.param(1)?.abs()),
                                max2(last_end.param(2)?.abs(), curr_start.param(2)?.abs()),
                            ));
                    between_uv_domain.expand_absolute(expand_dist);

                    // However, the domain must not spill out of the given domain.
                    match between_uv_domain.intersect(uv_domain) {
                        Ok(d) => between_uv_domain = d,
                        Err(_) => break 'decide,
                    }

                    let curve_ivl_mid_pt = line_point + between_ivl.evaluate(0.5) * line_vector;
                    let uv_guess = between_uv_domain.evaluate(0.5, 0.5);

                    // when Line's BetweenIvl MidPoint distance to surface is bigger
                    // than tolerance
                    let (success, solution) = surface_local_point_solve::<O>(
                        k,
                        self,
                        &between_uv_domain,
                        SolverOperation::Minimize,
                        curve_ivl_mid_pt,
                        uv_guess,
                    )?;
                    if !success || solution.start.solution_value > distance_tolerance {
                        break 'decide;
                    }
                }

                // If make it to here we assume the Line's BetweenIvl is coincident to
                // the surface because the Line's BetweenIvl mid point is within
                // tolerance of the surface.
                do_combine = true;
            }

            // Part 2: Arrive here when Line BetweenIvl is classified as
            // Coincident/NotCoincident
            if do_combine {
                let joined = join_across_coincidence(last_sol, &curr_sol, line_interval)?;
                sols.set_at(processed_end, &joined)?;
            } else {
                // Move current solution down to end of processed list - increment
                // processed count
                processed_end += 1;
                if ii != processed_end {
                    sols.set_at(processed_end, &curr_sol)?;
                }
            }
            ii += 1;
        }

        // Shrink solutions down to the proper size after all of resizing has been done.
        if sols.len() > processed_end + 1 {
            sols.set_size(processed_end + 1);
        }

        Ok(sols)
    }

    /// The intersections of `curve` over `interval` with the surface over `uv_domain`
    /// within `tol_3d` (`GlobalCurveIntersect`), sorted along the curve: solutions are
    /// `[curve t, surface u, surface v]`, naming `handles` (the curve, the surface).
    /// A degenerate curve is a point solve; a straight B-spline is a line
    /// intersection; a curve coincident with the surface becomes the range(s) of its
    /// drop onto it; otherwise the curve and surface cache trees are solved and the
    /// solutions combined ([`super::p10::global_curve_intersect_combine_solutions`]).
    /// A curve that lies on the surface over some knot spans only gives those spans
    /// as ranges, and the trees are solved over the rest (not upstream, #19912).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` when a cache cannot be built; those of the evaluations,
    /// the sub-solves and the drops; [`SolidError::Unported`] from unported callees
    /// (`surface.surface_p5`, `intersect.surface_drop_lib_p3`, ...).
    fn global_curve_intersect<O: SolutionObject>(
        &self,
        k: &Kernel,
        handles: [O; 2],
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        let [curve_handle, surface_handle] = handles;
        self.global_curve_intersect_in(
            k,
            [Some(curve_handle), Some(surface_handle)],
            None,
            uv_domain,
            curve,
            interval,
            distance_tolerance,
        )
    }

    /// [`Surface::global_curve_intersect`] over `cache`, this surface's cache when the
    /// caller holds it (upstream's `smsurf_GetSurfaceCache` hands every caller the
    /// one cache of the surface, with whatever tree and flags its holder set; here the
    /// line, point and tree solves use it); `None` builds one. The `handles` (curve,
    /// surface) are optional.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::global_curve_intersect`].
    #[allow(clippy::too_many_lines)]
    fn global_curve_intersect_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        cache: Option<&mut SurfaceCache<O>>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        self.global_curve_intersect_from(
            k,
            handles,
            cache,
            None,
            None,
            uv_domain,
            curve,
            interval,
            distance_tolerance,
        )
    }

    /// [`Surface::global_curve_intersect_in`] (no `context`) or
    /// [`Surface::global_curve_intersect_with_context`], the solve running in `modes`
    /// (`None`: the surface cache's own, [`SolveModes::of`]): its tree solves, line
    /// solve and point solves read them, and the caller's cache keeps its flags. The
    /// point solves' fast drop tests the face only when the solve's point testing is
    /// on and the cache's is too.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::global_curve_intersect`].
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn global_curve_intersect_from<'c, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        mut cache: Option<&mut SurfaceCache<O>>,
        mut context: Option<&'c mut (dyn SurfaceSolveContext<O> + 'c)>,
        modes: Option<SolveModes>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
    ) -> Result<SolutionArray<O>> {
        let [curve_handle, surface_handle] = handles;
        let point_test_off = modes.is_some_and(|m| !m.point_test_enabled);

        // Special case DegenerateCurve/Surface intersections
        if curve.is_degenerate(k, EFF_ZERO, Some(interval))? {
            let pnt = curve.evaluate_point(k, interval.min())?;

            // pass call to global surface/point intersect (status not checked: what the
            // call found before failing stays in the solutions)
            let mut sols: SolutionArray<O> = SolutionArray::new();
            let solve = if let Some(context) = context {
                // Each by its name: the prover takes no pointer to a function at an `O` that may
                // borrow.
                if point_test_off {
                    self.global_point_solve_into_with_context_point_test_off(
                        k,
                        surface_handle,
                        cache.as_deref(),
                        context,
                        uv_domain,
                        SolverOperation::Intersect,
                        pnt,
                        distance_tolerance,
                        None,
                        SolutionRequested::Single,
                        &mut sols,
                    )
                } else {
                    self.global_point_solve_into_with_context(
                        k,
                        surface_handle,
                        cache.as_deref(),
                        context,
                        uv_domain,
                        SolverOperation::Intersect,
                        pnt,
                        distance_tolerance,
                        None,
                        SolutionRequested::Single,
                        &mut sols,
                    )
                }
            } else {
                self.global_point_solve_into::<O>(
                    k,
                    surface_handle,
                    uv_domain,
                    SolverOperation::Intersect,
                    pnt,
                    distance_tolerance,
                    None,
                    SolutionRequested::Single,
                    &mut sols,
                )
            };
            // (passed on as the fork does, WR-663, tangency-labs/smlib 21dcf69)
            solve?;

            // set output values
            for sol in sols.as_mut_slice() {
                sol.num_objects = 2;
                sol.objects[0] = curve_handle;
                sol.objects[1] = surface_handle;
                *sol.start.param_mut(2)? = sol.start.param(1)?;
                *sol.start.param_mut(1)? = sol.start.param(0)?;
                *sol.start.param_mut(0)? = interval.min();
            }
            return Ok(sols);
        }

        // Special case Line/Surface intersections
        if b_spline_part(curve).is_some() {
            // Note: cannot use IsLinear() here: for GlobalLineIntersect(), we also
            // require constant speed. Use IsLine(). [B196] Tolerance: whatever we use
            // here can result in errors of that magnitude, so use a very tight one.
            if curve.is_line(k, 10, EFF_ZERO)?.is_some() {
                // get Line value at param=0.0 avoiding interval boundary problems
                let pv = curve.evaluate(k, interval.min(), 1, true, false)?;
                let (Some(&p0), Some(&d1)) = (pv.first(), pv.get(1)) else {
                    return Err(SolidError::surface(
                        OP_CURVE,
                        SurfaceFailure::Defect {
                            why: "the line's evaluation returned no point or first \
                                  derivative, though it returns the derivatives 0..=1 asked \
                                  of it",
                        },
                    ));
                };
                let line_point = p0 - interval.min() * d1;
                let operand_interval = context.as_deref().and_then(|context| {
                    curve_handle
                        .and_then(|curve| context.line_operand_interval(curve))
                        .or_else(|| interval.is_bounded().then_some(*interval))
                });

                // pass call to global surface/line intersect
                let mut sols = self.global_line_intersect_under(
                    k,
                    surface_handle,
                    cache,
                    context,
                    modes,
                    uv_domain,
                    line_point,
                    d1,
                    Some(interval),
                    false,
                    distance_tolerance,
                    operand_interval,
                )?;

                // for every solution set the object values
                for sol in sols.as_mut_slice() {
                    sol.num_objects = 2;
                    sol.objects[0] = curve_handle;
                    sol.objects[1] = surface_handle;
                }
                return Ok(sols);
            }
        }

        // init output
        let mut sols: SolutionArray<O> = SolutionArray::new();

        // Run quick not robust coincidence check.
        let coincident = self.curve_coincidence_found(
            k,
            handles,
            cache.as_deref(),
            context.as_deref_mut(),
            uv_domain,
            curve,
            interval,
            distance_tolerance,
            true,
            point_test_off,
        )?;

        // the parts of the curve the general solve looks at: all of it, unless parts
        // of it lie on the surface
        let mut gaps = vec![*interval];

        // When Coincident - make 3Dcurve projection an interval solution
        //                   more than 1 when curve wanders in and out of surface
        //                   boundary by more than dDistanceTolerance
        if coincident {
            let (uv_curves, dist_to_surface) = self.coincident_drop(
                k,
                surface_handle,
                cache.as_deref_mut(),
                context.as_deref_mut(),
                uv_domain,
                curve,
                interval,
                distance_tolerance,
            )?;

            // A curve that lies in a plane over some knot spans and leaves it over
            // others (#19912): those spans become ranges, and the general solve looks
            // for crossings over the rest.
            let split = if dist_to_surface <= distance_tolerance {
                None
            } else {
                self.spans_in_plane(k, handles, curve, interval, distance_tolerance)?
            };

            // Otherwise: a range solution per dropped curve
            let Some((ranges, span_gaps)) = split else {
                for uv_curve in &uv_curves {
                    sols.add(&coincident_range(k, handles, uv_curve, dist_to_surface)?);
                }
                return Ok(sols);
            };
            for range in &ranges {
                sols.add(range);
            }
            gaps = span_gaps;
        }

        // arrive here - need to do a general surf/curve intersection

        // Get surface cache before the curve cache. (SmSurfaceCache::GetTree() can
        // cause lots of additions to the curve cache, which could push this curve's
        // cache right out of the queue. So get the curve's cache afterwards.)
        let built;
        let surface_cache = if let Some(c) = cache {
            // (a cache of a face-aware context already ran the face's GetTree, as in
            // the line intersection)
            if context.is_some() && c.tree().is_some() {
                &*c
            } else {
                Self::held_cache(k, c, OP_CURVE)?
            }
        } else {
            built = self.lent_cache_from_context(
                k,
                surface_handle,
                OP_CURVE,
                context
                    .as_mut()
                    .map(|context| &mut **context as &mut dyn SurfaceSolveContext<O>),
            )?;
            &*built
        };
        let face_queries = context
            .as_deref()
            .and_then(SurfaceSolveContext::face_queries);
        let surface_tree = surface_cache.tree().ok_or_else(|| {
            Failure::new(
                OP_CURVE,
                SurfaceFailure::Defect {
                    why: "the surface cache has no tree, though each source gives one: \
                          GetTree builds it, or a solve context's build_surface_cache \
                          returns its cache with the tree ready",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        let curve_cache =
            match crate::curve::curve::p5::make_curve_cache::<O>(k, curve, curve_handle) {
                Ok(c) => c,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(e) => {
                    return Err(Failure::new(OP_CURVE, SurfaceFailure::SolveCacheNotMade)
                        .caused_by(e)
                        .into_error())
                }
            };
        let curve_tree = curve_cache.tree().ok_or_else(|| {
            Failure::new(OP_CURVE, SurfaceFailure::SolveCacheNotMade).into_error()
        })?;

        // the solutions name the trees' owners (LocalSolve: the curve, sm_GetOriginalSurface)
        let surface_domain = surface_cache.surface().natural_uv_domain_with_nurb(k)?;
        let operands = SolveOperands {
            operands: [
                curve_tree
                    .owner_object()?
                    .map(|h| (h, OperandDomain::Curve(curve.natural_interval()))),
                surface_tree
                    .owner_object()?
                    .map(|h| (h, OperandDomain::Surface(surface_domain))),
            ],
        };

        // the curve parameters where the coincident ranges (all of `sols` so far)
        // start and end
        let mut range_ends = Vec::new();
        for sol in sols.as_slice() {
            range_ends.push(sol.start.param(0)?);
            range_ends.push(sol.end.param(0)?);
        }

        // One solve per gap between the coincident ranges, each into its own array
        // (the solver inserts in its own order and would compare with the ranges).
        let mut found: Vec<Solution<O>> = sols.as_slice().to_vec();
        for gap in &gaps {
            // instance the Solver (not coincident: a coincident part is a range already)
            let mut gs = super::p1::CsiGlobalSolver::new(
                k,
                curve_tree,
                surface_tree,
                Some(surface_cache.surface()),
                false,
                *gap,
                *uv_domain,
            );
            gs.curve = Some(curve);
            gs.surface_cache = Some(surface_cache);
            gs.modes = modes;
            gs.face_queries = face_queries;
            gs.operands = Some(operands);

            // traverse curve and surface sub-division trees
            // for each sub-division leaf pair that has intersecting boundaries
            //   call SmCSIGlobalSolver::LocalSolve()
            let mut gap_sols = SolutionArray::new();
            gs.solve_it(
                &SolveRequest {
                    operation: SolverOperation::Intersect,
                    solution_requested: SolutionRequested::All,
                    tolerance_3d: distance_tolerance,
                    best_answer_so_far_sq: BIG_DOUBLE,
                    opt_vectors: &[],
                },
                &mut gap_sols,
            )?;

            // A point at a range's end parameter is that end, where the curve leaves
            // the surface. (A point elsewhere on the curve stays, even where the curve
            // comes back to the same place.)
            for sol in gap_sols.as_slice() {
                if sol.solution_type == SolutionType::SingleValue {
                    let t = sol.start.param(0)?;
                    if range_ends.iter().any(|&end| are_same(t, end)) {
                        continue;
                    }
                }
                found.push(*sol);
            }
        }

        // the combining below wants the solutions in curve parameter order (one gap
        // and no range is the solver's own order, kept as it was)
        if gaps.len() != 1 || !sols.is_empty() {
            found.sort_by(|a, b| a.start.parameters[0].total_cmp(&b.start.parameters[0]));
        }
        sols.reset();
        for sol in &found {
            sols.add(sol);
        }

        // combine duplicate solutions - find coincident regions (the call is not
        // checked upstream, which returns SM_SUCCESS; passed on as the fork does,
        // WR-663, tangency-labs/smlib 21dcf69)
        super::p10::global_curve_intersect_combine_solutions(
            k,
            self,
            uv_domain,
            curve,
            interval,
            distance_tolerance,
            &super::p10::CombineContext {
                curve_tree: Some(curve_tree),
                surface_cache: Some(surface_cache),
                curve_handle,
                surface_handle,
                edge_tolerance: super::p9::curve_edge_tolerance(curve, curve_handle, face_queries)?,
            },
            &mut sols,
        )?;
        Ok(sols)
    }

    /// `SimpleCoincidenceChecker` of `curve` over `interval` against this surface,
    /// under the caller's face solve `context` when there is one: whether its samples
    /// lie on the surface (all of them, or with `partial_coincidence_ok` enough of them).
    /// `point_test_off`: the solve's point testing is off.
    #[allow(clippy::too_many_arguments)] // the solve's operands and options
    fn curve_coincidence_found<'c, O: SolutionObject>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        cache: Option<&SurfaceCache<O>>,
        context: Option<&mut (dyn SurfaceSolveContext<O> + 'c)>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
        partial_coincidence_ok: bool,
        point_test_off: bool,
    ) -> Result<bool> {
        let coincidence = if let Some(context) = context {
            self.simple_coincidence_checker_from(
                k,
                uv_domain,
                curve,
                interval,
                distance_tolerance,
                partial_coincidence_ok,
                handles,
                cache,
                Some(context),
                point_test_off,
                None,
            )?
        } else {
            self.simple_coincidence_checker::<O>(
                k,
                uv_domain,
                curve,
                interval,
                distance_tolerance,
                partial_coincidence_ok,
                handles,
            )?
        };
        Ok(coincidence.is_some())
    }

    /// The drop of a coincident `curve` over `interval` onto this surface: its UV
    /// curves and the largest drop distance. `DropAndTrimCurve` keeps every curve;
    /// when it finds none, `DropCurve` keeps those within `distance_tolerance`. The
    /// drop's trace gets the surface's cache (`smsurf_GetSurfaceCache`: the face's,
    /// through a face-aware context).
    #[allow(clippy::too_many_arguments)] // the solve's operands and options
    fn coincident_drop<'b, 'c: 'b, O: SolutionObject + 'c>(
        &self,
        k: &Kernel,
        surface_handle: Option<O>,
        cache: Option<&mut SurfaceCache<O>>,
        mut context: Option<&'b mut (dyn SurfaceSolveContext<O> + 'c)>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
    ) -> Result<(Vec<Curve>, f64)> {
        let mut from_context;
        let cache = match (cache, context.as_mut()) {
            (Some(c), _) => Some(c),
            (None, Some(context)) if self.face()?.is_some() => {
                from_context = context.build_surface_cache(k, self, surface_handle)?;
                Some(&mut from_context)
            }
            (None, _) => None,
        };
        let dropped = self.drop_and_trim_curve_in_context::<NoObject, O>(
            k,
            cache,
            uv_domain,
            curve,
            interval,
            distance_tolerance,
            true,
            true,
            None,
            context.as_mut().map(|solver| DropSolveContext {
                solver: &mut **solver,
                handle: surface_handle,
            }),
        )?;
        let mut dist_to_surface = dropped.max_drop_to_surf;
        let mut uv_curves: Vec<Curve> = dropped.uv_curves;

        // DropAndTrimCurve() will miss curves that lie entirely within the
        // boundaries of the surface. Use DropCurve() for that. [090827]
        if uv_curves.is_empty() {
            // To find totally interior curves, try dropping the whole curve to the
            // surface asking only for those curves within dDistanceTolerance of the
            // surface in the output.
            if let Some((curves, dist, _deviation)) = ignored(surface_drop_curve(
                k,
                self,
                uv_domain,
                curve,
                interval,
                distance_tolerance,
                false,
                context.as_mut().map(|solver| DropSolveContext {
                    solver: &mut **solver,
                    handle: surface_handle,
                }),
            ))? {
                uv_curves = curves;
                dist_to_surface = dist;
            }
        }
        Ok((uv_curves, dist_to_surface))
    }

    /// The knot spans of `curve` over `interval` proved to lie within
    /// `distance_tolerance` of this surface, when it is a plane, as range solutions,
    /// and the intervals between them for the general solve (#19912). `None` when the
    /// surface is not a plane, the curve has no 3D NURB form or a weight that is not
    /// positive, or no span is proved to lie in the plane: the curve then keeps the
    /// ranges of its whole drop, as before.
    ///
    /// A B-spline span lies in the convex hull of its `p + 1` control points (a rational
    /// one, of their points with positive weights), so it lies within the tolerance of
    /// the plane when each of them does ([`control_point_distance`], rounding counted).
    /// Every other span is left to the general solve.
    fn spans_in_plane<O: SolutionObject>(
        &self,
        k: &Kernel,
        handles: [Option<O>; 2],
        curve: &Curve,
        interval: &Extent1d,
        distance_tolerance: f64,
    ) -> Result<Option<SpanSplit<O>>> {
        let SurfaceKind::Plane(plane) = self.kind() else {
            return Ok(None);
        };
        let Some(nurb) = b_spline_part(curve).and_then(BSplineCurve::gw_nurb) else {
            return Ok(None);
        };
        let (p, cpts, knots) = (nurb.degree(), nurb.cpts(), nurb.knots());
        let rational = nurb.is_rational();
        if cpts
            .iter()
            .any(|q| q.z == NOZ || (rational && !certified::above(q.w, 0.0)))
        {
            return Ok(None);
        }
        let (origin, normal, _) = plane.is_planar();

        let mut ranges = Vec::new();
        let mut gaps: Vec<Extent1d> = Vec::new();
        let mut last_was_gap = false;
        for s in p..cpts.len() {
            // the span [U_s, U_s+1] within the interval, and its control points
            let (Some(&lo), Some(&hi)) = (knots.get(s), knots.get(s + 1)) else {
                continue;
            };
            let (lo, hi) = (lo.max(interval.min()), hi.min(interval.max()));
            if !certified::above(hi, lo) {
                continue;
            }
            let hull = s.checked_sub(p).and_then(|first| cpts.get(first..=s));
            let mut farthest = Some(0.0_f64);
            for q in hull.unwrap_or(&[]) {
                let d = control_point_distance(q, rational, origin, normal);
                farthest = farthest
                    .filter(|_| d.at_most(distance_tolerance).is_yes())
                    .map(|f| f.max(d.value + d.bound));
            }
            if let Some(dist) = farthest.filter(|_| hull.is_some()) {
                let end = |t| -> Result<(f64, Point2)> {
                    Ok((
                        t,
                        plane.project_point_to_uv_domain(curve.evaluate_point(k, t)?),
                    ))
                };
                ranges.push(range_solution(handles, [end(lo)?, end(hi)?], dist)?);
                last_was_gap = false;
            } else {
                match gaps.last_mut() {
                    Some(gap) if last_was_gap => gap.add_value(hi),
                    _ => gaps.push(Extent1d::from_min_max(lo, hi)),
                }
                last_was_gap = true;
            }
        }
        Ok((!ranges.is_empty()).then_some((ranges, gaps)))
    }
}

/// The range solution of a curve lying on a surface over the drop `uv_curve`
/// (parameterised as the curve), at the drop distance `dist_to_surface`.
fn coincident_range<O: SolutionObject>(
    k: &Kernel,
    handles: [Option<O>; 2],
    uv_curve: &Curve,
    dist_to_surface: f64,
) -> Result<Solution<O>> {
    let ivl = uv_curve.natural_interval();
    let end = |t| -> Result<(f64, Point2)> {
        let uv = uv_curve.evaluate_point(k, t)?;
        Ok((t, Point2::new(uv.x, uv.y)))
    };
    range_solution(handles, [end(ivl.min())?, end(ivl.max())?], dist_to_surface)
}

// ---- SmSPGlobalSolver::LocalSolve --------------------------------------------------------------------

impl<O: SolutionObject> SpGlobalSolver<'_, '_, O> {
    /// `SmSPGlobalSolver::LocalSolve`: solves the point against the Bezier patch of the
    /// surface leaf node `branch[1]` and adds the solutions `[u, v]` kept (inside the
    /// solver's domain and passing the cache's point test) to `base.solutions`.
    /// Patches whose domain misses the solver's, or that are too far from the point
    /// (or, for the normal-based operations, whose normal cone cannot reach it), are
    /// skipped. Returns the request for more subdivision (always false).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without `surface_cache`; `InvalidInput` when the node is
    /// not a patch node of that cache; [`SolidError::Unported`]: `sm_SpLocalSolve`
    /// (`surface.surface_p5`).
    #[allow(clippy::too_many_lines)]
    pub fn local_solve_branch(
        &mut self,
        branch: &crate::geom::global_solver::Branch,
    ) -> Result<bool> {
        let k = self.kernel;
        // locals
        let point_node = *self.base.branch_node(branch, 0)?;
        let (surface_id, surface_node) = self.base.branch_entry(branch, 1)?;
        let surface_node = *surface_node;
        let cache = self.surface_cache.ok_or_else(|| {
            SolidError::surface(
                OP_SP,
                SurfaceFailure::SolverWithout {
                    part: SolverPart::SurfaceCache,
                },
            )
        })?;
        let patch = cache.patch(surface_id)?.clone();
        let test_pnt = point_node.bbox.min();
        let tree1 = self.base.tree(1)?;

        // If the classification of the node is outside then we can quit here
        let modes = SolveModes::of(cache, self.modes);
        if !is_node_valid(tree1.owner(), cache, modes, &surface_node)? {
            return Ok(false);
        }

        // when BezierPatch is approximate get original Surface else use BezierPatch
        let original = original_surface(tree1, &surface_node)?;
        if Some(original) != cache.surface_handle() {
            return Err(SolidError::invalid_input(
                OP_SP,
                "surface cache does not own the tree's surface",
            ));
        }
        let mut uv_domain = patch.aux.uv_domain;

        // skip nodes whose domains are not in the Solver domain limit
        if uv_domain.are_disjoint(&self.uv_domain, 0.0) {
            return Ok(false);
        }

        // copy patch decomposition continuities, set problem boundaries to
        // DISCONTINUOUS
        let mut u_conts = patch.u_curve_conts;
        let mut v_conts = patch.v_curve_conts;
        if self.uv_domain.min().x >= uv_domain.min().x {
            u_conts[0] = ContinuityType::Discontinuous;
        }
        if self.uv_domain.max().x <= uv_domain.max().x {
            u_conts[1] = ContinuityType::Discontinuous;
        }
        if self.uv_domain.min().y >= uv_domain.min().y {
            v_conts[0] = ContinuityType::Discontinuous;
        }
        if self.uv_domain.max().y <= uv_domain.max().y {
            v_conts[1] = ContinuityType::Discontinuous;
        }

        // Do interval tests and reject if disjoint or adjust if sUVDomain is not
        // completely inside of m_crUVDomain
        if !uv_domain.is_contained_by(&self.uv_domain, EFF_ZERO) {
            // Need to adjust continuities (the status is ignored upstream; as the fork, a
            // branch outside the domain of interest has no answers, WR-663,
            // tangency-labs/smlib 21dcf69)
            match ignored(uv_domain.intersect(&self.uv_domain))? {
                Some(d) => uv_domain = d,
                None => return Ok(false),
            }
            // Check for zero in either domain bound
            if are_same(uv_domain.max().x, uv_domain.min().x)
                || are_same(uv_domain.max().y, uv_domain.min().y)
            {
                // not upstream (#23057): a sliver of the patch is skipped unsolved,
                // not excluded by its enclosure
                self.leaves_solved += 1;
                return Ok(false);
            }
        }

        let op = self.base.operation;
        let tol = self.base.tolerance_3d;

        // skip solving for points too far away to generate a solution (not upstream: a single
        // best minimum culls with at most the margin within which a solution merges into the
        // best, [`GlobalSolver::cull_tolerance`])
        if op == SolverOperation::Minimize || op == SolverOperation::Normalize {
            let mut dist =
                patch.pseudo_box.distance_to_point(test_pnt) - self.base.cull_tolerance();
            if dist < 0.0 {
                dist = 0.0;
            }
            if dist * dist > self.base.best_answer_so_far_sq {
                return Ok(false);
            }
        }

        // skip solving for points too far away for an intersection
        if op == SolverOperation::Intersect && !patch.pseudo_box.contains_point(test_pnt, tol) {
            return Ok(false);
        }

        // assume that we will be solving for SurfacePoints
        let mut solve_for_surface = true;

        // skip solving for SurfacePoints that can't project to surface along surface
        // normals (we can still solve for surfaceBoundary CurvePoints)
        if (op == SolverOperation::Minimize
            || op == SolverOperation::Maximize
            || op == SolverOperation::Normalize)
            && !patch.pseudo_box.contains_point(test_pnt, tol)
        {
            // build a polar box of TestPoint/PseudoBox Vector directions
            let corners = patch.pseudo_box.corners();
            let mut tmp_polar = PolarBox::default();
            for corner in corners {
                if tmp_polar.state() == PolarBoxState::Unbounded {
                    break;
                }
                tmp_polar.add_vector(corner - test_pnt, None);
            }

            // when SurfacePatch/Temp PolarBoxes are disjoint
            if tmp_polar.state() != PolarBoxState::Unbounded
                && tmp_polar.are_disjoint(&cache.polar_box_unstored(k, surface_id)?)
            {
                // no solution possible based on polar box check
                solve_for_surface = false;
            }
        }

        // not upstream (#23057): no enclosure excluded this leaf, and its solve may find
        // nothing, so an empty answer no longer proves that there is no point
        self.leaves_solved += 1;

        // solve
        let solutions = sp_local_solve::<O>(
            k,
            &patch,
            cache.surface(),
            &uv_domain,
            u_conts,
            v_conts,
            test_pnt,
            tol,
            op,
            solve_for_surface,
            modes.process_boundary_curves,
        )?;

        // For every solution, set some solution parameters, and then check whether to
        // keep the point, based on whether it's within the trimmed surface boundaries
        // (i.e., the surface's Face boundaries), if the surface is trimmed.
        let owner0 = self.base.tree(0)?.owner_object()?;
        for found in solutions.as_slice() {
            let mut solution = *found;
            let uv_found = Point2::new(solution.start.param(0)?, solution.start.param(1)?);

            // set solution parameters
            solution.nodes[0] = branch.first().copied().flatten();
            solution.nodes[1] = branch.get(1).copied().flatten();
            solution.num_variables = 2;
            solution.num_objects = 2;
            solution.objects[0] = owner0;
            solution.objects[1] = Some(original);

            // Keep this solution if: Solution Point is within surface->Owner
            // trimBoundaries, or: surface has no owner trimBoundaries, or: Point
            // testing is off.
            if is_point_valid(
                k,
                self.base.tree(1)?.owner(),
                cache,
                modes,
                uv_found,
                None,
                self.face_queries,
            )? {
                let key = if op == SolverOperation::Minimize || op == SolverOperation::Maximize {
                    SortKey::ByValueWithParameter
                } else {
                    SortKey::ByFirstTwoParameters
                };
                // (the status is not checked upstream)
                ignore_status(self.add_sorted_solution(&solution, key, true))?;
            }
        }
        Ok(false)
    }
}

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry8Part15: Sized {
    fn invert_point_near_singularity_for(
        &self,
        k: &Kernel,
        test_pt: Point3,
        uv_domain: &Extent2d,
        uv_guess: Point2,
        tol: f64,
        farthest: bool,
    ) -> Result<SingularityInversion>;
    fn invert_near_singularity_body(
        &self,
        k: &Kernel,
        test_pt: Point3,
        uv_domain: &Extent2d,
        uv_guess: Point2,
        tol: f64,
        farthest: bool,
    ) -> Result<SingularityInversion>;
    #[allow(clippy::too_many_arguments)]
    fn singular_boundary_distance(
        &self,
        k: &Kernel,
        sing_uv: Point2,
        sing_dir: SurfParamType,
        answer: Point2,
        uv_domain: &Extent2d,
        test_pt: Point3,
        tol: f64,
        enclose: &dyn Fn(Point2, Point3) -> Result<Option<(f64, f64)>>,
    ) -> Result<Option<f64>>;
    #[allow(clippy::too_many_arguments)]
    fn drop_to_degen_iso(
        &self,
        k: &Kernel,
        sing_uv: Point2,
        sing_dir: SurfParamType,
        diff_vec: Vec3,
        good_domain: &Extent1d,
        test_pt: Point3,
        tol: f64,
    ) -> Result<(Point2, Point3)>;
}

impl SurfaceInGeometry8Part15 for Surface {
    /// [`Surface::invert_point_near_singularity`] for a closest point (`farthest`
    /// false) or for a maximize (`farthest` true, not upstream): of the drops the
    /// farthest from `test_pt` is kept, and where it is proven nearer than the guess
    /// the guess is kept; either is reported [`TerminationReason::UnableToConverge`]
    /// (the point-solve stepper's `Maximize` ends its iteration at an inversion's
    /// answer; the nearest drop ended goldens `surface_point_solve_p3` `matrix_0105` at
    /// 18192 against the guess's 21900, and the drops minimize along their iso curves,
    /// so nothing here shows that the guess or a drop is a maximum).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::invert_point_near_singularity`]; with `farthest`, no
    /// refusal for the distance.
    fn invert_point_near_singularity_for(
        &self,
        k: &Kernel,
        test_pt: Point3,
        uv_domain: &Extent2d,
        uv_guess: Point2,
        tol: f64,
        farthest: bool,
    ) -> Result<SingularityInversion> {
        self.invert_near_singularity_body(k, test_pt, uv_domain, uv_guess, tol, farthest)
    }

    /// [`Surface::invert_point_near_singularity_for`]'s work.
    fn invert_near_singularity_body(
        &self,
        k: &Kernel,
        test_pt: Point3,
        uv_domain: &Extent2d,
        uv_guess: Point2,
        tol: f64,
        farthest: bool,
    ) -> Result<SingularityInversion> {
        let reason = TerminationReason::FoundAnswerConverged;

        // (the statuses SMLib drops here are passed on, as the fork does, WR-663,
        // tangency-labs/smlib 21dcf69)
        let (srf_pt, su, sv) = self.evaluate_1st_derivatives(k, uv_guess, false, false)?;
        if srf_pt.closer_than(tol, test_pt) {
            return Ok(SingularityInversion {
                uv: uv_guess,
                reason,
            });
        }

        let sing_dir;
        let degen_param; // the one that doesn't move the point
        let good_param; // the one leaving the singularity
        let good_domain;
        let mut sing_uv = Point2::UNDEF;

        if su.length_squared() < sv.length_squared() {
            sing_dir = SurfParamType::U;
            degen_param = uv_guess.x;
            good_param = uv_guess.y;
            good_domain = uv_domain.v_interval();
            sing_uv.x = degen_param;
            sing_uv.y = if good_param < good_domain.mid() {
                good_domain.min()
            } else {
                good_domain.max()
            };
        } else {
            sing_dir = SurfParamType::V;
            degen_param = uv_guess.y;
            good_param = uv_guess.x;
            good_domain = uv_domain.u_interval();
            sing_uv.x = if good_param < good_domain.mid() {
                good_domain.min()
            } else {
                good_domain.max()
            };
            sing_uv.y = degen_param;
        }

        // test crTestPt/SurfaceNormal(sSingUV) dist against dTol (status ignored)
        let on_normal = ignored(is_point_on_normal(
            k,
            self,
            Some(uv_domain),
            sing_uv,
            test_pt,
            None,
            tol,
        ))?;

        // Don't trust this routine's bIsSolution alone: near a singularity, it might
        // return true when it's not (because of dotting with a near-zero deriv).
        // Call it good only if the distance is also small.
        if let Some(n) = on_normal {
            if n.good_point && (n.drop_to_surf < tol || n.drop_to_surf <= EFF_ZERO) {
                return Ok(SingularityInversion {
                    uv: sing_uv,
                    reason,
                });
            }
        }

        // Ok, neither the guess uv nor the pole is a solution. Find the degenerate
        // param, at the pole, where the non-degenerate tangent points towards the
        // test point.
        let pole_pt = self.evaluate_point(k, sing_uv)?;
        let diff_vec = test_pt - pole_pt; // we know this isn't zero.
        let (degen, roots) =
            self.degen_param_search(k, sing_uv, diff_vec, true, sing_dir, tol, true)?;
        // (not upstream) The rounding of this surface's point evaluation: where it has
        // no bound ([`point_rounding`]), no distance comparison below can be proven, and
        // the inversion is upstream's (the search's answer, its drop, no refusal).
        let bounded = point_rounding(k, self, uv_guess)?.is_some();
        // (not upstream) The degenerate parameters to drop onto: the search's answer,
        // then every parameter where upstream's search solve reports found from one of
        // its starts. The iso curve through the closest point is the most aligned one
        // only where the boundary is a collapsed pole; where it is not collapsed, or the
        // alignment is flat along it, a less aligned iso curve can pass nearer the test
        // point (goldens `surface_p8` gen1651, gen1460). The nearest drop is kept, the
        // search's answer unless another is proven nearer; upstream drops onto the
        // search's answer only.
        let mut degen_params: Vec<f64> = Vec::new();
        if degen.converged {
            degen_params.push(if sing_dir == SurfParamType::U {
                degen.uv.x
            } else {
                degen.uv.y
            });
        }
        if bounded {
            for r in roots {
                if !degen_params.contains(&r) {
                    degen_params.push(r);
                }
            }
        }
        if degen_params.is_empty() {
            // Probably out of bounds (SM_TR_OUT_OF_BOUNDS / SM_TR_UNABLE_TO_CONVERGE).
            return Err(SolidError::surface(
                OP_INVERT,
                SurfaceFailure::DegenerateParameterNotFound,
            ));
        }

        // (not upstream) The enclosure of the true distance from `test_pt` to the
        // surface's point at `at`, whose evaluation is `pt`: the computed distance's own
        // rounding ([`certified::distance`]) and the evaluation's ([`point_rounding`]);
        // `None` where the evaluation has no bound or a number is not finite.
        let enclose = |at: Point2, pt: Point3| -> Result<Option<(f64, f64)>> {
            let d = certified::distance(pt, test_pt);
            let Some(e) = point_rounding(k, self, at)? else {
                return Ok(None);
            };
            let reach = d.bound + e;
            let lo = certified::next_down(d.value - reach);
            let hi = certified::next_up(d.value + reach);
            Ok((lo.is_finite() && hi.is_finite()).then_some((lo, hi)))
        };

        // (each kept: the parameters and the enclosure of its distance)
        let mut kept: Option<(Point2, Option<(f64, f64)>)> = None;
        let mut first_err = None;
        for param in degen_params {
            sing_uv = if sing_dir == SurfParamType::U {
                Point2::new(param, sing_uv.y)
            } else {
                Point2::new(sing_uv.x, param)
            };
            // (a failing drop drops that parameter; with none left, the first failure
            // is returned, as upstream returns its one drop's)
            let dropped =
                self.drop_to_degen_iso(k, sing_uv, sing_dir, diff_vec, &good_domain, test_pt, tol);
            let (uv, found_pt) = match dropped {
                Ok(v) => v,
                Err(e)
                    if e.is_unported_or_cancelled()
                        || matches!(e, SolidError::PreparationRequired { .. }) =>
                {
                    return Err(e)
                }
                Err(e) => {
                    first_err.get_or_insert(e);
                    continue;
                }
            };
            // (a later drop replaces the kept one only where it is proven nearer (for a
            // maximize, farther): its enclosure wholly below (above) the kept one's, so
            // drops equally near within the rounding keep the search's answer; one
            // without an enclosure replaces nothing, and is replaced by any with one)
            let d = enclose(uv, found_pt)?;
            let replaces = match (&kept, d) {
                (None, _) | (Some((_, None)), Some(_)) => true,
                (Some((_, Some((klo, khi)))), Some((lo, hi))) => {
                    if farthest {
                        lo > *khi
                    } else {
                        hi < *klo
                    }
                }
                (Some(_), None) => false,
            };
            if replaces {
                kept = Some((uv, d));
            }
        }
        let Some((uv, found_d)) = kept else {
            return Err(first_err.unwrap_or_else(|| {
                SolidError::surface(
                    OP_INVERT,
                    SurfaceFailure::Defect {
                        why: "no drop was kept and none failed, though there is at least one \
                              degenerate parameter and each one's drop is kept or fails",
                    },
                )
            }));
        };
        if !bounded {
            return Ok(SingularityInversion { uv, reason });
        }

        // (not upstream) The answer and the guess compared, each distance enclosed with
        // its evaluation's rounding: the guess's own point (a pole, where every
        // degenerate parameter gives the same point) differs from the answer's only by
        // that rounding, which no comparison below can mistake for a distance. A
        // distance without an enclosure is refused, never compared: one that is not a
        // number, or one at a point past a rational net's knots, where the evaluation's
        // rounding has no bound ([`point_rounding`]; the guess's is bounded here).
        let (Some((found_lo, found_hi)), Some((guess_lo, guess_hi))) =
            (found_d, enclose(uv_guess, srf_pt)?)
        else {
            return Err(SolidError::surface(
                OP_INVERT,
                SurfaceFailure::DistanceNotEnclosed,
            ));
        };
        // (not upstream) For a maximize the guess is kept where the drop kept is proven
        // nearer the test point than it: the stepper ends its iteration at the answer,
        // and stepping on from the guess ends nearer still (goldens
        // `surface_point_solve_p3` matrix_0105: the one drop 18192 away, the guess
        // 21900; matrix_0822 and matrix_0957 end at 0.591 and 0.619 when stepping on).
        // The drops minimize along their iso curves, so nothing here shows that the
        // guess or the farthest drop is a maximum: either is reported unconverged.
        if farthest {
            let uv = if found_hi < guess_lo { uv_guess } else { uv };
            return Ok(SingularityInversion {
                uv,
                reason: TerminationReason::UnableToConverge,
            });
        }
        // (not upstream) The answer is the closest point only if it is not farther from
        // the test point than the guess: one proven farther is not an answer. The method
        // assumes the boundary at `sSingUV` is a pole; where it is not collapsed, the
        // iso curve at the degenerate parameter can lie far from the test point (goldens
        // `surface_p8` gen1191: 35505.9 away, the guess 1395.2), and upstream reports it
        // found.
        if found_lo > guess_hi {
            return Err(SolidError::surface(
                OP_INVERT,
                SurfaceFailure::FartherThanGuess {
                    found: found_lo,
                    guess: guess_hi,
                },
            ));
        }
        // (not upstream) The pole assumption checked: the boundary at `sSingUV` is a
        // pole only if every point of it is the same point. The test point is dropped
        // onto that boundary (the iso curve at the boundary's good parameter, over the
        // uv domain's degenerate interval, from the answer's degenerate parameter), and
        // an answer farther than a boundary point proven nearer is not the closest
        // point (goldens `surface_p8` gen1191: the answer 1163.2 from the test point,
        // the boundary `u = 1` within 9.4 of it, upstream's search found). A failing
        // drop or an enclosure that does not exist proves nothing, and refuses nothing.
        if let Some(near_hi) = self.singular_boundary_distance(
            k, sing_uv, sing_dir, uv, uv_domain, test_pt, tol, &enclose,
        )? {
            if near_hi < found_lo {
                return Err(SolidError::surface(
                    OP_INVERT,
                    SurfaceFailure::SingularBoundaryNotPole {
                        boundary: near_hi,
                        found: found_lo,
                    },
                ));
            }
        }
        Ok(SingularityInversion { uv, reason })
    }

    /// The upper end of the enclosed distance from `test_pt` to the nearest point found
    /// on the singular boundary through `sing_uv` (not upstream, WR-57): `test_pt`
    /// dropped onto the iso curve at `sing_uv`'s good parameter (the boundary along
    /// `sing_dir`), over `uv_domain`'s interval in `sing_dir`, from `answer`'s
    /// parameter in it. `None` where the iso curve, the drop or the evaluation fails,
    /// the boundary point is not inside `uv_domain`, or the distance has no enclosure
    /// (`enclose`, the caller's).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`], cancellation and preparation errors only; any other
    /// failure gives `None`.
    #[allow(clippy::too_many_arguments)]
    fn singular_boundary_distance(
        &self,
        k: &Kernel,
        sing_uv: Point2,
        sing_dir: SurfParamType,
        answer: Point2,
        uv_domain: &Extent2d,
        test_pt: Point3,
        tol: f64,
        enclose: &dyn Fn(Point2, Point3) -> Result<Option<(f64, f64)>>,
    ) -> Result<Option<f64>> {
        let passes = |e: &SolidError| {
            e.is_unported_or_cancelled() || matches!(e, SolidError::PreparationRequired { .. })
        };
        let (boundary_dir, boundary_param, degen_domain, guess) = if sing_dir == SurfParamType::U {
            (
                SurfParamType::V,
                sing_uv.y,
                uv_domain.u_interval(),
                answer.x,
            )
        } else {
            (
                SurfParamType::U,
                sing_uv.x,
                uv_domain.v_interval(),
                answer.y,
            )
        };
        let mut boundary = match self.create_iso_parametric_curve(
            k,
            boundary_dir,
            boundary_param,
            tol,
            None,
            false,
        ) {
            Ok(iso) => iso.curve,
            Err(e) if passes(&e) => return Err(e),
            Err(_) => return Ok(None),
        };
        enable_out_of_bounds(&mut boundary);
        let dropped = match boundary.drop_point(
            k,
            &degen_domain,
            test_pt,
            None,
            tol,
            Some(degen_domain.clamp_value(guess)),
            SolverOperation::Minimize,
        ) {
            Ok(d) => d,
            Err(e) if passes(&e) => return Err(e),
            Err(_) => return Ok(None),
        };
        let t = dropped.parameter;
        if !t.is_finite() {
            return Ok(None);
        }
        let at = if sing_dir == SurfParamType::U {
            Point2::new(t, boundary_param)
        } else {
            Point2::new(boundary_param, t)
        };
        // (a point of the surface only inside its uv domain: the drop runs out of bounds)
        if !(at.x.is_finite() && at.y.is_finite() && uv_domain.contains_point(at, 0.0)) {
            return Ok(None);
        }
        let pt = match self.evaluate_point(k, at) {
            Ok(p) => p,
            Err(e) if passes(&e) => return Err(e),
            Err(_) => return Ok(None),
        };
        Ok(enclose(at, pt)?.map(|(_, hi)| hi))
    }

    /// The drop of `InvertPointNearSingularity` onto the iso curve at the degenerate
    /// parameter of `sing_uv` (singular in `sing_dir`): the parameters of the dropped
    /// point and the point. `diff_vec` is the test point's offset from the pole, which
    /// with the surviving derivative at `sing_uv` gives the drop's guess.
    ///
    /// # Errors
    ///
    /// Those of iso curve creation, the evaluations and the curve drop.
    #[allow(clippy::too_many_arguments)]
    fn drop_to_degen_iso(
        &self,
        k: &Kernel,
        sing_uv: Point2,
        sing_dir: SurfParamType,
        diff_vec: Vec3,
        good_domain: &Extent1d,
        test_pt: Point3,
        tol: f64,
    ) -> Result<(Point2, Point3)> {
        // Now find the non-degenerate param: drop to iso-curve.
        let degen_param = if sing_dir == SurfParamType::U {
            sing_uv.x
        } else {
            sing_uv.y
        };
        // (CreateIsoParametricCurve with the tolerance dTol, status checked)
        let mut iso_curve = self
            .create_iso_parametric_curve(k, sing_dir, degen_param, tol, None, false)?
            .curve;
        enable_out_of_bounds(&mut iso_curve);

        // Get a guess param. First re-evaluate at the param that's going in the right
        // direction.
        let (_, su, sv) = self.evaluate_1st_derivatives(k, sing_uv, false, false)?;
        let good_deriv = if sing_dir == SurfParamType::U { sv } else { su };
        let mut guess_t = diff_vec.dot(good_deriv) / good_deriv.dot(good_deriv);
        guess_t = good_domain.clamp_value(guess_t);

        // same-point tol for close solutions
        let dropped = iso_curve.drop_point(
            k,
            good_domain,
            test_pt,
            None,
            tol,
            Some(guess_t),
            SolverOperation::Minimize,
        )?;
        // DropPoint always writes rdDroppedParameter (initialised to 0.0), used as is
        let good_param = dropped.parameter;

        let uv = if sing_dir == SurfParamType::U {
            Point2::new(degen_param, good_param)
        } else {
            Point2::new(good_param, degen_param)
        };
        Ok((uv, self.evaluate_point(k, uv)?))
    }
}

/// A bound on `|computed - exact|` of [`Surface::evaluate_point`] at `uv` (not upstream,
/// WR-57), for the kinds whose point is their NURB's (`N_SrfEvalPt` on a B-spline,
/// ball patch, sphere, torus, surface of revolution or of extrusion); `None` for any
/// other kind (their evaluations are their own), a power-basis form, a net that is not
/// finite or has a weight that is not positive, and a rational net evaluated past its
/// knots (where its weight sum is not bounded below).
///
/// The bound is derived from the net, not the point (Higham, *Accuracy and Stability of
/// Numerical Algorithms*, 2nd ed., section 3.1, the standard model): `N_SrfEvalPt` takes
/// each homogeneous coordinate through the Cox-de Boor recurrence (`p` levels in u,
/// `q` in v, each a difference, a sum, a quotient, two products and a sum) and two
/// blending sums of `p + 1` and `q + 1` terms, so it is within `gamma(8 (p + q + 2))` of
/// `sum |N_i| |N_j| |P_ij|`. Inside the knots the basis is non-negative and sums to 1, so
/// that is at most the net's largest coordinate; past them (an out-of-bounds
/// evaluation continues the end span `[a, b]` as a polynomial) each recurrence level
/// grows `sum |N|` by at most `1 + 2 d / (b - a)` at a distance `d` past the span, as
/// [`extrapolation`] counts. A rational net's weight sum carries the same relative
/// error, and dividing by it (at least the smallest weight inside the knots) adds
/// `2 g m W / (w - g W)` (`m` the largest Euclidean coordinate, `W`, `w` the largest and
/// smallest weights) and two roundings. The coordinate bound times 2 (above `sqrt 3`,
/// with room for the bound's own rounding) bounds the point.
pub fn point_rounding(k: &Kernel, surface: &Surface, uv: Point2) -> Result<Option<f64>> {
    Ok(evaluation_net(k, surface)?.and_then(|net| net_point_rounding(&net, uv)))
}

/// The B-spline net whose evaluation is [`Surface::evaluate`]'s for `surface` (WR-57):
/// a B-spline's own, a ball patch's, a sphere's, torus's or surface of revolution's
/// NURB and a surface of extrusion's; `None` for every other kind (their evaluations
/// are their own).
pub(crate) fn evaluation_net<'s>(
    k: &Kernel,
    surface: &'s Surface,
) -> Result<Option<Cow<'s, BSplineSurface>>> {
    Ok(Some(match surface.kind_with_nurb(k)? {
        SurfaceKind::BSpline(s) => Cow::Borrowed(s),
        SurfaceKind::BallPatch(s) => Cow::Borrowed(s.net()),
        SurfaceKind::SurfOfRevolution(_) | SurfaceKind::Sphere(_) | SurfaceKind::Torus(_) => {
            Cow::Borrowed(surface.analytic_base_with_nurb(k)?)
        }
        SurfaceKind::SurfOfExtrusion(_) => surface.extrusion_base_with_nurb(k)?,
        _ => return Ok(None),
    }))
}
