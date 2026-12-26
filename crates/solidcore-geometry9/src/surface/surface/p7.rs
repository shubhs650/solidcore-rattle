// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p7` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p7::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p7::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p7::*;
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

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part14: Sized {
    fn is_planar(&self, k: &Kernel, tol_3d: f64) -> Result<Planar>;
    fn flat_corners(
        &self,
        k: &Kernel,
        angle_tol_deg: f64,
        want_points: bool,
    ) -> Result<FlatCorners>;
    #[allow(clippy::too_many_arguments)]
    fn global_point_solve_0<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        uv_domain: &Extent2d,
        op: SolverOperation,
        test_point: Point3,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<SolutionArray<O>>;
    fn global_curve_solve<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
    ) -> Result<SolutionArray<O>>;
    fn global_curve_solve_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
        context: &mut dyn SurfaceSolveContext<O>,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    fn global_curve_solve_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
        context: Option<&mut dyn SurfaceSolveContext<O>>,
    ) -> Result<SolutionArray<O>>;
    fn global_surface_solve<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
    ) -> Result<SolutionArray<O>>;
    fn global_surface_solve_with<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
    ) -> Result<(SolutionArray<O>, Vec<SolutionNodes>)>;
    fn global_surface_solve_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
        context: &mut dyn SurfaceSolveContext<O>,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    fn global_surface_solve_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
        context: Option<&mut dyn SurfaceSolveContext<O>>,
    ) -> Result<(SolutionArray<O>, Vec<SolutionNodes>)>;
}

impl SurfaceInGeometry9Part14 for Surface {
    /// Whether the surface is planar within `tol_3d`, with a plane point, unit normal
    /// and the largest deviation seen (`IsPlanar`, virtual): a plane always is; the
    /// others test the pseudo box of `CalculateBoundingBox` over the natural domain,
    /// not expanded by the zone tolerance.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the bounding box (the base
    /// `SmSurface::CalculateBoundingBox` of a curve-bounded surface); `Unported` errors
    /// of an offset surface's bounding box (its other failures are ignored, as
    /// upstream).
    fn is_planar(&self, k: &Kernel, tol_3d: f64) -> Result<Planar> {
        // the unpadded box: the zone-tolerance padding made flat surfaces fail small
        // tolerances
        match self.kind_with_nurb(k)? {
            SurfaceKind::Plane(p) => {
                let (point, normal, deviation) = p.is_planar();
                Ok(Planar {
                    is_planar: true,
                    point,
                    normal,
                    deviation,
                })
            }
            SurfaceKind::BSpline(s) => {
                Ok(planar_of(k, s, &self.natural_uv_domain_with_nurb(k)?)?.is_planar(tol_3d))
            }
            SurfaceKind::BallPatch(s) => {
                Ok(planar_of(k, s.net(), &self.natural_uv_domain_with_nurb(k)?)?.is_planar(tol_3d))
            }
            // SmSurface::IsPlanar on the blend's own (virtual) CalculateBoundingBox: the
            // net's pseudo box grown by the bound; a box that fails is not planar (the
            // fork's IsPlanar, the only one a blend meets)
            SurfaceKind::ProceduralBlend(pb) => {
                let req = BoundingBoxRequest {
                    normal: false,
                    pseudo: true,
                    polar: false,
                    pseudo_guess: None,
                    polar_guess: None,
                    expand_by_zone_tol: false,
                    expand_tolerance: None,
                };
                let domain = self.natural_uv_domain_with_nurb(k)?;
                let boxed = ignored(pb.calculate_bounding_box(k, &domain, &req, self))?
                    .and_then(|b| b.pseudo);
                let shown = boxed.is_some();
                let mut planar = boxed.unwrap_or_else(PseudoBox::new).is_planar(tol_3d);
                if !shown {
                    planar.is_planar = false;
                }
                Ok(planar)
            }
            // SmSurfOfRevolution (and SmCone, SmSphere, SmTorus) inherit
            // SmBSplineSurface::CalculateBoundingBox
            SurfaceKind::Cone(s) => {
                Ok(
                    planar_of(k, s.rev().base(), &self.natural_uv_domain_with_nurb(k)?)?
                        .is_planar(tol_3d),
                )
            }
            SurfaceKind::Sphere(s) => {
                Ok(
                    planar_of(k, s.base().base(), &self.natural_uv_domain_with_nurb(k)?)?
                        .is_planar(tol_3d),
                )
            }
            SurfaceKind::Torus(s) => {
                Ok(
                    planar_of(k, s.base().base(), &self.natural_uv_domain_with_nurb(k)?)?
                        .is_planar(tol_3d),
                )
            }
            SurfaceKind::SurfOfRevolution(s) => {
                Ok(
                    planar_of(k, s.base(), &self.natural_uv_domain_with_nurb(k)?)?
                        .is_planar(tol_3d),
                )
            }
            // (and SmSurfOfExtrusion)
            // (`CalculateBoundingBox`'s `GetOrCreateGwNurbPointer` makes a recognised
            // extrusion's NURB)
            SurfaceKind::SurfOfExtrusion(s) => {
                let base = s.base_with_nurb(k)?;
                Ok(planar_of(k, &base, &self.natural_uv_domain_with_nurb(k)?)?.is_planar(tol_3d))
            }
            // SmSurface body: use the virtual box and ignore ordinary failures,
            // which leave the default pseudo box. The kernel is available here.
            SurfaceKind::OffsetSurface(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::SrfInVolume(_) => {
                let pseudo = ignored(self.calculate_bounding_box(
                    k,
                    &self.natural_uv_domain_with_nurb(k)?,
                    [false, true, false],
                    false,
                ))?;
                // a surface that cannot be boxed is not shown planar, as the fork
                // (tangency-labs/smlib 21dcf69)
                let not_shown = pseudo.is_none();
                let pseudo = pseudo
                    .and_then(|b| b.pseudo_box)
                    .unwrap_or_else(PseudoBox::new);
                let mut planar = pseudo.is_planar(tol_3d);
                if not_shown {
                    planar.is_planar = false;
                }
                Ok(planar)
            }
        }
    }

    /// The flat corners of the natural domain within `angle_tol_deg` and, when
    /// `want_points`, their positions (`GetFlatCorners`; upstream's default angle is
    /// `SM_EFF_ZERO_DEG`).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::is_flat_corner`].
    fn flat_corners(
        &self,
        k: &Kernel,
        angle_tol_deg: f64,
        want_points: bool,
    ) -> Result<FlatCorners> {
        // init output
        let mut points = want_points.then_some([Vec3::UNDEF; 4]);

        // locals
        let d = self.natural_uv_domain_with_nurb(k)?;
        let corners = [
            Point2::new(d.u_min(), d.v_min()),
            Point2::new(d.u_min(), d.v_max()),
            Point2::new(d.u_max(), d.v_min()),
            Point2::new(d.u_max(), d.v_max()),
        ];

        // check each corner
        let mut rtn = 0u32;
        for (c, bit) in corners.iter().zip(FLAT_CORNER_BITS) {
            if self.is_flat_corner(k, *c, angle_tol_deg)? {
                rtn |= bit;
            }
        }

        // optional output: each bit is tested (WR-384; upstream masks the return value
        // while testing, `if (lRtn &= bit)`, so it loses every other corner)
        if let Some(pts) = points.as_mut() {
            for ((c, bit), p) in corners.iter().zip(FLAT_CORNER_BITS).zip(pts.iter_mut()) {
                if rtn & bit != 0 {
                    if let Some(v) = ignored(self.evaluate_point(k, *c))? {
                        *p = v;
                    }
                }
            }
        }

        Ok(FlatCorners { flags: rtn, points })
    }

    /// The extrema of the distance from `test_point` to the surface over `uv_domain`
    /// (`GlobalPointSolve_0`, the original global point solve over the surface
    /// cache's decomposition tree). `surface` is this surface's handle in the
    /// solutions' objects and the cache's owner.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for `AtDistance` without a target distance, or when the
    /// surface cache or its tree cannot be built; those of the solve
    /// ([`SpGlobalSolver::local_solve_branch`]).
    #[allow(clippy::too_many_arguments)]
    fn global_point_solve_0<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: O,
        uv_domain: &Extent2d,
        op: SolverOperation,
        test_point: Point3,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        requested: SolutionRequested,
    ) -> Result<SolutionArray<O>> {
        self.global_point_solve_0_in(
            k,
            surface,
            None,
            None,
            false,
            uv_domain,
            op,
            test_point,
            distance_tolerance,
            opt_target_distance,
            requested,
        )
    }

    /// The global curve/surface solve over `uv_domain` and the curve's `interval`
    /// (`GlobalCurveSolve`: minimize, maximize, signed directed minimize, normalize):
    /// the solutions `[t, u, v]`, naming `handles` (the curve's, this surface's: the
    /// owners of their cache trees; upstream `&crCurve`, `this`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` when a cache cannot be built or has no tree, or for
    /// [`SolverOperation::AtDistance`] without a target; those of the solve (`SER`):
    /// the leaf solve of unit `surface.surface_p11`
    /// ([`super::p1::CsGlobalSolver::local_solve_branch`]).
    fn global_curve_solve<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
    ) -> Result<SolutionArray<O>> {
        self.global_curve_solve_in(
            k,
            uv_domain,
            curve,
            interval,
            op,
            distance_tolerance,
            opt_target_distance,
            opt_vectors,
            requested,
            handles,
            None,
        )
    }

    /// [`Surface::global_curve_solve`] of a face's surface by a caller that holds the
    /// face: `context` makes the surface's cache (`smsurf_GetSurfaceCache`, the face's
    /// trimmed cache) from the surface's handle, and its face queries serve the leaf
    /// solve's trim tests.
    ///
    /// # Errors
    ///
    /// As [`Surface::global_curve_solve`], and those of the context's cache
    /// preparation.
    fn global_curve_solve_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
        context: &mut dyn SurfaceSolveContext<O>,
    ) -> Result<SolutionArray<O>> {
        self.global_curve_solve_in(
            k,
            uv_domain,
            curve,
            interval,
            op,
            distance_tolerance,
            opt_target_distance,
            opt_vectors,
            requested,
            handles,
            Some(context),
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn global_curve_solve_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
        mut context: Option<&mut dyn SurfaceSolveContext<O>>,
    ) -> Result<SolutionArray<O>> {
        // get target cache locals (NER: a cache that cannot be built or has no tree)
        let surface_cache = match &mut context {
            Some(context) => solve_surface_cache_with(k, self, handles[1], &mut **context)?,
            None => solve_surface_cache(k, self, handles[1])?,
        };
        let surface_tree = surface_cache.tree().ok_or_else(|| {
            Failure::new(
                OP_SOLVE,
                SurfaceFailure::Defect {
                    why: "the solve's surface cache has no tree, but it is returned only after GetTree built one",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        let curve_cache = match crate::curve::curve::p5::make_curve_cache::<O>(k, curve, handles[0])
        {
            Ok(c) => c,
            Err(e)
                if e.is_unported_or_cancelled()
                    || matches!(e, SolidError::PreparationRequired { .. }) =>
            {
                return Err(e);
            }
            Err(e) => return Err(chained(OP_SOLVE, SurfaceFailure::CurveCacheNotBuilt, e)),
        };
        let curve_tree = curve_cache
            .tree()
            .ok_or_else(|| SolidError::surface(OP_SOLVE, SurfaceFailure::CurveCacheTreeNotBuilt))?;

        // instance the solver (the leaf solve reads the curve and the surface cache)
        let mut gs = super::p1::CsGlobalSolver::new(
            k,
            curve_tree,
            surface_tree,
            Some(self),
            *interval,
            *uv_domain,
        );
        gs.curve = Some(curve);
        gs.surface_cache = Some(&surface_cache);
        if let Some(context) = context.as_deref() {
            gs.face_queries = context.face_queries();
        }
        let domain = self.natural_uv_domain_with_nurb(k)?;
        gs.operands = Some(SolveOperands {
            operands: [
                handles[0].map(|h| (h, OperandDomain::Curve(curve.natural_interval()))),
                handles[1].map(|h| (h, OperandDomain::Surface(domain))),
            ],
        });

        let best = pair_solve_best_answer_sq(op, opt_target_distance, false)?;
        if op == SolverOperation::AtDistance {
            if let Some(t) = opt_target_distance {
                gs.base.set_at_distance(t);
            }
        }

        // pass call along to GlobalSolver (SER: checked)
        let mut solutions = SolutionArray::new();
        gs.solve_it(
            &SolveRequest {
                operation: op,
                solution_requested: requested,
                tolerance_3d: distance_tolerance,
                best_answer_so_far_sq: best,
                opt_vectors,
            },
            &mut solutions,
        )?;
        Ok(solutions)
    }

    /// The global surface/surface solve (`GlobalSurfaceSolve`: minimize, maximize,
    /// normalize, signed directed minimize/maximize, and intersect for nodes): the
    /// solutions `[u, v, other u, other v]` (for intersect, the node pairs), naming
    /// `handles` (this surface's and the other's: the owners of their cache trees).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` when a cache cannot be built or has no tree, or for
    /// [`SolverOperation::AtDistance`] without a target; those of the solve (`SER`):
    /// the leaf solve of unit `surface.surface_p11`
    /// ([`SsGlobalSolver::local_solve_branch`]).
    fn global_surface_solve<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
    ) -> Result<SolutionArray<O>> {
        Ok(self
            .global_surface_solve_with(
                k,
                uv_domain,
                other,
                other_uv_domain,
                op,
                distance_tolerance,
                opt_target_distance,
                opt_vectors,
                requested,
                handles,
            )?
            .0)
    }

    /// [`Surface::global_surface_solve`], also returning for every solution the boxes
    /// and patch UV domains of its two tree nodes (`m_apNodes[i]->m_sBBox`,
    /// `GetUVDomain()` of their `SmBezierPatch`es; what `SM_SR_NODES` callers read).
    ///
    /// # Errors
    ///
    /// As [`Surface::global_surface_solve`]; `InvalidInput` for a solution node that
    /// is not a patch of its cache.
    fn global_surface_solve_with<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
    ) -> Result<(SolutionArray<O>, Vec<SolutionNodes>)> {
        self.global_surface_solve_in(
            k,
            uv_domain,
            other,
            other_uv_domain,
            op,
            distance_tolerance,
            opt_target_distance,
            opt_vectors,
            requested,
            handles,
            None,
        )
    }

    /// [`Surface::global_surface_solve`] of face surfaces by a caller that holds the
    /// faces: `context` makes each surface's cache (`smsurf_GetSurfaceCache`, the
    /// face's trimmed cache) from its handle, and its face queries serve the leaf
    /// solve's trim tests.
    ///
    /// # Errors
    ///
    /// As [`Surface::global_surface_solve`], and those of the context's cache
    /// preparation.
    fn global_surface_solve_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
        context: &mut dyn SurfaceSolveContext<O>,
    ) -> Result<SolutionArray<O>> {
        Ok(self
            .global_surface_solve_in(
                k,
                uv_domain,
                other,
                other_uv_domain,
                op,
                distance_tolerance,
                opt_target_distance,
                opt_vectors,
                requested,
                handles,
                Some(context),
            )?
            .0)
    }

    #[allow(clippy::too_many_arguments)]
    fn global_surface_solve_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        op: SolverOperation,
        distance_tolerance: f64,
        opt_target_distance: Option<f64>,
        opt_vectors: &[Vec3],
        requested: SolutionRequested,
        handles: [Option<O>; 2],
        mut context: Option<&mut dyn SurfaceSolveContext<O>>,
    ) -> Result<(SolutionArray<O>, Vec<SolutionNodes>)> {
        // both surface caches and trees (NER)
        let (cache1, cache2) = match &mut context {
            Some(context) => {
                let cache1 = solve_surface_cache_with(k, self, handles[0], &mut **context)?;
                (
                    cache1,
                    solve_surface_cache_with(k, other, handles[1], &mut **context)?,
                )
            }
            None => (
                solve_surface_cache(k, self, handles[0])?,
                solve_surface_cache(k, other, handles[1])?,
            ),
        };
        let tree1 = cache1.tree().ok_or_else(|| {
            Failure::new(
                OP_SOLVE,
                SurfaceFailure::Defect {
                    why: "the solve's surface cache has no tree, but it is returned only after GetTree built one",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        let tree2 = cache2.tree().ok_or_else(|| {
            Failure::new(
                OP_SOLVE,
                SurfaceFailure::Defect {
                    why: "the solve's surface cache has no tree, but it is returned only after GetTree built one",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;

        let mut gs = SsGlobalSolver::new(
            tree1,
            tree2,
            [Some(self), Some(other)],
            *uv_domain,
            *other_uv_domain,
            k,
        );
        gs.caches = [Some(&cache1), Some(&cache2)];
        if let Some(context) = context.as_deref() {
            gs.face_queries = context.face_queries();
        }
        let (domain, other_domain) = (
            self.natural_uv_domain_with_nurb(k)?,
            other.natural_uv_domain_with_nurb(k)?,
        );
        gs.operands = Some(SolveOperands {
            operands: [
                handles[0].map(|h| (h, OperandDomain::Surface(domain))),
                handles[1].map(|h| (h, OperandDomain::Surface(other_domain))),
            ],
        });

        let best = pair_solve_best_answer_sq(op, opt_target_distance, true)?;
        if op == SolverOperation::AtDistance {
            if let Some(t) = opt_target_distance {
                gs.base.set_at_distance(t);
            }
        }

        // (SER: checked)
        let mut solutions = SolutionArray::new();
        gs.solve_it(
            &SolveRequest {
                operation: op,
                solution_requested: requested,
                tolerance_3d: distance_tolerance,
                best_answer_so_far_sq: best,
                opt_vectors,
            },
            &mut solutions,
        )?;

        let mut nodes = Vec::new();
        for s in solutions.as_slice() {
            let mut bboxes = [crate::geom::extent3d::Extent3d::new(); 2];
            let mut uv_domains = [Extent2d::new(); 2];
            for (i, (tree, cache)) in [(tree1, &cache1), (tree2, &cache2)].into_iter().enumerate() {
                if let (Some(id), Some(b), Some(d)) = (
                    s.nodes.get(i).copied().flatten(),
                    bboxes.get_mut(i),
                    uv_domains.get_mut(i),
                ) {
                    *b = tree.node(id)?.bbox;
                    *d = cache.patch(id)?.aux.uv_domain;
                }
            }
            nodes.push(SolutionNodes { bboxes, uv_domains });
        }
        Ok((solutions, nodes))
    }
}

/// `SmSurface::IsPlanar(tol_3d)` of a B-spline surface (the base body over the
/// `SmBSplineSurface::CalculateBoundingBox` override).
///
/// # Errors
///
/// [`SolidError::Unported`] from the bounding box.
pub fn b_spline_is_planar(k: &Kernel, s: &BSplineSurface, tol_3d: f64) -> Result<Planar> {
    Ok(planar_of(k, s, &s.natural_uv_domain())?.is_planar(tol_3d))
}

/// The pseudo box of a B-spline surface over `uv_domain`, not expanded by the zone
/// tolerance; a failed box is the default box, as upstream ignores the status.
fn planar_of(k: &Kernel, s: &BSplineSurface, uv_domain: &Extent2d) -> Result<PseudoBox> {
    let req = BoundingBoxRequest {
        normal: false,
        pseudo: true,
        polar: false,
        pseudo_guess: None,
        polar_guess: None,
        expand_by_zone_tol: false,
        expand_tolerance: None,
    };
    Ok(ignored(s.calculate_bounding_box(k, uv_domain, &req))?
        .and_then(|b| b.pseudo)
        .unwrap_or_else(PseudoBox::new))
}

/// `smsurf_GetSurfaceCache(surface)` and its `GetTree()` for a global solve (`NER`:
/// a cache that cannot be built or has no tree is `SM_ERR_NULL_POINTER`). The cache
/// is built for the solve (no cache store: unit `surface.surface_p1`'s
/// `CacheMakeOrValidate`); its contents are those of upstream's cached one.
fn solve_surface_cache<O: SolutionObject>(
    k: &Kernel,
    surface: &Surface,
    handle: Option<O>,
) -> Result<SurfaceCache<O>> {
    let mut cache = match super::p1::get_surface_cache(k, surface, handle) {
        Ok(c) => c,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(e) => return Err(chained(OP_SOLVE, SurfaceFailure::SurfaceCacheNotBuilt, e)),
    };
    match cache.get_tree(k) {
        Ok(_) => Ok(cache),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(e) => Err(chained(
            OP_SOLVE,
            SurfaceFailure::SurfaceCacheTreeNotBuilt,
            e,
        )),
    }
}

/// Finite-difference second, third and fourth directional derivatives of the surface
/// along the parameter-space direction `g1` at `uv` (`ComputeHigherOrderDerivs`): a
/// step of `1e-9 * g1`, backwards when the forward step leaves the natural domain.
///
/// # Errors
///
/// Those of `Evaluate1stDerivatives` and of the natural domain (a lazy analytic
/// surface makes its NURB first).
pub fn compute_higher_order_derivs<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
    g1: Vec2,
    want_g3: bool,
    want_g4: bool,
) -> Result<HigherOrderDerivs> {
    // locals
    let domain = surface.natural_uv_domain_with_nurb(k)?;

    // finite difference step - watch for stepping out of surface boundaries
    let mut step = EFF_ZERO_SQRT / 1000.0; // 1.0e-9
    let mut uv1 = uv + step * g1;
    if !domain.contains_point(uv1, 0.0) {
        step = -step;
        uv1 = uv + step * g1;
    }

    // compute 1st derivatives and first directional derivative at target point
    let (_, du, dv) = evaluate_1st_derivatives(k, surface, uv, Side::Left, Side::Left)?;
    let vec = du * g1.x + dv * g1.y;

    // compute 1st derivatives and first directional derivative at finite step point
    let (_, dud, dvd) = evaluate_1st_derivatives(k, surface, uv1, Side::Left, Side::Left)?;
    let vec_d1 = dud * g1.x + dvd * g1.y;

    // finite difference approx to 2nd directional derivative
    let delta_g1 = vec_d1 - vec;
    let g2 = delta_g1 / step;

    let mut out = HigherOrderDerivs {
        g2,
        g3: None,
        g4: None,
    };

    // for 3rd and 4th order directional derivatives
    if want_g3 || want_g4 {
        let uv2 = uv1 + step * g1;
        let (_, dud, dvd) = evaluate_1st_derivatives(k, surface, uv2, Side::Left, Side::Left)?;

        // finite difference approximation to 3rd order directional derivative
        let vec_d2 = dud * g1.x + dvd * g1.y;
        let delta_g1_2 = vec_d1 - vec_d2;
        let delta_g2 = delta_g1_2 - delta_g1;
        if want_g3 {
            out.g3 = Some(delta_g2 / step);
        }

        // get a 4th finite difference point
        let uv3 = uv2 + step * g1;
        let (_, dud, dvd) = evaluate_1st_derivatives(k, surface, uv3, Side::Left, Side::Left)?;

        // finite difference approximation to 4th order directional derivative
        let vec_d3 = dud * g1.x + dvd * g1.y;
        let delta_g1_3 = vec_d2 - vec_d3;
        let delta_g2_2 = delta_g1_3 - delta_g1_2;
        let delta_g3 = delta_g2_2 - delta_g2;
        if want_g4 {
            out.g4 = Some(delta_g3 / step);
        }
    }

    Ok(out)
}

/// The unit directional derivative at `uv` towards the middle of the natural domain
/// (`ComputeInwardVector`).
///
/// # Errors
///
/// Those of `Evaluate1stDerivatives` and of the natural domain (a lazy analytic
/// surface makes its NURB first); the status of `Unitize` for a zero result.
pub fn compute_inward_vector<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
) -> Result<Vec3> {
    // Surface eval
    let (_, du, dv) = evaluate_1st_derivatives(k, surface, uv, Side::Left, Side::Left)?;

    // towards midPoint UV vec
    let mid_uv = surface.natural_uv_domain_with_nurb(k)?.evaluate(0.5, 0.5);
    let dir_uv = mid_uv - uv;
    // (status ignored upstream; passed on as the fork does, WR-663,
    // tangency-labs/smlib 21dcf69)
    let dir_uv = dir_uv.unitize()?;

    // directional derivative
    let inward = dir_uv.x * du + dir_uv.y * dv;
    inward.unitize()
}

/// Whether the surface point at `uv` and the curve point at `parameter` are a
/// converged curve/surface extremum (`sm_PassSCConvergenceTest`): the displacement is
/// (numerically) perpendicular to both surface tangents and the curve tangent.
///
/// # Errors
///
/// Only [`SolidError::Unported`] (upstream ignores the evaluation statuses).
pub fn pass_sc_convergence_test<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
    curve: &Curve,
    parameter: f64,
) -> Result<bool> {
    // a point that cannot be evaluated is not shown converged, as the fork (WR-663,
    // tangency-labs/smlib 21dcf69)

    // surface eval
    let mut d = (Vec3::UNDEF, Vec3::UNDEF, Vec3::UNDEF);
    if !eval_1st_keep(k, surface, uv, Side::Left, Side::Left, &mut d)? {
        return Ok(false);
    }
    let (pnt, mut du, mut dv) = d;

    // curve eval
    let mut pv = [Vec3::UNDEF, Vec3::UNDEF];
    match ignored(curve.evaluate(k, parameter, 1, true, true))? {
        Some(v) => {
            for (dst, src) in pv.iter_mut().zip(v) {
                *dst = src;
            }
        }
        None => return Ok(false),
    }
    let [pv0, mut pv1] = pv;

    // curve surface displacement
    let diff = pnt - pv0;
    let scale = 1.0 + pnt.max_dimension();

    if du.dot(diff).abs() > EFF_ZERO * scale
        || dv.dot(diff).abs() > EFF_ZERO * scale
        || pv1.dot(diff).abs() > EFF_ZERO * scale
    {
        // A tangent is converged when the displacement is perpendicular to it within
        // `EFF_ZERO` radians, or when the displacement's length along it is within the
        // coordinates' own rounding (`EFF_ZERO * scale`, the scaled test above but on the unit
        // tangent, so the parametrisation's speed does not count). The second holds where the
        // points are much closer than their size: a circle of radius 10 m 1 mm from a 40 m
        // sheet has its point 1.2e-12 mm off the axis, an angle of 1.2e-12 radians over a 1 mm
        // gap, and its exact minimum was refused (#30901).
        let length = diff.length();
        let unit_diff = diff.unitize_or_z();
        for tangent in [&mut du, &mut dv, &mut pv1] {
            if tangent.length_squared() > EFF_ZERO_SQ {
                *tangent = tangent.unitize_or_z();
                let along = tangent.dot(unit_diff).abs();
                if along > EFF_ZERO && along * length > EFF_ZERO * scale {
                    return Ok(false);
                }
            }
        }
    }
    Ok(true)
}

/// Whether the points at `uv` on `surface` and `uv2` on `surface2` are a converged
/// surface/surface extremum (`sm_PassSSConvergenceTest`).
///
/// # Errors
///
/// Only [`SolidError::Unported`] (upstream ignores the evaluation statuses).
pub fn pass_ss_convergence_test<S1, S2>(
    k: &Kernel,
    surface: &S1,
    uv: Point2,
    surface2: &S2,
    uv2: Point2,
) -> Result<bool>
where
    S1: SurfaceEvaluate + ?Sized,
    S2: SurfaceEvaluate + ?Sized,
{
    // a point that cannot be evaluated is not shown converged, as the fork (WR-663,
    // tangency-labs/smlib 21dcf69)
    let mut d1 = (Vec3::UNDEF, Vec3::UNDEF, Vec3::UNDEF);
    if !eval_1st_keep(k, surface, uv, Side::Left, Side::Left, &mut d1)? {
        return Ok(false);
    }
    let mut d2 = (Vec3::UNDEF, Vec3::UNDEF, Vec3::UNDEF);
    if !eval_1st_keep(k, surface2, uv2, Side::Left, Side::Left, &mut d2)? {
        return Ok(false);
    }
    let (pnt, mut du, mut dv) = d1;
    let (pnt2, mut du2, mut dv2) = d2;
    let mut diff = pnt - pnt2;
    if du.dot(diff).abs() > EFF_ZERO
        || dv.dot(diff).abs() > EFF_ZERO
        || du2.dot(diff).abs() > EFF_ZERO
        || dv2.dot(diff).abs() > EFF_ZERO
    {
        if diff.length_squared() > EFF_ZERO_SQ {
            diff = diff.unitize_or_z();
        }
        for v in [&mut du, &mut dv, &mut du2, &mut dv2] {
            if v.length_squared() > EFF_ZERO_SQ {
                *v = v.unitize_or_z();
                if v.dot(diff).abs() > EFF_ZERO {
                    return Ok(false);
                }
            }
        }
    }
    Ok(true)
}

/// Which side of a seam of `this_surf` a point dropped from a boundary point of
/// `other_surf` should be on (`sm_CheckSeamDrop`): `this_uv` unchanged off seams,
/// moved to the domain boundary whose tangent agrees with the other surface's inward
/// tangent on a seam.
///
/// # Errors
///
/// `SM_ERR` at a pole or for a zero tangent of the other surface;
/// [`SolidError::Unported`] on a seam (`SmSurface::EvaluateSTEP`).
pub fn check_seam_drop<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    this_surf: &Surface,
    this_uv: Point2,
    this_domain: &Extent2d,
    other_surf: &S,
    other_uv: Point2,
    other_domain: &Extent2d,
    location: LocationType,
) -> Result<Point2> {
    if location == LocationType::Pole {
        return Err(SolidError::surface(OP_SEAM, SurfaceFailure::AtPole));
    }

    if location != LocationType::USeam
        && location != LocationType::VSeam
        && location != LocationType::UvSeam
    {
        return Ok(this_uv);
    }

    // pOther point is dropped onto a seam in pThis (evaluated in its STEP
    // parameterisation). Upstream ignores the status: on failure sPtDer keeps its
    // default-constructed (undefined) vectors.
    // (both statuses are passed on, as the fork does, WR-663, tangency-labs/smlib
    // 21dcf69)
    let pt_der = evaluate_step(k, this_surf, this_uv)?;

    let (_, other_u, other_v) =
        evaluate_1st_derivatives(k, other_surf, other_uv, Side::Left, Side::Left)?;

    // Unitize them, so that dot-product comparisons mean direction only.
    let mut other_u = other_u
        .unitize()
        .map_err(|_| SolidError::surface(OP_SEAM, SurfaceFailure::ZeroLengthTangent))?;
    let mut other_v = other_v
        .unitize()
        .map_err(|_| SolidError::surface(OP_SEAM, SurfaceFailure::ZeroLengthTangent))?;

    // Flip directions of the derivatives if they are at the top of their domains.
    if other_uv.x > other_domain.u_interval().mid() {
        other_u = -other_u;
    }
    if other_uv.y > other_domain.v_interval().mid() {
        other_v = -other_v;
    }

    let mut out = this_uv;
    let pick = |this_deriv: Vec3| {
        let dot_u = this_deriv.dot(other_u);
        let dot_v = this_deriv.dot(other_v);
        let other_deriv = if dot_u.abs() > dot_v.abs() {
            other_u
        } else {
            other_v
        };
        this_deriv.dot(other_deriv) > 0.0
    };

    if location == LocationType::USeam || location == LocationType::UvSeam {
        // Closed in U: get our u-deriv
        out.x = if pick(at(&pt_der, 1, 0)?) {
            this_domain.min().x
        } else {
            this_domain.max().x
        };
    }

    if location == LocationType::VSeam || location == LocationType::UvSeam {
        // Closed in V: get our v-deriv
        out.y = if pick(at(&pt_der, 0, 1)?) {
            this_domain.min().y
        } else {
            this_domain.max().y
        };
    }

    Ok(out)
}

/// Whether a local point drop from `guess_uv` converged well enough to skip the
/// global solve (`sm_GoodDropResult`): [`drop_result_verdict`] is
/// [`DropVerdict::Foot`].
///
/// # Errors
///
/// As [`drop_result_verdict`].
pub fn good_drop_result<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    domain: &Extent2d,
    pt_to_drop: Point3,
    guess_uv: Point2,
    sol: &SolutionEnd,
) -> Result<bool> {
    Ok(drop_result_verdict(k, surface, domain, pt_to_drop, guess_uv, sol)? == DropVerdict::Foot)
}

/// The surface/surface global solver (`SmSSGlobalSolver`): two surface cache trees.
/// Its constructor belongs to unit `surface.surface_p1`; the fields are public.
#[derive(Debug, Clone)]
pub struct SsGlobalSolver<'t, 's, O> {
    /// The `SmGlobalSolver` state.
    pub base: GlobalSolver<'t, O>,
    /// `m_pSurf1`.
    pub surface1: Option<&'s Surface>,
    /// `m_pSurf2`.
    pub surface2: Option<&'s Surface>,
    /// `m_crUVDomain1`.
    pub uv_domain1: Extent2d,
    /// `m_crUVDomain2`.
    pub uv_domain2: Extent2d,
    /// The kernel (upstream's `SmContext`), for the surfaces' seam tests.
    pub kernel: &'s Kernel,
    /// The caches holding the patches of the two trees' nodes, for the leaf solve
    /// (unit `surface.surface_p11`; upstream reaches them through the nodes' tree
    /// owners).
    pub caches: [Option<&'s SurfaceCache<O>>; 2],
    /// One prepared classifier for both caches, which may belong to one B-rep.
    pub face_queries: Option<&'s dyn crate::surface::surface_cache::face_context::FaceQueries<O>>,
    /// The handles and natural UV domains of the two surfaces, which the solutions
    /// name (`IdenticalSolutions` reads them through upstream's objects); `None` reads
    /// them from the handles themselves.
    pub operands: Option<SolveOperands<O>>,
}

impl<O: SolutionObject> SsGlobalSolver<'_, '_, O> {
    /// `BranchMayContainAnswers`: when normalizing two Bezier patch nodes, false when
    /// the patches' normal cones exclude a common normal direction; else the default
    /// branch test.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] for two patch nodes when normalizing without
    /// [`SsGlobalSolver::caches`] (the patch data lives in the surface caches:
    /// `surface.surface_cache_p1`); the production solve always sets them.
    pub fn may_contain_answers(&self, branch: &Branch) -> Result<bool> {
        let k = self.kernel;
        if self.base.operation == SolverOperation::Normalize {
            let node1 = self.base.branch_node(branch, 0)?;
            let node2 = self.base.branch_node(branch, 1)?;
            if node1.aux_type == AuxDataType::BezierSurface
                && node2.aux_type == AuxDataType::BezierSurface
            {
                if let [Some(cache1), Some(cache2)] = self.caches {
                    // the patches of the caches the leaf solve reads (unit
                    // surface.surface_p11 hands them over)
                    let id1 = branch.first().copied().flatten();
                    let id2 = branch.get(1).copied().flatten();
                    let (Some(id1), Some(id2)) = (id1, id2) else {
                        return Err(Failure::new(
                            OP_SOLVE,
                            SurfaceFailure::Defect {
                                why: "a branch has no surface node, but both its nodes were just read",
                            },
                        )
                        .with_status(SM_ERR_NULL_POINTER)
                        .into_error());
                    };
                    let tree1 = self.base.tree(0)?;
                    let tree2 = self.base.tree(1)?;
                    // (NER on m_pData: a patch node always holds its patch here; a node
                    // that is not a patch of these caches is a caller error,
                    // InvalidInput, not upstream's NULL data)
                    cache1.patch(id1)?;
                    cache2.patch(id2)?;
                    // If the classification of the node is outside then we can quit
                    // here (SM_SUCCESS: FALSE)
                    if !is_node_valid(tree1.owner(), cache1, cache1.solve_modes(), node1)? {
                        return Ok(false);
                    }
                    if !is_node_valid(tree2.owner(), cache2, cache2.solve_modes(), node2)? {
                        return Ok(false);
                    }
                    // (SER inside a SmBoolean function: a failure returns its non-zero
                    // status, TRUE)
                    let Some((cone_vec, cone_angle)) =
                        ignored(node1.bbox.cone_bound_to(&node2.bbox))?
                    else {
                        return Ok(true);
                    };
                    let polar1 = cache1.polar_box_unstored(k, id1)?;
                    let polar2 = cache2.polar_box_unstored(k, id2)?;
                    if polar1.is_disjoint_with_cone(cone_vec, cone_angle)
                        || polar2.is_disjoint_with_cone(cone_vec, cone_angle)
                        || polar1.are_disjoint(&polar2)
                    {
                        return Ok(false);
                    }
                    return self.base.branch_may_contain_answers(branch);
                }
                // The patches (the nodes' m_pData) are SurfaceCache::patch(node) of the
                // two surface caches, which the branch above reads. Without them (a
                // solver built without caches: tests and runners; the production SS
                // solve, Surface::global_surface_solve_in here, always sets `caches`
                // after SsGlobalSolver::new) the polar boxes are out of reach; the
                // error names the owner of the patch data (surface.surface_cache_p1).
                // (then sm_IsNodeValid of both nodes, returning SM_SUCCESS = FALSE when
                // outside, ComputeConeBoundTo and the polar box cone tests)
                return Err(SolidError::unported(
                    "SmBezierAux2d::GetPolarBox",
                    "surface.surface_cache_p1",
                ));
            }
        }

        self.base.branch_may_contain_answers(branch)
    }
}

impl<'t, O: SolutionObject + 't> GlobalSolve<'t, O> for SsGlobalSolver<'t, '_, O> {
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
        // (surface::surface::p11)
        self.local_solve_branch(branch)
    }

    fn identical_solutions(
        &self,
        sol1: &Solution<O>,
        sol2: &Solution<O>,
    ) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
        let k = self.kernel;
        // (surface::surface::p6)
        self.solutions_identical(k, sol1, sol2)
    }
}

// ---- callees in units not ported yet -------------------------------------------------------

/// `SmSurface::EvaluateSTEP(uv, 1, 1, TRUE, TRUE, TRUE, ..)`.
fn evaluate_step(k: &Kernel, surface: &Surface, uv: Point2) -> Result<Vec<Vec<Vec3>>> {
    surface.evaluate_step(k, uv, 1, 1, flags(Side::Left, Side::Left, true))
}
