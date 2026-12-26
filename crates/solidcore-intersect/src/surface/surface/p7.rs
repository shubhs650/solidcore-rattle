// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p7` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p7::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p7::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p7::*;
pub(crate) use ::solidcore_geometry9::surface::surface::p7::*;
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
pub trait SurfaceInIntersectPart3: Sized {
    fn create_parallel_projection_curves(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        projection_vector: Vec3,
        opt_projection_distance: Option<f64>,
        opt_approx_tol_3d: Option<f64>,
        opt_angle_tol_rad: Option<f64>,
    ) -> Result<(Vec<Curve>, Vec<Option<Curve>>)>;
    #[allow(clippy::too_many_arguments)]
    fn create_parallel_projection_curves_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        projection_vector: Vec3,
        opt_projection_distance: Option<f64>,
        opt_approx_tol_3d: Option<f64>,
        opt_angle_tol_rad: Option<f64>,
        context: &mut dyn SurfaceSolveContext<O>,
        handle: Option<O>,
    ) -> Result<(Vec<Curve>, Vec<Option<Curve>>)>;
    #[allow(clippy::too_many_arguments)]
    fn create_parallel_projection_curves_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        projection_vector: Vec3,
        opt_projection_distance: Option<f64>,
        opt_approx_tol_3d: Option<f64>,
        opt_angle_tol_rad: Option<f64>,
        context: Option<(&mut dyn SurfaceSolveContext<O>, Option<O>)>,
    ) -> Result<(Vec<Curve>, Vec<Option<Curve>>)>;
}

impl SurfaceInIntersectPart3 for Surface {
    /// The curves of the parallel projection of `curve` along `projection_vector`
    /// onto the surface over `uv_domain` (`CreateParallelProjectionCurves`): the
    /// intersection with the curve's linear sweep along the unit projection vector
    /// times the projection distance (given, else four times the largest distance
    /// between the curve's and the surface's boxes, the sweep then moved back by half
    /// to run both ways), through `SmAdvSurfaceIntersector::DoIntersection`. Returns
    /// the 3D curves and their UV curves on this surface (`None` for a `NULL` entry).
    /// The surface and curve continuity checks only report. `curve` is one of the
    /// `SmBSplineCurve` classes (B-spline, line, ellipse, hyperbola, parabola): its
    /// continuities, box and natural interval dispatch as upstream's virtuals, and the
    /// sweep uses its NURB.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` for a zero projection vector, a supplied approximation
    /// tolerance that is not finite, positive and normal (HANG-32), or a curve of
    /// another class; `SM_ERR_NULL_POINTER` without a surface cache; those of the
    /// continuities, the boxes, the sweep, its move and the intersection;
    /// [`SolidError::Unported`] from unported callees of the surface cache and the
    /// intersector.
    fn create_parallel_projection_curves(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        projection_vector: Vec3,
        opt_projection_distance: Option<f64>,
        opt_approx_tol_3d: Option<f64>,
        opt_angle_tol_rad: Option<f64>,
    ) -> Result<(Vec<Curve>, Vec<Option<Curve>>)> {
        self.create_parallel_projection_curves_in::<super::p4::NoObject>(
            k,
            uv_domain,
            curve,
            projection_vector,
            opt_projection_distance,
            opt_approx_tol_3d,
            opt_angle_tol_rad,
            None,
        )
    }

    /// [`Surface::create_parallel_projection_curves`] of a face's surface by a caller
    /// that holds the face: `context` makes this surface's cache from `handle`
    /// (`smsurf_GetSurfaceCache`, the face's trimmed cache) for the continuity check
    /// and the intersection, and the swept surface's (no handle) as its own.
    ///
    /// # Errors
    ///
    /// As [`Surface::create_parallel_projection_curves`], and those of the context's
    /// cache preparation.
    #[allow(clippy::too_many_arguments)]
    fn create_parallel_projection_curves_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        projection_vector: Vec3,
        opt_projection_distance: Option<f64>,
        opt_approx_tol_3d: Option<f64>,
        opt_angle_tol_rad: Option<f64>,
        context: &mut dyn SurfaceSolveContext<O>,
        handle: Option<O>,
    ) -> Result<(Vec<Curve>, Vec<Option<Curve>>)> {
        self.create_parallel_projection_curves_in(
            k,
            uv_domain,
            curve,
            projection_vector,
            opt_projection_distance,
            opt_approx_tol_3d,
            opt_angle_tol_rad,
            Some((context, handle)),
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn create_parallel_projection_curves_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        projection_vector: Vec3,
        opt_projection_distance: Option<f64>,
        opt_approx_tol_3d: Option<f64>,
        opt_angle_tol_rad: Option<f64>,
        mut context: Option<(&mut dyn SurfaceSolveContext<O>, Option<O>)>,
    ) -> Result<(Vec<Curve>, Vec<Option<Curve>>)> {
        // check input (ZERO_VEC_ER: fails unless |v|^2 >= SM_EFF_ZERO_SQ, so also for NaN)
        if projection_vector
            .length_squared()
            .partial_cmp(&EFF_ZERO_SQ)
            .is_none_or(core::cmp::Ordering::is_lt)
        {
            return Err(SolidError::invalid_input(OP_PROJ, "zero projection vector"));
        }

        // check input - a supplied approximation tolerance must be finite, positive and
        // normal (HANG-32): a subnormal one spins the C++ projector, and the FFI already
        // refuses it. Done before any cache or geometry preparation; `None` is unchanged.
        if opt_approx_tol_3d.is_some_and(|t| !(t.is_finite() && t >= f64::MIN_POSITIVE)) {
            return Err(SolidError::invalid_input(
                OP_PROJ,
                "approximation tolerance must be finite, positive and normal (HANG-32)",
            ));
        }

        // check state - internal surface continuities are better than C0 (NER; the
        // continuity is only reported)
        let ner = |e: SolidError| {
            if e.is_unported_or_cancelled() {
                e
            } else {
                chained(OP_PROJ, SurfaceFailure::SurfaceCacheNotBuilt, e)
            }
        };
        match context.as_mut() {
            Some((context, handle)) => context
                .build_surface_cache(k, self, *handle)
                .map_err(ner)?
                .surface_continuity(uv_domain)?,
            None => super::p2::surface_cache::<()>(k, self, None)
                .map_err(ner)?
                .surface_continuity(uv_domain)?,
        };

        // check state - internal curve continuities are better than C0 (only reported)
        curve.calculate_continuities(k, CONTINUITY_ANGLE)?;

        // Select projection distance to be greater than max dist between curve and
        // surface
        let projection_distance = if let Some(d) = opt_projection_distance {
            d
        } else {
            let surf_box = self
                .calculate_bounding_box(k, uv_domain, [true, false, false], true)?
                .normal_box
                .unwrap_or_default();
            let req = crate::nurbs::b_spline_curve::p2::BoundingBoxRequest {
                normal: true,
                pseudo: false,
                polar: false,
            };
            let curve_box = curve
                .calculate_bounding_box(k, &curve.natural_interval(), req, true)?
                .normal
                .unwrap_or_default();
            4.0 * curve_box.max_distance(&surf_box)
        };

        // sweep vector
        let sweep_vec = projection_vector.unitize()? * projection_distance;

        // swept surface (`const SmBSplineCurve&`: the class's NURB)
        // (the analytic classes' own NURB, swept exactly with no knot fix-up; when it is
        // missing, their virtual MakeNurb makes it on a copy)
        let mut sweep_curve: BSplineCurve = match curve.kind() {
            CurveKind::BSpline(c) => c.clone_exact(),
            CurveKind::Line(c) => c.base_with_nurb()?.clone_exact(),
            CurveKind::Ellipse(c) if c.base().gw_nurb().is_some() => c.base().clone_exact(),
            CurveKind::Ellipse(c) => {
                let mut c = c.clone();
                ignore_status(c.make_nurb(k))?;
                c.base().clone_exact()
            }
            CurveKind::Hyperbola(c) if c.base().gw_nurb().is_some() => c.base().clone_exact(),
            CurveKind::Hyperbola(c) => {
                let mut c = c.clone();
                ignore_status(c.make_nurb(None))?;
                c.base().clone_exact()
            }
            CurveKind::Parabola(c) if c.base().gw_nurb().is_some() => c.base().clone_exact(),
            CurveKind::Parabola(c) => {
                let mut c = c.clone();
                ignore_status(c.make_nurb(None))?;
                c.base().clone_exact()
            }
            _ => return Err(SolidError::invalid_input(OP_PROJ, "not an SmBSplineCurve")),
        };
        let mut projection_surface = Surface::from(BSplineSurface::create_linear_sweep(
            &mut sweep_curve,
            sweep_vec,
        )?);

        // when working with guessed Projection distance - move the swept surface so that
        // it sweeps forward and backwards from its start point
        if opt_projection_distance.is_none() {
            let mut transform = crate::geom::axis2_placement::Axis2Placement::default();
            transform.translate(sweep_vec * -0.5);
            projection_surface.transform(k, &transform, None)?;
        }

        // intersection
        let projection_domain = projection_surface.natural_uv_domain_with_nurb(k)?;
        let x = match context {
            Some((context, handle)) => {
                crate::intersect::surface_intersector::p5::do_intersection_with_context(
                    k,
                    self,
                    uv_domain,
                    &projection_surface,
                    &projection_domain,
                    [true, true],
                    opt_approx_tol_3d,
                    opt_angle_tol_rad,
                    context,
                    [handle, None],
                )?
            }
            None => crate::intersect::surface_intersector::p5::do_intersection(
                k,
                self,
                uv_domain,
                &projection_surface,
                &projection_domain,
                [true, true],
                opt_approx_tol_3d,
                opt_angle_tol_rad,
            )?,
        };
        Ok((x.curves_3d, x.surface1_uv_curves))
    }
}
