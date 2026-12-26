// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p3::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p3::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::p3::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::p3::*;
pub(crate) use ::solidcore_geometry7::intersect::surface_drop_lib::p3::*;
pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::p3::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p5::make_curve_cache;
use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::topology::DropStop;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::geom::tol::{approx_tol3d, scaled_zero_of_curve, ZONE_TOL_3D};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_intersector::sphere_span;
use crate::kernel::Kernel;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::plane::PlaneDropCurve;
use crate::surface::surface::p1::{map_to_2d_dir, zone_tol_3d, SurfaceSolveContext};
use crate::surface::surface::p2::{
    CreateUvTrimCurvePathType, DropCurveFailArgs, DropOutcome, SurfaceKind, UNSURE,
};
use crate::surface::surface::p4::FaceTest;
use crate::surface::surface::p5::within_a_pole;
use crate::surface::surface::Surface;
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled;
use crate::topology::ObjectHandle;

use super::boundary_moves::{uneven_widening, MoveBound};
use super::clamped_sliver::{
    gap_bound, is_clamped_sliver, is_knot_line_pole_sliver, refine_boundary_span, restored_pole,
    span_exceeds_budget, stays_at_corner, Span,
};
use super::knot_lines::{derivative_jumps, KnotLine, KnotLines};
use super::p1::{remove_duplicate_drop_point_solutions, DropFailRecord, DropPt};
use super::p2::{
    add_span_with_policy, add_to_curve_with_policy, flush_curve_with_policy, near_pole_polygon,
    seam_uv_tols, BoundaryPolicy, DropOffset, PointOutcome, SS_NONE,
};

/// `SM_ERR_NOT_CONVERGING` (`SmMessages.h`).
pub(crate) use crate::error::SM_ERR_NOT_CONVERGING;

/// `SM_ERR_DEGENERATE_SURFACE` (`SmMessages.h`): the drop domain is degenerate.
pub(crate) use crate::error::SM_ERR_DEGENERATE_SURFACE;

/// `SM_ERR_BAD_FIND_DEGEN_PARAM` (`SmMessages.h`): `FindDegenParamForDirection` failed
/// for a start point on a pole (recorded only).
pub(crate) use crate::error::SM_ERR_BAD_FIND_DEGEN_PARAM;

/// Enclose the gap on the emitted cubics. The normal and transverse
/// maxima alone need not occur at the same parameter.
/// Check the raw knots: grouping nearby knots could change the polynomial.
pub fn trace_gap(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    domain: &Extent2d,
    uv: &Curve,
    tol: f64,
) -> Result<Option<f64>> {
    let crate::curve::curve::CurveKind::BSpline(spline) = uv.kind() else {
        return Ok(None);
    };
    let Some(net) = spline.gw_nurb() else {
        return Ok(None);
    };
    if net.degree() != 3
        || net.is_rational()
        || net.cpts().len() < 4
        || net.knots().first() != net.knots().get(3)
        || net.knots().last() != net.knots().get(net.cpts().len())
        || net.n() % 3 != 0
        || net.knots().len() != net.cpts().len() + 4
    {
        return Ok(None);
    }
    // Successive cubics share one control point. Each active interval
    // must have multiplicity at least three at both ends.
    let mut gap = 0f64;
    let spans = net.knots().windows(8).zip(net.cpts().windows(4)).step_by(3);
    for (knots, points) in spans {
        let ([_, a, b, lo, hi, c, d, _], [p, q, r, s]) = (knots, points) else {
            return Ok(None);
        };
        if a != lo || b != lo || c != hi || d != hi {
            return Ok(None);
        }
        let polygon = [p, q, r, s].map(|pt| Point2::new(pt.x, pt.y));
        let Some(bound) = contained_span_gap(k, surface, curve, domain, polygon, (*lo, *hi), tol)?
        else {
            return Ok(None);
        };
        gap = gap.max(bound);
    }
    Ok(Some(gap))
}

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInIntersect: Sized {
    #[allow(clippy::too_many_arguments)]
    fn drop_curve_face_tested<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol_3d: f64,
        keep_all_drop_curves: bool,
        record: Option<DropFailRecord<'_, O>>,
        creating_uv_trim_curve: bool,
        classify: FaceTest<'_>,
    ) -> Result<PlaneDropCurve>;
}

impl SurfaceInIntersect for Surface {
    /// [`Surface::drop_curve`] of a face's surface by a caller that holds the face: the
    /// start point drop's trim boundary test (`pFace->PointClassify` in
    /// `GlobalPointSolve`'s fast drop) is `classify`, as in
    /// [`Surface::global_point_solve_face_tested`].
    ///
    /// # Errors
    ///
    /// As [`Surface::drop_curve`], and those of `classify`.
    #[allow(clippy::too_many_arguments)]
    fn drop_curve_face_tested<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol_3d: f64,
        keep_all_drop_curves: bool,
        record: Option<DropFailRecord<'_, O>>,
        creating_uv_trim_curve: bool,
        classify: FaceTest<'_>,
    ) -> Result<PlaneDropCurve> {
        if let SurfaceKind::Plane(p) = self.kind() {
            return p.drop_curve_owned_by_face_tested(
                k,
                uv_domain,
                curve,
                interval,
                approx_tol_3d,
                keep_all_drop_curves,
                creating_uv_trim_curve,
                self,
                classify,
            );
        }
        let d = self.drop_curve_base_in::<O>(
            k,
            uv_domain,
            curve,
            interval,
            approx_tol_3d,
            keep_all_drop_curves,
            record,
            Some(classify),
            None,
            TraceOptions::default(),
        )?;
        Ok(PlaneDropCurve {
            max_drop_to_surf: d.max_drop_to_surf,
            max_approx_dev: d.max_approx_dev,
            uv_curves: d.uv_curves.into_iter().map(Curve::from).collect(),
        })
    }
}
