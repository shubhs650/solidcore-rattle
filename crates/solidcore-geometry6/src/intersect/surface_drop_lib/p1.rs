// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p1::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p1::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::p1::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::intersect::IntersectFailure;
use crate::error::{native_failure, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject};
use crate::geom::tol::{are_same, are_same_to_tol};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{
    max2, rad_to_deg, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, ControlPointForm};
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOZ;
use crate::surface::surface::p2::{
    CreateUvTrimCurvePathType, DropCurveFail, DropCurveFailArgs, DropOutcome, UNSURE,
};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_cache::p1::SurfaceCache;

/// `SM_SUCCESS` (`SmMessages.h`).
pub(crate) use crate::error::SM_SUCCESS;

/// `SM_ERR_OUTSIDE_OF_DOMAIN` (`SmMessages.h`): `CheckSeamJump` cannot snap a seam
/// jump within tolerance.
pub(crate) use crate::error::SM_ERR_OUTSIDE_OF_DOMAIN;

/// Keeps the piecewise cubic Bezier UV curve of `ctrl_poly` (knot points at every
/// third point) inside `uv_domain` (`sm_FixBoundaryCurves`): knot points outside are
/// snapped to the boundary. Propose flattening at an exact contact, shortening
/// the outer handle of a crossing along its tangent and clamping the inner
/// neighbour of a terminal point. Even an exact contact must pass the end
/// radius check before the edit is kept. Returns whether a boundary
/// adjustment was made (`rbFixBCChange` is only ever set); fewer than four points
/// change nothing. Check all spans, since projecting the two neighbours
/// leaves the far handles unconstrained. If the proposed changes lose
/// containment, keep the original only when it passes the same check.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for `3k` points (`k >= 2`), which upstream reads past
/// (see the module notes). [`IntersectFailure::UvPolygonNotInDomain`] if neither
/// the original nor a repair can be proved inside the domain with
/// the shortened tangents and opposite ends of the spans preserved.
/// The polygon is then left as given.
pub fn fix_boundary_curves(
    ctrl_poly: &mut [Point3],
    uv_domain: &Extent2d,
    uv_tol_x: f64,
    uv_tol_y: f64,
) -> Result<bool> {
    use super::boundary_moves::{copy_polygon, polygon_inside, valid_repair};
    if ctrl_poly.len() < 4 {
        return Ok(false);
    }
    let traced = ctrl_poly.to_vec();
    if let Some(edit) = propose_boundary_curves(ctrl_poly, &traced, uv_domain, uv_tol_x, uv_tol_y)?
    {
        if valid_repair(None, &traced, ctrl_poly, uv_domain, (uv_tol_x, uv_tol_y))? {
            return Ok(edit.changed);
        }
    }
    copy_polygon(ctrl_poly, &traced)?;
    if polygon_inside(None, &traced, uv_domain)? {
        return Ok(false);
    }
    Err(SolidError::intersect_uv_polygon_not_in_domain(
        OP_FIX_CURVES,
    ))
}

/// The outputs of [`Surface::drop_and_trim_curve`].
#[derive(Debug)]
pub struct DropAndTrim {
    /// `rdMaxDropToSurf`: the largest drop distance of the kept curves.
    pub max_drop_to_surf: f64,
    /// `rdMaxApproxDev`: the largest deviation from a surface normal line.
    pub max_approx_dev: f64,
    /// `rUVCurves`: one UV trim curve per piece of the curve over the surface, each
    /// of a B-spline kind (`SmBSplineCurve` or a subclass such as `SmLine`).
    pub uv_curves: Vec<Curve>,
}

/// `SM_CAST_PTR(SmBSplineCurve, pCurve) != NULL`: the curve is of a B-spline kind
/// (`SmBSplineCurve` or a subclass: line, ellipse, hyperbola, parabola).
pub const fn is_bspline_kind(curve: &Curve) -> bool {
    match curve.kind() {
        CurveKind::BSpline(_)
        | CurveKind::Line(_)
        | CurveKind::Ellipse(_)
        | CurveKind::Hyperbola(_)
        | CurveKind::Parabola(_) => true,
        CurveKind::Hermite(_)
        | CurveKind::Conic(_)
        | CurveKind::Projected(_)
        | CurveKind::Iso(_)
        | CurveKind::Offset(_)
        | CurveKind::CrvInVolume(_)
        | CurveKind::CrvOnSurf(_)
        | CurveKind::TangentField(_)
        | CurveKind::Composite(_) => false,
    }
}

impl Surface {

    /// Not upstream (#18325): the exact ends of [`Surface::drop_iso_curve`]'s UV line
    /// when `curve` is, by construction, this surface's iso curve at a side of
    /// `uv_domain`; `None` otherwise (the computed ends stay).
    ///
    /// The line's computed ends are not inversions of the curve's end points: the start is
    /// the Newton point solve's and the end extrapolates it by the measured speed ratio
    /// `|S_w| / |C'|`, so both carry a few ulps of error (`0.8999999999999999` for an edge
    /// cut at `v = 0.9`).
    ///
    /// The premise that makes the answer exact is checked, not inferred from distances:
    /// the surface is a B-spline and `curve` is a B-spline equal, control point for control
    /// point and knot for knot, to the iso curve
    /// [`BSplineSurface::create_iso_parametric_curve`](crate::nurbs::b_spline_surface::BSplineSurface::create_iso_parametric_curve)
    /// makes at the side `f` nearest the computed start (the fixed coordinate: `u` when
    /// `iso_u`), trimmed to `uv_domain`, as `CreateNaturalUVTrimCurves` makes a face's
    /// natural edges. That curve is defined as `t -> S(f, t)` (extraction and trimming keep
    /// the surface's parameter along it), so the curve point at `t` is the surface point at
    /// `(f, t)` by construction and the exact UV ends are `(f, t0)` and `(f, t1)` for the
    /// interval `[t0, t1]`, both doubles. Both must lie in `uv_domain` (the computed ends
    /// are clamped to it). A curve made any other way (another surface or side, a split or
    /// reparameterised edge, a different domain) is not equal and keeps the computed ends.
    pub fn exact_iso_ends(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        iso_u: bool,
        start: Point2,
    ) -> Result<Option<ExactIsoLine>> {
        let SurfaceKind::BSpline(surface) = self.kind() else {
            return Ok(None);
        };
        let CurveKind::BSpline(b) = curve.kind() else {
            return Ok(None);
        };
        let Some(nurb) = b.gw_nurb() else {
            return Ok(None);
        };
        let (fixed, lo, hi, moving, param) = if iso_u {
            (
                start.x,
                uv_domain.u_min(),
                uv_domain.u_max(),
                uv_domain.v_interval(),
                SurfParamType::U,
            )
        } else {
            (
                start.y,
                uv_domain.v_min(),
                uv_domain.v_max(),
                uv_domain.u_interval(),
                SurfParamType::V,
            )
        };
        let side = if (fixed - lo).abs() <= (hi - fixed).abs() {
            lo
        } else {
            hi
        };
        let (t0, t1) = (interval.min(), interval.max());
        let inside = |t: f64| moving.min() <= t && t <= moving.max();
        if !inside(t0) || !inside(t1) {
            return Ok(None);
        }
        let options = IsoCurveOptions {
            domain: Some(*uv_domain),
            uv_iso_curve: false,
        };
        // an iso curve the surface cannot make is not this curve: the computed ends stay
        // (a cancel or a port defect still propagates)
        let Some(iso) =
            native_failure(surface.create_iso_parametric_curve(k, param, side, options))?
        else {
            return Ok(None);
        };
        let Some(made) = iso.curve.gw_nurb() else {
            return Ok(None);
        };
        let same = made.degree() == nurb.degree()
            && made.cpts() == nurb.cpts()
            && made.knots() == nurb.knots();
        Ok(same.then_some(ExactIsoLine {
            iso_u,
            side,
            t0,
            t1,
        }))
    }
}
