// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface_n_lib::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::p1::*;
use crate::methods::*;

use crate::error::nurbs::BSplineFailure;
use crate::error::{Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::are_same;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, SurfParamType};
use crate::nurbs::crv_adv::p1::CurveEnd;
use crate::nurbs::crv_basic::{curves_are_compatible, Curve};
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::crv_offset::OffsetParam;
use crate::nurbs::crv_tool::p2::make_compatible as make_curves_compatible;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::knots::{Side, MAX_DEGREE};
use crate::nurbs::math::{
    combine2_pts, power_basis_srf_eval_pts, srf_power_basis_eval_derivs, CPoint,
};
use crate::nurbs::srf_adv::p1::eval_pt_derivs_unbounded;
use crate::nurbs::srf_adv::p3::{
    create_swung_srf, create_trans_sweep_srf, extend_by_param_dist, ExtendContinuity,
};
use crate::nurbs::srf_adv::p4::create_coons_srf as bilinear_coons_srf;
use crate::nurbs::srf_adv::p6::{
    create_sweep_scale_traced, fill_n_sided_hole, SweepScaleOptions, SweepTrace,
};
use crate::nurbs::srf_basic::{size_arrays, Direction, Surface, SurfaceIndices};
use crate::nurbs::srf_common::ruled_srf;
use crate::nurbs::srf_tool::p3::{join, make_compatible as make_surfaces_compatible};
use crate::nurbs::srf_tool::p4::make_compatible_uv;

/// `SmSurface::DropCurve(context, domain, curve, interval, tol, maxDist, deviation,
/// uvCurves)` (virtual, with the default `bKeepAllDropCurves = TRUE`,
/// `pOptDropCurveFail = NULL`, `bCreatingUVTrimCurve = TRUE`), dispatched on the kind of
/// `srf` as upstream: the `SmPlane` override ([`crate::surface::plane::Plane::drop_curve`],
/// with the surface's owner) for a plane, the base body
/// ([`crate::surface::surface::Surface::drop_curve_base`]) otherwise. The surface is
/// the caller's (a face's surface keeps its owner).
fn drop_curve<O: crate::geom::solution_array::SolutionObject>(
    k: &Kernel,
    srf: &crate::surface::surface::Surface,
    domain: &Extent2d,
    curve: &BSplineCurve,
    interval: &Extent1d,
    approx_tol: f64,
    context: Option<crate::intersect::surface_drop_lib::p3::DropSolveContext<'_, O>>,
) -> Result<DroppedCurves> {
    use crate::curve::curve::{Curve as AnyCurve, CurveKind};

    let curve = AnyCurve::from(curve.clone());
    let out = match context {
        Some(context) => srf.drop_curve_with_context::<O>(
            k, domain, &curve, interval, approx_tol, true, None, true, context,
        )?,
        None => srf.drop_curve::<O>(k, domain, &curve, interval, approx_tol, true, None, true)?,
    };
    // the drop gives `SmBSplineCurve`s (for a plane a UV `SmLine` or B-spline)
    let uv_curves = out
        .uv_curves
        .into_iter()
        .map(|c| match c.kind() {
            CurveKind::BSpline(b) => Ok(b.clone()),
            CurveKind::Line(l) => Ok(l.base().clone()),
            _ => Err(invalid(OP_NONRAT, "plane drop curve is not a B-spline")),
        })
        .collect::<Result<Vec<_>>>()?;
    Ok(DroppedCurves { uv_curves })
}

// ---- sm_CreateNonRationalCurve --------------------------------------------------------

/// A non-rational copy of `curve`, with its UV trim curve (upstream
/// `sm_CreateNonRationalCurve`).
///
/// A non-rational `curve` is copied, together with `opt_uv_trim_curve` when given. A
/// rational one is approximated within `approx_tol` by a non-rational cubic
/// ([`BSplineCurve::approximate_rational_curve`]) and reparametrised by arc length;
/// with `opt_base_surface` the new curve is dropped onto it (over its natural
/// domain) and the first dropped curve is the UV trim curve (a given
/// `opt_uv_trim_curve` is ignored then).
///
/// # Errors
///
/// The errors of the rationality test, the approximation, the reparametrisation and
/// the drop; `InvalidInput` when the drop gives no
/// curve (upstream asserts exactly one).
pub fn create_non_rational_curve(
    k: &Kernel,
    curve: &BSplineCurve,
    opt_uv_trim_curve: Option<&BSplineCurve>,
    opt_base_surface: Option<&crate::surface::surface::Surface>,
    approx_tol: f64,
) -> Result<(BSplineCurve, Option<BSplineCurve>)> {
    create_non_rational_curve_with_context::<crate::surface::surface::p4::NoObject>(
        k,
        curve,
        opt_uv_trim_curve,
        opt_base_surface,
        approx_tol,
        None,
    )
}

/// [`create_non_rational_curve`] whose drop onto `opt_base_surface` runs under the
/// caller's face context.
///
/// # Errors
///
/// As [`create_non_rational_curve`], and those of the context.
pub fn create_non_rational_curve_with_context<O: crate::geom::solution_array::SolutionObject>(
    k: &Kernel,
    curve: &BSplineCurve,
    opt_uv_trim_curve: Option<&BSplineCurve>,
    opt_base_surface: Option<&crate::surface::surface::Surface>,
    approx_tol: f64,
    context: Option<crate::intersect::surface_drop_lib::p3::DropSolveContext<'_, O>>,
) -> Result<(BSplineCurve, Option<BSplineCurve>)> {
    // for rational curves
    if curve.is_rational()? {
        // Build arc-length parameterized nonRational curve approximation
        let mut new_curve = curve.approximate_rational_curve(approx_tol)?;
        new_curve.reparametrize_with_arc_length()?;

        // When given optional UVTrimCurve - build arc-length nonRational UVTrimCurve
        let mut new_uv_trim_curve = None;
        if let Some(base) = opt_base_surface {
            let trim_ivl = new_curve.natural_interval();
            let domain = base.natural_uv_domain_with_nurb(k)?;
            let dropped = drop_curve(k, base, &domain, &new_curve, &trim_ivl, approx_tol, context)?;
            new_uv_trim_curve = Some(
                dropped
                    .uv_curves
                    .into_iter()
                    .next()
                    .ok_or_else(|| invalid(OP_NONRAT, "no dropped curve"))?,
            );
        }
        Ok((new_curve, new_uv_trim_curve))
    } else {
        // make a curve copy and optional UVTrimCurve copy
        Ok((curve.copy(), opt_uv_trim_curve.map(BSplineCurve::copy)))
    }
}
