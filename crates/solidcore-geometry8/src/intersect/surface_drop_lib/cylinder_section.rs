// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::cylinder_section` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::intersect::surface_drop_lib::cylinder_section::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::cylinder_section::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO_PARAM;
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::{WEIGHT_MAX, WEIGHT_MIN};
use crate::surface::cone::Cone;
use crate::surface::surface::{Surface, SurfaceKind};

/// The exact UV curve on the cylinder `surface` of `curve` over `interval` (see the
/// module notes), within `uv_domain`; `None` where it does not apply or does not
/// check out, and the drop traces.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a NaN UV domain bound at an endpoint to be clamped;
/// [`SolidError::Unported`] from the evaluations.
pub fn exact_uv_curve(
    k: &Kernel,
    surface: &Surface,
    uv_domain: &Extent2d,
    curve: &Curve,
    interval: &Extent1d,
) -> Result<Option<BSplineCurve>> {
    let SurfaceKind::Cone(cone) = surface.kind() else {
        return Ok(None);
    };
    let Some(section) = Section::of(cone) else {
        return Ok(None);
    };
    let Some(nurb) = curve_nurb(curve) else {
        return Ok(None);
    };
    let Some(pieces) = pieces(&section, nurb, interval) else {
        return Ok(None);
    };
    let uv_tol = EFF_ZERO_PARAM
        * (1.0
            + uv_domain
                .u_interval()
                .length()
                .min(uv_domain.v_interval().length()));
    let Some(data) = join(&pieces, uv_domain, uv_tol)? else {
        return Ok(None);
    };
    let Some(uv_curve) = ignored(BSplineCurve::create_canonical(&CanonicalData {
        dim: 2,
        degree: data.degree,
        control_points: &data.points,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &data.multiplicities,
        knots: &data.knots,
        knot_type: KnotType::Unspecified,
        weights: Some(&data.weights),
        trim: None,
    }))?
    else {
        return Ok(None);
    };

    // the check: lifted onto the surface, the UV curve is on the curve
    let mut worst = 0.0_f64;
    let mut size = section.radius;
    for piece in &pieces {
        let [a, b] = piece.t;
        for i in 0..=CHECK_SAMPLES {
            let t = a + (b - a) * (i as f64 / CHECK_SAMPLES as f64);
            let Some(uv) = ignored(uv_curve.evaluate_point(t))? else {
                return Ok(None);
            };
            let uv = Point2::new(uv.x, uv.y);
            if !uv_domain.contains_point(uv, uv_tol) {
                return Ok(None);
            }
            let Some(on_surface) = ignored(surface.evaluate_point(k, uv))? else {
                return Ok(None);
            };
            let Some(on_curve) = ignored(curve.evaluate_point(k, t))? else {
                return Ok(None);
            };
            let gap = on_surface.distance(on_curve);
            if !gap.is_finite() {
                return Ok(None);
            }
            worst = worst.max(gap);
            size = size.max(on_curve.length() + section.radius);
        }
    }
    if worst > ON_SURFACE_REL * (1.0 + size) {
        return Ok(None);
    }
    Ok(Some(uv_curve))
}
