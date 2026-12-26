// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane::spline_section` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::plane::spline_section::*;

use super::p2::ClipPurpose;
use super::Plane;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::geom::expansion as exact;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, IsoCurveOptions, SurfParamType};
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::Direction;
use crate::surface::surface::p2::{SurfaceIntersection, TsectCurveType};

pub fn section_uv_curves(
    plane: &Plane,
    direction: SurfParamType,
    t: f64,
    curve: &Curve,
) -> Result<Option<(Curve, Curve)>> {
    let ivl = curve.natural_interval();
    let (s0, s1) = (ivl.min(), ivl.max());
    if !(s0 < s1 && s0.is_finite() && s1.is_finite()) {
        return Ok(None);
    }
    let (p0, p1) = if direction == SurfParamType::U {
        (CPoint::new(t, s0, NOZ, NOW), CPoint::new(t, s1, NOZ, NOW))
    } else {
        (CPoint::new(s0, t, NOZ, NOW), CPoint::new(s1, t, NOZ, NOW))
    };
    let spline_uv = Curve::from(BSplineCurve::from_nurb(
        NurbCurve::new(vec![p0, p1], 1, vec![s0, s0, s1, s1])?,
        2,
        false,
    ));
    let CurveKind::BSpline(bsp) = curve.kind() else {
        return Ok(None);
    };
    let Some(nurb) = bsp.gw_nurb() else {
        return Ok(None);
    };
    let mut uv_pw = Vec::new();
    for &pt in nurb.cpts() {
        if (pt.w != NOW && pt.w != 1.0) || pt.z == NOZ {
            return Ok(None);
        }
        let uv = plane.project_point_to_uv_domain(Point3::new(pt.x, pt.y, pt.z));
        if !(uv.x.is_finite() && uv.y.is_finite()) {
            return Ok(None);
        }
        uv_pw.push(CPoint::new(uv.x, uv.y, NOZ, NOW));
    }
    let plane_uv = Curve::from(BSplineCurve::from_nurb(
        NurbCurve::new(uv_pw, nurb.degree(), nurb.knots().to_vec())?,
        2,
        false,
    ));
    Ok(Some((spline_uv, plane_uv)))
}
