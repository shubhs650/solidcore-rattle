// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane::spline_section` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::plane::spline_section::*;
pub(crate) use ::solidcore_geometry7::surface::plane::spline_section::*;
use crate::methods::*;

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

pub fn intersect(
    k: &Kernel,
    spline: &BSplineSurface,
    domain: &Extent2d,
    plane: &Plane,
    plane_domain: &Extent2d,
    tolerance: f64,
) -> Result<Option<SurfaceIntersection>> {
    let Some((direction, t, multi_span)) = iso_parameter(spline, plane) else {
        return Ok(None);
    };
    let interval = if direction == SurfParamType::U {
        domain.u_interval()
    } else {
        domain.v_interval()
    };
    let natural = spline.natural_uv_domain();
    let interior = interval.min() < t && t < interval.max();
    if !(interior
        && natural.contains_point(domain.min(), 0.0)
        && natural.contains_point(domain.max(), 0.0))
    {
        return Ok(None);
    }
    let iso = spline.create_iso_parametric_curve(
        k,
        direction,
        t,
        IsoCurveOptions {
            domain: Some(*domain),
            uv_iso_curve: false,
        },
    )?;
    let clip = plane.clip_curve(
        k,
        plane_domain,
        &Curve::from(iso.curve),
        tolerance,
        ClipPurpose::Section,
    )?;
    if !clip.proper_crossings || clip.curves.is_empty() {
        return Ok(None);
    }
    let mut result = SurfaceIntersection::default();
    for curve in clip.curves {
        let Some(bound) = plane
            .curve_deviation(&curve)
            .filter(|&gap| gap <= tolerance)
        else {
            return Ok(None);
        };
        let kind = if curve.is_degenerate(k, EFF_ZERO, None)? {
            TsectCurveType::Touching
        } else {
            TsectCurveType::Crossing
        };
        let (uv1, uv2) = if multi_span {
            if kind == TsectCurveType::Touching {
                return Ok(None);
            }
            let Some((spline_uv, plane_uv)) = section_uv_curves(plane, direction, t, &curve)?
            else {
                return Ok(None);
            };
            (Some(spline_uv), Some(plane_uv))
        } else {
            (None, None)
        };
        result.curves_3d.push(curve);
        result.curve_types.push(kind);
        result.deviations.push(bound);
        result.surface1_uv_curves.push(uv1);
        result.surface2_uv_curves.push(uv2);
    }
    Ok(Some(result))
}
