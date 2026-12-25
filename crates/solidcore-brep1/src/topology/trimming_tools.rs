// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::trimming_tools` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;


use crate::math::det;
use std::borrow::Cow;

use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    EntityRef, Failure, Result, SolidError, SM_ERR_INVALID_INPUT, SM_ERR_NULL_POINTER,
};
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::point_set::{PointContainment, PointSequence};
use crate::geom::tol::{self, SmallTopoType, ZONE_TOL_3D};
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::{BSplineCurve, CanonicalData};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::p2::IsoCurveOptions;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::loopuse as lu1;
use crate::topology::vertexuse as vu1;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, RegionId};

pub const OP: &str = "topology::trimming_tools";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

use crate::topology::brep::p1::HealLoopHandle;

/// The `SmBSplineCurve` of a UV trim curve: the B-spline, or a conic's or line's B-spline part
/// (made on a copy when missing).
pub fn bspline_of(c: &Curve) -> Result<Cow<'_, BSplineCurve>> {
    match c.kind() {
        CurveKind::BSpline(b) => Ok(Cow::Borrowed(b)),
        CurveKind::Line(l) => l.base_with_nurb(),
        // the other SmBSplineCurve kinds (their constructors make the NURB)
        CurveKind::Ellipse(e) => conic_base(e.base()),
        CurveKind::Hyperbola(h) => conic_base(h.base()),
        CurveKind::Parabola(p) => conic_base(p.base()),
        _ => Err(null("UV trim curve is not a B-spline curve")),
    }
}

/// The B-spline part of a conic UV trim curve. A conic's constructor makes its NURB; one
/// without (its `MakeNurb` failed) is the null `GetOrCreateGwNurbPointer` upstream
/// dereferences.
pub fn conic_base(base: &BSplineCurve) -> Result<Cow<'_, BSplineCurve>> {
    if base.gw_nurb().is_none() {
        return Err(null("conic UV trim curve without NURB"));
    }
    Ok(Cow::Borrowed(base))
}

/// [`edge_uv_extremes`]: the UV start and end of an edge use and, when they come from
/// its UV trim curve, the curve's end weights.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeUvExtremes {
    /// `rStart`: the edge use's start in UV.
    pub start: Point2,
    /// `rdStartWeight`; `None` when computed from the vertex uses (upstream leaves it
    /// unset).
    pub start_weight: Option<f64>,
    /// `rEnd`: the edge use's end in UV.
    pub end: Point2,
    /// `rdEndWeight`; `None` as [`EdgeUvExtremes::start_weight`].
    pub end_weight: Option<f64>,
}

/// `GetEdgeUVExtremes(pEdgeuse, rStart, rdStartWeight, rEnd, rdEndWeight)`: the natural
/// ends of the edge use's UV trim curve (swapped, with their weights, for an
/// [`OrientType::Opposite`] edge use); without UV trim curve, the UV points of the edge
/// use's and its mate's vertex uses (`ComputeUVPoint(uv, FALSE)`, never swapped).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a missing vertex use or mate; those of
/// [`vu1::compute_uv_point`] and of the curve's ends.
pub fn edge_uv_extremes(k: &Kernel, b: &mut Brep, eu: EdgeuseId) -> Result<EdgeUvExtremes> {
    // get underlying edgeuse->UVTrimCurve
    let ends = match eu1::uv_trim_curve(b, eu)?.0 {
        Some(c) => Some(c.ends(k)?),
        None => None,
    };
    let Some(ends) = ends else {
        // Don't try to create a uv curve, the topology might not be
        // in good shape (as during read-in).  [B513]
        let vu1_id = eu1::vertexuse(b, eu)?.ok_or_else(|| null("edge use without vertex use"))?;
        let uv1 = vu1::compute_uv_point(k, b, vu1_id, false)?;
        let mate = eu1::mate(b, eu)?.ok_or_else(|| null("edge use without mate"))?;
        let vu2_id = eu1::vertexuse(b, mate)?.ok_or_else(|| null("mate without vertex use"))?;
        let uv2 = vu1::compute_uv_point(k, b, vu2_id, false)?;
        return Ok(EdgeUvExtremes {
            start: uv1,
            start_weight: None,
            end: uv2,
            end_weight: None,
        });
    };

    // get UVTrimCurve natural start/end positions and weights
    let mut start = Point2::new(ends.start.x, ends.start.y);
    let mut end = Point2::new(ends.end.x, ends.end.y);
    let mut start_weight = ends.start_weight;
    let mut end_weight = ends.end_weight;

    // swap ends when Orientation is reversed
    if eu1::orientation(b, eu)? == OrientType::Opposite {
        core::mem::swap(&mut start, &mut end);
        core::mem::swap(&mut start_weight, &mut end_weight);
    }
    Ok(EdgeUvExtremes {
        start,
        start_weight: Some(start_weight),
        end,
        end_weight: Some(end_weight),
    })
}

/// `IsIsoCurve(cpUVCurve, eSide, dLow, d2DTolerance)`: whether every control point's
/// `side` coordinate is within `tol_2d` of `low`. Not upstream (WR-97): a curve whose
/// `GetCanonical` fails is an error, where upstream returns `SER(GetCanonical)`'s error
/// status as `TRUE` and so counts it as an iso curve.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a curve that is not an `SmBSplineCurve`; those of
/// [`BSplineCurve::canonical`] (such as `SM_ERR` without a NURB); [`SolidError::Unported`].
pub fn is_iso_curve_at(curve: &Curve, side: SurfParamType, low: f64, tol_2d: f64) -> Result<bool> {
    let canon = bspline_of(curve)?.canonical()?;
    let coord = usize::from(side != SurfParamType::U);
    for p in &canon.control_points {
        if (p.component(coord) - low).abs() > tol_2d {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `IsIsoCurve(cpUVCurve, rSide, rdParameter)`: for u then v, when the curve's end
/// points agree in that coordinate within `SM_ZONE_TOL_3D / 10`, whether the curve is an
/// iso curve at their mean ([`is_iso_curve_at`]); the side and parameter of
/// the first that is.
///
/// # Errors
///
/// Those of the curve's ends and [`is_iso_curve_at`].
pub fn is_iso_curve(k: &Kernel, curve: &Curve) -> Result<Option<(SurfParamType, f64)>> {
    let tolerance = ZONE_TOL_3D / 10.0;
    let ends = curve.ends(k)?;
    for ii in 0..2 {
        let (s, e) = (ends.start.component(ii), ends.end.component(ii));
        if (s - e).abs() < tolerance {
            let side = if ii == 0 {
                SurfParamType::U
            } else {
                SurfParamType::V
            };
            let param = (s + e) / 2.0;
            if is_iso_curve_at(curve, side, param, tolerance)? {
                return Ok(Some((side, param)));
            }
        }
    }
    Ok(None)
}

/// Not upstream (#21421): the seam [`is_iso_curve_on_seam`] finds the UV curve on, as the
/// constant direction and the exact bound of the surface's natural domain in it (the range's
/// start when the curve's parameter is within a thousandth of the range of it, else its end);
/// `None` when the curve is not an iso curve on a seam.
///
/// # Errors
///
/// Those of [`is_iso_curve`] and the closure test.
pub fn iso_curve_seam(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
) -> Result<Option<(SurfParamType, f64)>> {
    let Some((side, param)) = is_iso_curve(k, curve)? else {
        return Ok(None);
    };
    let bounds = surface.natural_uv_domain_with_nurb(k)?;
    let closed = surface.is_closed(k, &bounds, side, None, false)?.0;
    let (lo, hi) = if side == SurfParamType::U {
        (bounds.min().x, bounds.max().x)
    } else {
        (bounds.min().y, bounds.max().y)
    };
    let range = Extent1d::from_raw(lo, hi);
    let tolerance = range.length() / 1000.0;
    if !closed {
        return Ok(None);
    }
    Ok(if (param - range.min()).abs() < tolerance {
        Some((side, range.min()))
    } else if (param - range.max()).abs() < tolerance {
        Some((side, range.max()))
    } else {
        None
    })
}
