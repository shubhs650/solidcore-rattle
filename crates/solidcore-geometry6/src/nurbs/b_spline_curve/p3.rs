// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::nurbs::b_spline_curve::p3::*;
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p3::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_curve::p3::*;
use crate::methods::*;

use crate::curve::curve::p2::{Curve, CurvePropertyType};
use crate::curve::curve::p7::{PropertyAnalysis, PropertyAnalysisOptions};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::error::nurbs::BSplineFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::{labels, AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_point_distance, plane_point_distance, point_project_to_plane,
    segment_point_distance,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::solution_array::{ObjectKind, SolutionEnd, SolutionObject, SolutionType};
use crate::geom::tol::{
    is_zero_to_tol, tol3d, xsect_tol_3d_from_zones, zone_tol_3d, SmallTopoType, ZONE_TOL_3D,
};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, max3, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::analysis::analysis_key;
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::b_spline_curve::p2::{BoundingBoxRequest, ControlPointForm};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::geom::dist_cpt_cpt;
use crate::nurbs::nurbs_crv::to_euclid;
use crate::surface::surface::Surface;

/// The kernel settings an analysis depends on, for [`analysis_key`]: every field of
/// [`crate::kernel::Tolerances`] bit for bit (destructuring exhaustively so new fields
/// cannot be missed) plus [`crate::kernel::UpstreamFixes`] packed as a bitmask.
pub fn analysis_settings(k: &Kernel) -> Vec<u64> {
    let crate::kernel::Tolerances {
        zone_tol_3d,
        xsect_tol_3d,
        approx_tol_3d,
        ang_tol_deg,
        tol_gap_gain,
        model_size_estimate,
        large_small_size_ratio,
    } = k.tolerances;
    let mut settings = Vec::new();
    let _ = settings.try_reserve(9);
    settings.extend_from_slice(&[
        zone_tol_3d.to_bits(),
        xsect_tol_3d.to_bits(),
        approx_tol_3d.to_bits(),
        ang_tol_deg.to_bits(),
        tol_gap_gain.to_bits(),
        model_size_estimate.to_bits(),
        large_small_size_ratio.to_bits(),
    ]);
    let mut word = 0u64;
    let mut bit = 0u32;
    for (_, on) in k.fixes.flags() {
        if on {
            word |= 1u64 << bit;
        }
        bit += 1;
        if bit == 64 {
            settings.push(word);
            word = 0;
            bit = 0;
        }
    }
    if bit > 0 {
        settings.push(word);
    }
    settings
}

/// `SmTol::IsDegenerate(const SmObject*)` of `curve` (its `SmCurve_TYPE` branch,
/// computed here): `IsDegenerate` at the intersection tolerance of two zone
/// tolerances of the curve, where a curve without edge (a B-spline here has no owner)
/// has the system zone tolerance (`SmTol::GetZoneTol3d(const SmObject*)`).
pub fn tol_is_degenerate(k: &Kernel, is_degenerate: &dyn Fn(f64) -> Result<bool>) -> Result<bool> {
    let zone = zone_tol_3d(k, SmallTopoType::NormalSize);
    let xsect = xsect_tol_3d_from_zones(k, zone, zone);
    is_degenerate(xsect)
}

/// The virtual methods of a class derived from `SmBSplineCurve` that
/// `SmBSplineCurve::AssertValid` calls on `this`.
pub struct DerivedOverrides<'a> {
    /// `GetDegree` (`None`: the NURB's degree, the base method).
    pub degree: Option<usize>,
    /// `IsAnalytic`.
    pub analytic: bool,
    /// `IsBounded`.
    pub bounded: bool,
    /// `IsDegenerate(tol)` over the natural interval.
    pub is_degenerate: &'a dyn Fn(f64) -> Result<bool>,
    /// Not upstream: the surface of the face whose UV trim this curve is
    /// (`GetEdgeuse()->GetFace()->GetSurface()`), WR-560; `None` for any other curve.
    pub trim_surface: Option<&'a Surface>,
    /// Not upstream: the edge this curve is the 3D curve or a UV trim of
    /// (`GetEdge()`, `GetEdgeuse()->GetEdge()`), read for WR-668's zero-speed tangent
    /// ends; `None` for a curve on no edge.
    pub edge_ends: Option<&'a EdgeEnds>,
}

/// Methods of [`BSplineCurve`] that need more than its own crate has.
pub trait BSplineCurveInGeometry6Part3: Sized {
    fn trimmed(&self, k: &Kernel, lo: f64, hi: f64) -> Result<Option<Self>>;
}

impl BSplineCurveInGeometry6Part3 for BSplineCurve {
    /// A copy trimmed to `[lo, hi]` ([`BSplineCurve::trim`]), or `None` where the trim
    /// fails.
    fn trimmed(&self, k: &Kernel, lo: f64, hi: f64) -> Result<Option<Self>> {
        let mut copy = self.clone();
        let mut interval = Extent1d::from_min_max(lo, hi);
        Ok(ignored(copy.trim(k, &mut interval, TrimMode::Notify))?.map(|()| copy))
    }
}

/// `pUVTrimCurve->AssertNoPeriodicJump(bClosedU, bClosedV, rSurfaceUVDomain)` for a
/// curve of any B-spline kind: [`BSplineCurve::assert_no_periodic_jump`] of its
/// `SmBSplineCurve` part, a line's NURB made on a copy first (`GetPolygon`'s
/// `GetOrCreateGwNurbPointer`; upstream makes it on the curve itself).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a curve that is not an `SmBSplineCurve` (upstream's
/// UV trim curves always are); those of [`BSplineCurve::assert_no_periodic_jump`].
pub fn assert_no_periodic_jump_of(
    curve: &Curve,
    surface_closed_u: bool,
    surface_closed_v: bool,
    surface_uv_domain: &Extent2d,
) -> Result<bool> {
    use crate::curve::curve::p2::CurveKind;
    let base = match curve.kind() {
        CurveKind::BSpline(c) => std::borrow::Cow::Borrowed(c),
        CurveKind::Line(c) => c.base_with_nurb()?,
        CurveKind::Ellipse(c) => std::borrow::Cow::Borrowed(c.base()),
        CurveKind::Parabola(c) => std::borrow::Cow::Borrowed(c.base()),
        CurveKind::Hyperbola(c) => std::borrow::Cow::Borrowed(c.base()),
        _ => {
            return Err(SolidError::invalid_input(
                "nurbs::b_spline_curve::p3::assert_no_periodic_jump",
                "the curve is not an SmBSplineCurve",
            ));
        }
    };
    base.assert_no_periodic_jump(surface_closed_u, surface_closed_v, surface_uv_domain)
}
