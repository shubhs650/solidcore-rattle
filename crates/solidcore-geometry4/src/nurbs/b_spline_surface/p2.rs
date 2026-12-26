// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::p2::*;

use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::error::nurbs::BSplineFailure;
use crate::error::{ignore_status, ignored, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::object::NotifyOperation;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::WorkCounters;
use crate::math::{EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, ControlPointForm, CurveCanonical, NurbCircleParam,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::nurbs_crv::crv_point_by_insertion;
use crate::nurbs::nurbs_srf::{is_nsrf_degenerate, split_srf};
use crate::nurbs::srf_basic::Direction;
use crate::nurbs::srf_tool::p1::{extract_iso_crv, extract_patch, ISO_MULT_ABOVE_DEGREE};

use super::p1::{
    BSplineSurface, BSplineSurfaceForm, BoundingBoxRequest, CanonicalSurfaceData, SurfParamType,
};

pub const OP_ISO: &str = "nurbs::b_spline_surface::p2::BSplineSurface::create_iso_parametric_curve";
pub const OP_REV: &str = "nurbs::b_spline_surface::p2::BSplineSurface::create_surf_of_revolution";

/// `CreateSurfOfRevolution`'s `SER(v.Unitize())` of a zero vector: the
/// `SM_ERR_INVALID_INPUT` that `SmVector3d::Unitize` returns.
pub fn unitize_status() -> SolidError {
    SolidError::b_spline(OP_REV, BSplineFailure::ZeroAxis)
}
pub const OP_PLANE: &str =
    "nurbs::b_spline_surface::p2::BSplineSurface::create_trimmed_plane_from_ruled";
pub const OP_DEGEN: &str = "nurbs::b_spline_surface::p2::BSplineSurface::is_degenerate_point";

/// The options of [`BSplineSurface::create_iso_parametric_curve`].
#[derive(Debug, Clone, Copy, Default)]
pub struct IsoCurveOptions {
    /// Domain whose bounds replace the natural domain and to which the curve is
    /// trimmed (`pOptDomain`).
    pub domain: Option<Extent2d>,
    /// Also build the UV line of the curve (`pOptUVIsoCurve`).
    pub uv_iso_curve: bool,
}

/// The result of [`BSplineSurface::create_sphere_from_arcs`].
#[derive(Debug, Clone)]
pub struct SphereFromArcs {
    /// Indices of the input arcs, ordered counter-clockwise about the sphere
    /// (`rCCWArcs`).
    pub ccw_arcs: Vec<usize>,
    /// Orientation of each of them relative to that order (`rOrients`).
    pub orients: Vec<OrientType>,
    /// The sphere, a surface of revolution (`rpNewSphere`).
    pub sphere: BSplineSurface,
}

/// An `SmCurve::IsArc` result: frame, radius, start and end angle (degrees).
pub struct ArcData {
    pub frame: Axis2Placement,
    pub radius: f64,
    pub start_deg: f64,
    pub end_deg: f64,
}

/// (not upstream) The generator of a three-arc sphere run on along its great circle, from
/// the pole `pole` past its other end `other` to `reach` degrees from the pole and 10% on
/// (as the sweep's angle takes 10% on), short of the antipode, in the generator's own
/// direction: from the pole where `from_pole`, else towards it ([`far_side_reach`]).
pub fn run_on_generator(
    centre: Point3,
    radius: f64,
    pole: Point3,
    other: Point3,
    from_pole: bool,
    reach: f64,
) -> Result<BSplineCurve> {
    use crate::math::det;
    let x = (pole - centre).unitize()?;
    let along = other - centre;
    let y = (along - x * along.dot(x)).unitize()?;
    let run = (reach * 1.1).min(179.0).max(reach);
    let mut frame = Axis2Placement::IDENTITY;
    if from_pole {
        frame.set_canonical(centre, x, y)?;
    } else {
        // from the far end back to the pole: the far end's direction, turning towards x
        let t = run.to_radians();
        let far = x * det::cos(t) + y * det::sin(t);
        frame.set_canonical(centre, far, x)?;
    }
    BSplineCurve::create_circle_segment(3, &frame, radius, 0.0, run, NurbCircleParam::Quadratic)
}

/// The parts of `SmPlane(point, x_dir, y_dir, (1, 1), domain)` that
/// `CreateTrimmedPlaneFromRuled` uses.
pub struct PlaneData {
    /// `EvaluateNormal` at the domain centre.
    pub normal: Vec3,
    /// The points at the natural domain corners `(0, 0)`, `(0, 1)`, `(1, 0)`, `(1, 1)`
    /// (relative).
    pub corners: [Point3; 4],
}

/// Makes the last control point of `trimmed`, a piece of `whole` ending at `u` inside its
/// domain, [`crv_point_by_insertion`]`(whole, u)` (not upstream, #17896): the point the
/// iso curve's neighbouring side starts or ends at, by the same arithmetic. A piece that
/// does not end at `u` (an interval the trim left whole) is not touched.
pub fn end_at_insertion_point(trimmed: &mut BSplineCurve, whole: &NlCurve, u: f64) -> Result<()> {
    let whole_end = whole.knots().last().copied();
    let piece = trimmed.nurb_ref()?;
    if piece.knots().last().copied() != Some(u) || whole_end.is_none_or(|e| u >= e) {
        return Ok(());
    }
    let end = crv_point_by_insertion(whole, u)?;
    let mut piece = piece.clone();
    if let Some(last) = piece.cpts_mut().last_mut() {
        *last = end;
    }
    trimmed.set_from_gw_nurb(Some(&piece))
}

/// Expands `ivl` relatively by 100 (degree 1), 1 (degree 2) or 0.5.
pub fn expand_by_degree(ivl: &mut Extent1d, deg: usize) {
    if deg == 1 {
        ivl.expand_relative(100.0);
    } else if deg == 2 {
        ivl.expand_relative(1.0);
    } else {
        ivl.expand_relative(0.5);
    }
}
