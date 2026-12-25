// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::p2` has in this crate, besides all that the crates below have under this name.


use crate::curve::ellipse::EllipseOptions;
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_plane_intersect, line_point_distance, shell_sort_double_array,
};
use crate::geom::geom_utility::p2::{circle_plane_intersect, CurveIntersection};
use crate::geom::tol::is_zero;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, IsoCurveOptions, LocationType, SurfParamType,
};
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::nurbs_srf::copy_nurb_surface;
use crate::surface::implicit;
use crate::surface::surf_of_revolution::p1::circle_direction_is_lost;

pub const OP_OFFSET: &str = "surface::cone::p2::Cone::create_offset_surface";
pub const OP_NURB_CYLINDER: &str = "surface::cone::p2::Cone::is_nurb_surface_cylinder";
pub const OP_REBUILD: &str = "surface::cone::p2::Cone::rebuild_step_from_nurb_parameters";
pub const OP_REPARAM: &str = "surface::cone::p2::Cone::reparameterize";
pub const OP_TRIM: &str = "surface::cone::p2::ellipse_trim_intervals";

/// `ANALYTIC_TOL_SCALE` (`SmConfig.h`).
pub const ANALYTIC_TOL_SCALE: f64 = 100.0;

/// A circular iso curve found by `IsArc` (or the apex of a cone with a vertex).
#[derive(Debug, Clone, Copy)]
pub struct IsoArc {
    /// `s*RefFrame`: origin at the centre, X towards the start point.
    pub frame: Axis2Placement,
    /// `d*Rad`.
    pub radius: f64,
    /// `d*StartAng`.
    pub start_ang: f64,
    /// `d*EndAng`.
    pub end_ang: f64,
}

/// The linear (generator) direction test shared by the recogniser and the rebuild:
/// `SM_SP_V` for a u of degree 1 with two control points, `SM_SP_U` for such a v,
/// else `SM_SP_NEITHER`.
pub fn linear_iso_param(s: &BSplineSurface) -> SurfParamType {
    if s.degree(SurfParamType::U) == 1 && s.number_control_points(SurfParamType::U) == 2 {
        SurfParamType::V
    } else if s.degree(SurfParamType::V) == 1 && s.number_control_points(SurfParamType::V) == 2 {
        SurfParamType::U
    } else {
        SurfParamType::Neither
    }
}

/// The point at the middle of the natural interval of a degenerate iso curve (status
/// ignored upstream: `SM_UNDEF_DOUBLE` on failure).
pub fn mid_point(curve: &BSplineCurve) -> Result<Point3> {
    Ok(ignored(curve.evaluate_point(curve.natural_interval().mid()))?.unwrap_or(Vec3::UNDEF))
}

/// What [`end_circles`] finds at the two ends of the sweep.
pub enum EndCircles {
    /// The top and bottom circles (one of zero radius at a vertex).
    Found(IsoArc, IsoArc),
    /// The end iso curves are not two arcs or an arc and a degenerate curve.
    NotCircular,
    /// The construction of an end iso curve failed with this error (upstream's
    /// `return FALSE`, which the cone tests take for "not a cone").
    IsoFailed(SolidError),
}

/// Top/bot start angles, end angles or x axes vary by more than `ang_tol`.
pub fn twisted(top: &IsoArc, bot: &IsoArc, ang_tol: f64) -> Result<bool> {
    // (AngleBetween's status is ignored upstream: its angle is then 0)
    let twist_ang = ignored(top.frame.x_axis().angle_between(bot.frame.x_axis()))?.unwrap_or(0.0);
    Ok((top.start_ang - bot.start_ang).abs() > ang_tol
        || (top.end_ang - bot.end_ang).abs() > ang_tol
        || twist_ang.abs() > ang_tol)
}

/// The segment classification of `sm_GetEllipseTrimIntervals` (`bInside[ii]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Inside {
    /// `FALSE`.
    No,
    /// `TRUE`.
    Yes,
    /// `UNSURE`: a degenerate segment, classified by its neighbours.
    Unsure,
}
