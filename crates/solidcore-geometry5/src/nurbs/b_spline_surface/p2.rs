// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::p2::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface::p2::*;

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
use crate::surface::plane::Plane;

use super::p1::{
    BSplineSurface, BSplineSurfaceForm, BoundingBoxRequest, CanonicalSurfaceData, SurfParamType,
};

/// `new SmPlane(point, x_dir, y_dir, (1, 1), domain)`, its normal
/// (`EvaluateNormal`) and the points at the corners of its natural domain
/// (`EvaluatePoint` at `GetMin`, `(0, 1)`, `(1, 0)`, `GetMax`).
pub fn new_plane(point: Point3, x_dir: Vec3, y_dir: Vec3, domain: &Extent2d) -> PlaneData {
    let plane = Plane::new(point, x_dir, y_dir, Vec2::new(1.0, 1.0), domain);
    let normal = plane.evaluate_normal();
    let plane_domain = plane.natural_uv_domain();
    let corners = [
        plane.evaluate_point(plane_domain.min()),
        plane.evaluate_point(plane_domain.evaluate(0.0, 1.0)),
        plane.evaluate_point(plane_domain.evaluate(1.0, 0.0)),
        plane.evaluate_point(plane_domain.max()),
    ];
    PlaneData { normal, corners }
}
