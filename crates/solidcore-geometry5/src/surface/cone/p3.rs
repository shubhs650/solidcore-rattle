// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::cone::p3::*;

use super::ConeStepInversion;
use crate::curve::ellipse::EllipseOptions;
use crate::curve::line::{BoundedLineOptions, CurveLocationType, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    circle_coplanar_circle_intersect_in_contact, line_closest_point, line_plane_intersect,
    parallelogram_cross_vectors, CircleCircle,
};
use crate::geom::geom_utility::p2::segment_segment_intersect;
use crate::geom::tol::are_same_to_tol;
use crate::geom::tol::is_zero;
use crate::geom::tol::within_contact_tol;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::math::det;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p3::bounded_scale;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BoundingBoxRequest, LocationType};
use crate::surface::plane::Plane;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p2::CONE_TYPE;
use crate::surface::surface::p2::CYLINDER_TYPE;

/// Not upstream (#24264): whether the piece over `piece` (within `u_range`) of the
/// hyperbola `(a cosh u, b sinh u)` clears the sharp-end splitting threshold. Its
/// smallest radius of curvature, `(a^2 sinh^2 u +
/// b^2 cosh^2 u)^(3/2) / (a b)` at the `u` nearest the vertex, above a ten-thousandth of
/// its average speed, the diagonal of its box over the length of `piece`
/// ([`bounded_scale`], read as [`BSplineCurve::split_sharp_ends`] reads it). The radius at
/// the vertex is `b^2 / a`, `d tan(a)` of the cone, while the speed grows to `a sinh u`
/// along the axis: a slender wall (slope 1e-3, radius 0.004) cut over its height reads as
/// a kink, which the general intersector's pieces do not.
pub fn resolves_its_vertex(piece: Extent1d, u_range: Extent1d, a: f64, b: f64) -> bool {
    let (u0, u1) = (piece.min(), piece.max());
    let slack = EFF_ZERO * (1.0 + u_range.min().abs().max(u_range.max().abs()));
    if !(u0 < u1 && u0 >= u_range.min() - slack && u1 <= u_range.max() + slack) {
        return false;
    }
    let nearest = u0.max(0.0).min(u1);
    let farthest = u0.abs().max(u1.abs());
    let along = a * (det::cosh(farthest) - det::cosh(nearest));
    let across = b * (det::sinh(u1) - det::sinh(u0));
    let (tol, _) = bounded_scale(det::hypot(along, across), u1 - u0);
    let (sh, ch) = (det::sinh(nearest), det::cosh(nearest));
    let speed_sq = a * a * sh * sh + b * b * ch * ch;
    let radius = speed_sq * sqrt(speed_sq) / (a * b);
    radius.is_finite() && tol.is_finite() && radius > tol
}
