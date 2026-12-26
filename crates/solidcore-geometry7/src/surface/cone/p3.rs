// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::cone::p3::*;
pub(crate) use ::solidcore_geometry5::surface::cone::p3::*;
pub(crate) use ::solidcore_geometry6::surface::cone::p3::*;

use super::{Cone, ConeStepInversion};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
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
use crate::geom::tol::{
    approx_tol3d, are_same_to_tol, contact_tol_3d, is_zero, within_contact_tol,
};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p3::bounded_scale;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BoundingBoxRequest, LocationType};
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::plane::Plane;
use crate::surface::sphere::Sphere;
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p2::{SurfaceIntersection, TsectCurveType, CONE_TYPE, CYLINDER_TYPE};
use crate::surface::surface::{Surface, SurfaceKind};

/// Full inputs for the general intersector callback, including edge flags and
/// optional tolerances which the analytic routines do not use.
pub struct GeneralIntersectionRequest<'a> {
    /// Creation context and tolerances.
    pub kernel: &'a Kernel,
    /// This cone (retain its analytic overrides).
    pub cone: &'a Cone,
    /// This cone's requested NURB domain.
    pub domain: &'a Extent2d,
    /// The other surface.
    pub other: IntersectTarget<'a>,
    /// Its requested NURB domain.
    pub other_domain: &'a Extent2d,
    /// Surface boundary participation flags, in operand order.
    pub use_surface_edges: [bool; 2],
    /// Optional approximation tolerance, before context clamping.
    pub approx_tol_3d: Option<f64>,
    /// Optional angular tolerance in radians.
    pub ang_tol_rad: Option<f64>,
}

/// World-coordinate rounding allowance when a boolean shifted far-from-origin operands back
/// near the origin (`TemporaryBrepTransform::shift_scale`):
///
/// Each cylinder carries world-scale quantization from rigid placement (`3` mul + `2` add +
/// `1` translate = `6` flops per coordinate) and the boolean's origin shift (`1` sub per
/// coordinate, `7` flops per coordinate; rounded to `8` including projection onto the common
/// plane). Both the axis origin and the generator endpoint carry this error (`2` points per
/// cylinder, Euclidean norm factor `sqrt(3) < 2`), and the tangent contact midpoint combines
/// two cylinders (`0.5 * (e_1 + e_2) + e_r`, at most `2 * sqrt(3) * gamma(8) * S < gamma(32) * S`
/// for `S = k.origin_shift_scale()`). Zero when no origin shift is active.
pub fn shifted_origin_rounding(k: &Kernel) -> f64 {
    crate::nurbs::math::gamma(32) * k.origin_shift_scale()
}

pub fn ellipse_contains(k: &Kernel, curve: &Curve, point: Point3) -> Result<bool> {
    let CurveKind::Ellipse(ellipse) = curve.kind() else {
        return Err(SolidError::surface(
            OP,
            SurfaceFailure::Defect {
                why: "a curve compared is not an ellipse, though both callers compare only \
                      the ellipse arcs the cone/cone branch built",
            },
        ));
    };
    Ok(ellipse.step_inversion(k, point, true, 0.0).1 != Some(CurveLocationType::Exterior))
}
