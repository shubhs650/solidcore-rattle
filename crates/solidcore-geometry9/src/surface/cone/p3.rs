// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::cone::p3::*;
pub(crate) use ::solidcore_geometry5::surface::cone::p3::*;
pub(crate) use ::solidcore_geometry6::surface::cone::p3::*;
pub(crate) use ::solidcore_geometry7::surface::cone::p3::*;
use crate::methods::*;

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
use crate::surface::surf_of_revolution::p3::Revolved;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p2::{SurfaceIntersection, TsectCurveType, CONE_TYPE, CYLINDER_TYPE};
use crate::surface::surface::{Surface, SurfaceKind};

impl Revolved for Cone {
    fn as_surf_of_revolution(&self) -> &SurfOfRevolution {
        self.rev()
    }
    fn convert_domain_from_nurbs_to_step(&self, k: &Kernel, domain: &Extent2d) -> Result<Extent2d> {
        crate::surface::surface::p1::convert_domain_from_nurbs_to_step_with(domain, |uv| {
            self.convert_uv_from_nurbs_to_step(k, uv)
        })
    }
}
