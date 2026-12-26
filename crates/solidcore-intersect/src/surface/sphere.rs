// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::sphere` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::sphere::*;
pub(crate) use ::solidcore_geometry6::surface::sphere::*;
pub(crate) use ::solidcore_geometry8::surface::sphere::*;
pub(crate) use ::solidcore_geometry9::surface::sphere::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_coplanar_circle_intersect, point_project_to_plane,
    shell_sort_double_array, triangle_decomposition,
};
use crate::geom::geom_utility::p2::{
    sphere_circle_sphere_circle_intersect, ContinuityType, CurveIntersection,
};
use crate::geom::tol::{are_same, are_same_to_tol, is_zero};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    max2, min2, rad_to_deg, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_PARAM, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, IsoCurveOptions, LocationType, SurfParamType,
};
use crate::nurbs::math::gamma;
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::nurbs_srf::copy_nurb_surface;
use crate::surface::cone::Cone;
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::plane::Plane;
use crate::surface::surf_of_revolution::{
    iso_circles_both_ways, test_for_iso_circles, IsoCircles, RevolutionIsoCurve, Revolved,
    SurfOfRevolution,
};
use crate::surface::surface::p1::convert_domain_from_nurbs_to_step_with;
use crate::surface::surface::p2::{
    scale_step_angular_derivatives, Surface, SurfaceIntersection, SurfaceKind, TsectCurveType,
    SPHERE_TYPE,
};
use crate::surface::torus::Torus;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// Methods of [`Sphere`] that need more than its own crate has.
pub trait SphereInIntersect: Sized {
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<SurfaceIntersection>;
}

impl SphereInIntersect for Sphere {
    /// The intersection curves of this sphere over `uv_domain` with `other` over
    /// `other_uv_domain` (`GlobalSurfaceIntersect`): the special cases of a plane or
    /// a surface of revolution ([`Self::intersect_with_plane`],
    /// [`SurfOfRevolution::intersect_with_sphere`]); where they need more, and for any
    /// other surface, the general intersection is called.
    ///
    /// # Errors
    ///
    /// Those of the special cases; [`SolidError::Unported`] for the general
    /// intersection (see the module docs).
    #[allow(clippy::too_many_arguments)] // upstream's argument list
    fn global_surface_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<SurfaceIntersection> {
        // (the sphere as the `this` of the general intersection: an unowned copy)
        Surface::from(self.clone()).global_surface_intersect(
            k,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d,
            ang_tol_rad,
        )
    }
}
