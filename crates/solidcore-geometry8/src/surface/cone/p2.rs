// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::cone::p2::*;
pub(crate) use ::solidcore_geometry6::surface::cone::p2::*;
pub(crate) use ::solidcore_geometry7::surface::cone::p2::*;
use crate::methods::*;

use super::Cone;
use crate::curve::curve::Curve;
use crate::curve::ellipse::{Ellipse, EllipseOptions};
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
use crate::geom::tol::{approx_tol3d, is_zero};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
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

/// Methods of [`Cone`] that need more than its own crate has.
pub trait ConeInGeometry8Part2: Sized {
    fn rebuild_cone_polar_converter(&mut self, k: &Kernel) -> Result<()>;
}

impl ConeInGeometry8Part2 for Cone {
    /// Rebuilds the polar converter with the cone's iso curves
    /// (`RebuildPolarConverter`, which calls the virtual `CreateIsoParametricCurve`).
    fn rebuild_cone_polar_converter(&mut self, k: &Kernel) -> Result<()> {
        let inside_out = self.inside_out;
        self.rev.rebuild_polar_converter(k, &|s, k, p, t| {
            Ok(super::p1::cone_iso_curve(s, inside_out, k, p, t, None, false)?.curve)
        })
    }
}
