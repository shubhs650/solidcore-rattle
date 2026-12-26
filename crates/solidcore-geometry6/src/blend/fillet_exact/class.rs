// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_exact::class` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::blend::fillet_exact::class::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_exact::class::*;

use crate::error::blend::BlendFailure;
use crate::error::{Result, SolidError};
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{det, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::Side;
use crate::surface::cone::Cone;
use crate::surface::sphere::Sphere;
use crate::surface::surface::p2::PLANE_TYPE;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::torus::Torus;

/// The cone's data (`GetZAxis`, `GetRadius(0)`, `GetRadius(1)`, `IsCylinder`,
/// `GetOrigin`).
pub struct ConeData {
    pub z: Vec3,
    pub r0: f64,
    pub r1: f64,
    pub cylinder: bool,
    pub origin: Point3,
}

impl ConeData {
    pub fn of(c: &Cone) -> Self {
        let frame = c.canonical().origin;
        Self {
            z: frame.z_axis(),
            r0: c.radius(0.0),
            r1: c.radius(1.0),
            cylinder: c.is_cylinder(),
            origin: frame.origin(),
        }
    }
}

/// A torus's data (its placement's origin and Z axis, its major and minor radii).
pub struct TorusData {
    pub origin: Point3,
    pub axis: Vec3,
    pub major: f64,
    pub minor: f64,
}

impl TorusData {
    pub fn of(t: &Torus) -> Self {
        let frame = t.base.position;
        Self {
            origin: frame.origin(),
            axis: frame.z_axis(),
            major: t.major_radius,
            minor: t.minor_radius,
        }
    }
}
