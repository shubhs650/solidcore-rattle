// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p1` has in this crate, besides all that the crates below have under this name.


use crate::error::intersect::IntersectFailure;
use crate::error::{native_failure, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{
    max2, rad_to_deg, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::NOZ;
use crate::surface::surface::p2::UNSURE;

/// `SM_SUCCESS` (`SmMessages.h`).
pub use crate::error::SM_SUCCESS;

/// `SM_ERR_OUTSIDE_OF_DOMAIN` (`SmMessages.h`): `CheckSeamJump` cannot snap a seam
/// jump within tolerance.
pub use crate::error::SM_ERR_OUTSIDE_OF_DOMAIN;
