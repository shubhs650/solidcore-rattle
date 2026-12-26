// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::datum::curve` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::datum::curve::*;
pub use ::solidcore_geometry5::geom::datum::curve::*;
pub use ::solidcore_geometry10::geom::datum::curve::*;

use super::{unit_or_no_direction, Circle, DatumFailure, Line, Tolerances};
use crate::curve::from_parameters::from_parameters;
use crate::error::{Result, SolidError};
use crate::eval::{Curve as Record, Frame};
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::math::gamma;

#[cfg(test)]
pub mod tests;
