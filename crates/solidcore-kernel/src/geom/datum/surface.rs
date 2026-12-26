// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::datum::surface` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::datum::surface::*;
pub use ::solidcore_geometry4::geom::datum::surface::*;

use super::{extent, tilt_within, unit_or_no_direction, Analytic, DatumFailure, Line, Tolerances};
use crate::eval::{Frame, Surface};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::{Result, SolidError};
use std::f64::consts::FRAC_PI_2;

#[cfg(test)]
pub mod tests;
