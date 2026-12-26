// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::relief_field` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::surface::relief_field::*;
pub use ::solidcore_geometry7::surface::relief_field::*;

use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::{det, Vec3};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW};
use crate::nurbs::offset_field::{Lock, Locks, OffsetField};
use crate::nurbs::srf_basic::Surface;
use crate::nurbs::srf_rebuild::uniform_on;
use crate::surface::cylinder_circle::Cylinder;

#[cfg(test)]
#[path = "relief_field_tests.rs"]
pub mod tests;
