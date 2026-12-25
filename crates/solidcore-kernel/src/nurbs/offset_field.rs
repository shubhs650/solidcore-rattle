// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::offset_field` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry2::nurbs::offset_field::*;

use crate::error::{Result, SolidError};
use crate::math::Vec3;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW};
use crate::nurbs::srf_basic::{Direction, Surface};
use crate::nurbs::srf_tool::{p1::insert_knots, p2::elevate_degree};

#[cfg(test)]
#[path = "offset_field_tests.rs"]
pub mod tests;
