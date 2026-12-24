// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::analytic_sign` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::analytic_sign::*;

use std::cmp::Ordering;

use super::expansion::{add_mul_into, grow_into_checked, sign};
use crate::math::Vec3;

#[cfg(test)]
#[path = "analytic_sign_tests.rs"]
pub mod tests;
