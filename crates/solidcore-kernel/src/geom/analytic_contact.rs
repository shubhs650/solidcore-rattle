// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::analytic_contact` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::analytic_contact::*;

use std::cmp::Ordering;

use super::analytic_sign::{
    decide, err, in_window, plane_side, vec_in_window, x_diff, x_diff3, x_dot, x_mul, x_norm2,
    x_sign, x_sum,
};
use crate::math::Vec3;

#[cfg(test)]
#[path = "analytic_contact_tests.rs"]
pub mod tests;
