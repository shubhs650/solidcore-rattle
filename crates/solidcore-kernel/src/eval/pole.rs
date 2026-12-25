// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::pole` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry1::eval::pole::*;
use super::spline::{Partials, MAX_PARTIAL_ORDER};
use super::vec::VecExt;
use super::EvalError;
use crate::math::det;
use crate::math::Vec3;

#[cfg(test)]
pub mod tests;
