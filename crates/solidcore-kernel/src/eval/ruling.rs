// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::ruling` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry10::eval::ruling::*;

use super::CurveEval;
use crate::math::det;
use crate::math::Vec3;
use std::f64::consts::{PI, TAU};

#[cfg(test)]
pub mod tests;
