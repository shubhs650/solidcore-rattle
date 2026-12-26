// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::outline` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub use ::solidcore_geometry2::eval::outline::*;
pub use ::solidcore_geometry10::eval::outline::*;

pub mod pieces;

use super::query::Query;
use super::vec::VecExt;
use crate::error::{Result, SolidError};
use crate::math::Vec3;
