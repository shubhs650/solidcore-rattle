// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry2::curve::*;

#[allow(clippy::module_inception)]
pub mod curve;
pub mod hyperbola;
pub mod line;
pub mod parabola;

use crate::error::{Result, SolidError};
