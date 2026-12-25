// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::profile::line_family` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry9::prism::profile::line_family::*;

pub mod clip;
pub mod generate;

use crate::math::Vec2;

pub use generate::{clip, Mark};
pub use support::dot_region;
