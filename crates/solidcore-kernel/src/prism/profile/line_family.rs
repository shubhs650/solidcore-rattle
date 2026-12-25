// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::profile::line_family` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry10::prism::profile::line_family::*;

pub mod support;

use crate::math::Vec2;

pub use generate::{clip, Mark};
pub use support::dot_region;

#[cfg(test)]
pub mod clip_tests;
#[cfg(test)]
pub mod generate_tests;
#[cfg(test)]
pub mod phase_tests;
