// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_intersect::surface::*;

pub mod offset_surface;
pub mod procedural_blend;
#[allow(clippy::module_inception)]
pub mod surface;
