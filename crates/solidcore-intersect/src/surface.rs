// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry10::surface::*;

pub mod plane;
pub mod sphere;
pub mod surf_of_extrusion;
pub mod surf_of_revolution;
#[allow(clippy::module_inception)]
pub mod surface;
