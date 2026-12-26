// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::*;

pub mod bend_volume;
#[allow(clippy::module_inception)]
pub mod surface;
pub mod twist_volume;
pub mod unbend_volume;
pub mod volume;
