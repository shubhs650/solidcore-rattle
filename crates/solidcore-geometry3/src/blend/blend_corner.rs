// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::blend::blend_corner::*;
pub(crate) use ::solidcore_geometry2::blend::blend_corner::*;

pub mod mixed;
pub mod tight_spec;
