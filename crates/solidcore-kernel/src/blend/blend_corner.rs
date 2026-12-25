// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep1::blend::blend_corner::*;

pub mod mixed;
pub mod on_face;
pub mod patch;
pub mod proved_trim;
