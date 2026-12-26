// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::heal::*;
pub(crate) use ::solidcore_geometry1::heal::*;
pub(crate) use ::solidcore_geometry4::heal::*;
pub(crate) use ::solidcore_geometry6::heal::*;
pub(crate) use ::solidcore_geometry7::heal::*;
pub(crate) use ::solidcore_geometry8::heal::*;

pub mod face_props;
pub mod gap;
pub mod stitch;
