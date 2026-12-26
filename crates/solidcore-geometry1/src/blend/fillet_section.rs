// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::blend::fillet_section::*;
pub(crate) use ::solidcore_geom::blend::fillet_section::*;

pub mod continuation;
pub mod form;
pub mod offset_box;
#[cfg_attr(target_feature = "sse2", path = "fillet_section/taylor_model.rustc.rs")]
pub mod taylor_model;
