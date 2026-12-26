// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_offset1::topology::*;
pub(crate) use ::solidcore_offset2::topology::*;

pub(crate) use solidcore_kernel::topology::*;

pub mod brep;
