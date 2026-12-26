// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::construction` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_offset1::offset::construction::*;
pub(crate) use ::solidcore_offset2::offset::construction::*;

pub mod extract;
pub mod extract_sheet;
pub mod labels;
pub mod mitres;

pub(crate) use solidcore_kernel::offset::construction::bernstein;
pub(crate) use solidcore_kernel::offset::construction::sheets;
