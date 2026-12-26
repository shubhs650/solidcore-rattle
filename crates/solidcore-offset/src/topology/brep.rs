// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::topology::brep::*;
pub use ::solidcore_offset2::topology::brep::*;
pub use ::solidcore_offset3::topology::brep::*;

pub use solidcore_kernel::topology::brep::*;

pub mod local_events;
pub mod local_operation;
