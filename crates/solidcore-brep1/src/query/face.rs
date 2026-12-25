// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry8::query::face::*;

pub mod bounds_memo;
pub mod p2;
pub mod p4;

// Supported public paths; numbered modules are implementation partitions.
pub use bounds_memo::key_of_face;
