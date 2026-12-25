// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edgeuse` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry6::topology::edgeuse::*;

pub mod p3;

// Supported public paths; numbered modules are implementation partitions.
pub use p3::BinormalOptions;
