// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::primitive::primitive_creation::*;

pub mod p2;
pub mod p3;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::Boolean2d;
