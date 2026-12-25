// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry10::topology::brep::*;

pub mod outer_shells;
pub mod p1;
pub mod p2;
pub mod p3;
pub mod validation;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::edges;
pub use p1::faces;
pub use p1::regions;
pub use p1::ParallelProjectionOptions;
