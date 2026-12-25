// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend3::blend::fillet_solver::*;

pub mod p4;
pub mod p5;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::{FilletSurfaceGenerator, FilletSurfaceGeneratorType};
