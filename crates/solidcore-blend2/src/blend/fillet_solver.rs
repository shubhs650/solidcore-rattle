// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_solver::*;

pub mod curve_blend_sih;
pub mod p1;
pub mod p2;
pub mod p4;
pub mod p5;

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::{FilletSurfaceGenerator, FilletSurfaceGeneratorType};
