// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::fillet_solver::*;
pub use ::solidcore_blend2::blend::fillet_solver::*;
pub use ::solidcore_blend3::blend::fillet_solver::*;
pub use ::solidcore_blend4::blend::fillet_solver::*;

pub mod curve_blend_sih;
pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;

pub mod surfaces;
pub mod trace_reach;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::{FilletSurfaceGenerator, FilletSurfaceGeneratorType};
