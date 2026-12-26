// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_geom::*;
pub(crate) use ::solidcore_blend2::blend::fillet_geom::*;

pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod p6;
pub mod tangent_end_rib;

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::{FilletCornerType, FilletErrorType};
