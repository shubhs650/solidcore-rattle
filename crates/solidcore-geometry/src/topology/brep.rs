// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::topology::brep::*;

pub mod p1;
pub mod p3;
pub mod p5;
pub mod validation;
