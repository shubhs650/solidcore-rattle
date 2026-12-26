// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::curve::curve::*;
pub(crate) use ::solidcore_geometry1::curve::curve::*;
pub(crate) use ::solidcore_geometry2::curve::curve::*;

pub mod p2;
pub mod p5;
