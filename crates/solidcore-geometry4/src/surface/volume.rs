// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::volume::*;

pub mod p1;
pub mod p2;
pub use p1::DirectionDiscontinuities;
pub use p1::Discontinuities3d;
pub use p1::EvalOptions;
pub use p2::InvPoints;
