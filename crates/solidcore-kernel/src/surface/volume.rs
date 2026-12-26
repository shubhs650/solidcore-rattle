// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::volume` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::surface::volume::*;
pub use ::solidcore_geometry4::surface::volume::*;
pub use ::solidcore_geometry5::surface::volume::*;
pub use ::solidcore_geometry6::surface::volume::*;
pub use ::solidcore_geometry8::surface::volume::*;
pub use ::solidcore_geometry9::surface::volume::*;

pub mod p1;
pub mod p2;

pub use assert_valid::MAX_VOLUME_CHAIN;
pub use p1::{DirectionDiscontinuities, Discontinuities3d, EvalOptions, Volume, VolumeKind};
pub use p2::InvPoints;
