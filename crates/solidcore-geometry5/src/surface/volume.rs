// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::volume::*;
pub(crate) use ::solidcore_geometry4::surface::volume::*;

pub mod assert_valid;
pub mod p1;
pub mod p2;

pub use assert_valid::MAX_VOLUME_CHAIN;
pub(crate) use p1::DirectionDiscontinuities;
pub(crate) use p1::Discontinuities3d;
pub(crate) use p1::EvalOptions;
pub use p1::Volume;
pub use p1::VolumeKind;
pub(crate) use p2::InvPoints;
