// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::volume::*;
pub(crate) use ::solidcore_geometry4::surface::volume::*;
pub(crate) use ::solidcore_geometry5::surface::volume::*;

pub mod p1;
pub(crate) mod p2 {
    pub(crate) use ::solidcore_geometry4::surface::volume::p2::*;
    pub(crate) use ::solidcore_geometry5::surface::volume::p2::*;
}

pub(crate) use assert_valid::MAX_VOLUME_CHAIN;
pub(crate) use p1::{DirectionDiscontinuities, Discontinuities3d, EvalOptions, Volume, VolumeKind};
pub(crate) use p2::InvPoints;
