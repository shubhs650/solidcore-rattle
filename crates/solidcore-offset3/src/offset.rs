// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_offset1::offset::*;
pub(crate) use ::solidcore_offset2::offset::*;

pub mod construction;
pub mod offset_executive;
pub mod offset_faces;
pub(crate) mod offset_geometry_creation {
    pub(crate) use ::solidcore_offset1::offset::offset_geometry_creation::*;
    pub(crate) use crate::curve::joint_copies::remove_joint_copies;
}
pub mod thin_features;
