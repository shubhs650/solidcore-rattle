// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::*;
pub use ::solidcore_offset2::offset::*;
pub use ::solidcore_offset3::offset::*;

pub mod construction;
pub mod curve_on_surfaces;
pub mod draft;
pub mod offset_executive;
pub mod offset_faces;
pub mod offset_geometry_creation;
pub mod screw_reach;
pub mod shell_seams;
pub mod thin_features;
pub mod wall_room;
