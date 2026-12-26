// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::offset_executive::*;
pub use ::solidcore_offset2::offset::offset_executive::*;
pub use ::solidcore_offset3::offset::offset_executive::*;

pub mod attributes {
    pub use ::solidcore_offset1::offset::offset_executive::attributes::*;
    pub use ::solidcore_offset2::offset::offset_executive::attributes::*;
}
pub mod breakthrough;
pub mod cancel;
pub mod consumed;
pub mod crossing_loops;
pub mod edgeuse;
pub mod eliminated_strip;
pub mod extinct_branches {
    pub use ::solidcore_offset1::offset::offset_executive::extinct_branches::*;
    pub use ::solidcore_offset2::offset::offset_executive::extinct_branches::*;
}
pub mod face;
pub mod meeting_index;
pub mod merge;
pub mod open_splits;
pub mod overhang;
pub mod p1;
pub mod p2;
pub mod reach;
pub mod short_wall;
pub mod spurs;
pub mod step_gaps;

// Supported public paths; numbered modules are implementation partitions.
pub use p2::{
    api_offset_brep_full, api_shell_brep_full, OffsetNotifications, OffsetOptions,
    ShellCopyIdentities, ShellOptions,
};
