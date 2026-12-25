// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset2::offset::offset_executive::*;

pub mod breakthrough;
pub mod by_shell;
pub mod cancel;
pub mod closed_thicken;
pub mod isolated;
pub mod merge;
pub mod open_step;
pub mod p1;
pub mod p2;
pub mod past_opening;
pub mod spline_seams;
pub mod spurs;
pub mod tube_pinch;

// Supported public paths; numbered modules are implementation partitions.
pub use p2::{
    api_offset_brep_full, api_shell_brep_full, OffsetNotifications, OffsetOptions,
    ShellCopyIdentities, ShellOptions,
};
