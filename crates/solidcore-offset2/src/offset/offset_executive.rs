// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_offset1::offset::offset_executive::*;

pub mod attributes;
pub mod cancel;
pub mod cavity;
pub mod covered_recess;
pub mod crossing_loops;
pub mod edgeuse;
pub mod eliminated_strip;
pub mod empty;
pub mod empty_lens;
pub mod extinct_branches;
pub mod meeting_index;
pub mod open_lens;
pub mod open_splits;
pub mod p1;
pub mod p2;
pub mod periodic_boundary;
pub mod step_gaps;

// Supported public paths; numbered modules are implementation partitions.
pub use p2::OffsetNotifications;
pub use p2::OffsetOptions;
pub use p2::ShellCopyIdentities;
pub use p2::ShellOptions;
