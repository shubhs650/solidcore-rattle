// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep4::heal::*;

pub mod bad_gaps;
pub mod coincident_edges;
pub mod face_loops;
pub mod heal_data;
pub mod partial_coincidence;
pub mod stitch;
