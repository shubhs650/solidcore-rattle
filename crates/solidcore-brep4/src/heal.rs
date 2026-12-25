// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep3::heal::*;

pub mod curve_cusps;
pub mod heal_data;
pub mod periodic_seams;
pub mod stitch;
