// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry2::surface::*;

pub mod extend;
pub mod face_pair;
pub mod face_pair_cylinder;
pub mod implicit;
pub mod mid_sheet;
pub mod procedural_sweep;
pub mod side;
#[allow(clippy::module_inception)]
pub mod surface;
