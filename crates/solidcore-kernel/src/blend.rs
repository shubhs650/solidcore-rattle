// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep8::blend::*;

pub mod blend_corner;
pub mod blend_setback;
pub mod definition_check;
pub mod fillet_classification;
pub mod fillet_cliff_overflow;
pub mod fillet_exact;
pub mod fillet_law;
pub mod fillet_overflow;
pub mod fillet_section;
pub mod foot_blend;
pub mod hcr;
pub mod round_room;
