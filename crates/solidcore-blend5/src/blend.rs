// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend4::blend::*;

pub mod blend_corner;
pub mod bore_cone;
pub use solidcore_kernel::blend::blend_setback;
pub mod consume;
pub use solidcore_kernel::blend::definition_check;
pub mod exact_round;
pub use solidcore_kernel::blend::fillet_classification;
pub use solidcore_kernel::blend::fillet_cliff_overflow;
pub mod fillet_executive;
pub use solidcore_kernel::blend::fillet_law;
pub use solidcore_kernel::blend::fillet_overflow;
pub mod fillet_removal;
pub use solidcore_kernel::blend::fillet_section;
pub use solidcore_kernel::blend::foot_blend;
pub use solidcore_kernel::blend::hcr;
pub use solidcore_kernel::blend::ids;
pub mod pinched_wall;
pub use solidcore_kernel::blend::round_room;
pub mod touching_faces;
