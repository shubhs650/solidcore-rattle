// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend7::blend::*;

pub mod apex_cone;
pub use solidcore_kernel::blend::blend_setback;
pub use solidcore_kernel::blend::definition_check;
pub mod exact_round;
pub use solidcore_kernel::blend::fillet_classification;
pub use solidcore_kernel::blend::fillet_cliff_overflow;
pub use solidcore_kernel::blend::fillet_law;
pub use solidcore_kernel::blend::fillet_overflow;
pub mod fillet_removal;
pub use solidcore_kernel::blend::fillet_section;
pub use solidcore_kernel::blend::foot_blend;
pub use solidcore_kernel::blend::hcr;
pub use solidcore_kernel::blend::ids;
pub mod rim_cone;
pub use solidcore_kernel::blend::round_room;
pub mod run_out;
pub mod wall_carried_down;
pub mod weld_bead;
