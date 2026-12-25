// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend5::blend::*;

pub mod apex_cone;
pub mod blend_corner;
pub use solidcore_kernel::blend::blend_setback;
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
pub mod past_opening;
pub mod rim_cone;
pub mod round_into_wall;
pub use solidcore_kernel::blend::round_room;
pub mod rounds_run_into;
pub mod run_out;
pub mod seam_pieces;
pub mod wall_carried_down;
pub mod weld_bead;
