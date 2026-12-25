// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend2::blend::*;

pub mod blend_corner;
pub use solidcore_kernel::blend::blend_setback;
pub use solidcore_kernel::blend::definition_check;
pub mod feature_executive;
pub use solidcore_kernel::blend::fillet_classification;
pub use solidcore_kernel::blend::fillet_cliff_overflow;
pub mod fillet_corner;
pub mod fillet_custom_solver;
pub mod fillet_executive;
pub mod fillet_geom;
pub mod fillet_intersector;
pub use solidcore_kernel::blend::fillet_law;
pub use solidcore_kernel::blend::fillet_overflow;
pub use solidcore_kernel::blend::fillet_section;
pub mod fillet_solver;
pub mod fillet_standard_solver;
pub mod fillet_tangent_rollover;
pub use solidcore_kernel::blend::foot_blend;
pub use solidcore_kernel::blend::hcr;
pub use solidcore_kernel::blend::ids;
pub use solidcore_kernel::blend::round_room;
