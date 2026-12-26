// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::blend::*;
pub use ::solidcore_geom::blend::*;
pub use ::solidcore_geometry1::blend::*;
pub use ::solidcore_geometry2::blend::*;
pub use ::solidcore_geometry3::blend::*;
pub use ::solidcore_geometry4::blend::*;
pub use ::solidcore_geometry5::blend::*;
pub use ::solidcore_geometry6::blend::*;
pub use ::solidcore_geometry7::blend::*;
pub use ::solidcore_geometry8::blend::*;
pub use ::solidcore_geometry9::blend::*;
pub use ::solidcore_geometry10::blend::*;
pub use ::solidcore_brep1::blend::*;
pub use ::solidcore_brep2::blend::*;
pub use ::solidcore_brep3::blend::*;
pub use ::solidcore_brep4::blend::*;
pub use ::solidcore_brep5::blend::*;
pub use ::solidcore_brep6::blend::*;
pub use ::solidcore_brep7::blend::*;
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
pub mod ids {
    pub use ::solidcore_base::blend::ids::*;
    pub use ::solidcore_brep1::blend::ids::*;
}
pub mod round_room;
