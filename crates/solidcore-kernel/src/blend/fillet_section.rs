// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::blend::fillet_section::*;
pub use ::solidcore_geom::blend::fillet_section::*;
pub use ::solidcore_geometry1::blend::fillet_section::*;
pub use ::solidcore_geometry2::blend::fillet_section::*;
pub use ::solidcore_geometry3::blend::fillet_section::*;
pub use ::solidcore_geometry4::blend::fillet_section::*;
pub use ::solidcore_geometry5::blend::fillet_section::*;
pub use ::solidcore_geometry6::blend::fillet_section::*;
pub use ::solidcore_geometry7::blend::fillet_section::*;
pub use ::solidcore_geometry8::blend::fillet_section::*;
pub use ::solidcore_geometry9::blend::fillet_section::*;
pub use ::solidcore_geometry10::blend::fillet_section::*;

pub mod certificate;
pub mod continuation;
pub mod definition;
pub mod definition_box;
pub mod feet_tm {
    pub use ::solidcore_geometry4::blend::fillet_section::feet_tm::*;
    pub use ::solidcore_geometry5::blend::fillet_section::feet_tm::*;
    pub use ::solidcore_geometry9::blend::fillet_section::feet_tm::*;
}
pub mod form;
pub mod offset_box;
pub mod recertify;
pub mod section;
pub mod series;
pub mod setback_station;
pub mod shared_profile;
pub mod smooth_interior;
pub mod smooth_interior_plan;
pub mod station;
pub mod tay;
pub mod taylor_model;
pub mod wall_plane;
