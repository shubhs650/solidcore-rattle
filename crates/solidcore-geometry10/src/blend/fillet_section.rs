// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::blend::fillet_section::*;
pub(crate) use ::solidcore_geom::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry1::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry4::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry5::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry7::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry8::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry9::blend::fillet_section::*;

pub mod certificate;
pub(crate) mod definition {
    pub(crate) use ::solidcore_geometry4::blend::fillet_section::definition::*;
    pub(crate) use ::solidcore_geometry8::blend::fillet_section::definition::*;
}
pub mod definition_box;
pub(crate) mod feet_tm {
    pub(crate) use ::solidcore_geometry4::blend::fillet_section::feet_tm::*;
    pub(crate) use ::solidcore_geometry5::blend::fillet_section::feet_tm::*;
    pub(crate) use ::solidcore_geometry9::blend::fillet_section::feet_tm::*;
}
pub mod recertify;
pub mod section;
pub mod setback_station;
pub(crate) mod shared_profile {
    pub(crate) use ::solidcore_geometry2::blend::fillet_section::shared_profile::*;
    pub(crate) use ::solidcore_geometry8::blend::fillet_section::shared_profile::*;
}
pub mod smooth_interior_plan;
pub(crate) mod station {
    pub(crate) use ::solidcore_geom::blend::fillet_section::station::*;
    pub(crate) use ::solidcore_geometry2::blend::fillet_section::station::*;
    pub(crate) use ::solidcore_geometry3::blend::fillet_section::station::*;
    pub(crate) use ::solidcore_geometry6::blend::fillet_section::station::*;
    pub(crate) use ::solidcore_geometry8::blend::fillet_section::station::*;
    pub(crate) use ::solidcore_geometry9::blend::fillet_section::station::*;
}
pub(crate) mod tay {
    pub(crate) use ::solidcore_geom::blend::fillet_section::tay::*;
    pub(crate) use ::solidcore_geometry2::blend::fillet_section::tay::*;
    pub(crate) use ::solidcore_geometry6::blend::fillet_section::tay::*;
}
pub(crate) mod taylor_model {
    pub(crate) use ::solidcore_geometry1::blend::fillet_section::taylor_model::*;
    pub(crate) use ::solidcore_geometry2::blend::fillet_section::taylor_model::*;
}
pub mod wall_plane;
