// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::blend::fillet_section::*;
pub(crate) use ::solidcore_geom::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry1::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_section::*;
pub(crate) use ::solidcore_geometry4::blend::fillet_section::*;

pub(crate) mod certificate {
    pub(crate) use ::solidcore_geom::blend::fillet_section::certificate::*;
    pub(crate) use ::solidcore_geometry2::blend::fillet_section::certificate::*;
    pub(crate) use ::solidcore_geometry3::blend::fillet_section::certificate::*;
    pub(crate) use ::solidcore_geometry4::blend::fillet_section::certificate::*;
}
pub mod definition_box;
pub mod feet_tm;
pub mod recertify;
pub mod section;
pub mod setback_station;
pub mod smooth_interior_plan;
pub(crate) mod station {
    pub(crate) use ::solidcore_geom::blend::fillet_section::station::*;
    pub(crate) use ::solidcore_geometry2::blend::fillet_section::station::*;
    pub(crate) use ::solidcore_geometry3::blend::fillet_section::station::*;
}
pub(crate) mod tay {
    pub(crate) use ::solidcore_geom::blend::fillet_section::tay::*;
    pub(crate) use ::solidcore_geometry2::blend::fillet_section::tay::*;
}
pub(crate) mod taylor_model {
    pub(crate) use ::solidcore_geometry1::blend::fillet_section::taylor_model::*;
    pub(crate) use ::solidcore_geometry2::blend::fillet_section::taylor_model::*;
}
pub mod wall_plane;
