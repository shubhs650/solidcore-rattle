// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mass` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::mass::*;
pub(crate) use ::solidcore_geometry3::mass::*;
pub(crate) use ::solidcore_geometry6::mass::*;
pub(crate) use ::solidcore_brep1::mass::*;
pub(crate) use ::solidcore_brep2::mass::*;
pub(crate) use ::solidcore_brep3::mass::*;
pub(crate) use ::solidcore_brep4::mass::*;

pub(crate) mod enclosure {
    pub(crate) use ::solidcore_geometry3::mass::enclosure::*;
    pub(crate) use ::solidcore_brep3::mass::enclosure::*;
}
pub mod integrator;
pub(crate) mod loop_area {
    pub(crate) use ::solidcore_geometry2::mass::loop_area::*;
    pub(crate) use ::solidcore_geometry6::mass::loop_area::*;
    pub(crate) use ::solidcore_brep1::mass::loop_area::*;
}
pub(crate) mod loop_moments {
    pub(crate) use ::solidcore_geometry3::mass::loop_moments::*;
    pub(crate) use ::solidcore_geometry6::mass::loop_moments::*;
    pub(crate) use ::solidcore_brep2::mass::loop_moments::*;
}
