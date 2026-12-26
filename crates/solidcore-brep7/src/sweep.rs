// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::sweep::*;
pub(crate) use ::solidcore_geometry5::sweep::*;
pub(crate) use ::solidcore_geometry6::sweep::*;
pub(crate) use ::solidcore_geometry7::sweep::*;
pub(crate) use ::solidcore_geometry10::sweep::*;
pub(crate) use ::solidcore_brep2::sweep::*;
pub(crate) use ::solidcore_brep3::sweep::*;
pub(crate) use ::solidcore_brep4::sweep::*;
pub(crate) use ::solidcore_brep5::sweep::*;

pub(crate) mod rotational_sweep_geometry {
    pub(crate) use ::solidcore_brep3::sweep::rotational_sweep_geometry::*;
    pub(crate) use ::solidcore_brep4::sweep::rotational_sweep_geometry::*;
}
pub(crate) mod section_blend {
    pub(crate) use ::solidcore_geometry4::sweep::section_blend::*;
    pub(crate) use ::solidcore_geometry5::sweep::section_blend::*;
    pub(crate) use ::solidcore_geometry6::sweep::section_blend::*;
    pub(crate) use ::solidcore_geometry7::sweep::section_blend::*;
    pub(crate) use ::solidcore_geometry10::sweep::section_blend::*;
}
pub mod topology_sweep;
