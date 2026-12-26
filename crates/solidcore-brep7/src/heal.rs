// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::heal::*;
pub(crate) use ::solidcore_geometry1::heal::*;
pub(crate) use ::solidcore_geometry4::heal::*;
pub(crate) use ::solidcore_geometry6::heal::*;
pub(crate) use ::solidcore_geometry7::heal::*;
pub(crate) use ::solidcore_geometry8::heal::*;
pub(crate) use ::solidcore_brep1::heal::*;
pub(crate) use ::solidcore_brep2::heal::*;
pub(crate) use ::solidcore_brep3::heal::*;
pub(crate) use ::solidcore_brep4::heal::*;
pub(crate) use ::solidcore_brep5::heal::*;
pub(crate) use ::solidcore_brep6::heal::*;

pub mod bad_gaps;
pub mod coincident_edges;
pub(crate) mod face_props {
    pub(crate) use ::solidcore_base::heal::face_props::*;
    pub(crate) use ::solidcore_brep1::heal::face_props::*;
    pub(crate) use ::solidcore_brep3::heal::face_props::*;
    pub(crate) use ::solidcore_brep6::heal::face_props::*;
}
pub(crate) mod gap {
    pub(crate) use ::solidcore_geometry1::heal::gap::*;
    pub(crate) use ::solidcore_geometry4::heal::gap::*;
    pub(crate) use ::solidcore_geometry6::heal::gap::*;
    pub(crate) use ::solidcore_geometry7::heal::gap::*;
    pub(crate) use ::solidcore_geometry8::heal::gap::*;
    pub(crate) use ::solidcore_brep1::heal::gap::*;
}
pub mod heal_data;
pub mod partial_coincidence;
pub mod periodic_seams;
pub mod stitch;
pub mod tolerance_defects;
