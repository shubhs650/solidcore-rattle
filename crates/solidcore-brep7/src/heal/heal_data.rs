// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::heal_data` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::heal::heal_data::*;
pub(crate) use ::solidcore_brep5::heal::heal_data::*;
pub(crate) use ::solidcore_brep6::heal::heal_data::*;

pub mod p1;
pub(crate) mod p2 {
    pub(crate) use ::solidcore_brep4::heal::heal_data::p2::*;
    pub(crate) use ::solidcore_brep5::heal::heal_data::p2::*;
    pub(crate) use ::solidcore_brep6::heal::heal_data::p2::*;
}
pub(crate) mod p3 {
    pub(crate) use ::solidcore_brep5::heal::heal_data::p3::*;
    pub(crate) use ::solidcore_brep6::heal::heal_data::p3::*;
}
