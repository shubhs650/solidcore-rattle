// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::query::face::*;
pub(crate) use ::solidcore_geometry4::query::face::*;
pub(crate) use ::solidcore_geometry6::query::face::*;
pub(crate) use ::solidcore_geometry8::query::face::*;
pub(crate) use ::solidcore_brep1::query::face::*;
pub(crate) use ::solidcore_brep2::query::face::*;
pub(crate) use ::solidcore_brep3::query::face::*;

pub(crate) mod bounds_memo {
    pub(crate) use ::solidcore_geometry4::query::face::bounds_memo::*;
    pub(crate) use ::solidcore_geometry6::query::face::bounds_memo::*;
    pub(crate) use ::solidcore_brep1::query::face::bounds_memo::*;
}
pub(crate) mod p1 {
    pub(crate) use ::solidcore_geometry4::query::face::p1::*;
    pub(crate) use ::solidcore_geometry6::query::face::p1::*;
    pub(crate) use ::solidcore_geometry8::query::face::p1::*;
    pub(crate) use ::solidcore_brep2::query::face::p1::*;
}
pub mod p2;
pub(crate) mod p3 {
    pub(crate) use ::solidcore_geometry4::query::face::p3::*;
    pub(crate) use ::solidcore_geometry6::query::face::p3::*;
    pub(crate) use ::solidcore_geometry8::query::face::p3::*;
    pub(crate) use ::solidcore_brep2::query::face::p3::*;
}
pub(crate) mod p4 {
    pub(crate) use ::solidcore_brep1::query::face::p4::*;
    pub(crate) use ::solidcore_brep3::query::face::p4::*;
}

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use bounds_memo::key_of_face;
pub(crate) use p1::{calculate_bounding_box, calculate_shell_bounding_box};
