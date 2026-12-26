// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::query::face::*;
pub(crate) use ::solidcore_geometry4::query::face::*;
pub(crate) use ::solidcore_geometry6::query::face::*;
pub(crate) use ::solidcore_geometry8::query::face::*;

pub mod bounds_memo;
pub(crate) mod p1 {
    pub(crate) use ::solidcore_geometry4::query::face::p1::*;
    pub(crate) use ::solidcore_geometry6::query::face::p1::*;
    pub(crate) use ::solidcore_geometry8::query::face::p1::*;
}
pub mod p2;
pub(crate) mod p3 {
    pub(crate) use ::solidcore_geometry4::query::face::p3::*;
    pub(crate) use ::solidcore_geometry6::query::face::p3::*;
    pub(crate) use ::solidcore_geometry8::query::face::p3::*;
}
pub mod p4;

// Supported public paths; numbered modules are implementation partitions.
pub use bounds_memo::key_of_face;
