// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::query::face::*;
pub(crate) use ::solidcore_geometry4::query::face::*;
pub(crate) use ::solidcore_geometry6::query::face::*;

pub(crate) mod bounds_memo {
    pub(crate) use ::solidcore_geometry4::query::face::bounds_memo::*;
    pub(crate) use ::solidcore_geometry6::query::face::bounds_memo::*;
}
pub mod p1;
pub mod p2;
pub mod p3;
