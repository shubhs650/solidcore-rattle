// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::prism::*;
pub(crate) use ::solidcore_geometry2::prism::*;
pub(crate) use ::solidcore_geometry3::prism::*;
pub(crate) use ::solidcore_geometry4::prism::*;
pub(crate) use ::solidcore_geometry5::prism::*;
pub(crate) use ::solidcore_geometry6::prism::*;
pub(crate) use ::solidcore_geometry7::prism::*;

pub mod profile;
pub(crate) mod read {
    pub(crate) use ::solidcore_geometry4::prism::read::*;
    pub(crate) use ::solidcore_geometry5::prism::read::*;
    pub(crate) use ::solidcore_geometry6::prism::read::*;
}
