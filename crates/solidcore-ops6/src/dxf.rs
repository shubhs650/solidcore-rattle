// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `dxf` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops1::dxf::*;

pub mod export;
pub(crate) mod import {
    pub(crate) use ::solidcore_ops1::dxf::import::*;
    pub(crate) use solidcore::prism::arc_conversion::finite_degrees;
    pub(crate) use solidcore::prism::arc_conversion::EllipseSupport;
    pub(crate) use solidcore::prism::transform::scale_value;
}
