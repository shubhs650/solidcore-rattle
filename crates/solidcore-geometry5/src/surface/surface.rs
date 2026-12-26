// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::surface::*;
pub(crate) use ::solidcore_geom::surface::surface::*;
pub(crate) use ::solidcore_geometry2::surface::surface::*;
pub(crate) use ::solidcore_geometry3::surface::surface::*;
pub(crate) use ::solidcore_geometry4::surface::surface::*;

pub mod approximate;
pub mod assert_valid;
pub(crate) mod certified_line {
    pub(crate) use ::solidcore_base::surface::surface::certified_line::*;
    pub(crate) use ::solidcore_geometry2::surface::surface::certified_line::*;
}
pub mod exact_pieces;
pub mod fold_certificate;
pub(crate) mod p1 {
    pub(crate) use ::solidcore_geom::surface::surface::p1::*;
    pub(crate) use ::solidcore_geometry4::surface::surface::p1::*;
}
pub(crate) mod p2 {
    pub(crate) use ::solidcore_base::surface::surface::p2::*;
    pub(crate) use ::solidcore_geometry3::surface::surface::p2::*;
    pub(crate) use ::solidcore_geometry4::surface::surface::p2::*;
}
pub mod p6;
pub mod p8;
pub(crate) use p2::TsectCurveType;
pub(crate) use p6::SurfaceContinuities;
