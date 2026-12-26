// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::surface::*;
pub(crate) use ::solidcore_geom::surface::surface::*;
pub(crate) use ::solidcore_geometry2::surface::surface::*;
pub(crate) use ::solidcore_geometry3::surface::surface::*;
pub(crate) use ::solidcore_geometry4::surface::surface::*;
pub(crate) use ::solidcore_geometry5::surface::surface::*;
pub(crate) use ::solidcore_geometry6::surface::surface::*;

pub(crate) mod approximate {
    pub(crate) use ::solidcore_geometry3::surface::surface::approximate::*;
    pub(crate) use ::solidcore_geometry5::surface::surface::approximate::*;
    pub(crate) use ::solidcore_geometry6::surface::surface::approximate::*;
}
pub mod assert_valid;
pub(crate) mod certified_line {
    pub(crate) use ::solidcore_base::surface::surface::certified_line::*;
    pub(crate) use ::solidcore_geometry2::surface::surface::certified_line::*;
    pub(crate) use ::solidcore_geometry6::surface::surface::certified_line::*;
}
pub mod exact_pieces;
pub mod fold_certificate;
pub mod p1;
pub(crate) mod p10 {
    pub(crate) use ::solidcore_geometry4::surface::surface::p10::*;
    pub(crate) use ::solidcore_geometry6::surface::surface::p10::*;
}
pub(crate) mod p11 {
    pub(crate) use ::solidcore_geometry4::surface::surface::p11::*;
    pub(crate) use ::solidcore_geometry6::surface::surface::p11::*;
}
pub(crate) mod p2 {
    pub(crate) use ::solidcore_base::surface::surface::p2::*;
    pub(crate) use ::solidcore_geometry3::surface::surface::p2::*;
    pub(crate) use ::solidcore_geometry4::surface::surface::p2::*;
    pub(crate) use ::solidcore_geometry6::surface::surface::p2::*;
}
pub mod p3;
pub(crate) mod p4 {
    pub(crate) use ::solidcore_geometry4::surface::surface::p4::*;
    pub(crate) use ::solidcore_geometry6::surface::surface::p4::*;
}
pub mod p5;
pub mod p6;
pub(crate) mod p7 {
    pub(crate) use ::solidcore_geometry4::surface::surface::p7::*;
    pub(crate) use ::solidcore_geometry6::surface::surface::p7::*;
}
pub(crate) mod p8 {
    pub(crate) use ::solidcore_geometry4::surface::surface::p8::*;
    pub(crate) use ::solidcore_geometry5::surface::surface::p8::*;
    pub(crate) use ::solidcore_geometry6::surface::surface::p8::*;
}
pub mod p9;
pub(crate) mod trim_row_gap {
    pub(crate) use ::solidcore_geometry4::surface::surface::trim_row_gap::*;
    pub(crate) use ::solidcore_geometry6::surface::surface::trim_row_gap::*;
}

pub(crate) use p1::StepSurface;
pub(crate) use p2::{Surface, SurfaceIntersection, SurfaceKind, TrimCacheSlot, TsectCurveType};
pub(crate) use p6::SurfaceContinuities;
