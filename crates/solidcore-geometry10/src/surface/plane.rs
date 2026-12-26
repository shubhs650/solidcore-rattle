// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::plane::*;
pub(crate) use ::solidcore_geometry5::surface::plane::*;
pub(crate) use ::solidcore_geometry6::surface::plane::*;
pub(crate) use ::solidcore_geometry7::surface::plane::*;
pub(crate) use ::solidcore_geometry8::surface::plane::*;
pub(crate) use ::solidcore_geometry9::surface::plane::*;

pub(crate) mod p1 {
    pub(crate) use ::solidcore_geometry4::surface::plane::p1::*;
    pub(crate) use ::solidcore_geometry5::surface::plane::p1::*;
    pub(crate) use ::solidcore_geometry6::surface::plane::p1::*;
    pub(crate) use ::solidcore_geometry8::surface::plane::p1::*;
    pub(crate) use ::solidcore_geometry9::surface::plane::p1::*;
}
pub(crate) mod p2 {
    pub(crate) use ::solidcore_geometry4::surface::plane::p2::*;
    pub(crate) use ::solidcore_geometry5::surface::plane::p2::*;
    pub(crate) use ::solidcore_geometry6::surface::plane::p2::*;
    pub(crate) use ::solidcore_geometry8::surface::plane::p2::*;
    pub(crate) use ::solidcore_geometry9::surface::plane::p2::*;
}
pub mod spline_section;

pub(crate) use p1::{Coincidence, Plane, PlaneDropCurve, PlaneIsoCurve};
