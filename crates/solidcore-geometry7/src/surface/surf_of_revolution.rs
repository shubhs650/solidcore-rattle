// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::*;
pub(crate) use ::solidcore_geometry5::surface::surf_of_revolution::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::*;

pub(crate) mod p1 {
    pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::p1::*;
    pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p1::*;
}
pub(crate) mod p2 {
    pub(crate) use ::solidcore_geometry5::surface::surf_of_revolution::p2::*;
    pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p2::*;
}
pub mod p3;
pub(crate) use p1::DirectrixAtGeneratorParam;
pub(crate) use p1::IsoCircles;
pub(crate) use p1::RevolutionIsoCurve;
pub(crate) use p1::SurfOfRevolution;
