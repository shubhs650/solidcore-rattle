// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::cone::*;
pub(crate) use ::solidcore_geometry5::surface::cone::*;
pub(crate) use ::solidcore_geometry6::surface::cone::*;
pub(crate) use ::solidcore_geometry7::surface::cone::*;
pub(crate) use ::solidcore_geometry8::surface::cone::*;
pub(crate) use ::solidcore_geometry9::surface::cone::*;

pub mod continued;
pub(crate) mod p1 {
    pub(crate) use ::solidcore_geometry4::surface::cone::p1::*;
    pub(crate) use ::solidcore_geometry6::surface::cone::p1::*;
    pub(crate) use ::solidcore_geometry8::surface::cone::p1::*;
    pub(crate) use ::solidcore_geometry9::surface::cone::p1::*;
}
pub mod p2;
pub mod p3;
pub(crate) mod ray {
    pub(crate) use ::solidcore_geometry5::surface::cone::ray::*;
    pub(crate) use ::solidcore_geometry9::surface::cone::ray::*;
}

pub(crate) use p1::{
    total_coincidence_checker, Apex, Coincidence, Cone, ConeCanonical, ConeStepInversion,
    PositivePoint,
};
pub use p2::ellipse_trim_intervals;
