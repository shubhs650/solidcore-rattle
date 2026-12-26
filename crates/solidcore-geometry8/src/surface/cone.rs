// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::cone::*;
pub(crate) use ::solidcore_geometry5::surface::cone::*;
pub(crate) use ::solidcore_geometry6::surface::cone::*;
pub(crate) use ::solidcore_geometry7::surface::cone::*;

pub mod p1;
pub mod p2;
pub(crate) mod p3 {
    pub(crate) use ::solidcore_geometry4::surface::cone::p3::*;
    pub(crate) use ::solidcore_geometry5::surface::cone::p3::*;
    pub(crate) use ::solidcore_geometry6::surface::cone::p3::*;
    pub(crate) use ::solidcore_geometry7::surface::cone::p3::*;
}

pub(crate) use p1::Apex;
pub(crate) use p1::Coincidence;
pub(crate) use p1::Cone;
pub(crate) use p1::ConeCanonical;
pub(crate) use p1::ConeStepInversion;
pub(crate) use p1::PositivePoint;
