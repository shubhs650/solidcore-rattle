// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::cone::*;

pub mod continued;
pub mod p2;
pub mod p3;
pub mod ray;

pub(crate) use p1::Apex;
pub(crate) use p1::Coincidence;
pub(crate) use p1::ConeCanonical;
pub(crate) use p1::ConeStepInversion;
pub(crate) use p1::PositivePoint;
