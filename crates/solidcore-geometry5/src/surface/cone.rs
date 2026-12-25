// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::surface::cone::*;

pub mod continued;
pub mod p2;
pub mod p3;
pub mod ray;

pub use p1::Apex;
pub use p1::Coincidence;
pub use p1::ConeCanonical;
pub use p1::ConeStepInversion;
pub use p1::PositivePoint;
