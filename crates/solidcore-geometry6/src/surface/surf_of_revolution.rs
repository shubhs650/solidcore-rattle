// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::*;
pub(crate) use ::solidcore_geometry5::surface::surf_of_revolution::*;

pub mod p1;
pub mod p2;
pub mod p3;
pub use p1::DirectrixAtGeneratorParam;
pub(crate) use p1::IsoCircles;
pub use p1::RevolutionIsoCurve;
pub use p1::SurfOfRevolution;
