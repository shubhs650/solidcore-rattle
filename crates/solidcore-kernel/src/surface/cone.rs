// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::surface::cone::*;
pub use ::solidcore_geometry5::surface::cone::*;
pub use ::solidcore_geometry6::surface::cone::*;
pub use ::solidcore_geometry7::surface::cone::*;
pub use ::solidcore_geometry8::surface::cone::*;
pub use ::solidcore_geometry9::surface::cone::*;
pub use ::solidcore_geometry10::surface::cone::*;

pub mod continued;
pub mod p1;
pub mod p2;
pub mod p3;
pub mod ray;

pub use p1::{
    total_coincidence_checker, Apex, Coincidence, Cone, ConeCanonical, ConeStepInversion,
    PositivePoint,
};
pub use p2::ellipse_trim_intervals;
