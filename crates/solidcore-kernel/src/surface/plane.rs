// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::surface::plane::*;
pub use ::solidcore_geometry5::surface::plane::*;
pub use ::solidcore_geometry6::surface::plane::*;
pub use ::solidcore_geometry7::surface::plane::*;
pub use ::solidcore_geometry8::surface::plane::*;
pub use ::solidcore_geometry9::surface::plane::*;
pub use ::solidcore_geometry10::surface::plane::*;
pub use ::solidcore_intersect::surface::plane::*;

pub mod cover;
pub mod p1;
pub mod p2;
pub mod spline_section {
    pub use ::solidcore_geometry5::surface::plane::spline_section::*;
    pub use ::solidcore_geometry7::surface::plane::spline_section::*;
    pub use ::solidcore_geometry10::surface::plane::spline_section::*;
}

pub use p1::{Coincidence, Plane, PlaneDropCurve, PlaneIsoCurve};
