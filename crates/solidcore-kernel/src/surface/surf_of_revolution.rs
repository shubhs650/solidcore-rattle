// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::surface::surf_of_revolution::*;
pub use ::solidcore_geometry5::surface::surf_of_revolution::*;
pub use ::solidcore_geometry6::surface::surf_of_revolution::*;
pub use ::solidcore_geometry7::surface::surf_of_revolution::*;
pub use ::solidcore_geometry8::surface::surf_of_revolution::*;
pub use ::solidcore_geometry9::surface::surf_of_revolution::*;
pub use ::solidcore_geometry10::surface::surf_of_revolution::*;
pub use ::solidcore_intersect::surface::surf_of_revolution::*;

pub mod p1;
pub mod p2;
pub mod p3;

pub(crate) use p1::iso_circles_both_ways;
pub use p1::{
    test_for_iso_circles, DirectrixAtGeneratorParam, IsoCircles, RevolutionIsoCurve,
    SurfOfRevolution,
};
pub use p3::Revolved;
