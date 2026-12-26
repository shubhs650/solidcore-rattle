// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_extrusion` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::surface::surf_of_extrusion::*;
pub use ::solidcore_geometry5::surface::surf_of_extrusion::*;
pub use ::solidcore_geometry6::surface::surf_of_extrusion::*;
pub use ::solidcore_geometry7::surface::surf_of_extrusion::*;
pub use ::solidcore_geometry8::surface::surf_of_extrusion::*;
pub use ::solidcore_geometry9::surface::surf_of_extrusion::*;
pub use ::solidcore_geometry10::surface::surf_of_extrusion::*;
pub use ::solidcore_intersect::surface::surf_of_extrusion::*;

pub mod p1;
pub mod p2;
pub mod plane_patch;

pub use p1::{CurveOrientType, GeneratorIntersection, SurfOfExtrusion};
pub use p2::{ExtrusionIntersection, IntersectTarget};
