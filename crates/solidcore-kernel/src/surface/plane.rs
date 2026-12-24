// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_intersect::surface::plane::*;

pub mod cover;
pub mod p1;
pub mod p2;

pub use p1::{Coincidence, Plane, PlaneDropCurve, PlaneIsoCurve};
