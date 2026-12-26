// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::crv_fit` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry1::nurbs::crv_fit::*;
pub use ::solidcore_geometry2::nurbs::crv_fit::*;
pub use ::solidcore_geometry3::nurbs::crv_fit::*;

pub mod end_directions;
pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod shared;
pub mod within;
