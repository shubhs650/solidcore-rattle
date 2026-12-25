// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_intersector` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry7::intersect::surface_intersector::*;

pub mod p3;

pub use p1::IntersectionPointType;
pub use p1::SrfIndex;
pub use p1::TsectPnt;
