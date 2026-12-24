// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_intersector` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::intersect::surface_intersector::*;

pub mod p1;
pub mod p3;
pub mod sphere_span;

pub use p1::IntersectionPointType;
pub use p1::SrfIndex;
pub use p1::TsectPnt;
