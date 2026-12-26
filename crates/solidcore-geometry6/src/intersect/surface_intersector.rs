// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_intersector` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_intersector::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_intersector::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_intersector::*;

pub mod p1;
pub(crate) mod sphere_span {
    pub(crate) use ::solidcore_base::intersect::surface_intersector::sphere_span::*;
    pub(crate) use ::solidcore_geometry5::intersect::surface_intersector::sphere_span::*;
}

pub(crate) use p1::IntersectionPointType;
pub(crate) use p1::SrfIndex;
pub use p1::TsectPnt;
