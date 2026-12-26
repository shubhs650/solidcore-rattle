// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_intersector` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_intersector::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_intersector::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_intersector::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_intersector::*;
pub(crate) use ::solidcore_geometry7::intersect::surface_intersector::*;

pub(crate) mod p1 {
    pub(crate) use ::solidcore_geometry4::intersect::surface_intersector::p1::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_intersector::p1::*;
}
pub mod p3;
pub(crate) mod sphere_span {
    pub(crate) use ::solidcore_base::intersect::surface_intersector::sphere_span::*;
    pub(crate) use ::solidcore_geometry5::intersect::surface_intersector::sphere_span::*;
    pub(crate) use ::solidcore_geometry7::intersect::surface_intersector::sphere_span::*;
}

pub(crate) use p1::IntersectionPointType;
pub(crate) use p1::SrfIndex;
pub(crate) use p1::TsectPnt;
