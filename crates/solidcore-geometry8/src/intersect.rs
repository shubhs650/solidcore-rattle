// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::*;
pub(crate) use ::solidcore_geometry3::intersect::*;
pub(crate) use ::solidcore_geometry4::intersect::*;
pub(crate) use ::solidcore_geometry5::intersect::*;
pub(crate) use ::solidcore_geometry6::intersect::*;
pub(crate) use ::solidcore_geometry7::intersect::*;

pub mod curve_class;
pub mod point_class;
pub mod surface_drop_curve;
pub mod surface_drop_lib;
pub(crate) mod surface_intersector {
    pub(crate) use ::solidcore_base::intersect::surface_intersector::*;
    pub(crate) use ::solidcore_geometry4::intersect::surface_intersector::*;
    pub(crate) use ::solidcore_geometry5::intersect::surface_intersector::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_intersector::*;
    pub(crate) use ::solidcore_geometry7::intersect::surface_intersector::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::intersect::surface_intersector::p1::*;
        pub(crate) use ::solidcore_geometry6::intersect::surface_intersector::p1::*;
    }
    pub(crate) mod sphere_span {
        pub(crate) use ::solidcore_base::intersect::surface_intersector::sphere_span::*;
        pub(crate) use ::solidcore_geometry5::intersect::surface_intersector::sphere_span::*;
        pub(crate) use ::solidcore_geometry7::intersect::surface_intersector::sphere_span::*;
    }
}
pub mod surface_silhouette;
pub mod surface_tracer;
pub mod trace_refit;
