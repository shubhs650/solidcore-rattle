// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::*;
pub(crate) use ::solidcore_geometry3::intersect::*;
pub(crate) use ::solidcore_geometry4::intersect::*;
pub(crate) use ::solidcore_geometry5::intersect::*;
pub(crate) use ::solidcore_geometry6::intersect::*;
pub(crate) use ::solidcore_geometry7::intersect::*;
pub(crate) use ::solidcore_geometry8::intersect::*;

pub mod curve_class;
pub(crate) mod point_class {
    pub(crate) use ::solidcore_base::intersect::point_class::*;
    pub(crate) use ::solidcore_geometry3::intersect::point_class::*;
    pub(crate) use ::solidcore_geometry4::intersect::point_class::*;
    pub(crate) use ::solidcore_geometry5::intersect::point_class::*;
    pub(crate) use ::solidcore_geometry6::intersect::point_class::*;
    pub(crate) use ::solidcore_geometry8::intersect::point_class::*;
}
pub mod surface_drop_curve;
pub mod surface_drop_lib;
pub mod surface_intersector;
pub mod surface_silhouette;
pub(crate) mod surface_tracer {
    pub(crate) use ::solidcore_geometry4::intersect::surface_tracer::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_tracer::*;
    pub(crate) use ::solidcore_geometry8::intersect::surface_tracer::*;
}
pub(crate) mod trace_refit {
    pub(crate) use ::solidcore_geometry4::intersect::trace_refit::*;
    pub(crate) use ::solidcore_geometry5::intersect::trace_refit::*;
    pub(crate) use ::solidcore_geometry6::intersect::trace_refit::*;
    pub(crate) use ::solidcore_geometry8::intersect::trace_refit::*;
}
