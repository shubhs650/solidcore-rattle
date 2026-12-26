// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::*;
pub(crate) use ::solidcore_geometry3::intersect::*;
pub(crate) use ::solidcore_geometry4::intersect::*;
pub(crate) use ::solidcore_geometry5::intersect::*;

pub mod curve_class;
pub mod point_class;
pub mod surface_drop_curve;
pub mod surface_drop_lib;
pub mod surface_intersector;
pub mod surface_tracer;
pub mod trace_refit;
