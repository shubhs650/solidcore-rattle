// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_intersect::intersect::*;

pub mod api_intersectors;
pub mod curve_class;
pub mod patch;
pub mod point_class;
pub mod ray_tracer;
pub mod topology_solver;
pub mod views;
