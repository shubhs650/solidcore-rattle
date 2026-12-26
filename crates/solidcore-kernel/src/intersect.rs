// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::intersect::*;
pub use ::solidcore_geometry3::intersect::*;
pub use ::solidcore_geometry4::intersect::*;
pub use ::solidcore_geometry5::intersect::*;
pub use ::solidcore_geometry6::intersect::*;
pub use ::solidcore_geometry7::intersect::*;
pub use ::solidcore_geometry8::intersect::*;
pub use ::solidcore_geometry9::intersect::*;
pub use ::solidcore_geometry10::intersect::*;
pub use ::solidcore_intersect::intersect::*;
pub use ::solidcore_brep1::intersect::*;
pub use ::solidcore_brep2::intersect::*;
pub use ::solidcore_brep3::intersect::*;
pub use ::solidcore_brep4::intersect::*;
pub use ::solidcore_brep6::intersect::*;
pub use ::solidcore_brep7::intersect::*;
pub use ::solidcore_brep8::intersect::*;

pub mod adv_surface_intersector;
pub mod api_intersectors;
pub mod curve_class;
pub mod point_class;
pub mod ray_tracer;
pub mod surface_drop_curve;
pub mod surface_drop_lib;
pub mod surface_intersector;
pub mod surface_silhouette;
pub mod surface_tracer;
pub mod topology_solver;
pub mod trace_refit;
pub mod views;
