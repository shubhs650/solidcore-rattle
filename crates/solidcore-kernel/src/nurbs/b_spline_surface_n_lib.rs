// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface_n_lib` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::*;
pub use ::solidcore_geometry4::nurbs::b_spline_surface_n_lib::*;
pub use ::solidcore_geometry6::nurbs::b_spline_surface_n_lib::*;
pub use ::solidcore_geometry9::nurbs::b_spline_surface_n_lib::*;
pub use ::solidcore_geometry10::nurbs::b_spline_surface_n_lib::*;
pub use ::solidcore_brep2::nurbs::b_spline_surface_n_lib::*;

pub mod approx;
pub mod p1;
pub mod p2;

// Supported public paths; numbered modules are implementation partitions.
pub use p2::{EvaluateFlags, OrientType};
