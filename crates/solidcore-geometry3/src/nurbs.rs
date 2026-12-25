// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry2::nurbs::*;

pub mod b_spline_curve;
pub mod b_spline_curve_n_lib;
pub mod b_spline_surface;
pub mod b_spline_surface_n_lib;
pub mod crv_fit;
pub mod curve_enclosure;
pub mod gordon;
pub mod n_sided;
pub mod network;
