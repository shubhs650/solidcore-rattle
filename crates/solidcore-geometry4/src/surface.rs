// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry3::surface::*;

pub mod b_spline_volume;
pub mod b_spline_volume_n_lib;
pub mod ball_patch;
pub mod bend_volume;
pub mod bspline_coincide;
pub mod cone;
pub mod curve_bounded_surface;
pub mod distance_bound;
pub mod extend;
pub mod face_pair;
pub mod offset_definition;
pub mod offset_surface;
pub mod plane;
pub mod procedural_blend;
pub mod procedural_sweep;
pub mod relief_field;
pub mod side;
pub mod sphere;
pub mod spline_seam;
pub mod srf_in_volume;
pub mod surf_of_extrusion;
pub mod surf_of_revolution;
#[allow(clippy::module_inception)]
pub mod surface;
pub mod surface_cache;
pub mod surface_point_solve;
pub mod torus;
pub mod trim_srf_cache;
pub mod twist_volume;
pub mod unbend_volume;
pub mod volume;
