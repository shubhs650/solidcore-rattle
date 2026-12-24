// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::surface::*;

pub mod b_spline_volume;
pub mod b_spline_volume_n_lib;
pub mod ball_patch;
pub mod bend_volume;
pub mod bspline_coincide;
pub mod cone;
pub mod cone_gap;
pub mod continued;
pub mod curve_bounded_surface;
pub mod cylinder_circle;
pub mod cylinder_wall;
pub mod distance_bound;
pub mod extend;
pub mod face_evaluation;
pub mod face_pair;
pub mod face_pair_cylinder;
pub mod face_surface;
pub mod from_parameters;
pub mod implicit;
pub mod mid_joint;
pub mod mid_sheet;
pub mod normal_cone;
pub mod offset_definition;
pub mod offset_surface;
pub mod offset_wall;
pub mod plane;
pub mod procedural_blend;
pub mod procedural_sweep;
pub mod reach;
pub mod recognise;
pub mod relief_field;
pub mod ruled_strip;
pub mod side;
pub mod sphere;
pub mod spline_seam;
pub mod srf_in_volume;
pub mod step_seam;
pub mod step_window;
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
