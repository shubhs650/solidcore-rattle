// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::geom::*;
pub use ::solidcore_geom::geom::*;
pub use ::solidcore_geometry1::geom::*;
pub use ::solidcore_geometry2::geom::*;
pub use ::solidcore_geometry3::geom::*;
pub use ::solidcore_geometry4::geom::*;
pub use ::solidcore_geometry5::geom::*;
pub use ::solidcore_geometry6::geom::*;
pub use ::solidcore_geometry7::geom::*;
pub use ::solidcore_geometry8::geom::*;
pub use ::solidcore_geometry9::geom::*;
pub use ::solidcore_geometry10::geom::*;
pub use ::solidcore_brep1::geom::*;
pub use ::solidcore_brep2::geom::*;
pub use ::solidcore_brep5::geom::*;
pub use ::solidcore_brep6::geom::*;

pub mod a_object;
pub mod affine_fit;
pub mod analytic_contact;
pub mod analytic_sign;
pub mod assert_array;
pub mod attribute;
pub mod axis2_placement;
pub mod certificates;
pub mod certified;
pub mod check_memo;
pub mod content;
pub mod context;
pub mod curve_sweep;
pub mod datum;
/// Planar endpoint incidence through a tolerance grid: cad-geom's, on its plain points.
pub use cad_geom::endpoint_incidence;
pub mod expansion;
pub mod extended_levels;
pub mod extent1d;
pub mod extent2d;
pub mod extent3d;
pub mod facing_trough;
pub mod footprint;
pub mod form_fill;
pub mod form_surface_replace;
pub mod geom_utility;
pub mod global_solver;
pub mod grid;
pub mod hash_table;
pub mod krawczyk;
pub mod line_query;
pub mod local_solve1d;
pub mod local_solve_nd;
pub mod matrix;
pub mod mesh_edit;
pub mod nurbs_enclosure;
pub mod object;
pub mod ordered_solve {
    pub use ::solidcore_base::geom::ordered_solve::*;
    pub use ::solidcore_geom::geom::ordered_solve::*;
}
pub mod parameter_line;
pub mod periodic_extent1d;
pub mod plane_height;
pub mod point_set;
pub mod polar_box;
pub mod polyline;
pub mod polynomial;
pub mod pseudo_box;
pub mod regularized_fit;
/// Outward-rounded gap bounds between rational rims: `solidcore-nurbs`, shared with the applications.
pub use solidcore_nurbs::rim_coincidence;
pub mod segment_band;
pub mod solution_array;
pub mod spline_interpolation;
pub mod spline_space;
pub mod step_matrix;
pub mod tol;
pub mod tools;
pub mod transform;
pub mod tree;
pub mod vector2d;
pub mod vector3d;
