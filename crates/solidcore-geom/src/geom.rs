// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::geom::*;

pub mod a_object;
pub mod affine_fit;
pub mod analytic_contact;
#[cfg_attr(target_feature = "sse2", path = "geom/analytic_sign.rustc.rs")]
pub mod analytic_sign;
pub mod assert_array;
pub mod attribute;
pub mod axial_section;
pub mod axis2_placement;
pub mod certificates;
#[cfg_attr(target_feature = "sse2", path = "geom/certified.rustc.rs")]
pub mod certified;
pub mod check_memo;
pub mod content;
pub mod context;
pub mod curve_sweep;
pub mod datum;
/// Planar endpoint incidence through a tolerance grid: cad-geom's, on its plain points.
pub(crate) use cad_geom::endpoint_incidence;
#[cfg_attr(target_feature = "sse2", path = "geom/expansion.rustc.rs")]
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
pub mod interval_vector;
pub mod krawczyk;
pub mod line_query;
pub mod local_solve1d;
pub mod local_solve_nd;
pub mod matrix;
pub mod mesh_edit;
pub mod nurbs_enclosure;
pub mod object;
pub mod ordered_solve;
pub mod periodic_extent1d;
pub mod plane_height;
pub mod point_set;
pub mod polar_box;
pub mod polyline;
pub mod polynomial;
pub mod pseudo_box;
pub mod regularized_fit;
pub mod revolve_plane;
/// Outward-rounded gap bounds between rational rims: `solidcore-nurbs`, shared with the applications.
pub(crate) use solidcore_nurbs::rim_coincidence;
pub mod segment_band;
pub mod solution_array;
pub mod spline_interpolation;
pub mod spline_space;
pub mod step_matrix;
pub mod tol;
pub mod transform;
pub mod tree;
