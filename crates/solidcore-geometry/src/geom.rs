// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::*;

pub mod a_object;
pub mod attribute;
pub mod certificates;
pub mod check_memo;
pub mod content;
pub mod context;
pub mod datum;
/// Planar endpoint incidence through a tolerance grid: cad-geom's, on its plain points.
pub use cad_geom::endpoint_incidence;
pub mod form_fill;
pub mod global_solver;
pub mod grid;
pub mod hash_table;
pub mod krawczyk;
pub mod object;
/// Outward-rounded gap bounds between rational rims: `solidcore-nurbs`, shared with the applications.
pub use solidcore_nurbs::rim_coincidence;
pub mod tol;
pub mod transform;
