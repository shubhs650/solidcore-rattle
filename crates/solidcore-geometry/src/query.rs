// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::query::*;

pub mod api_queries;
pub mod brep;
pub mod curve_surface_gap;
pub mod distance_bound;
pub mod edge;
pub mod face;
pub mod r#loop;
pub mod poly;
pub mod tangent_edge;
