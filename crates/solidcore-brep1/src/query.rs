// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry9::query::*;

pub mod api_queries;
pub mod brep;
pub mod continuity;
pub mod curve;
pub mod curve_surface_gap;
pub mod edge;
pub mod face;
pub mod r#loop;
pub mod normal;
pub mod poly;
pub mod poly_properties;
pub mod tangent_edge;
