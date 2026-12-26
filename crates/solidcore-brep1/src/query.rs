// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::query::*;
pub(crate) use ::solidcore_geometry1::query::*;
pub(crate) use ::solidcore_geometry3::query::*;
pub(crate) use ::solidcore_geometry4::query::*;
pub(crate) use ::solidcore_geometry5::query::*;
pub(crate) use ::solidcore_geometry6::query::*;
pub(crate) use ::solidcore_geometry7::query::*;
pub(crate) use ::solidcore_geometry8::query::*;
pub(crate) use ::solidcore_geometry9::query::*;

pub mod api_queries;
pub mod brep;
pub mod continuity;
pub mod curve;
pub mod curve_surface_gap;
pub(crate) mod distance_bound {
    pub(crate) use ::solidcore_geometry4::query::distance_bound::*;
    pub(crate) use ::solidcore_geometry5::query::distance_bound::*;
    pub(crate) use ::solidcore_geometry8::query::distance_bound::*;
    pub(crate) use ::solidcore_geometry9::query::distance_bound::*;
}
pub mod edge;
pub mod face;
pub mod r#loop;
pub mod normal;
pub mod poly;
pub mod poly_properties;
pub mod tangent_edge;
