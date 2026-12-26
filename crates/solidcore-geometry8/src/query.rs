// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::query::*;
pub(crate) use ::solidcore_geometry1::query::*;
pub(crate) use ::solidcore_geometry3::query::*;
pub(crate) use ::solidcore_geometry4::query::*;
pub(crate) use ::solidcore_geometry5::query::*;
pub(crate) use ::solidcore_geometry6::query::*;
pub(crate) use ::solidcore_geometry7::query::*;

pub mod api_queries;
pub(crate) mod brep {
    pub(crate) use ::solidcore_geom::query::brep::*;
    pub(crate) use ::solidcore_geometry4::query::brep::*;
    pub(crate) use ::solidcore_geometry6::query::brep::*;
    pub(crate) mod ray {
        pub(crate) use ::solidcore_geometry4::query::brep::ray::*;
        pub(crate) use ::solidcore_geometry6::query::brep::ray::*;
    }
}
pub mod curve_surface_gap;
pub mod distance_bound;
pub mod edge;
pub mod face;
pub mod r#loop;
