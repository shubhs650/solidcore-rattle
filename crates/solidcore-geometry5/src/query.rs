// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::query::*;
pub(crate) use ::solidcore_geometry1::query::*;
pub(crate) use ::solidcore_geometry3::query::*;
pub(crate) use ::solidcore_geometry4::query::*;

pub(crate) mod brep {
    pub(crate) use ::solidcore_geom::query::brep::*;
    pub(crate) use ::solidcore_geometry4::query::brep::*;
}
pub mod curve_surface_gap;
pub mod distance_bound;
pub(crate) mod face {
    pub(crate) use ::solidcore_geometry3::query::face::*;
    pub(crate) use ::solidcore_geometry4::query::face::*;
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry3::query::face::p2::*;
        pub(crate) use ::solidcore_geometry4::query::face::p2::*;
    }
}
pub mod r#loop;
