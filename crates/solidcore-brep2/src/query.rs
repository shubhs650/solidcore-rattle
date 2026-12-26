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
pub(crate) use ::solidcore_brep1::query::*;

pub(crate) mod api_queries {
    pub(crate) use ::solidcore_geometry3::query::api_queries::*;
    pub(crate) use ::solidcore_geometry8::query::api_queries::*;
    pub(crate) use ::solidcore_brep1::query::api_queries::*;
}
pub mod brep;
pub mod circle_edge;
pub mod contact;
pub mod curve_surface_gap;
pub mod deviation;
pub mod distance_bound;
pub mod edge;
pub mod edge_turn;
pub mod face;
pub mod joint_offset;
pub mod like_features;
pub(crate) mod r#loop {
    pub(crate) use ::solidcore_geometry4::query::r#loop::*;
    pub(crate) use ::solidcore_geometry5::query::r#loop::*;
    pub(crate) use ::solidcore_geometry6::query::r#loop::*;
    pub(crate) use ::solidcore_geometry8::query::r#loop::*;
    pub(crate) use ::solidcore_brep1::query::r#loop::*;
}
pub mod path_plane;
pub mod point_identity;
pub(crate) mod poly {
    pub(crate) use ::solidcore_geometry1::query::poly::*;
    pub(crate) use ::solidcore_brep1::query::poly::*;
}
pub mod proved_pcurve;
pub mod same_surface;
pub mod seam_bound;
pub mod section_corners;
pub(crate) mod tangent_edge {
    pub(crate) use ::solidcore_geometry1::query::tangent_edge::*;
    pub(crate) use ::solidcore_brep1::query::tangent_edge::*;
}
pub mod tess;
pub mod trim_onto_domain;
pub mod vertex_meet;
pub mod walls_square;
