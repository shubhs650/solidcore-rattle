// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::query::*;
pub use ::solidcore_geometry1::query::*;
pub use ::solidcore_geometry3::query::*;
pub use ::solidcore_geometry4::query::*;
pub use ::solidcore_geometry5::query::*;
pub use ::solidcore_geometry6::query::*;
pub use ::solidcore_geometry7::query::*;
pub use ::solidcore_geometry8::query::*;
pub use ::solidcore_geometry9::query::*;
pub use ::solidcore_brep1::query::*;
pub use ::solidcore_brep2::query::*;
pub use ::solidcore_brep3::query::*;
pub use ::solidcore_brep4::query::*;
pub use ::solidcore_brep5::query::*;
pub use ::solidcore_brep6::query::*;
pub use ::solidcore_brep7::query::*;
pub use ::solidcore_brep8::query::*;

pub mod api_queries;
pub mod brep;
pub mod circle_edge;
pub mod contact;
pub mod continuity;
pub mod curve_folds;
pub mod curve_surface_gap;
pub mod deviation;
pub mod distance_bound {
    pub use ::solidcore_geometry4::query::distance_bound::*;
    pub use ::solidcore_geometry5::query::distance_bound::*;
    pub use ::solidcore_geometry8::query::distance_bound::*;
    pub use ::solidcore_geometry9::query::distance_bound::*;
    pub use ::solidcore_brep2::query::distance_bound::*;
}
pub mod edge;
pub mod edge_contacts {
    pub use ::solidcore_brep5::query::edge_contacts::*;
    pub use ::solidcore_brep7::query::edge_contacts::*;
}
pub mod edge_turn;
#[cfg(any(test, feature = "test-support"))]
#[allow(
    clippy::all,
    clippy::pedantic,
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    dead_code,
    missing_docs,
    reason = "test support: test code, built outside `cfg(test)` only for the unit tests of the layer crates above"
)]
pub mod exact;
pub mod face;
pub mod face_normal_angle;
pub mod face_surface;
pub mod flush_contact;
pub mod joint_offset;
pub mod like_features;
pub mod line_contact;
pub mod line_meeting;
pub mod r#loop;
pub mod normal;
pub mod offset_wall;
pub mod path_plane;
pub mod planar_disjoint;
pub mod point_identity;
pub mod poly;
pub mod poly_properties;
pub mod proved_pcurve;
pub mod pull_side;
pub mod same_surface;
pub mod seam_bound;
pub mod section_corners;
pub mod self_intersection;
pub mod tangent_edge;
pub mod tangent_side;
pub mod tess;
pub mod tool_reach;
pub mod trim_onto_domain;
pub mod vertex_meet;
pub mod walls_square;

pub use face_surface::{
    face_line_hits, face_surface_feet, face_surface_intersect, FaceLineHit, SurfaceFoot,
};
pub use line_meeting::{
    distance_across_surface, line_unit_direction, nearer_line_meeting, nearest_line_hit,
    point_along_line,
};
