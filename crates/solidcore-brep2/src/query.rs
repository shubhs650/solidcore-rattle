// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep1::query::*;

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
pub mod path_plane;
pub mod point_identity;
pub mod proved_pcurve;
pub mod same_surface;
pub mod seam_bound;
pub mod section_corners;
pub mod tess;
pub mod trim_onto_domain;
pub mod vertex_meet;
pub mod walls_square;
