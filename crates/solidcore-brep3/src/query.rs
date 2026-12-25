// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep2::query::*;

pub mod api_queries;
pub mod brep;
pub mod curve_folds;
pub mod face;
pub mod face_normal_angle;
pub mod faces_continue;
pub mod self_intersection;
pub mod tangent_side;
