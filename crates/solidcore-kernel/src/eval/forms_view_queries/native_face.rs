// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::forms_view_queries::native_face` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry2::eval::forms_view_queries::native_face::*;
pub use ::solidcore_geometry3::eval::forms_view_queries::native_face::*;
pub use ::solidcore_geometry5::eval::forms_view_queries::native_face::*;
use super::Projection as Proj;
use crate::eval::ray_tensor::{zip, Interval};
use crate::math::Vec3;
use crate::nurbs::math::CPoint as HPoint;
pub mod prepare;
pub use prepare::FaceBuilder;
use screen::region_contains_box;
pub use screen::{
    contains, project_hull, segment_touches_box, visibility_outside, Region, RegionBoundary,
};
pub use trim::{restrict_trim, TrimEndpoint, TrimPiece};
