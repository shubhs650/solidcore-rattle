// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep7::query::*;

pub mod line_meeting;
pub mod moved_face;
pub mod tool_reach;

pub use face_surface::{
    face_line_hits, face_surface_feet, face_surface_intersect, FaceLineHit, SurfaceFoot,
};
pub use line_meeting::{
    distance_across_surface, line_unit_direction, nearer_line_meeting, nearest_line_hit,
    point_along_line,
};
