// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep6::query::*;

pub mod contact;
pub mod edge_contacts;
pub mod face_surface;
pub mod flush_contact;
pub mod line_contact;
pub mod planar_disjoint;
pub mod pull_side;

pub use face_surface::{
    face_line_hits, face_surface_feet, face_surface_intersect, FaceLineHit, SurfaceFoot,
};
