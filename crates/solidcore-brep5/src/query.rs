// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep4::query::*;

pub mod api_queries;
pub mod brep;
pub mod contact;
pub mod edge_contacts;
pub mod face;
pub mod offset_wall;
pub mod planar_disjoint;
pub mod pull_side;
pub mod tool_reach;

pub use face_surface::face_surface_feet;
pub use face_surface::face_surface_intersect;
pub use face_surface::FaceLineHit;
pub use face_surface::SurfaceFoot;
