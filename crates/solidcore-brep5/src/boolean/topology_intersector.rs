// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep4::boolean::topology_intersector::*;

pub mod coincident_strip;
pub mod curved_strip;
pub mod duplicate_edge_run;
pub mod edge_along_face;
pub mod p2;
pub mod seam_straddle;

pub use p1::EdgeFaceIntersect;
pub use p1::ExistingSsi;
pub use p1::FaceFaceCoincidence;
pub use p1::FaceFaceIntersect;
pub use p1::ImprintFace;
pub use p1::IntersectionResults;
pub use p1::IntersectionTable;
pub use p1::MateMap;
pub use p1::Reason;
pub use p1::Relations;
pub use p1::SplitTwoEdges;
pub use p1::VertexFaceIntersect;
pub use p3::CoincidentSurfacesMerge;
pub use p3::CurveClassesMerge;
pub use p3::CurveOnSurfaces;
pub use p3::CurveOnSurfacesMerge;
