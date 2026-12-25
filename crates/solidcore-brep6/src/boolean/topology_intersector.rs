// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::boolean::topology_intersector::*;

pub mod p1;
pub mod p2;
pub mod p3;

pub use p1::EdgeFaceIntersect;
pub use p1::ExistingSsi;
pub use p1::FaceFaceCoincidence;
pub use p1::FaceFaceIntersect;
pub use p1::ImprintFace;
pub use p1::IntersectionResults;
pub use p1::IntersectionTable;
pub use p1::IntersectorBrep;
pub use p1::MateMap;
pub use p1::Reason;
pub use p1::Relations;
pub use p1::SplitTwoEdges;
pub use p1::VertexFaceIntersect;
pub use p3::{
    CoincidentSurfacesMerge, CurveClassesMerge, CurveOnSurfaces, CurveOnSurfacesMerge,
    IntersectorBrepP3,
};
