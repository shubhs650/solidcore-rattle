// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep2::boolean::topology_intersector::*;
pub use ::solidcore_brep3::boolean::topology_intersector::*;
pub use ::solidcore_brep4::boolean::topology_intersector::*;
pub use ::solidcore_brep5::boolean::topology_intersector::*;
pub use ::solidcore_brep6::boolean::topology_intersector::*;
pub use ::solidcore_brep7::boolean::topology_intersector::*;

pub mod coincident_strip;
pub mod curved_strip;
pub mod duplicate_edge_run;
pub mod edge_along_face {
    pub use ::solidcore_brep5::boolean::topology_intersector::edge_along_face::*;
    pub use ::solidcore_brep7::boolean::topology_intersector::edge_along_face::*;
}
pub mod p1;
pub mod p2;
pub mod p3;
pub mod seam_straddle {
    pub use ::solidcore_brep5::boolean::topology_intersector::seam_straddle::*;
    pub use ::solidcore_brep7::boolean::topology_intersector::seam_straddle::*;
}

pub use p1::{
    EdgeFaceIntersect, ExistingSsi, FaceFaceCoincidence, FaceFaceIntersect, ImprintFace,
    IntersectionResults, IntersectionTable, IntersectorBrep, MateMap, Reason, Relations,
    SplitTwoEdges, TopologyIntersector, VertexFaceIntersect,
};
pub use p3::{
    CoincidentSurfacesMerge, CurveClassesMerge, CurveOnSurfaces, CurveOnSurfacesMerge,
    IntersectorBrepP3,
};
