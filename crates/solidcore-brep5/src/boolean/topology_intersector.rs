// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::boolean::topology_intersector::*;
pub(crate) use ::solidcore_brep3::boolean::topology_intersector::*;
pub(crate) use ::solidcore_brep4::boolean::topology_intersector::*;

pub mod coincident_strip;
pub mod curved_strip;
pub mod duplicate_edge_run;
pub mod edge_along_face;
pub(crate) mod p1 {
    pub(crate) use ::solidcore_brep2::boolean::topology_intersector::p1::*;
    pub(crate) use ::solidcore_brep3::boolean::topology_intersector::p1::*;
    pub(crate) use ::solidcore_brep4::boolean::topology_intersector::p1::*;
}
pub mod p2;
pub mod seam_straddle;

pub(crate) use p1::EdgeFaceIntersect;
pub(crate) use p1::ExistingSsi;
pub(crate) use p1::FaceFaceCoincidence;
pub(crate) use p1::FaceFaceIntersect;
pub(crate) use p1::ImprintFace;
pub(crate) use p1::IntersectionResults;
pub(crate) use p1::IntersectionTable;
pub(crate) use p1::MateMap;
pub(crate) use p1::Reason;
pub(crate) use p1::Relations;
pub(crate) use p1::SplitTwoEdges;
pub(crate) use p1::VertexFaceIntersect;
pub(crate) use p3::CoincidentSurfacesMerge;
pub(crate) use p3::CurveClassesMerge;
pub(crate) use p3::CurveOnSurfaces;
pub(crate) use p3::CurveOnSurfacesMerge;
