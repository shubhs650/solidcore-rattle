// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_intersector` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_intersector::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_intersector::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_intersector::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_intersector::*;
pub(crate) use ::solidcore_geometry7::intersect::surface_intersector::*;
pub(crate) use ::solidcore_geometry9::intersect::surface_intersector::*;

pub mod node_ends;
pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod singular_splits;
pub mod sphere_span;
pub mod tangent_curves;
pub mod tangent_tracer;

pub(crate) use p1::IntersectionPointType;
pub(crate) use p1::SrfIndex;
pub use p1::SurfaceIntersector;
pub use p1::TsectId;
pub(crate) use p1::TsectPnt;
