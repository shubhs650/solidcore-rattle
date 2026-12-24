// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Intersections: curve/curve, curve/surface, surface/surface (marching and
//! tracing), face/face and B-rep/B-rep intersection graphs.
//!
//! Upstream: `SmSurfaceIntersector`, `SmSurfaceTracer`, `SmTopologyIntersector`,
//! `SmPolyIntersector`, `SmSSIData` in `source/SMLib`, and
//! `SM_API/SmApiIntersectors`.

pub mod point_class;
pub mod surface_drop_lib;
pub mod surface_intersector;
