// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The surface/surface intersector `SmSurfaceIntersector` and its intersection point
//! `SmTsectPnt`.
//!
//! Upstream: `source/SMLib/src/SmSurfaceIntersector.cpp`,
//! `source/SMLib/inc/SmSurfaceIntersector.h`. The file is split over several plan
//! units (`intersect.surface_intersector_p1`, `_p2`, ...); each lives in its own
//! submodule and adds methods to [`SurfaceIntersector`] (or free functions).

pub mod sphere_span;
