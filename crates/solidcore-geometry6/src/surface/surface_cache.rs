// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface_cache::*;
pub(crate) use ::solidcore_geometry5::surface::surface_cache::*;

pub mod face_context;
pub mod p1;
pub mod p2;
pub mod p3;

pub use p1::AltSrfCache;
pub(crate) use p1::AltSrfCacheType;
pub(crate) use p1::BezierAux2d;
pub(crate) use p1::BezierPatch;
pub(crate) use p1::PatchBoundaryBoundingPlanes;
pub use p1::SolveModes;
pub use p1::SurfaceCache;
pub(crate) use p1::SurfaceCacheOptions;
pub(crate) use p1::SurfaceCacheState;
