// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::surface::surface_cache::*;

pub mod p1;

pub use p1::AltSrfCacheType;
pub use p1::BezierAux2d;
pub use p1::BezierPatch;
pub use p1::PatchBoundaryBoundingPlanes;
pub use p1::SurfaceCacheOptions;
pub use p1::SurfaceCacheState;
