// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::surface::surface_cache::*;
pub use ::solidcore_geometry5::surface::surface_cache::*;
pub use ::solidcore_geometry6::surface::surface_cache::*;
pub use ::solidcore_geometry8::surface::surface_cache::*;
pub use ::solidcore_geometry9::surface::surface_cache::*;
pub use ::solidcore_geometry10::surface::surface_cache::*;

pub mod face_context {
    pub use ::solidcore_geometry6::surface::surface_cache::face_context::*;
    pub use ::solidcore_geometry10::surface::surface_cache::face_context::*;
}
pub mod p1;
pub mod p2;
pub mod p3;

pub use p1::{
    AltSrfCache, AltSrfCacheType, BezierAux2d, BezierPatch, PatchBoundaryBoundingPlanes,
    SolveModes, SurfaceCache, SurfaceCacheOptions, SurfaceCacheState,
};
