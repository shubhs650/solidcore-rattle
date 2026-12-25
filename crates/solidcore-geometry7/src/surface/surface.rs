// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry6::surface::surface::*;

pub mod assert_valid;
pub mod exact_pieces;
pub mod fold_certificate;
pub mod p1;
pub mod p3;
pub mod p5;
pub mod p6;
pub mod p9;

pub use p1::StepSurface;
pub use p2::{Surface, SurfaceIntersection, SurfaceKind, TrimCacheSlot, TsectCurveType};
pub use p6::SurfaceContinuities;
