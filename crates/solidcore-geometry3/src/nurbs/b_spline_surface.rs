// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::nurbs::b_spline_surface::*;

pub mod closure;
pub mod net_ties;
pub mod p1;
pub mod p2;

pub use p1::BSplineSurface;
pub use p1::BSplineSurfaceForm;
pub use p1::BoundingBoxRequest;
pub use p1::BoundingBoxes;
pub use p1::CanonicalSurfaceData;
pub use p1::ControlPointNet;
pub use p1::LocationType;
pub(crate) use p1::SurfParamType;
pub use p1::SurfaceCanonical;
pub use p2::ControlPointBlock;
