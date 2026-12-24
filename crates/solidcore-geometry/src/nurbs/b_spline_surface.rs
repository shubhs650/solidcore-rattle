// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::nurbs::b_spline_surface::*;

pub mod closure;
pub mod net_ties;
pub mod p1;
pub mod p2;

pub use p1::{
    BSplineSurface, BSplineSurfaceForm, BoundingBoxRequest, BoundingBoxes, CanonicalSurfaceData,
    ControlPointNet, LocationType, SurfParamType, SurfaceCanonical,
};
pub use p2::{
    ControlPointBlock, IsoCurveOptions, IsoParametricCurve, SphereFromArcs, TrimmedPlane,
};
