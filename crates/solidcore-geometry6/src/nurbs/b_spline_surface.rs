// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::nurbs::b_spline_surface::*;
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface::*;
pub(crate) use ::solidcore_geometry5::nurbs::b_spline_surface::*;

pub(crate) mod p1 {
    pub(crate) use ::solidcore_base::nurbs::b_spline_surface::p1::*;
    pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::p1::*;
}
pub mod p2;

pub(crate) use p1::{
    BSplineSurface, BSplineSurfaceForm, BoundingBoxRequest, BoundingBoxes, CanonicalSurfaceData,
    ControlPointNet, LocationType, SurfParamType, SurfaceCanonical,
};
pub(crate) use p2::ControlPointBlock;
pub(crate) use p2::IsoCurveOptions;
pub use p2::IsoParametricCurve;
pub(crate) use p2::SphereFromArcs;
pub use p2::TrimmedPlane;
