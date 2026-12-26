// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::nurbs::b_spline_curve::*;
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::*;

pub mod p3;

pub(crate) use p1::{
    BSplineCurve, BSplineCurveForm, CanonicalData, Ends, KnotType, NurbCircleParam, ProjectionType,
    Tessellation,
};
pub(crate) use p2::BoundingBoxRequest;
pub(crate) use p2::BoundingBoxes;
pub(crate) use p2::ControlPointForm;
pub(crate) use p2::CurveCanonical;
pub use p3::GapCurves;
pub use p3::GapFix;
pub use p3::GapIntersection;
pub(crate) use p3::OnPlane;
pub(crate) use p3::SegmentLine;
