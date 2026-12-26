// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::nurbs::b_spline_curve::*;
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_curve::*;

pub mod p1;
pub mod p2;
pub mod p3;
pub mod trim_image;

pub(crate) use p1::{
    BSplineCurve, BSplineCurveForm, CanonicalData, Ends, KnotType, NurbCircleParam, ProjectionType,
    Tessellation,
};
pub use p2::AnalyticCurve;
pub(crate) use p2::BoundingBoxRequest;
pub(crate) use p2::BoundingBoxes;
pub(crate) use p2::ControlPointForm;
pub(crate) use p2::CurveCanonical;
pub(crate) use p3::{GapCurves, GapFix, GapIntersection, OnPlane, SegmentLine};
