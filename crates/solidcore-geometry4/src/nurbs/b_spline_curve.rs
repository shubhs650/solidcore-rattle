// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry3::nurbs::b_spline_curve::*;

pub mod p3;

pub use p1::{
    BSplineCurve, BSplineCurveForm, CanonicalData, Ends, KnotType, NurbCircleParam, ProjectionType,
    Tessellation,
};
pub use p2::BoundingBoxRequest;
pub use p2::BoundingBoxes;
pub use p2::ControlPointForm;
pub use p2::CurveCanonical;
pub use p3::{GapCurves, GapFix, GapIntersection, OnPlane, SegmentLine};
