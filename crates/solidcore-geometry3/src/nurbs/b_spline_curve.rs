// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::nurbs::b_spline_curve::*;

pub mod affine;
pub mod analysis;
pub mod p1;
pub mod p2;
pub mod p3;
pub mod speed;
pub mod trim_image;

pub use p1::{
    BSplineCurve, BSplineCurveForm, CanonicalData, Ends, KnotType, NurbCircleParam, ProjectionType,
    Tessellation,
};
pub use p2::BoundingBoxRequest;
pub use p2::BoundingBoxes;
pub use p2::ControlPointForm;
pub use p2::CurveCanonical;
pub use p3::OnPlane;
pub use p3::SegmentLine;
