// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::curve::curve::*;
pub(crate) use ::solidcore_geometry1::curve::curve::*;
pub(crate) use ::solidcore_geometry2::curve::curve::*;
pub(crate) use ::solidcore_geometry3::curve::curve::*;
pub(crate) use ::solidcore_geometry4::curve::curve::*;
pub(crate) use ::solidcore_geometry5::curve::curve::*;
pub(crate) use ::solidcore_geometry6::curve::curve::*;
pub(crate) use ::solidcore_geometry7::curve::curve::*;

pub mod bspline_part;
pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod p6;
pub mod p7;
pub mod p8;
pub mod p9;
pub mod projected_pair;
pub mod projected_pair_all;
pub mod projected_pair_ellipse;
pub mod projected_pair_monotone;
pub mod turning;

pub(crate) use p2::knots_ignoring_status;
pub(crate) use p2::Curve;
pub use p2::CurveEvaluate;
pub(crate) use p2::CurveKind;
pub(crate) use p2::CurvePropertyType;
pub(crate) use p2::KnotsWithStatus;
pub(crate) use p2::LineIntersection;
pub(crate) use p2::OwnerChange;
pub(crate) use p2::StepOff;
pub(crate) use p2::TessStepResult;

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::ApproximateCurveOptions;
pub(crate) use p3::ArcLengthParameter;
