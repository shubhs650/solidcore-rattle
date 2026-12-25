// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry5::curve::curve::*;

pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod p6;
pub mod p8;
pub mod p9;
pub mod projected_pair;
pub mod projected_pair_all;
pub mod projected_pair_ellipse;
pub mod projected_pair_monotone;
pub mod turning;

pub use p2::knots_ignoring_status;
pub use p2::Curve;
pub use p2::CurveKind;
pub use p2::CurvePropertyType;
pub use p2::KnotsWithStatus;
pub use p2::LineIntersection;
pub use p2::OwnerChange;
pub use p2::StepOff;
pub use p2::TessStepResult;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::ApproximateCurveOptions;
pub use p3::ArcLengthParameter;
