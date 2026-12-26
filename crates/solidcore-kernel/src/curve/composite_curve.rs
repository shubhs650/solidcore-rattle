// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::composite_curve` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::curve::composite_curve::*;
pub use ::solidcore_geometry6::curve::composite_curve::*;
pub use ::solidcore_geometry8::curve::composite_curve::*;
pub use ::solidcore_geometry9::curve::composite_curve::*;

pub mod p1;
pub mod p2;

pub use p1::{
    BuiltComposites, CompositeApproximation, CompositeCanonical, CompositeCurve,
    CompositeCurveSegment, CornerCurves, OffsetCornerType, OffsetMapAttribute,
};
pub use p2::{OffsetDirection, OffsetParams, OffsetPiece, TrimmedOffsets};
