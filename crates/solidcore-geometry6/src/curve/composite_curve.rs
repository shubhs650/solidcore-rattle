// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::composite_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::composite_curve::*;

pub mod p1;
pub mod p2;

pub use p1::BuiltComposites;
pub(crate) use p1::CompositeApproximation;
pub use p1::CompositeCanonical;
pub use p1::CompositeCurve;
pub use p1::CompositeCurveSegment;
pub use p1::CornerCurves;
pub(crate) use p1::OffsetCornerType;
pub(crate) use p1::OffsetMapAttribute;
pub(crate) use p2::OffsetDirection;
pub(crate) use p2::OffsetParams;
