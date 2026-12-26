// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry4::intersect::curve_class::*;

pub mod p4;
pub mod p7;
pub(crate) mod p8 {
    pub(crate) use ::solidcore_geometry3::intersect::curve_class::p8::*;
    pub(crate) use ::solidcore_geometry4::intersect::curve_class::p8::*;
}

pub(crate) use p1::CciSurfaceGaps;
pub(crate) use p1::CrvDirOnFaceType;
pub(crate) use p1::IntervalPosition;
pub(crate) use p1::TouchData;
pub(crate) use p1::MAX_INTERVALS;
pub(crate) use p2::RefineCci;
pub(crate) use p2::ResetOptions;
pub(crate) use p3::FoundInterval;
pub(crate) use p3::NO_INTERVAL;
pub use p4::ClassificationInit;
pub(crate) use p7::CoincidentMaybe;
pub(crate) use p7::UNDEF_LOOP_INDEX;
