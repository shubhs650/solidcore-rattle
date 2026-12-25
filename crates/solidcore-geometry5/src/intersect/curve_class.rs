// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::intersect::curve_class::*;

pub mod p4;
pub mod p7;

pub use p1::CciSurfaceGaps;
pub use p1::CrvDirOnFaceType;
pub use p1::IntervalPosition;
pub use p1::TouchData;
pub use p1::MAX_INTERVALS;
pub use p2::RefineCci;
pub use p2::ResetOptions;
pub use p3::FoundInterval;
pub use p3::NO_INTERVAL;
pub use p4::ClassificationInit;
pub use p7::CoincidentMaybe;
pub use p7::UNDEF_LOOP_INDEX;
