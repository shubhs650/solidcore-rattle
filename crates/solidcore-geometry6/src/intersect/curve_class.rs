// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry4::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry5::intersect::curve_class::*;

pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod p6;
pub mod p7;
pub mod p8;

pub use p1::compute_face_point_class;
pub use p1::get_cci_geometry_in;
pub use p1::src_zone_tol_3d_of;
pub use p1::CciGeometryRefs;
pub(crate) use p1::CciSurfaceGaps;
pub(crate) use p1::CrvDirOnFaceType;
pub use p1::CurveClassification;
pub use p1::CurveInterval;
pub(crate) use p1::IntervalPosition;
pub(crate) use p1::TouchData;
pub(crate) use p1::MAX_INTERVALS;
pub(crate) use p2::RefineCci;
pub(crate) use p2::ResetOptions;
pub(crate) use p3::FoundInterval;
pub(crate) use p3::NO_INTERVAL;
pub(crate) use p4::ClassificationInit;
pub(crate) use p7::CoincidentMaybe;
pub(crate) use p7::UNDEF_LOOP_INDEX;
