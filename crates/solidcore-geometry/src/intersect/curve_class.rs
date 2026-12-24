// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curve classification: a curve split into homogeneous intervals by where it meets
//! the boundaries of the object it is classified against, each interval carrying the
//! point classifications of its ends and interior (`SmCurveClassification`).
//!
//! Upstream: `source/SMLib/src/SmCurveClass.cpp`, `source/SMLib/inc/SmCurveClass.h`.
//! The file is split over several plan units (`intersect.curve_class_p1`, `_p2`, ...);
//! each lives in its own submodule and adds methods to [`CurveClassification`] (or
//! free functions).

pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod p6;
pub mod p7;
pub mod p8;
pub mod p9;

pub use p1::compute_face_point_class;
pub use p1::get_cci_geometry_in;
pub use p1::get_cci_surface_gaps;
pub use p1::get_curve_curve_angle;
pub use p1::src_zone_tol_3d_of;
pub use p1::xsect_tol_2d_or_3d_for_classify_pair;
pub use p1::CciGeometryRefs;
pub use p1::CciSurfaceGaps;
pub use p1::CrvDirOnFaceType;
pub use p1::CurveClassification;
pub use p1::CurveInterval;
pub use p1::IntervalPosition;
pub use p1::TouchData;
pub use p1::MAX_INTERVALS;
pub use p2::RefineCci;
pub use p2::ResetOptions;
pub use p3::curve_is_degenerate;
pub use p3::FoundInterval;
pub use p3::NO_INTERVAL;
pub use p4::ClassificationInit;
pub use p7::set_do_filleting_geometry;
pub use p7::CoincidentMaybe;
pub use p7::UNDEF_LOOP_INDEX;
