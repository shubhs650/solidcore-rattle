// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curve classification: a curve split into homogeneous intervals by where it meets
//! the boundaries of the object it is classified against, each interval carrying the
//! point classifications of its ends and interior (`SmCurveClassification`).
//!
//! Upstream: `source/SMLib/src/SmCurveClass.cpp`, `source/SMLib/inc/SmCurveClass.h`.
//! The file is split over several plan units (`intersect.curve_class_p1`, `_p2`, ...);
//! each lives in its own submodule and adds methods to [`CurveClassification`] (or
//! free functions).

pub mod p8;
