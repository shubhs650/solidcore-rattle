// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::mixed::algebra` has in this crate, besides all that the crates below have under this name.


use crate::error::blend::{BlendFailure, MixedStep};
use crate::error::{Result, SolidError};
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE};

/// Whether break `t` lies within rounding of the break `back` before it: within
/// `1e-13·(1 + |t|)`, the gap [`union`] drops. A curve whose breaks are this close would
/// keep a segment the union of its breaks with another curve's does not, so the record
/// check refuses it (`BezierCurveRecord::validate_read`).
#[must_use]
pub fn breaks_merge(back: f64, t: f64) -> bool {
    t <= back + 1e-13 * (1.0 + t.abs())
}

/// Whether breaks `x < y` of two curves are one break to [`refine`]: each lies within the
/// rounding `refine` skips (`1e-14·(1 + |t|)`) of the other, so refining either curve to the
/// other's break adds no segment. Two breaks that [`breaks_merge`] but do not coincide would
/// leave the two curves [`common`] refines with different segment counts, so the record check
/// refuses them (`CornerRecord::validate`).
#[must_use]
pub fn breaks_coincide(x: f64, y: f64) -> bool {
    y <= x + 1e-14 * (1.0 + y.abs()) && x >= y - 1e-14 * (1.0 + x.abs())
}
