// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::blend` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_geometry5::curve::blend::*;
 // NaN-refusing tests

use crate::curve::curve::Curve;
use crate::error::{Result, SolidError};
use crate::geom::geom_utility::p2::{evaluate_curve_continuity, ContinuityType, CurveEval};
use crate::geom::tol::{ANG_TOL_DEG, ZONE_TOL_3D};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};

/// One end of a blend: the curve, which of its ends, the contact asked there and the shape
/// factor, the distance of the blend's first inner control point from the end as a fraction of
/// the chord between the two ends (not read at G0).
#[derive(Clone, Copy, Debug)]
pub struct BlendEnd<'a> {
    /// The curve.
    pub curve: &'a Curve,
    /// Which of its ends.
    pub end: End,
    /// The contact asked there.
    pub contact: Contact,
    /// The shape factor, finite and positive at G1 and G2.
    pub shape: f64,
}

/// What [`blend_curve`] made.
#[derive(Debug)]
pub struct BlendCurve {
    /// The blend, a Bézier curve on `[0, 1]` from the first end to the second.
    pub curve: Curve,
    /// Its degree.
    pub degree: usize,
    /// Its control points, `degree + 1`.
    pub control_points: Vec<Point3>,
    /// The continuity measured at each end (the first, then the second), each at least the
    /// contact asked there.
    pub measured: [ContinuityType; 2],
}
