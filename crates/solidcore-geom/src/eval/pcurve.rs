// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::pcurve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::eval::pcurve::*;

use super::vec::VecExt;
use crate::math::det;
use crate::math::Vec3;
use crate::nurbs::math::gamma;
use crate::nurbs::math::NOW;
use crate::nurbs::math::UNIT;
use crate::SolidError;
use std::collections::HashMap;

/// Most knots a cut takes (the neutral `solidcore-nurbs`' bound, which its cut checks).
use solidcore_nurbs::knot_cut::MAX_KNOTS;

/// The knot span of a parameter (moved to the neutral `solidcore-nurbs`, re-exported here).
pub(crate) use solidcore_nurbs::find_span;

/// Boehm insertion and the exact cut (moved to the neutral `solidcore-nurbs`, re-exported here).
pub(crate) use solidcore_nurbs::knot_cut::insert_guide_knot;
#[cfg(feature = "test-support")]
use solidcore_nurbs::knot_cut::insert_knot;
pub(crate) use solidcore_nurbs::knot_cut::{drop_unsupported_knots, segment};
use solidcore_nurbs::knot_cut::{segment_data, SegmentError};

/// The kernel's error for a cut refusal of `operation`.
pub fn into_solid(error: SegmentError, operation: &'static str) -> SolidError {
    use solidcore_nurbs::knot_cut::Kind;
    match error.kernel_reason() {
        (Kind::InvalidInput, reason) => SolidError::invalid_input(operation, reason),
        (Kind::PortInvariant, reason) => SolidError::port_invariant(operation, reason),
        (Kind::Unsupported, reason) => SolidError::Unsupported { operation, reason },
    }
}

/// Exact authored tensor-row restriction using separate knot-difference factors.
/// Shares the existing cut and insertion algorithms without changing native pcurves.
pub fn segment_guide(
    p: usize,
    knots: &[f64],
    ctrl: &[[f64; 4]],
    a: f64,
    b: f64,
) -> crate::Result<(Vec<f64>, Vec<[f64; 4]>)> {
    solidcore_nurbs::knot_cut::segment_guide_data(p, knots, ctrl, a, b)
        .map_err(|error| into_solid(error, "eval::pcurve::segment_guide"))
}
