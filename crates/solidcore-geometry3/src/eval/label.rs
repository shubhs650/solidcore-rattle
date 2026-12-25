// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::label` has in this crate, besides all that the crates below have under this name.

use super::vec::{v3, VecExt};
use super::{Curve, CurveEval, Frame, Surface, SurfaceEval};
use crate::math::det;

/// A parameter's natural range: periodic with period 2π, or between two bounds (infinite for
/// an unbounded direction). The record's `Natural`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Natural {
    /// Periodic, period 2π.
    Periodic,
    /// Between the two bounds.
    Range(f64, f64),
}

/// The active interval of a spline's knots: `[knots[degree], knots[count]]` for `count` control
/// points.
#[must_use]
pub fn knot_domain(k: &[f64], count: usize) -> Natural {
    let degree = k.len().saturating_sub(count + 1);
    match (k.get(degree), k.get(count)) {
        (Some(a), Some(b)) => Natural::Range(*a, *b),
        _ => Natural::Range(0., 0.),
    }
}
