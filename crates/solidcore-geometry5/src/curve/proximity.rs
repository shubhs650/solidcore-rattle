// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::proximity` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::proximity::*;

use crate::curve::length_bound::Span;
use crate::error::Result;
use crate::geom::certified::{next_down, next_up};
use crate::geom::context::ProofWork;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::vector3d::Vec3;
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::gamma;

/// Pre-hoisted per-knot-span evaluator for repeated [`Curve::piece_ball`] queries over
/// sub-intervals of a single curve (such as `surface::normal_cone::least_crossing_sine`).
///
/// Builds each knot span's [`Span`] and runs [`spline_piece_connected`] lazily at most once
/// per span instead of re-extracting knots and control points on every bisected sub-piece,
/// while returning bit-for-bit identical `(centre, radius)` balls to [`Curve::piece_ball`].
pub struct PieceBallPrep<'c>(pub PieceBallPrepInner<'c>);

impl<'c> PieceBallPrep<'c> {

    /// Initial non-empty knot-span pieces `(x, y, span_idx)` in the exact order of
    /// [`Curve::hull_breaks`].
    pub fn initial_pieces(&self) -> Vec<(f64, f64, usize)> {
        match &self.0 {
            PieceBallPrepInner::Line { bounds, .. } => {
                bounds.iter().map(|&(x, y)| (x, y, 0)).collect()
            }
            PieceBallPrepInner::Spline { intervals, .. } => intervals
                .iter()
                .enumerate()
                .map(|(i, &(x, y))| (x, y, i))
                .collect(),
        }
    }

    /// Evaluates [`Curve::piece_ball`] on `[x, y]` within knot span `span_idx` (zero heap
    /// allocations for `p <= 7` once the span is loaded).
    ///
    /// # Errors
    ///
    /// The kernel's cancellation.
    pub fn piece_ball(
        &mut self,
        span_idx: usize,
        x: f64,
        y: f64,
    ) -> Result<Option<(Vec3, f64)>> {
        if !(x.is_finite() && y.is_finite() && x <= y) {
            return Ok(None);
        }
        match &mut self.0 {
            PieceBallPrepInner::Line { line, .. } => {
                let Some(tube) = soft(Form::Line(line).tube(x, y))?.flatten() else {
                    return Ok(None);
                };
                Ok(ball_from_tube(tube))
            }
            PieceBallPrepInner::Spline {
                curve,
                intervals,
                states,
                loaded,
            } => {
                if x >= y {
                    let Some(tube) = soft(Form::Spline(curve).tube(x, y))?.flatten() else {
                        return Ok(None);
                    };
                    return Ok(ball_from_tube(tube));
                }
                let Some(&(span_a, span_b)) = intervals.get(span_idx) else {
                    return Ok(None);
                };
                let Some(state) = states.get_mut(span_idx) else {
                    return Ok(None);
                };
                let loaded_idx = match *state {
                    SpanState::Unloaded => {
                        if !spline_piece_connected(curve, span_a, span_b)? {
                            *state = SpanState::Invalid;
                            return Ok(None);
                        }
                        if let Some(span) = soft(Span::of(curve, 0.5 * (span_a + span_b)))? {
                            let idx = loaded.len();
                            loaded.push(span);
                            *state = SpanState::Ready(idx);
                            idx
                        } else {
                            *state = SpanState::Invalid;
                            return Ok(None);
                        }
                    }
                    SpanState::Invalid => return Ok(None),
                    SpanState::Ready(idx) => idx,
                };
                let Some(span) = loaded.get(loaded_idx) else {
                    return Ok(None);
                };
                Ok(span
                    .hull_with(x, y, tube_from_hull)
                    .flatten()
                    .and_then(ball_from_tube))
            }
        }
    }
}
