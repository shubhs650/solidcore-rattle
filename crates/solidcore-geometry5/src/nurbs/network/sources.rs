// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::network::sources` has in this crate, besides all that the crates below have under this name.


use crate::error::{Result, SolidError};
use crate::eval::{Curve as CurveRecord, CurveEval, EvalError, Surface as SurfaceRecord};
use crate::geom::extent1d::Extent1d;
use crate::geom::vector2d::Point2;
use crate::math::Vec3;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::crv_fit::p1::{interp_given_params, interp_knot_vector};
use crate::nurbs::knots::{KnotVector, Side};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;

use super::{dist_to_segment, finite, unit, CrossFace, FaceFrame, NetCurve};

const OP: &str = "nurbs::network::sources";

/// Most pieces of one chain of sketch curves. A chain of a body's edges has no limit here: the
/// network refuses any curve of more than its `MAX_JOINTS` joints (1024,
/// [`super::NetworkSurfaceRefusal::TooManyPieces`]). This limit is below that one, so the network
/// never refuses a chain of sketch curves for its pieces.
pub const MAX_CHAIN_CURVES: usize = 1000;
/// Most points a curve through 3D points follows (a longer list is resampled).
pub const MAX_WIRE_POINTS: usize = 400;
/// How far apart two pieces of a sketch chain may end and still meet (mm).
pub const SKETCH_GAP: f64 = 1e-6;
/// Samples of an edge along which it is measured, and found nearest a point.
pub const EDGE_SAMPLES: usize = 16;

pub fn bad(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// Why a source of a network cannot be made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SourceRefusal {
    /// No pieces, or more than [`MAX_CHAIN_CURVES`] sketch curves.
    Count,
    /// Pieces that do not meet end to end.
    Apart,
    /// A curve of no length.
    NoLength,
    /// A curve that cannot be evaluated.
    NotEvaluated,
    /// A point that is not a finite number.
    NotFinite,
    /// A curve the kernel cannot make from its numbers, and why.
    Refused(&'static str),
    /// A face beside an edge that the kernel cannot make from its numbers, and why.
    FaceRefused(&'static str),
    /// Points no smooth curve can be found through, and why.
    NotFollowed(&'static str),
}

/// Why an error stops a source: its reason for a refusal of the input, `None` for a signal the
/// caller must see (a cancel, the fuel running out, a preparation needed).
pub fn refusal_reason(e: &SolidError) -> Option<&'static str> {
    match e {
        SolidError::Cancelled { .. }
        | SolidError::OutOfFuel { .. }
        | SolidError::PreparationRequired { .. } => None,
        SolidError::InvalidInput { reason, .. }
        | SolidError::Unsupported { reason, .. }
        | SolidError::PortInvariant { reason, .. } => Some(reason),
        SolidError::Degenerate { .. } => Some("degenerate geometry"),
        SolidError::NotConverged { .. } => Some("a solve did not converge"),
        _ => Some("the kernel refuses it"),
    }
}

/// The reason of an evaluator's refusal of a curve.
pub fn eval_reason(e: &EvalError) -> &'static str {
    match e {
        EvalError::Unsupported(_) => "a kind the evaluator does not take",
        EvalError::Invalid(_) => "invalid geometry",
        EvalError::TooLarge(_) => "too large",
        _ => "it cannot be evaluated",
    }
}

/// How a chain measures its pieces: by their exact lengths (sketch curves), or along
/// [`EDGE_SAMPLES`] samples of each (a body's edges).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Measure {
    /// Each piece's length.
    Exact,
    /// The length of the polyline through samples of each piece.
    Sampled,
}

/// A 3D polyline followed smoothly: a cubic through its points by chord length (fewer points, a
/// lower degree; a long one resampled first).
pub struct Polyline {
    curve: Curve,
    end: f64,
}

impl Polyline {
    /// The curve through `pts`. An interpolation the kernel refuses is
    /// [`SourceRefusal::NotFollowed`].
    ///
    /// # Errors
    ///
    /// The kernel's signals (a cancel, the fuel running out).
    pub fn new(pts: &[Vec3]) -> Result<std::result::Result<Polyline, SourceRefusal>> {
        let mut clean: Vec<Vec3> = Vec::new();
        for p in pts {
            if !finite(*p) {
                return Ok(Err(SourceRefusal::NotFinite));
            }
            if clean.last().is_none_or(|q| q.distance(*p) > 1e-9) {
                clean.push(*p);
            }
        }
        let pts = resample(&clean, MAX_WIRE_POINTS);
        if pts.len() < 2 {
            return Ok(Err(SourceRefusal::NoLength));
        }
        let mut params = vec![0.0];
        for w in pts.windows(2) {
            if let [a, b] = w {
                params.push(params.last().copied().unwrap_or(0.0) + a.distance(*b));
            }
        }
        let end = params.last().copied().unwrap_or(0.0);
        let degree = (pts.len() - 1).min(3);
        let made = interp_knot_vector(&params, degree).and_then(|knots| {
            interp_given_params(&pts, &params, &KnotVector::from_slice(&knots)?, degree)
        });
        match made {
            Ok(curve) => Ok(Ok(Polyline { curve, end })),
            Err(e) => match refusal_reason(&e) {
                Some(why) => Ok(Err(SourceRefusal::NotFollowed(why))),
                None => Err(e),
            },
        }
    }
}

impl NetCurve for Polyline {
    fn point(&mut self, t: f64) -> Option<Vec3> {
        let q = self
            .curve
            .eval(t.clamp(0.0, 1.0) * self.end, Side::Left)
            .ok()?;
        finite(q).then_some(q)
    }
}

/// At most `max` points evenly along a polyline by arc length, its ends kept.
fn resample(pts: &[Vec3], max: usize) -> Vec<Vec3> {
    if pts.len() <= max || max < 2 {
        return pts.to_vec();
    }
    let mut cum = vec![0.0];
    for w in pts.windows(2) {
        if let [a, b] = w {
            cum.push(cum.last().copied().unwrap_or(0.0) + a.distance(*b));
        }
    }
    let total = cum.last().copied().unwrap_or(0.0);
    (0..max)
        .filter_map(|i| {
            let at = total * i as f64 / (max - 1) as f64;
            let j = cum
                .partition_point(|c| *c <= at)
                .saturating_sub(1)
                .min(pts.len().saturating_sub(2));
            let (c0, c1) = (*cum.get(j)?, *cum.get(j + 1)?);
            let w = if c1 > c0 {
                ((at - c0) / (c1 - c0)).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let (p, q) = (*pts.get(j)?, *pts.get(j + 1)?);
            Some(p + (q - p) * w)
        })
        .collect()
}

/// The distance from `p` to the polyline `pts`, and the nearest segment's direction.
pub fn nearest(pts: &[Vec3], p: Vec3) -> Option<(f64, Vec3)> {
    pts.windows(2)
        .filter_map(|w| match w {
            [a, b] => Some((dist_to_segment(p, *a, *b), *b - *a)),
            _ => None,
        })
        .min_by(|x, y| x.0.total_cmp(&y.0))
}
