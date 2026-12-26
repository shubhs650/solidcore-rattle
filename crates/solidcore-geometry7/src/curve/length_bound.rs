// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::length_bound` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::curve::length_bound::*;
pub(crate) use ::solidcore_geometry4::curve::length_bound::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::curve::CurveFailure;
use crate::error::query::QueryFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::PI;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::surface::side::Bracket;
use cad_geom::interval::{norm3_upper, round_up, Ivl};

/// A B-spline's length over `[a, b]`, its pieces halved down to `width` (module docs).
/// The piece whose width halving narrows most is halved first, and the halving stops
/// where that part is no more than the piece's rounding, which halving does not narrow
/// (each piece carries its own): past that the bracket would widen. The result depends on
/// the widths alone.
pub fn spline_bound(k: &Kernel, c: &BSplineCurve, a: f64, b: f64, width: f64) -> Result<Reached> {
    if c.degree()? == 0 {
        return Err(SolidError::invalid_input(OP, "a B-spline of degree 0"));
    }
    let mut spans: Vec<Span> = Vec::new();
    let mut queue = std::collections::BinaryHeap::new();
    for w in breaks(c, a, b)?.windows(2) {
        k.check_cancelled(OP)?;
        let [lo, hi] = w else { continue };
        if hi <= lo {
            continue;
        }
        let span = Span::of(c, 0.5 * (lo + hi))?;
        queue.push(Queued(spans.len(), span.narrow_piece(*lo, *hi)?));
        spans.push(span);
    }
    let mut done: Vec<Piece> = Vec::new();
    // the width of the bracket the pieces give, its sums' rounding included
    let total = |q: &std::collections::BinaryHeap<Queued>, d: &[Piece]| -> f64 {
        let pieces = q.iter().map(|x| &x.1).chain(d.iter());
        summed(pieces, q.len() + d.len()).map_or(f64::INFINITY, |b| b.upper - b.lower)
    };
    let mut pieces = queue.len();
    // (the total is summed afresh every 64 halvings: a running sum of widths that start
    // infinite cannot be kept)
    let mut halvings = 0usize;
    // whether the halving stopped because the widest piece is mostly rounding
    let mut floored = false;
    while pieces < MAX_PIECES {
        k.check_cancelled(OP)?;
        if halvings % 64 == 0 && total(&queue, &done) <= width {
            break;
        }
        let Some(Queued(s, piece)) = queue.pop() else {
            break;
        };
        // the widest piece is mostly rounding: halving it (or any other) widens the bracket
        if piece.geometric <= (piece.upper - piece.lower) - piece.geometric {
            done.push(piece);
            floored = true;
            break;
        }
        let Some(span) = spans.get(s) else {
            return Err(SolidError::invalid_input(OP, "a piece without its span"));
        };
        let m = 0.5 * (piece.a + piece.b);
        if !(m > piece.a && m < piece.b) {
            // halved to the parameter's resolution: kept as it is
            done.push(piece);
            continue;
        }
        queue.push(Queued(s, span.narrow_piece(piece.a, m)?));
        queue.push(Queued(s, span.narrow_piece(m, piece.b)?));
        pieces += 1;
        halvings += 1;
    }
    done.extend(queue.into_iter().map(|q| q.1));
    let Some(bracket) = summed(done.iter(), done.len()) else {
        return Err(SolidError::invalid_input(OP, "no piece"));
    };
    // stopped at the rounding (or every piece halved to the parameter's resolution): no
    // halving narrows it, so a narrower width is refused
    let reached = bracket.upper - bracket.lower;
    if floored || (reached > width && done.len() < MAX_PIECES) {
        return Ok(at_floor(bracket, width, done.len()));
    }
    // stopped at the cap still wider than asked: naming the width reached
    let refusal = (reached > width).then_some(CurveFailure::LengthPastPieceCap {
        asked: width,
        reached,
        pieces: done.len(),
    });
    Ok(Reached { bracket, refusal })
}

/// Whether a B-spline's length over `[a, b]` is at most `limit`, settling as [`spline_bound`]
/// halves but before it would narrow to the limit itself: every 64 halvings the pieces' bracket
/// is asked whether it settles it ([`settles`]). A sliver's edge is a few µm long and its limit
/// a tolerance above that, so an enclosure already settles it; an edge far longer than the limit
/// is settled the other way by its lower end long before the halving cap, where narrowing to the
/// limit would never arrive (module docs).
pub fn spline_at_most(
    k: &Kernel,
    c: &BSplineCurve,
    a: f64,
    b: f64,
    limit: f64,
    most: usize,
) -> Result<Option<bool>> {
    if c.degree()? == 0 {
        return Err(SolidError::invalid_input(OP, "a B-spline of degree 0"));
    }
    let mut spans: Vec<Span> = Vec::new();
    let mut queue = std::collections::BinaryHeap::new();
    for w in breaks(c, a, b)?.windows(2) {
        let [lo, hi] = w else { continue };
        if hi <= lo {
            continue;
        }
        let span = Span::of(c, 0.5 * (lo + hi))?;
        queue.push(Queued(spans.len(), span.piece(*lo, *hi)?));
        spans.push(span);
    }
    let mut done: Vec<Piece> = Vec::new();
    let mut pieces = queue.len();
    let mut halvings = 0usize;
    let most = most.min(MAX_PIECES);
    loop {
        k.check_cancelled(OP)?;
        // the total is summed afresh every 64 halvings, as `spline_bound` keeps it
        if halvings % 64 == 0 {
            let all = queue.iter().map(|q| &q.1).chain(done.iter());
            if let Some(bracket) = summed(all, queue.len() + done.len()) {
                if let Some(settled) = settles(bracket, limit) {
                    return Ok(Some(settled));
                }
            }
        }
        if pieces >= most {
            return Ok(None);
        }
        let Some(Queued(s, piece)) = queue.pop() else {
            return Ok(None);
        };
        // the widest piece is mostly rounding: halving it (or any other) widens the bracket
        if piece.geometric <= (piece.upper - piece.lower) - piece.geometric {
            return Ok(None);
        }
        let Some(span) = spans.get(s) else {
            return Err(SolidError::invalid_input(OP, "a piece without its span"));
        };
        let m = 0.5 * (piece.a + piece.b);
        if !(m > piece.a && m < piece.b) {
            // halved to the parameter's resolution: kept as it is
            done.push(piece);
            continue;
        }
        queue.push(Queued(s, span.piece(piece.a, m)?));
        queue.push(Queued(s, span.piece(m, piece.b)?));
        pieces += 1;
        halvings += 1;
    }
}

/// Certified 3D interval enclosure of the exact arc-length centroid
/// `int C(t) |C'(t)| dt / int |C'(t)| dt` of B-spline `c` over its natural domain, kept
/// relative to the curve's first control point (`origin`) and narrowed until the Euclidean
/// half-width is at most `target_radius` (or [`MAX_PIECES`] or the rounding floor stops it).
///
/// # Errors
///
/// `InvalidInput` for degree 0, non-finite `target_radius`, malformed curve, or zero-length
/// curve; [`CurveFailure::LengthPastPieceCap`] when the curve already has more than
/// [`MAX_PIECES`] nonempty spans; [`QueryFailure::BoundOverflows`] when finite inputs overflow
/// the enclosure; cancellation via `k.check_cancelled`.
pub fn bspline_centroid_enclosure(
    k: &Kernel,
    c: &BSplineCurve,
    target_radius: f64,
) -> Result<CentroidEnclosure> {
    if !(target_radius.is_finite() && target_radius >= 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "a centroid target radius not finite",
        ));
    }
    let p = c.degree()?;
    if p == 0 {
        return Err(SolidError::invalid_input(OP, "a B-spline of degree 0"));
    }
    let domain = c.natural_interval();
    let (a, b) = (domain.min(), domain.max());
    if !(a.is_finite() && b.is_finite() && b > a) {
        return Err(SolidError::invalid_input(OP, "a malformed B-spline"));
    }
    let bad = || SolidError::invalid_input(OP, "a malformed B-spline");
    let cpts = c.control_points()?;
    let last = cpts.len().checked_sub(1).ok_or_else(bad)?;
    if last < p {
        return Err(bad());
    }
    let (unique, mult) = c.knots(None)?;
    let mut knots = Vec::new();
    for (t, m) in unique.iter().zip(&mult) {
        k.check_cancelled(OP)?;
        for _ in 0..*m {
            knots.push(*t);
        }
    }
    // Walk nonempty spans inside [a, b] once and cap the initial span count before constructing
    // spans or the refinement queue.
    let mut span_entries: Vec<(usize, f64, f64)> = Vec::new();
    for j in p..=last {
        k.check_cancelled(OP)?;
        let (Some(&lo), Some(&hi)) = (knots.get(j), knots.get(j + 1)) else {
            return Err(bad());
        };
        if !(lo.is_finite() && hi.is_finite()) {
            return Err(bad());
        }
        let s_lo = lo.max(a);
        let s_hi = hi.min(b);
        if s_hi <= s_lo {
            continue;
        }
        if span_entries.len() >= MAX_PIECES {
            return Err(Failure::new(
                OP,
                CurveFailure::LengthPastPieceCap {
                    asked: target_radius,
                    reached: f64::INFINITY,
                    pieces: span_entries.len() + 1,
                },
            )
            .into_error());
        }
        span_entries.push((j, s_lo, s_hi));
    }
    let mut spans: Vec<Span> = Vec::new();
    let mut intervals: Vec<(f64, f64)> = Vec::new();
    for &(j, s_lo, s_hi) in &span_entries {
        k.check_cancelled(OP)?;
        spans.push(Span::from_window(p, cpts, &knots, j)?);
        intervals.push((s_lo, s_hi));
    }
    let Some(first) = spans.first() else {
        return Err(SolidError::invalid_input(OP, "a curve of no spans"));
    };
    let (base, base_err) = (first.origin, first.origin_err);
    let mut queue = std::collections::BinaryHeap::new();
    for (idx, (span, &(lo, hi))) in spans.iter().zip(&intervals).enumerate() {
        k.check_cancelled(OP)?;
        queue.push(QueuedCentroid(
            idx,
            span.centroid_piece(lo, hi, base, base_err, idx == 0)?,
        ));
    }
    let mut done: Vec<CentroidPiece> = Vec::new();
    let mut pieces = queue.len();
    let mut halvings = 0usize;
    while pieces < MAX_PIECES {
        k.check_cancelled(OP)?;
        if halvings.trailing_zeros() >= 4 {
            let all = queue.iter().map(|q| &q.1).chain(done.iter());
            if enclose_centroid_rel(all).is_some_and(|(_, r)| r <= target_radius) {
                break;
            }
        }
        let Some(QueuedCentroid(s, piece)) = queue.pop() else {
            break;
        };
        if !piece.narrowable || piece.key.is_nan() || piece.key <= 0.0 {
            done.push(piece);
            break;
        }
        let Some(span) = spans.get(s) else {
            return Err(SolidError::invalid_input(OP, "a piece without its span"));
        };
        let m = 0.5 * (piece.a + piece.b);
        if !(m > piece.a && m < piece.b) {
            done.push(piece);
            continue;
        }
        queue.push(QueuedCentroid(
            s,
            span.centroid_piece(piece.a, m, base, base_err, s == 0)?,
        ));
        queue.push(QueuedCentroid(
            s,
            span.centroid_piece(m, piece.b, base, base_err, s == 0)?,
        ));
        pieces += 1;
        halvings += 1;
    }
    done.extend(queue.into_iter().map(|q| q.1));
    let Some((rel, _)) = enclose_centroid_rel(done.iter()) else {
        return Err(SolidError::query(OP, QueryFailure::BoundOverflows));
    };
    Ok(CentroidEnclosure {
        origin: base,
        origin_err: base_err,
        rel,
    })
}
