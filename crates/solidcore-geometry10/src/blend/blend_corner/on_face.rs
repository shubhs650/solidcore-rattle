// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Whether a Setback's spring curve stays inside its trimmed face: it comes within no gap of
//! any of the face's other edges (solidcore#2343 (d), the owner's ruling B there).
//!
//! Upstream: none. The fork's ruling on smlib#85 part C asked that the spring curve's
//! parameter-plane control triangle `(P^, X^, Q^)` lie inside the trimmed face; that is the
//! convex-hull bound for the curve itself, sound but loose (it refuses setbacks whose spring
//! curve stays on the face). Ruling B on solidcore#2343 checks the curve.
//!
//! | Rust              | Upstream |
//! |-------------------|----------|
//! | [`Clearance`]     | none     |
//! | [`bezier_pieces`], [`bezier_spans`] | none |
//! | [`clear_of`]      | none     |
//!
//! Decided on control points, never at sample points (`docs/definitions-and-certificates.md`
//! §1): a rational Bézier piece with positive weights lies in the convex hull of its
//! control points (Farin, *Curves and Surfaces for CAGD*). Two pieces whose hulls are
//! proved farther apart than the gap and both pieces' rounding (their boxes', or their gap
//! along the line between their centroids: `apart`) come no nearer than the gap. Otherwise the wider of the two is halved (de Casteljau on its
//! homogeneous points) and the halves are tried in turn. A piece halved [`DEPTH`] times is
//! halved no further, and a pair still undecided then, or once [`PAIRS`] pairs have been
//! tried, is [`Clearance::Near`]: an undecided spring curve is not taken as clear. The
//! rounding is Higham's `gamma` of the operations each point has been through, as
//! `blend_setback::containment` bounds its patches.
//!
//! Deviations: no recursion: the pairs are kept on an explicit stack, each piece halved at
//! most [`DEPTH`] times, at most [`PAIRS`] pairs per curve and piece list.
pub(crate) use ::solidcore_geometry5::blend::blend_corner::on_face::*;
pub(crate) use ::solidcore_geometry7::blend::blend_corner::on_face::*;
use crate::methods::*;

use std::borrow::Cow;
use std::collections::VecDeque;

use cad_geom::interval::{round_up, Ivl};

use crate::blend::blend_setback::SpringCurve;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::geom::extent3d::Extent3d;
use crate::geom::vector3d::sqrt;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};

/// The rational Bézier pieces of `curve` as homogeneous points, one piece per knot span: of
/// the B-spline a line, a conic or a B-spline curve is built on (the whole of it, which holds
/// an edge it is trimmed to; a line's or an ellipse's made on a copy where it holds none
/// yet). `None` for a curve of another kind, a planar (2D) one, one whose B-spline is not
/// made, or one whose weights are not all positive and finite: such a curve has no hull to
/// bound it by.
///
/// # Errors
///
/// Those of the B-spline's decomposition into its Bézier pieces; a cancellation while an
/// ellipse's is made.
pub fn bezier_pieces(k: &Kernel, curve: &Curve) -> Result<Option<Vec<Vec<Hom>>>> {
    Ok(bezier_spans(k, curve)?.map(|spans| spans.into_iter().map(|(_, piece)| piece).collect()))
}

/// [`bezier_pieces`] with each piece's knot span `[a, b]` on the B-spline, which is the
/// curve's own parameter where the curve is a B-spline or evaluates through its B-spline.
///
/// # Errors
///
/// As [`bezier_pieces`].
pub fn bezier_spans(k: &Kernel, curve: &Curve) -> Result<Option<Vec<Span>>> {
    let Some(base) = spline_base(k, curve)? else {
        return Ok(None);
    };
    let Some(nurb) = base.nurb.as_ref() else {
        return Ok(None);
    };
    let mut pieces = Vec::new();
    for bez in nurb.decompose_bez()? {
        let (Some(&a), Some(&b)) = (bez.knots().first(), bez.knots().last()) else {
            return Ok(None);
        };
        let mut piece = Vec::new();
        for cp in bez.cpts() {
            let Some(h) = homogeneous(cp) else {
                return Ok(None);
            };
            piece.push(h);
        }
        pieces.push(([a, b], piece));
    }
    Ok(Some(pieces))
}

/// How far each Euclidean point of the pieces [`bezier_pieces`] gives for `curve` can be
/// from the exact one, over all of them; `None` where [`bezier_pieces`] gives none or the
/// bound is not finite.
///
/// `decompose_bez` makes each point by levels of `alpha a + (1 - alpha) b`, one level per
/// knot insertion, from points of earlier levels or copies of them, so a point is at most
/// `D` levels from the B-spline's control points, `D` its degree times its knot count. The
/// exact points of every level are convex combinations of the control points, within `M`,
/// their largest homogeneous coordinate (the weight among them), and their weights at least
/// `w`, the least weight. One level rounds `alpha` (a quotient of two knot differences) by
/// `gamma(3)`, `1 - alpha` and the combination by `gamma(3)` and `gamma(2)` more, and adds
/// at most `gamma(9) (M + e)` to its inputs' error `e`; after `D` levels a homogeneous
/// coordinate is within `E = gamma(9 D) M`. A Euclidean coordinate `x / w` is then within
/// `E (1 + P) / (w - E)` and its division's `gamma(1) P`, `P = M / w` bounding it, and a
/// point within `sqrt 3` of that; `2` for `sqrt 3`, `gamma(8)` for the rounding of the bound.
///
/// # Errors
///
/// As [`bezier_pieces`].
pub fn pieces_rounding(k: &Kernel, curve: &Curve) -> Result<Option<f64>> {
    let Some(base) = spline_base(k, curve)? else {
        return Ok(None);
    };
    let Some(nurb) = base.nurb.as_ref() else {
        return Ok(None);
    };
    let (mut most, mut w_min) = (0.0f64, f64::INFINITY);
    for cp in nurb.cpts() {
        let Some(h) = homogeneous(cp) else {
            return Ok(None);
        };
        most = h.iter().fold(most, |m, c| m.max(c.abs()));
        w_min = w_min.min(h[3]);
    }
    let levels = nurb
        .degree()
        .checked_mul(nurb.knots().len())
        .and_then(|d| d.checked_mul(9));
    let Some(levels) = levels else {
        return Ok(None);
    };
    let g = gamma(levels);
    let e = g * most;
    let p = most / w_min;
    let r = 2.0 * (e * (1.0 + p) / (w_min - e) + gamma(1) * p) * (1.0 + gamma(8));
    let bounded = (0.0..0.5).contains(&g) && w_min > e && r.is_finite();
    Ok(bounded.then_some(r))
}

/// The B-spline `curve` is built on ([`bezier_pieces`]); `None` for a curve of another kind
/// or an ellipse whose B-spline cannot be made.
fn spline_base<'a>(k: &Kernel, curve: &'a Curve) -> Result<Option<Cow<'a, BSplineCurve>>> {
    let base: Cow<'_, BSplineCurve> = match curve.kind() {
        CurveKind::BSpline(c) => Cow::Borrowed(c),
        CurveKind::Line(c) => c.base_with_nurb()?,
        CurveKind::Ellipse(c) if c.base().nurb.is_none() => {
            let mut copy = c.clone();
            match copy.make_nurb(k) {
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => return Ok(None),
                Ok(()) => Cow::Owned(copy.base().clone()),
            }
        }
        CurveKind::Ellipse(c) => Cow::Borrowed(c.base()),
        CurveKind::Hyperbola(c) => Cow::Borrowed(&c.base),
        CurveKind::Parabola(c) => Cow::Borrowed(c.base()),
        _ => return Ok(None),
    };
    Ok(Some(base))
}

/// Choose the chord's cylindrical spring, or a lift in a certified interval if the chord
/// runs into a trim. The midpoint must stay in the face's proved box, so projecting that
/// box onto the cylinder axis bounds every possible lift. At fixed curve parameter the
/// displacement is linear in lift. Its norm per unit lift is at most `(3/8)/min W`,
/// because the only changing Bernstein term is `6s²(1-s)²/W(s)`. Certifying the
/// middle curve with that extra gap proves clearance for the entire lift interval.
///
/// The caller checks the rest of the removed piece on the chosen curve. An exhausted
/// subdivision budget means clearance could not be proved.
///
/// # Errors
/// Cancellation or an error from the bounding or clearance query.
pub fn fit_cylindrical_spring(
    k: &Kernel,
    spring: &SpringCurve,
    axis: Vec3,
    face_box: impl FnOnce() -> Result<Option<Extent3d>>,
    mut clear: impl FnMut(&SpringCurve, f64) -> Result<bool>,
) -> Result<Option<(SpringCurve, f64)>> {
    const HALF_PEAK: f64 = 0.375;

    let chord = spring.chord_lift;
    let lifted = |lift| spring.clone().axially_lifted(axis, lift);
    if !chord.is_finite() {
        return Ok(None);
    }
    let preferred = lifted(chord);
    if clear(&preferred, 0.0)? {
        return Ok(Some((preferred, chord)));
    }

    let min_w = spring
        .from_p
        .curve
        .iter()
        .chain(&spring.from_q.curve)
        .fold(f64::INFINITY, |m, p| m.min(p[3]));
    let drift = round_up((HALF_PEAK / min_w) * (1.0 + gamma(8)));
    if !(drift.is_finite() && drift > 0.0) {
        return Ok(None);
    }
    let mut near = chord;
    // Include lift zero as a seed to preserve a proved fit even where the open
    // interval around it is narrower than the subdivision budget can resolve.
    let mut good = if chord != 0.0 && clear(spring, 0.0)? {
        0.0
    } else {
        let Some(bounds) = face_box()? else {
            return Ok(None);
        };
        let Some(&[x, y, z, w]) = spring.from_p.curve.last() else {
            return Ok(None);
        };
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for corner in bounds.corners() {
            // Project the relative homogeneous midpoint with outward rounding.
            let term = |c, h, a| (Ivl::from(c).mul_f64(w) - Ivl::from(h)).mul_f64(a);
            let dz =
                term(corner.x, x, axis.x) + term(corner.y, y, axis.y) + term(corner.z, z, axis.z);
            let bound = dz / Ivl::from(HALF_PEAK);
            if !bound.is_finite() {
                return Ok(None);
            }
            lo = lo.min(bound.lo);
            hi = hi.max(bound.hi);
        }
        if lo.partial_cmp(&hi) != Some(std::cmp::Ordering::Less) {
            return Ok(None);
        }
        near = chord.max(lo).min(hi);
        let mut cells = VecDeque::from([(near, hi), (lo, near)]);
        let mut seed = None;
        // Two cells at the root and up to six rounds of binary subdivision.
        for _ in 0..254 {
            k.check_cancelled(OP)?;
            let Some((a, b)) = cells.pop_front() else {
                break;
            };
            let m = a.midpoint(b);
            if !(a < m && m < b) {
                continue;
            }
            let radius = round_up((m - a).max(b - m));
            if clear(&lifted(m), round_up(drift * radius))? {
                seed = Some(m);
                break;
            }
            cells.extend([(a, m), (m, b)]);
        }
        let Some(seed) = seed else { return Ok(None) };
        seed
    };
    // Refine toward the chord with a proved interval around each new choice.
    // One eighth of each step keeps that interval narrow as the bracket shrinks.
    for _ in 0..8 {
        k.check_cancelled(OP)?;
        let next = near.midpoint(good);
        if clear(&lifted(next), round_up(drift * (good - next).abs() * 0.125))? {
            good = next;
        } else {
            near = next;
        }
    }
    Ok(Some((lifted(good), good)))
}
