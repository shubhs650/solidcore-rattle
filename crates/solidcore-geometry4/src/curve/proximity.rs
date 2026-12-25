// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::proximity` has in this crate, besides all that the crates below have under this name.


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

pub const OP: &str = "curve::proximity::proved_near";
pub const OP_DISJOINT: &str = "curve::proximity::proved_disjoint";

/// How many times a piece is halved at most.
pub const DEPTH: usize = 32;

/// How many windows, each four times the last, [`Curve::crossing_reach`] tries.
pub const CROSSING_WINDOWS: usize = 8;

/// How many 1.5x steps [`Curve::crossing_reach`] tries on each one-sided exit search.
pub const EXIT_WIDTH_STEPS: usize = 24;

/// How many bisections [`Curve::crossing_reach`] runs when bracketing a parallel turn.
pub const EXIT_BISECT_STEPS: usize = 8;

/// Maximum tube-subdivision depth for [`point_past_curve`].
pub const EXIT_SUBDIV_DEPTH: usize = 6;

/// Maximum tube evaluations per [`point_past_curve`] check.
pub const EXIT_MAX_PIECES: usize = 64;

/// The most pieces tried for one bound.
pub const MAX_PIECES: usize = 4096;

/// A piece of a curve enclosed by a segment: the piece lies within `rho` of the segment
/// from `a` to `b`, and the segment within `rho` of the piece (module docs).
#[derive(Clone, Copy, Debug)]
pub struct Tube {
    pub a: Vec3,
    pub b: Vec3,
    pub rho: f64,
}

/// The form a curve is enclosed by.
pub enum Form<'c> {
    Line(&'c crate::curve::line::Line),
    Spline(&'c BSplineCurve),
}

/// A failed evaluation proves nothing (`None`); a cancellation and an unported callee are
/// passed on.
pub fn soft<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// Where two curves run together ([`Curve::proved_overlap`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Overlap {
    /// No run: fewer than two ends of the curves lie within the radius of the other, or the
    /// ends that do are within the radius of each other and the curves touch at a point there
    /// or meet only there (module docs, "A loop").
    Apart,
    /// The curves run together over the run, proved: every point of each part within the
    /// radius of the other part.
    Proved(Run),
    /// The run's ends were found within the radius, but the run is not proved: the curves may
    /// part between its ends, be of a kind without a hull, or be closer than the pieces tried
    /// could show.
    Unproved(Run),
}

/// The run of two curves ([`Overlap`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Run {
    /// The run's part of this curve's interval, then of the other's.
    pub intervals: [Extent1d; 2],
    /// The same as fractions of the intervals given (0 at the start, 1 at the end), this
    /// curve's, then the other's, each `[low, high]`.
    pub fractions: [[f64; 2]; 2],
    /// Whether the other curve runs along the run in this curve's sense.
    pub same_sense: bool,
}

/// An upper bound of the distance from `p` to the segment from `a` to `b` (module docs).
pub fn segment_distance(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let along = b - a;
    let w = p - a;
    let len2 = along.dot(along);
    let t = if len2 > 0.0 {
        (w.dot(along) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    ((w - along * t).length() + gamma(4) * (w.length() + along.length())) * (1.0 + gamma(2))
}

pub fn charged_order(values: &mut [f64], mut spend: impl FnMut(usize) -> bool) -> Option<()> {
    fn exchange(
        values: &mut [f64],
        a: usize,
        b: usize,
        spend: &mut impl FnMut(usize) -> bool,
    ) -> Option<()> {
        if !spend(4) {
            return None;
        }
        let first = *values.get(a)?;
        let second = *values.get(b)?;
        *values.get_mut(a)? = second;
        *values.get_mut(b)? = first;
        Some(())
    }
    fn sift(
        values: &mut [f64],
        mut root: usize,
        end: usize,
        spend: &mut impl FnMut(usize) -> bool,
    ) -> Option<()> {
        if !spend(1) {
            return None;
        }
        loop {
            let left = root.checked_mul(2)?.checked_add(1)?;
            if left >= end {
                return Some(());
            }
            let right = left.checked_add(1)?;
            let mut greatest = left;
            if right < end {
                if !spend(1) {
                    return None;
                }
                if values.get(left)?.total_cmp(values.get(right)?).is_lt() {
                    greatest = right;
                }
            }
            if !spend(1) {
                return None;
            }
            if !values.get(root)?.total_cmp(values.get(greatest)?).is_lt() {
                return Some(());
            }
            exchange(values, root, greatest, spend)?;
            root = greatest;
        }
    }
    let n = values.len();
    for root in (0..n / 2).rev() {
        sift(values, root, n, &mut spend)?;
    }
    for end in (1..n).rev() {
        exchange(values, 0, end, &mut spend)?;
        sift(values, 0, end, &mut spend)?;
    }
    Some(())
}

// Checked accounting for the same native span/hull helpers, not a new hull.
fn proof_spline_counts(c: &BSplineCurve) -> Option<(u64, u64, u64)> {
    let nurb = c.nurb.as_ref()?;
    let k = u64::try_from(nurb.knots().len()).ok()?;
    let p = u64::try_from(nurb.degree()).ok()?;
    (p < 32).then_some((k, p, p.checked_add(1)?))
}

pub fn charge_optional(work: Option<&ProofWork>, cost: Option<u64>) -> Result<()> {
    if let Some(work) = work {
        if !work.charge(cost) {
            return Err(work.stopped(OP));
        }
    }
    Ok(())
}

fn charge_span_hull(c: &BSplineCurve, work: Option<&ProofWork>) -> Result<()> {
    let Some(work) = work else {
        return Ok(());
    };
    let cost = (|| {
        let (k, p, q) = proof_spline_counts(c)?;
        let growth = k.checked_mul(2)?.checked_add(8)?;
        // Two unique-knot/multiplicity vectors plus expanded knots and H points.
        let span_storage = growth
            .checked_mul(48)?
            .checked_add(k.checked_mul(8)?)?
            .checked_add(q.checked_mul(32)?)?
            .checked_add(p.checked_mul(16)?)?
            .checked_add(120)?;
        let span_events = k
            .checked_mul(3)?
            .checked_add(q.checked_mul(4)?)?
            .checked_add(p.checked_mul(2)?)?
            .checked_add(1)?;
        let t = p.checked_mul(q)?.checked_div(2)?;
        let hull_events = q
            .checked_mul(p.checked_add(q)?.checked_add(t)?)?
            .checked_add(q.checked_mul(4)?)?;
        let hull_storage = q.checked_mul(56)?.checked_add(48)?.checked_add(
            q.checked_mul(
                p.checked_mul(8)?
                    .checked_add(q.checked_mul(32)?)?
                    .checked_add(48)?,
            )?,
        )?;
        span_storage
            .checked_add(span_events)?
            .checked_add(hull_events)?
            .checked_add(hull_storage)
    })();
    charge_optional(Some(work), cost)
}

/// `a`, and the unique knots of `c` strictly inside `(a, b)`, and `b`.
pub fn spline_breaks(c: &BSplineCurve, a: f64, b: f64) -> Result<Vec<f64>> {
    spline_breaks_observed(c, a, b, None)
}

pub fn spline_breaks_observed(
    c: &BSplineCurve,
    a: f64,
    b: f64,
    work: Option<&ProofWork>,
) -> Result<Vec<f64>> {
    if let Some(work) = work {
        let cost = proof_spline_counts(c).and_then(|(k, _, _)| {
            let growth = k.checked_mul(2)?.checked_add(8)?;
            growth
                .checked_mul(48)?
                .checked_add(48)?
                .checked_add(k.checked_mul(2)?)
        });
        charge_optional(Some(work), cost)?;
    }
    let nurb = c.nurb_ref()?;
    let knt = nurb.knot_vector()?;
    let raw = knt.knots();
    let mut logical = 0;
    let mut out = if work.is_some() {
        let mut values = Vec::new();
        crate::curve::curve::p2::proof_vec_capacity(work, &mut values, &mut logical, 1, 8, OP)?;
        values.push(a);
        values
    } else {
        vec![a]
    };
    if crate::curve::length_bound::raw_knots_exact(raw) {
        let mut prev: Option<f64> = None;
        for &t in raw {
            if prev == Some(t) {
                continue;
            }
            prev = Some(t);
            if t > a && t < b {
                if work.is_some() {
                    crate::curve::curve::p2::proof_vec_capacity(
                        work,
                        &mut out,
                        &mut logical,
                        1,
                        8,
                        OP,
                    )?;
                }
                out.push(t);
            }
        }
    } else {
        let (unique, _) = c.knots(None)?;
        // Iterator order and cut values remain the existing ones.
        let inside = unique.into_iter().filter(|&t| t > a && t < b);
        if work.is_some() {
            for t in inside {
                crate::curve::curve::p2::proof_vec_capacity(
                    work,
                    &mut out,
                    &mut logical,
                    1,
                    8,
                    OP,
                )?;
                out.push(t);
            }
        } else {
            out.extend(inside);
        }
    }
    crate::curve::curve::p2::proof_vec_capacity(work, &mut out, &mut logical, 1, 8, OP)?;
    out.push(b);
    Ok(out)
}

/// The chord-to-curve part of the tube proof requires a connected spline piece.
/// At a knot of multiplicity degree + 1, the two one-sided limits are separate control
/// points. Equal homogeneous points prove the limits agree; otherwise decline the tube.
/// Check the closed interval so that a trim endpoint cannot silently use the other limit.
pub fn spline_piece_connected(c: &BSplineCurve, a: f64, b: f64) -> Result<bool> {
    let nurb = c.nurb_ref()?;
    let knots = nurb.knots();
    let Some((&first, &last)) = knots.first().zip(knots.last()) else {
        return Ok(false);
    };
    // Use the actual knots. Grouping nearby values by a tolerance can hide a break.
    let mut start = knots.partition_point(|&t| t < a || t == first);
    let end = knots.partition_point(|&t| t <= b && t < last);
    let Some(inside) = knots.get(start..end) else {
        return Ok(false);
    };
    for run in inside.chunk_by(|x, y| x == y) {
        if run.len() > nurb.degree() {
            let endpoints = start
                .checked_sub(1)
                .and_then(|i| nurb.cpts().get(i))
                .zip(nurb.cpts().get(start));
            if run.len() - 1 != nurb.degree() || !endpoints.is_some_and(|(p, q)| p == q) {
                return Ok(false);
            }
        }
        start += run.len();
    }
    Ok(true)
}

/// Builds a [`Tube`] from its hull control points and rounding bound.
pub fn tube_from_hull(pts: &[Vec3], rounding: f64) -> Option<Tube> {
    let (Some(&first), Some(&last)) = (pts.first(), pts.last()) else {
        return None;
    };
    let reach = pts
        .iter()
        .fold(0.0_f64, |m, &p| m.max(segment_distance(p, first, last)));
    let rho = reach + 2.0 * 3.0_f64.sqrt() * rounding;
    rho.is_finite().then_some(Tube {
        a: first,
        b: last,
        rho,
    })
}

/// Converts a [`Tube`] into its enclosing ball `(centre, radius)` (bit-identical to
/// [`Curve::piece_ball`]).
pub fn ball_from_tube(tube: Tube) -> Option<(Vec3, f64)> {
    let centre = (tube.a + tube.b) * 0.5;
    let half = 0.5 * (tube.b - tube.a).length();
    let size = tube.a.length() + tube.b.length();
    let radius = (half + tube.rho + gamma(4) * size) * (1.0 + gamma(4));
    radius.is_finite().then_some((centre, radius))
}

impl Form<'_> {
    /// The parameters to cut `[a, b]` at so that each piece lies in one knot span.
    pub fn breaks(&self, a: f64, b: f64) -> Result<Vec<f64>> {
        self.breaks_observed(a, b, None)
    }

    pub fn breaks_observed(&self, a: f64, b: f64, work: Option<&ProofWork>) -> Result<Vec<f64>> {
        match self {
            Form::Line(_) => {
                charge_optional(work, Some(42))?;
                Ok(vec![a, b])
            }
            Form::Spline(c) => spline_breaks_observed(c, a, b, work),
        }
    }

    /// The tube of the piece over `[a, b]` (`a <= b`); `None` where it has no certified
    /// hull (a weight not positive, a number not finite, a malformed B-spline).
    pub fn tube(&self, a: f64, b: f64) -> Result<Option<Tube>> {
        self.tube_observed(a, b, None)
    }

    pub fn tube_observed(&self, a: f64, b: f64, work: Option<&ProofWork>) -> Result<Option<Tube>> {
        charge_optional(work, Some(1))?;
        let sqrt3 = 3.0_f64.sqrt();
        match self {
            Form::Line(l) => {
                let Some([(p, ep), (q, eq)]) = l.segment_over(&Extent1d::from_min_max(a, b)) else {
                    return Ok(None);
                };
                Ok(Some(Tube {
                    a: p,
                    b: q,
                    rho: 2.0 * sqrt3 * ep.max(eq),
                }))
            }
            Form::Spline(c) => {
                if work.is_none() && a < b {
                    if let Ok(nurb) = c.nurb_ref() {
                        if let Ok(knt) = nurb.knot_vector() {
                            let raw = knt.knots();
                            if crate::curve::length_bound::raw_knots_exact(raw)
                                && !raw.iter().any(|&t| t > a && t < b)
                            {
                                if !spline_piece_connected(c, a, b)? {
                                    return Ok(None);
                                }
                                let Some(span) = soft(Span::of(c, 0.5 * (a + b)))? else {
                                    return Ok(None);
                                };
                                return Ok(span.hull_with(a, b, tube_from_hull).flatten());
                            }
                        }
                    }
                }
                if let Some(work) = work {
                    let cost = proof_spline_counts(c)
                        .and_then(|(k, _, _)| k.checked_mul(4)?.checked_add(1));
                    charge_optional(Some(work), cost)?;
                }
                if !spline_piece_connected(c, a, b)? {
                    return Ok(None);
                }
                let cuts = spline_breaks_observed(c, a, b, work)?;
                let mut points: Vec<Vec3> = Vec::new();
                let mut logical_points = 0;
                let mut rounding = 0.0_f64;
                for w in cuts.windows(2) {
                    let [x, y] = *w else { continue };
                    charge_optional(work, Some(1))?;
                    let hull = if y > x {
                        charge_span_hull(c, work)?;
                        soft(Span::of(c, 0.5 * (x + y)))?.and_then(|span| span.hull(x, y))
                    } else {
                        // a piece of no length: its point as evaluated
                        if let Some(work) = work {
                            charge_optional(Some(work), c.proof_native_point_work(work))?;
                        }
                        charge_optional(work, Some(48))?;
                        let p = c.evaluate_point(x)?;
                        let size = p.x.abs().max(p.y.abs()).max(p.z.abs());
                        let e = gamma(16 * (c.degree()? + 2)) * (1.0 + size);
                        Some((vec![p], e))
                    };
                    let Some((pts, e)) = hull else {
                        return Ok(None);
                    };
                    crate::curve::curve::p2::proof_vec_capacity(
                        work,
                        &mut points,
                        &mut logical_points,
                        pts.len(),
                        24,
                        OP,
                    )?;
                    points.extend(pts);
                    rounding = rounding.max(e);
                }
                if points.is_empty() {
                    return Ok(None);
                }
                charge_optional(work, u64::try_from(points.len()).ok())?;
                Ok(tube_from_hull(&points, rounding))
            }
        }
    }
}

/// Compact per-span load state for [`PieceBallPrep`]; loaded [`Span`] evaluators live in a
/// separate pool so unloaded spans do not reserve inline evaluator arrays.
#[derive(Clone, Copy)]
pub enum SpanState {
    Unloaded,
    Invalid,
    Ready(usize),
}

pub enum PieceBallPrepInner<'c> {
    Line {
        line: &'c crate::curve::line::Line,
        bounds: Option<(f64, f64)>,
    },
    Spline {
        curve: &'c BSplineCurve,
        intervals: Vec<(f64, f64)>,
        states: Vec<SpanState>,
        loaded: Vec<Span>,
    },
}

/// A cone that holds every tangent direction of a curve piece, and the piece's two ends.
#[derive(Clone, Copy, Debug)]
pub struct TangentCone {
    /// The cone's unit axis (the direction of the piece's chord).
    pub axis: Vec3,
    /// Its half angle in radians, rounding included.
    pub half_angle: f64,
    /// The piece's ends, each within `rounding` of the exact one.
    pub ends: [Vec3; 2],
    /// The rounding bound of the ends (a length).
    pub rounding: f64,
}

/// The angle between `a` and `b`, by `atan2` of the cross and the dot products.
pub fn angle(a: Vec3, b: Vec3) -> f64 {
    det::atan2(a.cross(b).length(), a.dot(b))
}

/// Certified lower bound on the Euclidean distance from `q` to any point on the segment
/// `[a, b]`, accounting for floating-point rounding (`0.0` when degenerate or unproved).
///
/// For any nonzero direction `w`, the affine function `y -> (q - y) . w` attains its minimum
/// over `[a, b]` at an endpoint, so `||q - y|| >= min((q - a).w, (q - b).w) / ||w||` holds
/// unconditionally even if `w` is not the exact shortest vector.
pub fn point_segment_lower_bound(q: Vec3, a: Vec3, b: Vec3) -> f64 {
    let along = b - a;
    let r0 = q - a;
    let len2 = along.dot(along);
    let lam = if len2 > 0.0 {
        (r0.dot(along) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let foot = a + along * lam;
    let w = q - foot;
    let w_len = w.length();
    if !(w_len.is_finite() && w_len > 0.0) {
        return 0.0;
    }
    let r1 = q - b;
    let min_dot = r0.dot(w).min(r1.dot(w));
    let scale = q.length() + a.length().max(b.length());
    let rel = r0.length().max(r1.length());
    let rounding = (gamma(2) * scale + gamma(4) * rel) * w_len;
    let gap = min_dot * (1.0 - gamma(1)) - rounding;
    if gap > 0.0 {
        (gap / w_len) * (1.0 - gamma(4))
    } else {
        0.0
    }
}

/// One side of a crossing's certified exit rectangle ([`Curve::crossing_reach_by_exit`]).
#[derive(Clone, Copy)]
pub struct SideExit {
    pub t_end: f64,
    pub q_c: Vec3,
    pub err_c: f64,
    pub c_open_end: bool,
    pub s_end: f64,
    pub q_e: Vec3,
    pub err_e: f64,
    pub e_open_end: bool,
}

/// Result of testing one candidate arc-length width on one side of a crossing.
pub enum SideProbe {
    /// Both curves stayed strictly transverse and both far ends exited the `tol`-tube.
    Exited(SideExit),
    /// Both curves stayed strictly transverse, but at least one end is still within `tol`.
    Transverse,
    /// Tangent cones overlapped (curve turned parallel to edge) or lacked a cone.
    NotTransverse,
}
