// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::clamped_sliver` has in this crate, besides all that the crates below have under this name.


use core::cmp::Ordering;

use crate::blend::fillet_section::certificate::{curve_derivs_over, NurbsCurve};
use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::curve::line::Line;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::is_dog_leg;
use crate::geom::tol::is_zero;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::Vec3;
use crate::mass::enclosure::partials_over;

/// Whether the flush's fix-up (`fix_boundary_curves`) moves `ours`, the polygon point
/// next to the interior knot point `knot` on the stretched span's side, made with the
/// fix-up's own tests the same way: the knot lies within the `uv_tol_x` by `uv_tol_y`
/// band of a boundary and is on it or the curve runs along it there, which needs
/// `ours` to lie no farther across the boundary than along it; the point then takes the
/// knot's coordinate, a move unless it has it already. The fix-up's other moves leave
/// a polygon in the domain alone (the knots are not snapped, the end neighbours not
/// clamped), and a move of the neighbour on the other side is the same with the
/// stretch or without it.
pub fn fix_up_moves(
    domain: &Extent2d,
    knot: Point2,
    ours: Point2,
    uv_tol_x: f64,
    uv_tol_y: f64,
) -> bool {
    let (u0, v0) = (domain.min().x, domain.min().y);
    let (u1, v1) = (domain.max().x, domain.max().y);
    let along_u = (ours.x - knot.x).abs() <= (ours.y - knot.y).abs();
    let along_v = (ours.y - knot.y).abs() <= (ours.x - knot.x).abs();
    let moves_u = (knot.x < u0 + uv_tol_x || knot.x > u1 - uv_tol_x)
        && ((knot.x == u0 || knot.x == u1) || along_u)
        && ours.x != knot.x;
    let moves_v = (knot.y < v0 + uv_tol_y || knot.y > v1 - uv_tol_y)
        && ((knot.y == v0 || knot.y == v1) || along_v)
        && ours.y != knot.y;
    moves_u || moves_v
}

/// Whether the points clamped into `domain` lie in a box at most `tol_x` by `tol_y`.
pub fn clamped_box_within(domain: &Extent2d, points: [Point2; 4], tol_x: f64, tol_y: f64) -> bool {
    let clamped = points.map(|p| domain.clamp_point(p));
    let extent = |f: fn(&Point2) -> f64| {
        let (lo, hi) = clamped
            .iter()
            .map(f)
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                (lo.min(x), hi.max(x))
            });
        hi - lo
    };
    let width = extent(|p| p.x);
    let height = extent(|p| p.y);
    // a NaN coordinate fails both comparisons
    width <= tol_x && height <= tol_y
}

/// The most pieces [`gap_within`] encloses before it gives up (module docs, the stretch
/// enclosure): `2^13`, so a stretch costs at most that many centred enclosures (each
/// two of the surface's partials and two of the curve's). The face-7 stretch of the
/// regression test needs 3359 at its tolerance; past the cap the sliver is kept.
pub const MAX_ENCLOSURE_PIECES: usize = 1 << 13;

/// The most pieces [`span_exceeds_budget`] encloses: the first six levels of the
/// bisection. The gap is then known at the 63 inner points spaced by 1/64 of the span.
/// Each piece takes the same time, and a tight tolerance on a curved rim needs thousands
/// of them to prove a fit. An excursion narrower than that spacing can stay unseen.
pub const MAX_SEARCH_PIECES: usize = (1 << 6) - 1;

/// The operation [`gap_within`] names when it is cancelled.
pub const GAP_OP: &str = "intersect::surface_drop_lib::clamped_sliver::gap_within";

pub type IV3 = V3<Ivl>;

/// Whether no interior knot of the full knot vector `knots` (degree `p`, `n` control
/// points: the knots `p + 1 .. n`) repeats more than `p` times, so the B-spline is
/// continuous across every knot. `false` for a knot vector of the wrong length.
pub fn interior_knots_continuous(knots: &[f64], p: usize, n: usize) -> bool {
    if knots.len() != n + p + 1
        || knots.iter().any(|t| !t.is_finite())
        || knots.windows(2).any(|w| matches!(w, [a,b] if a>b))
    {
        return false;
    }
    let Some(interior) = knots.get(p + 1..n) else {
        // no interior knot
        return true;
    };
    let mut run = 0usize;
    let mut prev: Option<f64> = None;
    for &k in interior {
        run = if prev == Some(k) { run + 1 } else { 1 };
        if run > p {
            return false;
        }
        prev = Some(k);
    }
    true
}

/// `a + b`, `a - b` and `a * s` of interval vectors.
pub fn add3(a: IV3, b: IV3) -> IV3 {
    V3 {
        x: a.x + b.x,
        y: a.y + b.y,
        z: a.z + b.z,
    }
}

pub fn sub3(a: IV3, b: IV3) -> IV3 {
    V3 {
        x: a.x - b.x,
        y: a.y - b.y,
        z: a.z - b.z,
    }
}

pub fn scale3(a: IV3, s: Ivl) -> IV3 {
    V3 {
        x: a.x * s,
        y: a.y * s,
        z: a.z * s,
    }
}

/// An upper bound of the length of every vector in `a`, rounding included.
pub fn norm_up(a: IV3) -> f64 {
    let (x, y, z) = (a.x.mag(), a.y.mag(), a.z.mag());
    round_up(round_up(round_up(round_up(x * x) + round_up(y * y)) + round_up(z * z)).sqrt())
}

/// Enclose the cubic and its derivative in powers of `tau`. Form the
/// differences before multiplying by an interval. Otherwise the four
/// Bernstein weights can sum to a wide interval, so even translating a
/// small UV span away from zero can exhaust the gap proof's piece limit.
pub fn bezier(polygon: [Point2; 4], tau: Ivl) -> ([Ivl; 2], [Ivl; 2]) {
    let coord = |c: [f64; 4]| {
        let [p0, p1, p2, p3] = c.map(Ivl::from);
        let (d0, d1, d2) = (p1 - p0, p2 - p1, p3 - p2);
        let second = d1 - d0;
        let third = (d2 - d1) - second;
        let three = Ivl::from(3.0);
        let point = p0 + tau * (three * d0 + tau * (three * second + tau * third));
        let deriv = three * (d0 + tau * (Ivl::from(2.0) * second + tau * third));
        (point, deriv)
    };
    let (u, du) = coord(polygon.map(|p| p.x));
    let (v, dv) = coord(polygon.map(|p| p.y));
    ([u, v], [du, dv])
}

/// `x` cut to `[lo, hi]`, which holds the exact value; `None` where they do not meet.
pub fn cut(x: Ivl, lo: f64, hi: f64) -> Option<Ivl> {
    let (a, b) = (x.lo.max(lo), x.hi.min(hi));
    (a <= b).then_some(Ivl::new(a, b))
}

/// An inconclusive enclosure cannot certify a fit or prove it needs a split.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpanGap {
    /// An upper bound over the whole span.
    Within(f64),
    /// A point proved farther than the spatial tolerance.
    Outside,
    /// No enclosure for this data or within the piece budget.
    Unknown,
}

impl SpanGap {
    pub fn upper(self) -> Option<f64> {
        match self {
            Self::Within(gap) => Some(gap),
            _ => None,
        }
    }
}
