// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::trim_row_gap` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::Result;
use crate::math::Point2;
use crate::nurbs::b_spline_surface::BSplineSurface;

use super::exact_pieces::exact_nurbs_curve_data;

// Keep the operation name reported by the existing B-rep query on cancellation.
pub const OP: &str = "query::curve_surface_gap";

/// How far, relative to the knot (and at least absolutely), an end of a trim along a row may
/// be from one of the row's knots and still be compared as the trim from that knot
/// ([`row_piece_gap_bound`]): a few roundings. The bound counts the move, so any value would be
/// sound; this only says where the move is tried.
pub const ROW_KNOT_SNAP: f64 = 64.0 * f64::EPSILON;

/// Not upstream: an upper bound on the speed `|r'|` of the row `row` (its homogeneous control
/// points, enclosed: a chain of rational Bézier segments of degree `p` over the distinct knots
/// `breaks`) over the segments that meet `[a, b]`, as [`row_lipschitz`] bounds a chain's:
/// `2p w_max diam / ((r_1 - r_0) w_min)` on a segment over `[r_0, r_1]`. `None` for data not
/// of that shape (a weight not positive) or a bound that is not finite.
pub fn row_speed(row: &[[Ivl; 4]], breaks: &[f64], p: usize, [a, b]: [f64; 2]) -> Option<f64> {
    let mut most = 0.0_f64;
    for (j, pair) in breaks.windows(2).enumerate() {
        let &[r0, r1] = pair else {
            return None;
        };
        if r1 < a || r0 > b {
            continue;
        }
        let seg = row.get(j * p..=j * p + p)?;
        let span = Ivl::from(r1) - Ivl::from(r0);
        if !span.is_positive() {
            return None;
        }
        let (mut w_max, mut w_min) = (0.0_f64, f64::INFINITY);
        let mut points = Vec::new();
        for &[x, y, z, w] in seg {
            if !w.is_positive() {
                return None;
            }
            w_max = w_max.max(w.hi);
            w_min = w_min.min(w.lo);
            points.push(V3 {
                x: x / w,
                y: y / w,
                z: z / w,
            });
        }
        if w_min.is_nan() || w_min <= 0.0 {
            return None;
        }
        let mut diam = 0.0_f64;
        for x in &points {
            for y in &points {
                diam = diam.max(norm_upper(minus(*x, *y))?);
            }
        }
        let speed = Ivl::from(2.0 * p as f64) * Ivl::from(w_max) * Ivl::from(diam)
            / (span * Ivl::from(w_min));
        most = most.max(speed.hi);
    }
    most.is_finite().then_some(most)
}

/// `s a + t b` of two homogeneous points, enclosed: one step of de Casteljau for
/// [`row_piece_gap_bound`].
pub fn blend4([a0, a1, a2, a3]: [Ivl; 4], [b0, b1, b2, b3]: [Ivl; 4], s: Ivl, t: Ivl) -> [Ivl; 4] {
    [
        s * a0 + t * b0,
        s * a1 + t * b1,
        s * a2 + t * b2,
        s * a3 + t * b3,
    ]
}

/// Not upstream (#22034, #22820): the indices in `net.pw` of the net's row of control points
/// interpolated directly at `v` (for every `u` index):
/// - row `0` where `v` is the start of clamped `v` knots;
/// - row `net.nv - 1` where `v` is their end;
/// - row `first - 1` where `v` is an interior `C^0` knot of exact multiplicity `q` (`q > 0`,
///   appearing at indices `first..first + q`, as at a sphere's equator `v = 0.5`).
///
/// `None` for any other `v`, or `v` knots that are not clamped and non-decreasing. At each
/// such `v`, the basis function in `v` for that row is identically `1` from both sides and
/// every other basis function is `0`, so the net's points at that `v` are exactly the rational
/// curve of that row's points and weights, of the net's `u` knots and degree.
pub fn end_row(net: &Nurbs, v: f64) -> Option<Vec<usize>> {
    let q = net.q;
    if net.nv == 0 || net.v.len() != net.nv + q + 1 {
        return None;
    }
    let (Some(&v0), Some(&v1)) = (net.v.first(), net.v.last()) else {
        return None;
    };
    let (start, end) = (net.v.get(..=q)?, net.v.get(net.nv..)?);
    if !(v0 < v1 && start.iter().all(|&x| x == v0) && end.iter().all(|&x| x == v1)) {
        return None;
    }
    let k = if v == v0 {
        0
    } else if v == v1 {
        net.nv.checked_sub(1)?
    } else if q > 0 && v0 < v && v < v1 {
        if !net.v.windows(2).all(|w| matches!(w, [a, b] if a <= b)) {
            return None;
        }
        let first = net.v.partition_point(|&x| x < v);
        let after = net.v.partition_point(|&x| x <= v);
        if after.checked_sub(first)? != q || first <= q || after > net.nv {
            return None;
        }
        first.checked_sub(1)?
    } else {
        return None;
    };
    Some((0..net.nu).map(|j| j * net.nv + k).collect())
}

/// Not upstream (#22034): an upper bound on `max |s - ψ(s)|` over `[lo, hi]`, for
/// At equal parameters: the largest `|s_j - t_j|` over the distinct knots
/// `t_j` of `curve_knots` (a chain of Bézier segments over `[lo, hi]`), where
/// `s_j = lo + (r - u_0) (hi - lo) / (u_1 - u_0)` for the row's knot `r` facing `t_j`: the
/// `j`-th distinct knot of `row_knots` (over the side `[u_0, u_1]`), or with `rev` (the trim
/// running the row backwards) the `j`-th from the end, with `u_1 - r` for `r - u_0`. Enclosed
/// in outward-rounded interval arithmetic. `None` where the two chains have not the same
/// number of segments, or the bound is not finite.
pub fn psi_shift(
    curve_knots: &[f64],
    row_knots: &[f64],
    [u0, u1]: [f64; 2],
    [lo, hi]: [f64; 2],
    rev: bool,
) -> Option<f64> {
    let distinct = |k: &[f64]| {
        let mut d = k.to_vec();
        d.dedup();
        d
    };
    let (t, r) = (distinct(curve_knots), distinct(row_knots));
    if t.len() != r.len() || t.len() < 2 {
        return None;
    }
    let side = Ivl::from(u1) - Ivl::from(u0);
    if !side.is_positive() {
        return None;
    }
    let length = Ivl::from(hi) - Ivl::from(lo);
    let mut most = 0.0_f64;
    for (j, &tj) in t.iter().enumerate() {
        let x = if rev {
            Ivl::from(u1) - Ivl::from(*r.iter().rev().nth(j)?)
        } else {
            Ivl::from(*r.get(j)?) - Ivl::from(u0)
        };
        let s = Ivl::from(lo) + x * length / side;
        let d = (s - Ivl::from(tj)).mag();
        if !d.is_finite() {
            return None;
        }
        most = most.max(d);
    }
    Some(most)
}

/// An upper bound on the speed `|r'|` of the chain of rational Bézier segments with the
/// control points and weights `row` of degree `p` over the knots `k` ([`bezier_chain`]'s), for
/// a trim-gap proof. On a segment over `[a, b]` with points `D_k`, weights `w_k`
/// and `W = Σ w_k B_k`, `r' = Σ (w_k B_k)' (D_k - r) / W` (as `Σ (w_k B_k)' = W'`), where
/// `Σ |B_k'| <= 2p / (b - a)` (each `B_k'` is `p / (b - a)` times a difference of two
/// Bernstein polynomials of degree `p - 1`, which sum to 1) and `|D_k - r|` is at most the
/// largest distance between two of the segment's points (`r` in their hull), so
/// `|r'| <= 2p w_max diam / ((b - a) w_min)`; the chain's speed is at most the largest
/// segment's. `None` for data not of that shape or a bound that is not finite.
pub fn row_lipschitz(row: &[(V3<Ivl>, f64)], k: &[f64], p: usize) -> Option<f64> {
    let spans = row.len().checked_sub(1)?;
    if p == 0 || spans < p || spans.checked_rem(p)? != 0 {
        return None;
    }
    let mut most = 0.0_f64;
    for j in 0..spans.checked_div(p)? {
        let seg = row.get(j * p..=j * p + p)?;
        let (a, b) = (*k.get(p + j * p)?, *k.get(p + (j + 1) * p)?);
        let span = Ivl::from(b) - Ivl::from(a);
        if !span.is_positive() {
            return None;
        }
        let mut diam = 0.0_f64;
        for (x, _) in seg {
            for (y, _) in seg {
                diam = diam.max(norm_upper(minus(*x, *y))?);
            }
        }
        let (mut w_max, mut w_min) = (0.0_f64, f64::INFINITY);
        for &(_, w) in seg {
            w_max = w_max.max(w);
            w_min = w_min.min(w);
        }
        if w_min.is_nan() || w_min <= 0.0 {
            return None;
        }
        let speed = Ivl::from(2.0 * p as f64) * Ivl::from(w_max) * Ivl::from(diam)
            / (span * Ivl::from(w_min));
        most = most.max(speed.hi);
    }
    most.is_finite().then_some(most)
}

/// Whether the knots `k` of a curve of degree `p` with `n` points are clamped and every
/// interior knot has multiplicity exactly `p`, the distinct knots increasing: the curve is a
/// chain of rational Bézier segments, each set by its own `p + 1` points.
pub fn bezier_chain(k: &[f64], p: usize, n: usize) -> bool {
    if p == 0 || k.len() != n + p + 1 {
        return false;
    }
    let mut runs: Vec<(f64, usize)> = Vec::new();
    for &x in k {
        if !x.is_finite() {
            return false;
        }
        match runs.last_mut() {
            Some((y, m)) if *y == x => *m += 1,
            Some((y, _)) if *y > x => return false,
            _ => runs.push((x, 1)),
        }
    }
    let Some((&(_, first), rest)) = runs.split_first() else {
        return false;
    };
    let Some((&(_, last), interior)) = rest.split_last() else {
        return false;
    };
    first == p + 1 && last == p + 1 && interior.iter().all(|&(_, m)| m == p)
}

/// The point `(x, y, z) / w` of homogeneous data, enclosed; `None` for a weight that is not
/// positive or data that are not finite.
pub fn point_of([x, y, z, w]: [f64; 4]) -> Option<V3<Ivl>> {
    if !(w.is_finite() && w > 0.0 && x.is_finite() && y.is_finite() && z.is_finite()) {
        return None;
    }
    let w = Ivl::from(w);
    Some(V3 {
        x: Ivl::from(x) / w,
        y: Ivl::from(y) / w,
        z: Ivl::from(z) / w,
    })
}

/// `sqrt(x^2 + y^2 + z^2)` of an enclosure, an upper bound; `None` unless finite.
pub fn norm_upper(v: V3<Ivl>) -> Option<f64> {
    let sq = |a: Ivl| {
        let m = Ivl::from(a.mag());
        m * m
    };
    let s = sq(v.x) + sq(v.y) + sq(v.z);
    let hi = s.sqrt().hi;
    (v.x.is_finite() && v.y.is_finite() && v.z.is_finite() && hi.is_finite()).then_some(hi)
}

pub fn minus(a: V3<Ivl>, b: V3<Ivl>) -> V3<Ivl> {
    V3 {
        x: a.x - b.x,
        y: a.y - b.y,
        z: a.z - b.z,
    }
}
