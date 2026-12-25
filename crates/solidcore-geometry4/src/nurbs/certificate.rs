// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The certificate on a guided edge of a railed loft: a proved upper bound of the distance
//! between the loft's surface and a guide rail, between two stations, by the convex hull of
//! Bernstein coefficients ([`crate::query::distance_bound`]'s pieces and hull).
//!
//! Upstream: none (not in SMLib or SolidCraft; tangency-labs/solidcore#3140, the hull case on #3140).
//!
//! | Rust               | Upstream |
//! |--------------------|----------|
//! | [`span_bound`]     | (none)   |
//! | [`turn_about_axis`] | (none)  |
//! | [`on_circle`]      | (none)   |
//! | [`meridian_collapse`] | (none) |
//! | [`proved_polyline`] | (none) |
//!
//! **What is bounded.** Between two stations the rail runs from parameter `t_a` to `t_b`
//! and the surface holds a point near each end, at `(u_a, v_a)` and `(u_b, v_b)`. With
//! `tau` in `[0, 1]`, the correspondence `R(t(tau))` against `S(u(tau), v(tau))`, all three
//! parameters linear in `tau`, is bounded: `D(tau) = S(u(tau), v(tau)) - R(t(tau))`. Every
//! point of the rail's arc is then within the bound of a point of the surface, and every point
//! of the surface's curve `S(u(tau), v(tau))` within it of the rail. The correspondence is any
//! one; the bound holds for it, whatever the nodes' accuracy (they are found by projection,
//! which is not trusted).
//!
//! **How.** `tau` is cut where the surface line crosses a knot line of the surface's Bézier
//! patches or the rail's parameter crosses a knot of its Bézier spans, so each interval lies in
//! one patch and one span. On an interval the patch is restricted to the rectangle the line
//! spans (de Casteljau, [`Bernstein2::restrict`]), turned so the line runs corner to corner,
//! and read along that diagonal: for a tensor patch of degrees `(p, q)`,
//! `P(s, s) = sum_k c_k B_k^(p+q)(s)` with
//! `c_k = sum_(i + j = k) b_ij C(p, i) C(q, j) / C(p + q, k)` (the product of the two
//! Bernstein bases, Farouki and Rajan 1988), a convex combination of the patch's coefficients.
//! The rail's span is restricted likewise. In homogeneous form, both about the same point,
//! `D = N / (W_s W_r)` with `N = S_h W_r - R_h W_s`; with positive weights every value of `D`
//! lies in the box of the Euclidean control points of `(N, W_s W_r)`, widened for the
//! coefficients' error ([`Piece::widened_box`]). The bound is the box's farthest corner from
//! the origin, rounded up.
//!
//! **The coefficients' error** (Higham, *Accuracy and Stability of Numerical Algorithms*,
//! 2nd ed., section 3.1, `gamma_n = n u / (1 - n u)`), carried as one absolute bound per
//! homogeneous coefficient, as [`crate::query::distance_bound`] carries it:
//! - the surface's patches: their own error from [`BezierPatches::piece_about`] (the form's, the
//!   extraction's and the translation's);
//! - the rail's spans: the extraction's where it inserts knots (`gamma_(16 r)` of the net's
//!   largest coefficient, the bound [`BezierPatches::of`] takes for a surface's), and the
//!   translation's, `gamma_2 (|x| + |p| w)` per coordinate;
//! - each restriction: at most two de Casteljau splits each way, each adding
//!   `gamma_(2 (du + dv) + 4)` of the largest coefficient and its error (the bound
//!   [`Piece::quarters`] charges a split both ways);
//! - the diagonal: each `c_k` a sum of at most `min(p, q) + 1` terms, each a coefficient
//!   times a ratio of three exact binomials, so within `gamma_(p + q + 4)` of the largest
//!   coefficient; the input error passes through the convex combination unchanged;
//! - each product of two polynomials ([`Bernstein2::mul`]): a coefficient is a sum of at
//!   most `N = (da + 1)(db + 1)` terms, each two coefficients scaled by two exact binomials
//!   and multiplied, then divided by two, so within `gamma_(N + 7)` of the product of the two
//!   largest coefficients; the inputs' errors `ea`, `eb` add `ea |b| + |a| eb + ea eb`;
//! - the difference: `gamma_1` of the sum of the two products' sizes.
//!
//! **The intervals' ends.** A restriction's split parameters are rounded, so the piece read
//! is the polynomial over an interval whose ends are off by at most `gamma_4` of the patch's
//! unit interval. Over that sliver `D` moves by at most its derivative's bound times its
//! width: the derivative of a Bernstein polynomial of degree `n` is bounded by `2 n` times its
//! largest coefficient, so each interval's bound adds `2 n gamma_4` times the largest
//! Euclidean coefficient of `N` over the least of `W_s W_r`.
//!
//! **Where the bound is too loose.** A linear correspondence slides along the rail where the
//! surface's parameters do not run in step with the rail's, and the slide counts in `|D|`. A
//! piece whose bound exceeds the tolerance is halved at the rail's middle parameter, and its new
//! node is the rail's point there found on the surface (by projection, not trusted), so the
//! correspondence follows the rail piece by piece; at most [`MAX_HALVINGS`] halvings, and at
//! most [`MAX_SEGMENTS`] pieces in all (past them the span is not proved: an infinite bound).
//! A piece whose rail middle is itself farther than the tolerance from the surface (by its
//! projection, which only steers here) is not halved: no correspondence brings it within the
//! tolerance, and its bound stands. Nor is a piece with an end farther than the tolerance from
//! its rail point (by a point evaluation of each, which also only steers): that end (mostly a
//! cut's node, placed on the line, so off the rail by the slide) stays an end of one half, and
//! `D` there is the first or last control point of that half's bound (#25084: on a loft whose surface has knot lines close together along the rail, each
//! halving crossed them again, and the cuts' new nodes were halved until the pieces ran out).
//! The largest bound over the pieces is returned: the caller decides (a station there, or a
//! refusal).
//!
//! **Across a closed surface's seam.** Where the surface closes on itself in a direction (its
//! two boundary curves there within the kernel's zone tolerance, by
//! [`Surface::is_closed`]),
//! a rail along or across the seam has its nodes found on either side of it: one near the low
//! end of the parameter, the next near the high end. The line between them runs the long way,
//! across the whole surface, and no halving brings it back (#25084: a closed section given as
//! one curve, a rail through its start). A piece whose nodes lie more than half the domain
//! apart in that direction is taken the short way instead: from its first node to the seam at
//! one end of the domain, and from the other end on to its second node, the seam reached at the
//! rail parameter and other surface parameter that fraction of the way along. Each of the two
//! is a correspondence like any other, so its bound holds for it whatever the seam's gap; the
//! closure test only steers.
//!
//! Deviations: not upstream. No recursion: the intervals wait on a work list ([`on_circle`]'s
//! pieces too, at most [`MAX_CIRCLE_HALVINGS`] deep and [`MAX_CIRCLE_PIECES`] in all, and
//! [`meridian_collapse`]'s, at most [`MAX_COLLAPSE_HALVINGS`] deep and
//! [`MAX_COLLAPSE_PIECES`] in all).

use std::collections::btree_map::Entry;
use std::collections::BTreeMap;

use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::offset::construction::bernstein::{Bernstein2, Binomials, MAX_DEGREE};
use crate::query::distance_bound::Piece;

pub const OP: &str = "nurbs::certificate";

/// Most halvings of one interval between knot crossings.
pub const MAX_HALVINGS: usize = 12;
/// Most pieces one span's correspondence is taken in (a resource bound).
pub const MAX_SEGMENTS: usize = 1 << 16;

pub fn failed(reason: &'static str) -> SolidError {
    SolidError::Unsupported {
        operation: OP,
        reason,
    }
}

/// A rail's Bézier spans about a point: per span its parameter range, its homogeneous
/// coefficients `(X - p W, Y - p W, Z - p W, W)` as degree-`r` polynomials on `[0, 1]`, and the
/// error each coefficient may carry.
pub struct RailSpans {
    pub spans: Vec<([f64; 2], [Bernstein2; 4])>,
    pub err: f64,
    pub err_xyz: f64,
    pub err_w: f64,
}

/// One end of a span: the rail's parameter there and the surface's parameters.
#[derive(Clone, Copy, Debug)]
pub struct Node {
    /// The rail's parameter.
    pub t: f64,
    /// The surface's parameters.
    pub uv: Point2,
}

impl RailSpans {
    /// The rail `nurb`'s spans about `p`.
    ///
    /// # Errors
    ///
    /// `Unsupported` for a point `p`, a control point, a weight or a knot that is not finite
    /// (checked before any bound is taken: `f64::max` passes a NaN over), a weight that is
    /// not positive, or coefficients that are not finite; those of the decomposition.
    pub fn about(nurb: &NurbCurve, p: Point3) -> Result<Self> {
        let r = nurb.degree();
        let w = |c: &CPoint| if c.w == NOW { 1.0 } else { c.w };
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return Err(failed("a rail's centre that is not finite"));
        }
        if !nurb.knots().iter().all(|u| u.is_finite()) {
            return Err(failed("a rail's knot that is not finite"));
        }
        let mut net_xyz = 0.0_f64;
        let mut max_w = 0.0_f64;
        let mut rational = false;
        for c in nurb.cpts() {
            let wc = w(c);
            if ![c.x, c.y, c.z, wc].iter().all(|v| v.is_finite()) {
                return Err(failed("a rail's control point that is not finite"));
            }
            #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
            if !(wc > 0.0) {
                return Err(failed("a rail's weight that is not positive"));
            }
            if c.w != NOW {
                rational = true;
            }
            net_xyz = net_xyz.max(c.x.abs()).max(c.y.abs()).max(c.z.abs());
            max_w = max_w.max(wc.abs());
        }
        // an interior knot below full multiplicity is where the extraction inserts
        let knots = nurb.knots();
        let (Some(&first), Some(&last)) = (knots.first(), knots.last()) else {
            return Err(failed("a rail without knots"));
        };
        let mut inserts = false;
        let mut i = 0;
        while let Some(&u) = knots.get(i) {
            let mut m = 1;
            while knots.get(i + m) == Some(&u) {
                m += 1;
            }
            if u > first && u < last && m < r {
                inserts = true;
            }
            i += m;
        }
        // Translate the homogeneous control points about `p` before Bézier extraction:
        // knot insertion is linear in `(x, y, z, w)`, so translating first keeps extraction
        // rounding at the shifted curve's own scale rather than the world distance `far`,
        // and leaves the weights `w` untouched by the translation.
        let far = p.x.abs().max(p.y.abs()).max(p.z.abs());
        let mut shifted_xyz = 0.0_f64;
        let mut shifted_cpts = Vec::new();
        for c in nurb.cpts() {
            let wc = w(c);
            let sx = c.x - p.x * wc;
            let sy = c.y - p.y * wc;
            let sz = c.z - p.z * wc;
            if ![sx, sy, sz].iter().all(|v| v.is_finite()) {
                return Err(failed("a rail's coefficients are not finite"));
            }
            shifted_xyz = shifted_xyz.max(sx.abs()).max(sy.abs()).max(sz.abs());
            shifted_cpts.push(CPoint::new(sx, sy, sz, c.w));
        }
        let shifted = NurbCurve::new(shifted_cpts, r, knots.to_vec())?;
        let mut spans = Vec::new();
        for span in shifted.decompose_bez()? {
            let (Some(&a), Some(&b)) = (span.knots().first(), span.knots().last()) else {
                return Err(failed("a rail span without its knots"));
            };
            let mut h: [Vec<f64>; 4] = [Vec::new(), Vec::new(), Vec::new(), Vec::new()];
            for c in span.cpts() {
                let wc = w(c);
                #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
                if !(wc > 0.0) {
                    return Err(failed("a rail's weight that is not positive"));
                }
                let [hx, hy, hz, hw] = &mut h;
                hx.push(c.x);
                hy.push(c.y);
                hz.push(c.z);
                hw.push(wc);
            }
            let d = span.degree();
            let [hx, hy, hz, hw] = h;
            spans.push((
                [a, b],
                [
                    Bernstein2::new(d, 0, hx)?,
                    Bernstein2::new(d, 0, hy)?,
                    Bernstein2::new(d, 0, hz)?,
                    Bernstein2::new(d, 0, hw)?,
                ],
            ));
        }
        // Translation `c - p w` rounds by at most `gamma_2 * (|c| + far * w)` on the
        // coordinates and 0 on the weights. Knot insertion takes convex combinations of the
        // shifted control points, so it passes `e_shift` through without amplification and
        // adds `gamma_(16 r)` of the shifted coordinate size to `err_xyz` and of `max_w` to
        // `err_w` (0 for a non-rational curve whose weights are identically 1).
        let e_shift = gamma(2) * (net_xyz + far * max_w);
        let err_xyz = if inserts {
            e_shift + gamma(16 * r) * (shifted_xyz + e_shift)
        } else {
            e_shift
        };
        let err_w = if inserts && rational {
            gamma(16 * r) * max_w
        } else {
            0.0
        };
        let err = err_xyz.max(err_w);
        if !err.is_finite() {
            return Err(failed("a rail's coefficients are not finite"));
        }
        Ok(Self {
            spans,
            err,
            err_xyz,
            err_w,
        })
    }

    pub fn knots(&self) -> Vec<f64> {
        let mut out: Vec<f64> = self.spans.iter().flat_map(|(ab, _)| *ab).collect();
        out.sort_by(f64::total_cmp);
        out.dedup();
        out
    }
}

pub fn largest(h: &[Bernstein2; 4]) -> f64 {
    h.iter()
        .map(Bernstein2::max_abs_coefficient)
        .fold(0.0_f64, f64::max)
}

pub fn largest_xyz(h: &[Bernstein2; 4]) -> f64 {
    h[0].max_abs_coefficient()
        .max(h[1].max_abs_coefficient())
        .max(h[2].max_abs_coefficient())
}

/// `a`'s restriction to `[lo, hi]` of its first variable (and `[vlo, vhi]` of its second),
/// with the error bound it adds: at most two splits each way.
fn restricted(h: &[Bernstein2; 4], err: f64, u: [f64; 2], v: [f64; 2]) -> ([Bernstein2; 4], f64) {
    let (du, dv) = h[3].degrees();
    let add = 2.0 * gamma(2 * (du + dv) + 4) * (largest(h) + err);
    (
        h.clone().map(|c| c.restrict(u[0], u[1], v[0], v[1])),
        err + add,
    )
}

/// `h` with its first variable reversed (`reverse_u`) and its second (`reverse_v`).
fn reversed(h: &Bernstein2, reverse_u: bool, reverse_v: bool) -> Result<Bernstein2> {
    let (du, dv) = h.degrees();
    let c = h.coefficients();
    let mut out = vec![0.0; c.len()];
    for i in 0..=du {
        for j in 0..=dv {
            let (si, sj) = (
                if reverse_u { du - i } else { i },
                if reverse_v { dv - j } else { j },
            );
            if let (Some(slot), Some(&x)) =
                (out.get_mut(i * (dv + 1) + j), c.get(si * (dv + 1) + sj))
            {
                *slot = x;
            }
        }
    }
    Bernstein2::new(du, dv, out)
}

/// The patch `h` read along its diagonal `(s, s)`: a polynomial of degree `du + dv` in `s`
/// (module docs).
fn diagonal(h: &Bernstein2, b: &Binomials) -> Result<Bernstein2> {
    let (du, dv) = h.degrees();
    let n = du + dv;
    let c = h.coefficients();
    let mut out = vec![0.0; n + 1];
    for i in 0..=du {
        for j in 0..=dv {
            if let (Some(slot), Some(&x)) = (out.get_mut(i + j), c.get(i * (dv + 1) + j)) {
                *slot += x * (b.get(du, i) * b.get(dv, j) / b.get(n, i + j));
            }
        }
    }
    Bernstein2::new(n, 0, out)
}

/// The product `a b` and its error, the inputs within `ea` and `eb` (module docs).
fn product(
    a: &Bernstein2,
    ea: f64,
    b: &Bernstein2,
    eb: f64,
    bi: &Binomials,
) -> Result<(Bernstein2, f64)> {
    let (ma, mb) = (a.max_abs_coefficient(), b.max_abs_coefficient());
    let terms = (a.degrees().0 + 1) * (b.degrees().0 + 1);
    let err = gamma(terms + 7) * ma * mb + ea * mb + ma * eb + ea * eb;
    Ok((a.mul(b, bi)?, err))
}

/// The bound over one interval of `tau`, `[t0, t1]` of the span: the patch `piece` (its
/// rectangle in the surface's parameters), the rail's span `rail` over `range` with error
/// `rail_err`, and the nodes' parameters at the interval's ends.
#[allow(clippy::too_many_arguments)]
pub fn interval_bound(
    piece: &Piece,
    rail: &[Bernstein2; 4],
    range: [f64; 2],
    rail_err: f64,
    uv0: Point2,
    uv1: Point2,
    t0: f64,
    t1: f64,
    bi: &Binomials,
) -> Result<f64> {
    let [pu0, pu1, pv0, pv1] = piece.uv;
    let local = |x: f64, lo: f64, hi: f64| ((x - lo) / (hi - lo)).clamp(0.0, 1.0);
    let (su0, su1) = (local(uv0.x, pu0, pu1), local(uv1.x, pu0, pu1));
    let (sv0, sv1) = (local(uv0.y, pv0, pv1), local(uv1.y, pv0, pv1));
    let (h, e_s) = restricted(
        &piece.h,
        piece.err,
        [su0.min(su1), su0.max(su1)],
        [sv0.min(sv1), sv0.max(sv1)],
    );
    let mut s = Vec::with_capacity(4);
    for c in &h {
        s.push(diagonal(&reversed(c, su0 > su1, sv0 > sv1)?, bi)?);
    }
    let (p, q) = h[3].degrees();
    let e_s = e_s + gamma(p + q + 4) * (largest(&h) + e_s);
    let (r0, r1) = (local(t0, range[0], range[1]), local(t1, range[0], range[1]));
    let (rh, e_r) = restricted(rail, rail_err, [r0.min(r1), r0.max(r1)], [0.0, 1.0]);
    let mut r = Vec::with_capacity(4);
    for c in &rh {
        r.push(reversed(c, r0 > r1, false)?);
    }
    let (Some(sw), Some(rw)) = (s.get(3), r.get(3)) else {
        return Err(failed("a homogeneous piece without its weight"));
    };
    let mut n: Vec<Bernstein2> = Vec::with_capacity(4);
    let mut e_n = 0.0_f64;
    for k in 0..3 {
        let (Some(sk), Some(rk)) = (s.get(k), r.get(k)) else {
            return Err(failed("a homogeneous piece without its coordinates"));
        };
        let (a, ea) = product(sk, e_s, rw, e_r, bi)?;
        let (b, eb) = product(rk, e_r, sw, e_s, bi)?;
        let size = a.max_abs_coefficient() + b.max_abs_coefficient();
        e_n = e_n.max(ea + eb + gamma(1) * size);
        n.push(a.sub(&b, bi)?);
    }
    let (den, e_d) = product(sw, e_s, rw, e_r, bi)?;
    let [Some(nx), Some(ny), Some(nz)] =
        [n.first(), n.get(1), n.get(2)].map(Option::<&Bernstein2>::cloned)
    else {
        return Err(failed("a homogeneous piece without its coordinates"));
    };
    let degree = den.degrees().0;
    let lifted = Piece {
        h: [nx, ny, nz, den],
        err: e_n.max(e_d),
        lower: 0.0,
        depth: 0,
        uv: [t0, t1, 0.0, 1.0],
    };
    let (lo, hi) = lifted.widened_box()?;
    let mut sum = 0.0_f64;
    let mut far = 0.0_f64;
    for (l, u) in lo.into_iter().zip(hi) {
        let m = l.abs().max(u.abs());
        far = far.max(m);
        sum += m * m;
    }
    // the ends' sliver (module docs): 2 n gamma_4 of the largest Euclidean coefficient
    #[allow(clippy::cast_precision_loss)] // a degree, at most 2 * MAX_DEGREE
    let sliver = 2.0 * degree as f64 * gamma(4) * far;
    let bound = sum.sqrt() * (1.0 + gamma(4)) + sliver;
    if !bound.is_finite() {
        return Err(failed("a span's bound is not finite"));
    }
    Ok(bound)
}

/// A piece of the correspondence: its two nodes (the surface's parameters and the rail's)
/// and how many times it was halved.
#[derive(Clone, Copy)]
pub struct Segment {
    pub uv0: Point2,
    pub t0: f64,
    pub uv1: Point2,
    pub t1: f64,
    pub depth: usize,
}

/// `seg` taken the short way across a seam of `seams` (module docs, "Across a closed surface's
/// seam") where its nodes lie more than half the domain apart in that direction: from its
/// first node to the seam at one end of the domain, and from the other end on to its second
/// node, a part of no length left out. `None` where it crosses no seam that way.
pub fn across_seam(seg: Segment, seams: &[Option<[f64; 2]>; 2]) -> Option<Vec<Segment>> {
    for (axis, ends) in seams.iter().enumerate() {
        let Some([lo, hi]) = *ends else {
            continue;
        };
        let pick = |p: Point2| if axis == 0 { (p.x, p.y) } else { (p.y, p.x) };
        let put = |along: f64, other: f64| {
            if axis == 0 {
                Point2::new(along, other)
            } else {
                Point2::new(other, along)
            }
        };
        let ((a, oa), (b, ob)) = (pick(seg.uv0), pick(seg.uv1));
        // a node off the domain or not finite crosses nothing: it is refused further on
        let inside = |x: f64| (lo..=hi).contains(&x);
        if !(inside(a) && inside(b) && 2.0 * (b - a).abs() > hi - lo) {
            continue;
        }
        // the first node's way to its end of the domain, and the second node's from the other
        let (end_a, end_b, to_seam, from_seam) = if a > b {
            (hi, lo, (hi - a).max(0.0), (b - lo).max(0.0))
        } else {
            (lo, hi, (a - lo).max(0.0), (hi - b).max(0.0))
        };
        let sum = to_seam + from_seam;
        let f = if sum > 0.0 { to_seam / sum } else { 0.0 };
        let t = seg.t0 + (seg.t1 - seg.t0) * f;
        let other = oa + (ob - oa) * f;
        let mut out = Vec::with_capacity(2);
        if f > 0.0 {
            out.push(Segment {
                uv0: seg.uv0,
                t0: seg.t0,
                uv1: put(end_a, other),
                t1: t,
                depth: seg.depth,
            });
        }
        if f < 1.0 {
            out.push(Segment {
                uv0: put(end_b, other),
                t0: t,
                uv1: seg.uv1,
                t1: seg.t1,
                depth: seg.depth,
            });
        }
        return Some(out);
    }
    None
}

/// The knot lines of the patches (`rects`, their rectangles): each value once, the u lines,
/// then the v lines, in order. A line is the end of the patch before it and the start of the
/// one after it, and of every patch across the other direction: once each, a piece is cut
/// once where it crosses it, not into points between cuts at the same line.
pub fn knot_lines(rects: &[[f64; 4]]) -> [Vec<f64>; 2] {
    let mut lines = [Vec::new(), Vec::new()];
    for &[u0, u1, v0, v1] in rects {
        let [us, vs] = &mut lines;
        us.extend([u0, u1]);
        vs.extend([v0, v1]);
    }
    for line in &mut lines {
        line.sort_by(f64::total_cmp);
        line.dedup();
    }
    lines
}

/// How close two crossings of a piece (as fractions of it) are one cut, and how close a node
/// is moved onto a knot (as a fraction of the knots' span, [`snapped`]), with `merge_close`
/// ([`cut`]): a pcurve's knots that close are one knot twice to a checker.
pub const CLOSE_CUTS: f64 = 1e-10;

/// `seg` cut where it crosses a knot line of the patches (`lines`, [`knot_lines`]) or a knot of
/// `rail_knots`, the cut's crossing coordinate set to the knot itself (so a cut is not cut
/// again); `None` where it crosses none. Every crossing is cut, however near an end of the
/// piece: a piece is bounded on the one rail span and the one patch at its middle, so it must
/// lie in them. With `merge_close`, a cut's other coordinates are moved onto a knot within
/// rounding of them ([`snapped`]), so that a later piece is not cut again a rounding away.
pub fn cut(
    seg: Segment,
    lines: &[Vec<f64>; 2],
    rail_knots: &[f64],
    merge_close: bool,
) -> Option<Vec<Segment>> {
    // each crossing: its fraction along the segment, and which coordinate is the knot
    let mut cuts: Vec<(f64, usize, f64)> = Vec::new();
    let mut cross = |x0: f64, x1: f64, knot: f64, which: usize| {
        if (x0 < knot && knot < x1) || (x1 < knot && knot < x0) {
            cuts.push(((knot - x0) / (x1 - x0), which, knot));
        }
    };
    let [us, vs] = lines;
    for &knot in us {
        cross(seg.uv0.x, seg.uv1.x, knot, 0);
    }
    for &knot in vs {
        cross(seg.uv0.y, seg.uv1.y, knot, 1);
    }
    for &knot in rail_knots {
        cross(seg.t0, seg.t1, knot, 2);
    }
    if cuts.is_empty() {
        return None;
    }
    cuts.sort_by(|x, y| x.0.total_cmp(&y.0));
    // With `merge_close`, crossings within rounding of each other (a rail knot where the
    // surface's knot line built from the same arc lies) are one cut, its point on every knot
    // they cross: a piece between them would be of no length but rounding, and a pcurve's knots
    // that close are one knot twice. The point is off the segment by rounding only, and the
    // pieces either side are bounded as they are, so the bound still holds for them.
    let mut groups: Vec<Vec<(f64, usize, f64)>> = Vec::new();
    for c in cuts {
        match groups.last_mut() {
            Some(g) if merge_close && g.first().is_some_and(|f| c.0 - f.0 <= CLOSE_CUTS) => {
                g.push(c);
            }
            _ => groups.push(vec![c]),
        }
    }
    let mut out = Vec::new();
    let (mut uv, mut t) = (seg.uv0, seg.t0);
    for group in groups {
        let Some(&(f, _, _)) = group.first() else {
            continue;
        };
        let mut uv_at = Point2::new(
            seg.uv0.x + (seg.uv1.x - seg.uv0.x) * f,
            seg.uv0.y + (seg.uv1.y - seg.uv0.y) * f,
        );
        let mut t_at = seg.t0 + (seg.t1 - seg.t0) * f;
        if merge_close {
            uv_at = onto_lines(uv_at, lines);
            t_at = snapped(t_at, rail_knots);
        }
        for (_, which, knot) in group {
            match which {
                0 => uv_at.x = knot,
                1 => uv_at.y = knot,
                _ => t_at = knot,
            }
        }
        out.push(Segment {
            uv0: uv,
            t0: t,
            uv1: uv_at,
            t1: t_at,
            depth: seg.depth,
        });
        (uv, t) = (uv_at, t_at);
    }
    out.push(Segment {
        uv0: uv,
        t0: t,
        uv1: seg.uv1,
        t1: seg.t1,
        depth: seg.depth,
    });
    Some(out)
}

/// `x` moved onto the knot of `knots` within [`CLOSE_CUTS`] of their span of it, if one is: a
/// node that close to a knot line would leave a piece of rounding's length when a later piece
/// is cut there. Nodes are not trusted (the bound holds whatever they are).
pub fn snapped(x: f64, knots: &[f64]) -> f64 {
    let (Some(lo), Some(hi)) = (
        knots.iter().copied().reduce(f64::min),
        knots.iter().copied().reduce(f64::max),
    ) else {
        return x;
    };
    let near = CLOSE_CUTS * (hi - lo);
    knots
        .iter()
        .copied()
        .find(|k| (x - k).abs() <= near)
        .unwrap_or(x)
}

/// `uv` with each coordinate [`snapped`] onto the knot lines in its direction.
pub fn onto_lines(uv: Point2, lines: &[Vec<f64>; 2]) -> Point2 {
    Point2::new(snapped(uv.x, &lines[0]), snapped(uv.y, &lines[1]))
}

/// `uv` and, where it lies on a seam of `seams` (an end of the domain in a direction where the
/// surface closes), the same point at the seam's other side: one to four points, `uv` first.
pub fn seam_sides(uv: Point2, seams: &[Option<[f64; 2]>; 2]) -> Vec<Point2> {
    let mut out = vec![uv];
    for (axis, ends) in seams.iter().enumerate() {
        let Some([lo, hi]) = *ends else {
            continue;
        };
        let other = |x: f64| {
            if x == lo {
                Some(hi)
            } else if x == hi {
                Some(lo)
            } else {
                None
            }
        };
        let mut more = Vec::new();
        for q in &out {
            let (x, y) = (q.x, q.y);
            if axis == 0 {
                if let Some(x) = other(x) {
                    more.push(Point2::new(x, y));
                }
            } else if let Some(y) = other(y) {
                more.push(Point2::new(x, y));
            }
        }
        out.extend(more);
    }
    out
}

/// Which way round the line through `origin` along `axis` the curve `nurb` turns over
/// `interval` of its parameter, proved: `Some(1.0)` when `axis . ((c(t) - origin) x c'(t))` is
/// positive all along it (counter-clockwise seen from the tip of `axis`), `Some(-1.0)` when it
/// is negative all along it, `None` when that is not proved: the curve turns back or stands
/// still about the line somewhere, or the bound is too loose to tell. Not upstream
/// (solidcraft#12920: an edge on a cylinder projected along the axis is an arc of its circle
/// only if it turns one way round). `axis` need not be a unit vector.
///
/// **How.** On each Bézier span, in homogeneous form about `origin` ([`RailSpans::about`]),
/// `c - origin = H / W` and `c' = (H' W - H W') / W^2`, so `(c - origin) x c' = (H x H') / W^2`
/// (the `H x H` term vanishes). With positive weights the sign along `axis` is that of
/// `q = axis . (H x H')`, a polynomial of degree `2r - 1` on the span. By the convex hull
/// property it lies between its least and largest Bernstein coefficient, so the sign is proved
/// where every coefficient clears its error bound with one sign, on every span the interval
/// meets (a span it meets in part is restricted to that part first).
///
/// **The coefficients' error**, from the spans' own ([`RailSpans::about`], [`restricted`]):
/// `H'` (`r` times differences) within `2 r e + gamma_2 2 r |H|`; each product of `H x H'` as
/// [`product`]; each component a difference, `gamma_1` of the two products' sizes; `q` three
/// scaled sums, `gamma_4` of their size on top of the components' errors scaled by `|axis|`.
///
/// # Errors
///
/// `Unsupported` for an interval that is not increasing and finite, a weight that is not
/// positive or coefficients that are not finite; those of the decomposition.
pub fn turn_about_axis(
    nurb: &NurbCurve,
    origin: Point3,
    axis: Vec3,
    interval: [f64; 2],
) -> Result<Option<f64>> {
    let [t0, t1] = interval;
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
    if !(t0 < t1) || !t0.is_finite() || !t1.is_finite() {
        return Err(failed("an interval that is not increasing and finite"));
    }
    let spans = RailSpans::about(nurb, origin)?;
    let bi = Binomials::new();
    let a = [axis.x, axis.y, axis.z];
    let mut sign = None;
    for ([sa, sb], h) in &spans.spans {
        let (lo, hi) = (t0.max(*sa), t1.min(*sb));
        if lo >= hi || sb <= sa {
            continue;
        }
        let (u0, u1) = ((lo - sa) / (sb - sa), (hi - sa) / (sb - sa));
        let (h, e) = if u0 > 0.0 || u1 < 1.0 {
            restricted(h, spans.err, [u0, u1], [0.0, 1.0])
        } else {
            (h.clone(), spans.err)
        };
        let [hx, hy, hz, _] = &h;
        let r = hx.degrees().0;
        #[allow(clippy::cast_precision_loss)]
        let k = 2.0 * r as f64;
        let m = [hx, hy, hz]
            .iter()
            .map(|c| c.max_abs_coefficient())
            .fold(0.0_f64, f64::max);
        let ed = k * e + gamma(2) * k * m;
        let (dx, dy, dz) = (hx.deriv_u(), hy.deriv_u(), hz.deriv_u());
        // a component of H x H', p dq - q dp, and its error
        let comp = |p: &Bernstein2,
                    dq: &Bernstein2,
                    q: &Bernstein2,
                    dp: &Bernstein2|
         -> Result<(Bernstein2, f64)> {
            let (l, el) = product(p, e, dq, ed, &bi)?;
            let (rr, er) = product(q, e, dp, ed, &bi)?;
            let size = l.max_abs_coefficient() + rr.max_abs_coefficient();
            Ok((l.sub(&rr, &bi)?, el + er + gamma(1) * size))
        };
        let (cx, ex) = comp(hy, &dz, hz, &dy)?;
        let (cy, ey) = comp(hz, &dx, hx, &dz)?;
        let (cz, ez) = comp(hx, &dy, hy, &dx)?;
        let q = cx
            .scale(a[0])
            .add(&cy.scale(a[1]), &bi)?
            .add(&cz.scale(a[2]), &bi)?;
        let size = a[0].abs() * cx.max_abs_coefficient()
            + a[1].abs() * cy.max_abs_coefficient()
            + a[2].abs() * cz.max_abs_coefficient();
        let eq = a[0].abs() * ex + a[1].abs() * ey + a[2].abs() * ez + gamma(4) * size;
        let (lo_q, hi_q) = (q.min_coefficient(), q.max_coefficient());
        if !eq.is_finite() || !lo_q.is_finite() || !hi_q.is_finite() {
            return Err(failed("a curve's turn coefficients are not finite"));
        }
        let here = if lo_q > eq {
            1.0
        } else if hi_q < -eq {
            -1.0
        } else {
            return Ok(None);
        };
        match sign {
            Some(s) if s != here => return Ok(None),
            _ => sign = Some(here),
        }
    }
    Ok(sign)
}

/// Most pieces [`on_circle`] bounds in all (a resource bound; past it: [`OnCircle::Unproved`]).
pub const MAX_CIRCLE_PIECES: usize = 1 << 12;
/// Most halvings of one Bézier span in [`on_circle`].
pub const MAX_CIRCLE_HALVINGS: usize = 40;

/// One piece of [`on_circle`]'s work list: its span, its range in the span's `[0, 1]`, its
/// homogeneous coefficients about the centre, their error and its halving depth.
pub type CirclePiece = (usize, [f64; 2], [Bernstein2; 4], f64, f64, usize);

/// What [`on_circle`] proves of a curve and a circle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OnCircle {
    /// Every point of the curve is proved within the tolerance of the circle's radius about
    /// its centre and within it of its plane.
    Within,
    /// The curve's point at this parameter is farther than the tolerance from the circle's
    /// radius or plane, past its evaluation's rounding (a witness).
    Outside(f64),
    /// Neither, within [`MAX_CIRCLE_HALVINGS`] and [`MAX_CIRCLE_PIECES`]: the curve comes to
    /// the tolerance's edge, or its bound does not tighten.
    Unproved,
}

/// Whether the piece `h` (homogeneous about the centre, coordinates within `e_xyz` and
/// weights within `e_w`) is proved within `tol` of the circle's radius and plane
/// ([`on_circle`]).
#[allow(clippy::too_many_arguments)]
pub fn circle_piece_within(
    h: &[Bernstein2; 4],
    e_xyz: f64,
    e_w: f64,
    normal: Vec3,
    normal_len: f64,
    radius: f64,
    tol: f64,
    bi: &Binomials,
) -> Result<bool> {
    let [hx, hy, hz, hw] = h;
    let w_lo = hw.min_coefficient() - e_w;
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
    if !(w_lo > 0.0) {
        return Ok(false);
    }
    let (xx, exx) = product(hx, e_xyz, hx, e_xyz, bi)?;
    let (yy, eyy) = product(hy, e_xyz, hy, e_xyz, bi)?;
    let (zz, ezz) = product(hz, e_xyz, hz, e_xyz, bi)?;
    let (ww, eww) = product(hw, e_w, hw, e_w, bi)?;
    let r2 = radius * radius;
    let f = xx.add(&yy, bi)?.add(&zz, bi)?.sub(&ww.scale(r2), bi)?;
    let size = xx.max_abs_coefficient()
        + yy.max_abs_coefficient()
        + zz.max_abs_coefficient()
        + r2 * ww.max_abs_coefficient();
    let ef = exx + eyy + ezz + r2 * eww + gamma(6) * size;
    let g = hx
        .scale(normal.x)
        .add(&hy.scale(normal.y), bi)?
        .add(&hz.scale(normal.z), bi)?;
    let n1 = normal.x.abs() + normal.y.abs() + normal.z.abs();
    let eg = n1 * e_xyz
        + gamma(4)
            * (normal.x.abs() * hx.max_abs_coefficient()
                + normal.y.abs() * hy.max_abs_coefficient()
                + normal.z.abs() * hz.max_abs_coefficient());
    let up = 1.0 + gamma(8);
    let f_max = (f.max_abs_coefficient() + ef) / (w_lo * w_lo) * up;
    // (the square root's argument rounded down: `r2` carries one rounding, the difference
    // another, so a cancellation cannot raise the denominator)
    let radial = f_max / (radius + (r2 * (1.0 - gamma(2)) - f_max).max(0.0).sqrt()) * up;
    let plane = (g.max_abs_coefficient() + eg) / w_lo / normal_len * up;
    Ok(radial <= tol && plane <= tol)
}

/// Whether the point of the piece `h` (homogeneous about the centre, coordinates within
/// `e_xyz` and weights within `e_w`) at `s` of it lies farther than `tol` from the circle's
/// radius or plane by more than its evaluation's rounding ([`on_circle`]'s witness).
#[allow(clippy::too_many_arguments)]
pub fn circle_point_outside(
    h: &[Bernstein2; 4],
    e_xyz: f64,
    e_w: f64,
    s: f64,
    normal: Vec3,
    normal_len: f64,
    radius: f64,
    tol: f64,
) -> bool {
    let [hx, hy, hz, hw] = h;
    let d = hw.degrees().0;
    // de Casteljau rounds once per level: within gamma_(2d) of the largest coefficient
    let eh_xyz = e_xyz + gamma(2 * d + 4) * (largest_xyz(h) + e_xyz);
    let eh_w = e_w + gamma(2 * d + 4) * (hw.max_abs_coefficient() + e_w);
    let w = hw.eval(s, 0.0);
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // a NaN is no witness
    if !(w - eh_w > 0.0) {
        return false;
    }
    let x = Vec3::new(hx.eval(s, 0.0), hy.eval(s, 0.0), hz.eval(s, 0.0)) / w;
    let dist = x.length();
    // |x| moves by at most (sqrt(3) eh_xyz + |x| eh_w) / (w - eh_w) for the numerators'
    // and the weight's errors, doubled with the norms' and the products' own rounding
    let slack = 2.0 * (2.0 * eh_xyz + dist * eh_w) / (w - eh_w) + gamma(8) * (dist + radius);
    let radial = (dist - radius).abs() - slack;
    let plane = normal.dot(x).abs() / normal_len - slack;
    radial > tol || plane > tol
}

/// Most pieces [`meridian_collapse`] bounds in all (a resource bound; past it:
/// [`Collapse::Unproved`]).
pub const MAX_COLLAPSE_PIECES: usize = 1 << 12;
/// Most halvings of one Bézier span in [`meridian_collapse`].
pub const MAX_COLLAPSE_HALVINGS: usize = 30;

/// What [`meridian_collapse`] proves of a generatrix and an offset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Collapse {
    /// The surface's profile bends to one side all along (and the generatrix keeps to one
    /// side of the axis, so the offset moves to the same side of it everywhere), and at
    /// every point the profile's radius of curvature less the offset is below the
    /// tolerance: the offset passes every point's centre of curvature.
    Everywhere,
    /// As [`Self::Everywhere`], but at every point the radius of curvature less the offset
    /// is at least the tolerance: no point's offset reaches its centre of curvature.
    Nowhere,
    /// Neither: the profile is not proved to bend to one side all along, or the generatrix
    /// to keep to one side of the axis (it crosses it, comes more than the tolerance past
    /// it at an end, or touches it inside other than where a piece ends), its radius of
    /// curvature comes to the offset plus the tolerance (or crosses it), or the bounds do
    /// not settle within [`MAX_COLLAPSE_HALVINGS`] and [`MAX_COLLAPSE_PIECES`].
    Unproved,
}

/// A point of the axis through `axis_point` along `axis` close to the foot of `near` on
/// it, and a bound on how far each of its coordinates is from a point of that axis. Not
/// upstream (solidcraft#18018's review: bounds taken about a far `axis_point` carry its
/// rounding, which grows with its distance from the geometry).
///
/// With `tau = axis . (near - axis_point) / |axis|^2` as rounded (any `tau` names a
/// point of the axis), `axis_point + tau axis` is held exactly as an expansion
/// ([`crate::geom::expansion`]) and rounded once per coordinate: off by at most
/// `gamma_2` of the sum of its components' magnitudes ([`crate::geom::expansion::to_f64`]),
/// charged as `gamma_4` of that sum (the sum and the bound rounded too). The bound is in
/// the frame of the point found, not of `axis_point`: far along the axis it stays the
/// rounding of a coordinate near `near`.
///
/// `None` for a `tau` that is not finite (a zero axis) or a product out of the expansion's
/// range ([`crate::geom::expansion::product`]).
#[must_use]
pub fn axis_foot(axis_point: Point3, axis: Vec3, near: Point3) -> Option<(Point3, f64)> {
    use crate::geom::expansion;
    let tau = axis.dot(near - axis_point) / axis.length_squared();
    if !tau.is_finite() {
        return None;
    }
    let mut foot = [0.0_f64; 3];
    let mut off = 0.0_f64;
    for (slot, (p, v)) in foot.iter_mut().zip([
        (axis_point.x, axis.x),
        (axis_point.y, axis.y),
        (axis_point.z, axis.z),
    ]) {
        let exact = expansion::add(&[p], &expansion::product(v, tau)?);
        *slot = expansion::to_f64(&exact);
        let size: f64 = exact.iter().map(|c| c.abs()).sum();
        off = off.max(gamma(4) * size);
    }
    let [x, y, z] = foot;
    (x.is_finite() && y.is_finite() && z.is_finite() && off.is_finite())
        .then(|| (Point3::new(x, y, z), off))
}

/// A generatrix proved in a plane through the axis ([`meridian_collapse`]): the plane's
/// normal `m`, the radial direction `e = a x m` in it, `e . (center - foot)` and its error,
/// and the error factor of `e`'s direction.
pub struct Meridian {
    m: Vec3,
    e: Vec3,
    s_e: f64,
    es_e: f64,
    cp_one: f64,
    dir: f64,
}

/// [`meridian_collapse`]'s plane test: the plane through the axis (unit `a` through `foot`,
/// within `off` of it) and the control point farthest from it, if every span lies in it to
/// the test's rounding; `None` otherwise.
pub fn meridian_plane(
    nurb: &NurbCurve,
    spans: &RailSpans,
    a: Vec3,
    foot: Point3,
    off: f64,
    center: Point3,
    bi: &Binomials,
) -> Result<Option<Meridian>> {
    let mut farthest: Option<(f64, Vec3)> = None;
    for c in nurb.cpts() {
        let w = if c.w == NOW { 1.0 } else { c.w };
        let v = a.cross(Point3::new(c.x / w, c.y / w, c.z / w) - foot);
        let l = v.length();
        if l.is_finite() && farthest.is_none_or(|(best, _)| l > best) {
            farthest = Some((l, v));
        }
    }
    let Some((l, v)) = farthest.filter(|&(l, _)| l > 0.0) else {
        return Ok(None);
    };
    let m = v / l;
    let one = |v: Vec3| v.x.abs() + v.y.abs() + v.z.abs();
    let cp = center - foot;
    let s = m.dot(cp);
    let z = a.dot(cp);
    // `n . (center - foot)`: its rounding, and the foot's distance from the axis
    let shift = |n: Vec3| {
        gamma(4)
            * (n.x.abs() * (center.x.abs() + foot.x.abs())
                + n.y.abs() * (center.y.abs() + foot.y.abs())
                + n.z.abs() * (center.z.abs() + foot.z.abs()))
            + one(n) * off * (1.0 + gamma(3))
    };
    let es = shift(m);
    // (the direction of `a`, normalised from the axis, is within `gamma_2` of it)
    let tilt = m.dot(a).abs() + gamma(5) * one(m) * one(a);
    for (_, [hx, hy, hz, hw]) in &spans.spans {
        let g = hx
            .scale(m.x)
            .add(&hy.scale(m.y), bi)?
            .add(&hz.scale(m.z), bi)?
            .add(&hw.scale(s), bi)?;
        let w_max = hw.max_abs_coefficient();
        let size = m.x.abs() * hx.max_abs_coefficient()
            + m.y.abs() * hy.max_abs_coefficient()
            + m.z.abs() * hz.max_abs_coefficient()
            + s.abs() * w_max;
        let reach = a.x.abs() * hx.max_abs_coefficient()
            + a.y.abs() * hy.max_abs_coefficient()
            + a.z.abs() * hz.max_abs_coefficient()
            + z.abs() * w_max
            + (one(a) + z.abs()) * spans.err;
        let eg = (one(m) + s.abs()) * spans.err
            + es * (w_max + spans.err)
            + gamma(5) * size
            + tilt * reach;
        #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
        if !(g.max_abs_coefficient() <= eg) {
            return Ok(None);
        }
    }
    let e = a.cross(m);
    Ok(Some(Meridian {
        m,
        e,
        s_e: e.dot(cp),
        es_e: shift(e),
        cp_one: one(cp),
        // `a x m` against the exact axis's: `a` within `gamma_2` of its direction, the
        // cross product's rounding `gamma_2`, both of `|a|_1 |m|_1`
        dir: gamma(6) * one(a) * one(m),
    }))
}

/// What a piece of [`meridian_collapse`] finds.
pub enum PieceCollapse {
    /// The signs that must hold all along (the curvature's, `true` positive, and the
    /// radial coordinate's in a meridian plane; `true` for a profile off the axis), and
    /// whether the offset passes every centre of curvature there.
    Decided([bool; 2], bool),
    /// Not settled at this size: halve it.
    Halve,
    /// A bound that is not finite: halving does not help.
    Unbounded,
}

/// The sign `p` keeps on its piece (`true` positive): some coefficient beyond `err` of zero
/// with that sign, none beyond `err` with the other, except a coefficient at an end of the
/// generatrix (`ends`: the piece starts it, ends it), which may be within `end_allow`
/// (at least `err`) of zero on either side. `None` if no coefficient is beyond `err`, two
/// beyond it have opposite signs, or one is NaN.
///
/// **PROVEN (the bound it gives, for a positive answer; a negative one is its mirror).**
/// Each true coefficient is within `err` of the computed one, so it is at least `-2 err`, or
/// `-(end_allow + err)` at an end of the generatrix. The Bernstein basis is non-negative and
/// sums to one, so on the piece `p >= -2 err (1 - B_end) - (end_allow + err) B_end >=
/// -max(2 err, end_allow + err)`, `B_end` the end coefficients' basis functions summed.
fn one_sign(p: &Bernstein2, err: f64, ends: [bool; 2], end_allow: f64) -> Option<bool> {
    let c = p.coefficients();
    let last = c.len().saturating_sub(1);
    let mut sign: Option<bool> = None;
    for (i, &x) in c.iter().enumerate() {
        let at_end = (i == 0 && ends[0]) || (i == last && ends[1]);
        // at an end of the generatrix, a zero within the end's allowance signs nothing (a
        // pole, to the tolerance)
        if at_end && x.abs() <= end_allow.max(err) {
            continue;
        }
        let s = if x > err {
            true
        } else if x < -err {
            false
        } else if x.abs() <= err {
            // a zero within rounding signs nothing (the generatrix touching the axis where
            // a piece ends, as a horn torus's)
            continue;
        } else {
            // NaN
            return None;
        };
        if sign.is_some_and(|t| t != s) {
            return None;
        }
        sign = Some(s);
    }
    sign
}

/// [`meridian_collapse`] on one piece `h` of a generatrix in the plane `plane`
/// (homogeneous about the centre, within `e`; `ends` as [`collapse_pieces`]'), with
/// `q = along + tol`: the radial coordinate's sign, then [`collapse_piece`].
pub fn meridian_piece(
    h: &[Bernstein2; 4],
    e: f64,
    ends: [bool; 2],
    plane: &Meridian,
    q: f64,
    tol: f64,
    bi: &Binomials,
) -> Result<PieceCollapse> {
    let [hx, hy, hz, hw] = h;
    let n = plane.e;
    let x = hx
        .scale(n.x)
        .add(&hy.scale(n.y), bi)?
        .add(&hz.scale(n.z), bi)?
        .add(&hw.scale(plane.s_e), bi)?;
    let w_max = hw.max_abs_coefficient();
    let (mx, my, mz) = (
        hx.max_abs_coefficient(),
        hy.max_abs_coefficient(),
        hz.max_abs_coefficient(),
    );
    let size = n.x.abs() * mx + n.y.abs() * my + n.z.abs() * mz + plane.s_e.abs() * w_max;
    let one_n = n.x.abs() + n.y.abs() + n.z.abs();
    let ex = (one_n + plane.s_e.abs()) * e
        + plane.es_e * (w_max + e)
        + gamma(5) * size
        + plane.dir * (mx + my + mz + 3.0 * e + plane.cp_one * (w_max + e));
    if !ex.is_finite() {
        return Ok(PieceCollapse::Unbounded);
    }
    // At an end of the generatrix the radial coordinate may come up to `tol` past the axis
    // (a pole snapped to the axis, to the tolerance; solidcraft#18018's second review):
    // `w_lo` bounds the true weight below on the piece, so a true end coefficient
    // `>= -(end_allow + ex) >= -tol w_lo` bounds `x / W >= -tol` there ([`one_sign`]). The
    // rounding of `end_allow` (at most four roundings up) is charged by the `1 - gamma_4`.
    let w_lo = hw.min_coefficient() - e;
    let end_allow = if w_lo > 0.0 {
        tol * w_lo * (1.0 - gamma(4)) - ex
    } else {
        ex
    };
    let Some(outside) = one_sign(&x, ex, ends, end_allow) else {
        return Ok(PieceCollapse::Halve);
    };
    Ok(match collapse_piece(h, e, plane.m, q, bi)? {
        PieceCollapse::Decided([bends, _], collapses) => {
            PieceCollapse::Decided([bends, outside], collapses)
        }
        other => other,
    })
}

/// A derivative (`n` times differences) and its error.
fn deriv(p: &Bernstein2, e: f64) -> (Bernstein2, f64) {
    #[allow(clippy::cast_precision_loss)]
    let n = 2.0 * p.degrees().0 as f64;
    (p.deriv_u(), n * e + gamma(2) * n * p.max_abs_coefficient())
}

/// `a b - c d` (each with its error) and its error.
fn diff(
    a: (&Bernstein2, f64),
    b: (&Bernstein2, f64),
    c: (&Bernstein2, f64),
    d: (&Bernstein2, f64),
    bi: &Binomials,
) -> Result<(Bernstein2, f64)> {
    let (l, el) = product(a.0, a.1, b.0, b.1, bi)?;
    let (r, er) = product(c.0, c.1, d.0, d.1, bi)?;
    let size = l.max_abs_coefficient() + r.max_abs_coefficient();
    Ok((l.sub(&r, bi)?, el + er + gamma(1) * size))
}

/// The sign of `p` beyond `err` on the piece (`Some(true)` positive), or what to do.
fn strict_sign(p: &Bernstein2, err: f64) -> std::result::Result<bool, PieceCollapse> {
    let (lo, hi) = (p.min_coefficient(), p.max_coefficient());
    if !err.is_finite() || !lo.is_finite() || !hi.is_finite() {
        Err(PieceCollapse::Unbounded)
    } else if lo > err {
        Ok(true)
    } else if hi < -err {
        Ok(false)
    } else {
        Err(PieceCollapse::Halve)
    }
}

/// [`meridian_collapse`] on one piece `h` of any generatrix, decided on its profile
/// (homogeneous about the foot, within `e`), with the axis `v` as given, `q = along + tol`
/// and `f = 4 |v|^2 q^2` as rounded.
pub fn profile_piece(
    h: &[Bernstein2; 4],
    e: f64,
    v: Vec3,
    q: f64,
    f: f64,
    bi: &Binomials,
) -> Result<PieceCollapse> {
    let [hx, hy, hz, hw] = h;
    if hw.degrees().0 == 0 {
        // a point: no tangent
        return Ok(PieceCollapse::Unbounded);
    }
    // `x0 p0 + x1 p1 + x2 p2` of the coordinates (exact factors) and its error
    let lin = |terms: [(&Bernstein2, f64); 3]| -> Result<(Bernstein2, f64)> {
        let [(p0, x0), (p1, x1), (p2, x2)] = terms;
        let r = p0
            .scale(x0)
            .add(&p1.scale(x1), bi)?
            .add(&p2.scale(x2), bi)?;
        let size = x0.abs() * p0.max_abs_coefficient()
            + x1.abs() * p1.max_abs_coefficient()
            + x2.abs() * p2.max_abs_coefficient();
        Ok((r, (x0.abs() + x1.abs() + x2.abs()) * e + gamma(3) * size))
    };
    // `v x H` and `v . H`
    let (c1, ec1) = lin([(hz, v.y), (hy, -v.z), (hx, 0.0)])?;
    let (c2, ec2) = lin([(hx, v.z), (hz, -v.x), (hy, 0.0)])?;
    let (c3, ec3) = lin([(hy, v.x), (hx, -v.y), (hz, 0.0)])?;
    let (zeta, ezeta) = lin([(hx, v.x), (hy, v.y), (hz, v.z)])?;
    let (s1, es1) = product(&c1, ec1, &c1, ec1, bi)?;
    let (s2, es2) = product(&c2, ec2, &c2, ec2, bi)?;
    let (s3, es3) = product(&c3, ec3, &c3, ec3, bi)?;
    let sigma = s1.add(&s2, bi)?.add(&s3, bi)?;
    let esig = es1
        + es2
        + es3
        + gamma(2)
            * (s1.max_abs_coefficient() + s2.max_abs_coefficient() + s3.max_abs_coefficient());
    // off the axis
    match strict_sign(&sigma, esig) {
        Ok(true) => {}
        Ok(false) => return Ok(PieceCollapse::Unbounded),
        Err(other) => return Ok(other),
    }
    let (dw, edw) = deriv(hw, e);
    let (ds, eds) = deriv(&sigma, esig);
    let (dz, edz) = deriv(&zeta, ezeta);
    let sigma2 = sigma.scale(2.0);
    let (alpha, ea) = diff((&ds, eds), (hw, e), (&sigma2, 2.0 * esig), (&dw, edw), bi)?;
    let (beta, eb) = diff((&dz, edz), (hw, e), (&zeta, ezeta), (&dw, edw), bi)?;
    let (da, eda) = deriv(&alpha, ea);
    let (db, edb) = deriv(&beta, eb);
    let alpha3 = alpha.scale(3.0);
    let ea3 = 3.0 * ea + gamma(1) * alpha3.max_abs_coefficient();
    let (alpha2, ea2) = diff((&da, eda), (hw, e), (&alpha3, ea3), (&dw, edw), bi)?;
    let beta2x = beta.scale(2.0);
    let (beta2, eb2) = diff((&db, edb), (hw, e), (&beta2x, 2.0 * eb), (&dw, edw), bi)?;
    // kappa = 2 sigma alpha beta_2 - 2 sigma beta alpha_2 + beta alpha^2
    let (ab2, eab2) = product(&alpha, ea, &beta2, eb2, bi)?;
    let (t1, et1) = product(&sigma, esig, &ab2, eab2, bi)?;
    let (ba2, eba2) = product(&beta, eb, &alpha2, ea2, bi)?;
    let (t2, et2) = product(&sigma, esig, &ba2, eba2, bi)?;
    let (aa, eaa) = product(&alpha, ea, &alpha, ea, bi)?;
    let (t3, et3) = product(&beta, eb, &aa, eaa, bi)?;
    let d12 = t1.sub(&t2, bi)?;
    let ed12 = et1 + et2 + gamma(1) * (t1.max_abs_coefficient() + t2.max_abs_coefficient());
    let kappa = d12.scale(2.0).add(&t3, bi)?;
    let ek =
        2.0 * ed12 + et3 + gamma(1) * (2.0 * d12.max_abs_coefficient() + t3.max_abs_coefficient());
    let bends = match strict_sign(&kappa, ek) {
        Ok(b) => b,
        Err(other) => return Ok(other),
    };
    // (rounding keeps a sum's sign: `q <= 0` is `along + tol <= 0` exactly)
    if q <= 0.0 {
        return Ok(PieceCollapse::Decided([bends, true], false));
    }
    // delta = alpha^2 + 4 sigma beta^2
    let (bb, ebb) = product(&beta, eb, &beta, eb, bi)?;
    let (sbb, esbb) = product(&sigma, esig, &bb, ebb, bi)?;
    let sbb4 = sbb.scale(4.0);
    let delta = aa.add(&sbb4, bi)?;
    let ed = eaa + 4.0 * esbb + gamma(1) * (aa.max_abs_coefficient() + sbb4.max_abs_coefficient());
    let (d2, ed2) = product(&delta, ed, &delta, ed, bi)?;
    let (d3, ed3) = product(&d2, ed2, &delta, ed, bi)?;
    let (kk, ekk) = product(&kappa, ek, &kappa, ek, bi)?;
    let (ww, eww) = product(hw, e, hw, e, bi)?;
    let (kw, ekw) = product(&kk, ekk, &ww, eww, bi)?;
    // `f` as rounded: `|v|^2` `gamma_3`, `q` `gamma_1` twice, `q q` and the product
    // `gamma_1` each (the 4 exact); the scaling `gamma_1`
    let t = kw.scale(f);
    let et = f * ekw + gamma(9) * f * (kw.max_abs_coefficient() + ekw);
    let p = d3.sub(&t, bi)?;
    let ep = ed3 + et + gamma(1) * (d3.max_abs_coefficient() + t.max_abs_coefficient());
    Ok(match strict_sign(&p, ep) {
        Ok(above) => PieceCollapse::Decided([bends, true], !above),
        Err(other) => other,
    })
}

/// [`meridian_collapse`] on one piece `h` (homogeneous about the centre, within `e`), with
/// the plane's normal `m` and `q = along + tol`: `B`'s sign and the curvature test (the
/// radial sign is [`meridian_piece`]'s).
fn collapse_piece(
    h: &[Bernstein2; 4],
    e: f64,
    m: Vec3,
    q: f64,
    bi: &Binomials,
) -> Result<PieceCollapse> {
    let [hx, hy, hz, hw] = h;
    if hw.degrees().0 == 0 {
        // a point: no tangent
        return Ok(PieceCollapse::Unbounded);
    }
    let (dw, edw) = deriv(hw, e);
    // A = W H' - W' H, a component at a time
    let tangent = |hi: &Bernstein2| {
        let (dh, edh) = deriv(hi, e);
        diff((hw, e), (&dh, edh), (&dw, edw), (hi, e), bi)
    };
    let (ax, eax) = tangent(hx)?;
    let (ay, eay) = tangent(hy)?;
    let (az, eaz) = tangent(hz)?;
    let (dax, edax) = deriv(&ax, eax);
    let (day, eday) = deriv(&ay, eay);
    let (daz, edaz) = deriv(&az, eaz);
    let (cx, ecx) = diff((&ay, eay), (&daz, edaz), (&az, eaz), (&day, eday), bi)?;
    let (cy, ecy) = diff((&az, eaz), (&dax, edax), (&ax, eax), (&daz, edaz), bi)?;
    let (cz, ecz) = diff((&ax, eax), (&day, eday), (&ay, eay), (&dax, edax), bi)?;
    let b = cx
        .scale(m.x)
        .add(&cy.scale(m.y), bi)?
        .add(&cz.scale(m.z), bi)?;
    let eb = m.x.abs() * ecx
        + m.y.abs() * ecy
        + m.z.abs() * ecz
        + gamma(4)
            * (m.x.abs() * cx.max_abs_coefficient()
                + m.y.abs() * cy.max_abs_coefficient()
                + m.z.abs() * cz.max_abs_coefficient());
    let (lo, hi) = (b.min_coefficient(), b.max_coefficient());
    if !eb.is_finite() || !lo.is_finite() || !hi.is_finite() {
        return Ok(PieceCollapse::Unbounded);
    }
    let bends = if lo > eb {
        true
    } else if hi < -eb {
        false
    } else {
        return Ok(PieceCollapse::Halve);
    };
    // (rounding keeps a sum's sign: `q <= 0` is `along + tol <= 0` exactly)
    if q <= 0.0 {
        return Ok(PieceCollapse::Decided([bends, true], false));
    }
    let (xx, exx) = product(&ax, eax, &ax, eax, bi)?;
    let (yy, eyy) = product(&ay, eay, &ay, eay, bi)?;
    let (zz, ezz) = product(&az, eaz, &az, eaz, bi)?;
    let aa = xx.add(&yy, bi)?.add(&zz, bi)?;
    let eaa = exx
        + eyy
        + ezz
        + gamma(2)
            * (xx.max_abs_coefficient() + yy.max_abs_coefficient() + zz.max_abs_coefficient());
    let (aa2, eaa2) = product(&aa, eaa, &aa, eaa, bi)?;
    let (aa3, eaa3) = product(&aa2, eaa2, &aa, eaa, bi)?;
    let (w2, ew2) = product(hw, e, hw, e, bi)?;
    let (w4, ew4) = product(&w2, ew2, &w2, ew2, bi)?;
    let (b2, eb2) = product(&b, eb, &b, eb, bi)?;
    let (wb, ewb) = product(&w4, ew4, &b2, eb2, bi)?;
    let q2 = q * q;
    let t = wb.scale(q2);
    let et = q2 * ewb + gamma(4) * q2 * wb.max_abs_coefficient();
    let p = aa3.sub(&t, bi)?;
    let ep = eaa3 + et + gamma(1) * (aa3.max_abs_coefficient() + t.max_abs_coefficient());
    let (lo, hi) = (p.min_coefficient(), p.max_coefficient());
    if !ep.is_finite() || !lo.is_finite() || !hi.is_finite() {
        return Ok(PieceCollapse::Unbounded);
    }
    Ok(if hi < -ep {
        PieceCollapse::Decided([bends, true], true)
    } else if lo > ep {
        PieceCollapse::Decided([bends, true], false)
    } else {
        PieceCollapse::Halve
    })
}
