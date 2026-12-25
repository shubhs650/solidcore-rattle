// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::on_face` has in this crate, besides all that the crates below have under this name.


use std::borrow::Cow;
use std::collections::VecDeque;

use cad_geom::interval::{round_up, Ivl};
use crate::error::Result;
use crate::geom::extent3d::Extent3d;
use crate::geom::vector3d::sqrt;
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};

pub const OP: &str = "blend::blend_corner::on_face::clear_of";

/// A homogeneous point `(x w, y w, z w, w)`.
pub type Hom = [f64; 4];

/// A rational Bezier piece of a curve's B-spline: its knot span and homogeneous points.
pub type Span = ([f64; 2], Vec<Hom>);

/// How many times a piece is halved at most: a piece of a part's size, tens of millimetres,
/// is then under 1e-10 long, the rounding of the part's coordinates (§4.4 of the
/// definitions doc).
pub const DEPTH: usize = 40;

/// How many pairs of pieces [`clear_of`] tries at most for one curve against one list of
/// pieces. Near a closest approach a few pairs stay at each halving, so a decided case needs
/// a few hundred.
pub const PAIRS: usize = 4096;

/// Whether one curve comes within a gap of another ([`clear_of`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Clearance {
    /// Proved to stay farther than the gap from the other everywhere.
    Clear,
    /// Within the gap somewhere, or not shown not to be within [`DEPTH`] and [`PAIRS`].
    Near,
}

/// A control point as a homogeneous point; `None` for a planar (2D) one or one whose
/// weight is not positive and finite.
pub fn homogeneous(cp: &CPoint) -> Option<Hom> {
    if cp.z == NOZ {
        return None;
    }
    let h = if cp.w == NOW {
        [cp.x, cp.y, cp.z, 1.0]
    } else {
        [cp.x, cp.y, cp.z, cp.w]
    };
    (h.iter().all(|c| c.is_finite()) && h[3] > 0.0).then_some(h)
}

/// A piece on the stack: its homogeneous points, how many more times it may be halved, and
/// the rounding bound of its Euclidean points (that of the piece it was halved from).
#[derive(Clone)]
pub struct Piece {
    pub points: Vec<Hom>,
    pub depth: usize,
    pub rounding: f64,
}

impl Piece {
    /// A piece as given: its Euclidean points are within `rounding` of the exact ones after
    /// [`DEPTH`] halvings of `degree` averaging steps each and the division by the weight:
    /// `3 gamma(ops + 2)` of its largest homogeneous coordinate over its least weight (shrunk
    /// by the weights' own rounding), `ops = 8 + DEPTH degree` (the 8 for the knot insertions
    /// that cut a B-spline into its pieces and the division). `None` where a weight is not
    /// positive or a coordinate not finite.
    pub fn new(points: &[Hom]) -> Option<Self> {
        let degree = points.len().checked_sub(1)?;
        let (mut most, mut w_min) = (0.0f64, f64::INFINITY);
        for h in points {
            if !h.iter().all(|c| c.is_finite()) {
                return None;
            }
            most = most.max(h[0].abs()).max(h[1].abs()).max(h[2].abs());
            w_min = w_min.min(h[3]);
        }
        let ops = 8 + DEPTH * degree;
        let shrink = 1.0 - gamma(ops);
        if !(w_min > 0.0 && shrink > 0.0) {
            return None;
        }
        Some(Self {
            points: points.to_vec(),
            depth: DEPTH,
            rounding: 3.0 * gamma(ops + 2) * most / (w_min * shrink),
        })
    }

    /// Its Euclidean points; `None` where a weight is not positive.
    pub fn euclidean(&self) -> Option<Vec<Vec3>> {
        let mut out = Vec::new();
        for h in &self.points {
            if h[3].is_nan() || h[3] <= 0.0 {
                return None;
            }
            out.push(Vec3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3]));
        }
        Some(out)
    }

    /// Its two halves at the middle of its parameter (de Casteljau), each halvable once less.
    pub fn halves(&self) -> (Self, Self) {
        let d = self.points.len().saturating_sub(1);
        let mut work = self.points.clone();
        let mut left = Vec::new();
        let mut right = Vec::new();
        for k in 0..=d {
            if let Some(&h) = work.first() {
                left.push(h);
            }
            if let Some(&h) = work.get(d - k) {
                right.push(h);
            }
            for i in 0..d - k {
                if let (Some(&a), Some(&b)) = (work.get(i), work.get(i + 1)) {
                    if let Some(w) = work.get_mut(i) {
                        *w = [
                            0.5 * (a[0] + b[0]),
                            0.5 * (a[1] + b[1]),
                            0.5 * (a[2] + b[2]),
                            0.5 * (a[3] + b[3]),
                        ];
                    }
                }
            }
        }
        right.reverse();
        let depth = self.depth.saturating_sub(1);
        (
            Self {
                points: left,
                depth,
                rounding: self.rounding,
            },
            Self {
                points: right,
                depth,
                rounding: self.rounding,
            },
        )
    }
}

/// The widest extent of `points` along an axis.
pub fn width(points: &[Vec3]) -> f64 {
    let (lo, hi) = extent(points);
    (hi.x - lo.x).max(hi.y - lo.y).max(hi.z - lo.z)
}

/// The box of `points`, its least and greatest corners.
fn extent(points: &[Vec3]) -> (Vec3, Vec3) {
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for p in points {
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    (lo, hi)
}

/// A lower bound on the distance between the convex hulls of `a` and `b`, less its own
/// rounding: the larger of the distance between their boxes and their gap along the line
/// between their centroids (any unit direction `u` separates them by `min u . b - max u . a`;
/// that one closes on the hulls' distance as near-parallel pieces shrink, where the boxes'
/// does not). The boxes' gaps are rounded by `2 gamma(1)` of the largest coordinate `s`, their
/// sum of squares by `gamma(6)`; each projection by `gamma(3) sqrt 3 s |u|`, and the quotient
/// by `|u|` by `gamma(4)`.
pub fn apart(a: &[Vec3], b: &[Vec3]) -> f64 {
    let ((alo, ahi), (blo, bhi)) = (extent(a), extent(b));
    let size = [alo, ahi, blo, bhi].iter().fold(0.0f64, |m, c| {
        m.max(c.x.abs()).max(c.y.abs()).max(c.z.abs())
    });
    let gap = |l: f64, h: f64| l - h;
    let mut squares = 0.0;
    for d in [
        gap(blo.x, ahi.x).max(gap(alo.x, bhi.x)),
        gap(blo.y, ahi.y).max(gap(alo.y, bhi.y)),
        gap(blo.z, ahi.z).max(gap(alo.z, bhi.z)),
    ] {
        let d = (d - 2.0 * gamma(1) * size).max(0.0);
        squares += d * d;
    }
    let boxes = sqrt(squares * (1.0 - gamma(6))) * (1.0 - gamma(2));
    let centroid = |p: &[Vec3]| {
        let (sum, count) = p
            .iter()
            .fold((Vec3::ZERO, 0.0), |(s, c), &q| (s + q, c + 1.0));
        sum * (1.0 / count)
    };
    let w = centroid(b) - centroid(a);
    // the line between the centroids, and its parts square to each piece's chord (for
    // near-parallel pieces side by side, whatever their shift along each other)
    let square_to = |p: &[Vec3]| match (p.first(), p.last()) {
        (Some(&first), Some(&last)) => {
            let t = last - first;
            let tt = t.dot(t);
            if tt > 0.0 {
                w - t * (w.dot(t) / tt)
            } else {
                w
            }
        }
        _ => w,
    };
    let mut best = boxes;
    for u in [w, square_to(a), square_to(b)] {
        let length = u.length();
        if length.is_nan() || length <= 0.0 {
            continue;
        }
        let reach_a = a.iter().fold(f64::NEG_INFINITY, |m, p| m.max(u.dot(*p)));
        let reach_b = b.iter().fold(f64::INFINITY, |m, p| m.min(u.dot(*p)));
        let along = (reach_b - reach_a) / length * (1.0 - gamma(4))
            - 2.0 * gamma(3) * sqrt(3.0) * size * (1.0 + gamma(4));
        best = best.max(along);
    }
    best
}
