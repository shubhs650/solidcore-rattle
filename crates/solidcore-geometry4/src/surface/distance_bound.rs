// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::distance_bound` has in this crate, besides all that the crates below have under this name.


use std::cmp::Ordering;
use std::collections::BinaryHeap;

use cad_geom::interval::norm3_upper;

use crate::blend::fillet_section::interval::{round_down, round_up, Ivl};
use crate::error::query::QueryFailure;
use crate::geom::certified::above;
use crate::geom::extent2d::Extent2d;
use crate::math::Point3;
use crate::nurbs::knots::BEZIER_POLL_MASK;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::nurbs::srf_tool::p1::decompose_to_bez_with_poll;
use crate::offset::construction::bernstein::Bernstein2;
use crate::{Result, SolidError};

pub const OP: &str = "query::distance_bound::face_distance_lower_bound";

/// The most patches subdivided for one bound.
pub const MAX_PATCHES: usize = 4096;

/// A piece of a face's surface: its homogeneous coordinates about the point, as Bernstein
/// polynomials on the unit square, and the absolute error each coefficient may carry.
#[derive(Debug, Clone)]
pub struct Piece {
    /// `X W - p W`, `Y W - p W`, `Z W - p W`, `W`.
    pub h: [Bernstein2; 4],
    /// The bound on every coefficient's error.
    pub err: f64,
    /// The certified lower bound of the piece's distance from the point.
    pub lower: f64,
    /// Its subdivision depth.
    pub depth: usize,
    /// Its rectangle in the surface's NURB parameters, `[u0, u1, v0, v1]` (to the rounding
    /// of the splits that made it).
    pub uv: [f64; 4],
}

impl PartialEq for Piece {
    fn eq(&self, o: &Self) -> bool {
        self.lower.total_cmp(&o.lower) == Ordering::Equal
    }
}
impl Eq for Piece {}
impl PartialOrd for Piece {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Piece {
    // the heap pops the smallest bound first
    fn cmp(&self, o: &Self) -> Ordering {
        o.lower.total_cmp(&self.lower)
    }
}

impl Piece {
    /// The piece with its bound, the coefficients `h` within `err` each, over `uv`.
    pub fn new(h: [Bernstein2; 4], err: f64, depth: usize, uv: [f64; 4]) -> Result<Self> {
        let lower = hull_bound(&h, err)?;
        Ok(Self {
            h,
            err,
            lower,
            depth,
            uv,
        })
    }

    /// The box of its Euclidean control points about the point, each coordinate widened
    /// by the error a quotient of coefficients within `err` can carry: every point of the
    /// piece lies in it (the hull, with positive weights).
    pub fn widened_box(&self) -> Result<([f64; 3], [f64; 3])> {
        let (lo, hi, widen) = euclid_box(&self.h, self.err)?;
        Ok((lo.map(|l| l - widen), hi.map(|u| u + widen)))
    }

    /// Its centre's Euclidean point about the point, and the centre's parameters.
    pub fn centre(&self) -> ([f64; 3], [f64; 2]) {
        let [x, y, z, w] = &self.h;
        let wc = w.eval(0.5, 0.5);
        let [u0, u1, v0, v1] = self.uv;
        (
            [
                x.eval(0.5, 0.5) / wc,
                y.eval(0.5, 0.5) / wc,
                z.eval(0.5, 0.5) / wc,
            ],
            [0.5 * (u0 + u1), 0.5 * (v0 + v1)],
        )
    }

    /// The certified range of `x . u` over the piece, for a direction `u`: the least and
    /// largest of its Euclidean control points' (its hull), each moved out by the widening
    /// along `u` and the products' rounding.
    pub fn extent_along(&self, u: [f64; 3]) -> Result<(f64, f64)> {
        let (lo, hi, widen) = euclid_box(&self.h, self.err)?;
        let size = lo.iter().chain(&hi).fold(0.0_f64, |m, v| m.max(v.abs())) + widen;
        let norm1 = u[0].abs() + u[1].abs() + u[2].abs();
        let (mut least, mut most) = (f64::INFINITY, f64::NEG_INFINITY);
        for e in euclid_points(&self.h) {
            let d = e[0] * u[0] + e[1] * u[1] + e[2] * u[2];
            least = least.min(d);
            most = most.max(d);
        }
        let slack = widen * norm1 + gamma(3) * size * norm1;
        Ok((least - slack, most + slack))
    }

    /// Its four quarters: one de Casteljau level each way, which adds the rounding of a
    /// convex combination per level (`gamma` of twice the degree plus two) of the largest
    /// coefficient.
    pub fn quarters(&self) -> Result<[Self; 4]> {
        let largest = self
            .h
            .iter()
            .map(Bernstein2::max_abs_coefficient)
            .fold(0.0_f64, f64::max);
        let (du, dv) = self.h[3].degrees();
        let err = self.err + gamma(2 * (du + dv) + 4) * (largest + self.err);
        let split = |h: &Bernstein2| {
            let (l, r) = h.split_u(0.5);
            let (ll, lr) = l.split_v(0.5);
            let (rl, rr) = r.split_v(0.5);
            [ll, lr, rl, rr]
        };
        let [x0, x1, x2, x3] = split(&self.h[0]);
        let [y0, y1, y2, y3] = split(&self.h[1]);
        let [z0, z1, z2, z3] = split(&self.h[2]);
        let [w0, w1, w2, w3] = split(&self.h[3]);
        let [u0, u1, v0, v1] = self.uv;
        let (um, vm) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let depth = self.depth + 1;
        Ok([
            Self::new([x0, y0, z0, w0], err, depth, [u0, um, v0, vm])?,
            Self::new([x1, y1, z1, w1], err, depth, [u0, um, vm, v1])?,
            Self::new([x2, y2, z2, w2], err, depth, [um, u1, v0, vm])?,
            Self::new([x3, y3, z3, w3], err, depth, [um, u1, vm, v1])?,
        ])
    }
}

/// The certified lower bound of the distance from the origin (the point) to the patch whose
/// homogeneous coefficients `h` carry at most `err` each, from the hull of its Euclidean
/// control points, each widened by the error a quotient of coefficients within `err` can
/// carry: the larger of two bounds, each rounded down. The box's distance; and the hull's
/// support along `u`, the direction of the points' mean (for X in the hull, X . u is at
/// least the least P . u, and |X| >= X . u / |u|), which, unlike the box, tightens with the
/// square of the piece's size on a piece tilted to the axes.
pub fn hull_bound(h: &[Bernstein2; 4], err: f64) -> Result<f64> {
    let (lo, hi, widen) = euclid_box(h, err)?;
    let points = euclid_points(h);
    let size = lo.iter().chain(&hi).fold(0.0_f64, |m, v| m.max(v.abs()));
    let mut sum_points = [0.0_f64; 3];
    for e in &points {
        for (t, v) in sum_points.iter_mut().zip(e) {
            *t += v;
        }
    }
    let mut sum = 0.0_f64;
    for (l, u) in lo.into_iter().zip(hi) {
        let out = (l - widen).max(-(u + widen)).max(0.0);
        // (each difference rounded up by at most gamma_1 of its terms' size)
        let out = (out - gamma(1) * (l.abs().max(u.abs()) + widen)).max(0.0);
        sum += out * out;
    }
    let by_box = sum.sqrt() * (1.0 - gamma(5));
    // the support along u: each P . u rounded within gamma_3 |P| |u|, each P within widen
    // per coordinate of the true point (sqrt 3 widen in length, under 2 widen)
    let [sx, sy, sz] = sum_points;
    let len = (sx * sx + sy * sy + sz * sz).sqrt();
    let mut by_support = 0.0_f64;
    if len > 0.0 && len.is_finite() {
        let u = [sx / len, sy / len, sz / len];
        let u_len = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt() * (1.0 + gamma(6));
        let least = points
            .iter()
            .map(|e| e[0] * u[0] + e[1] * u[1] + e[2] * u[2])
            .fold(f64::INFINITY, f64::min);
        let slack = 2.0 * widen * u_len + gamma(3) * size * 3.0 * u_len;
        let lower = (least - slack) / u_len * (1.0 - gamma(2));
        if lower.is_finite() {
            by_support = lower.max(0.0);
        }
    }
    let bound = by_box.max(by_support);
    if !bound.is_finite() {
        return Err(SolidError::Unsupported {
            operation: OP,
            reason: "a patch's box is not finite",
        });
    }
    Ok(bound.max(0.0))
}

/// The Euclidean control points of the homogeneous coefficients `h`.
fn euclid_points(h: &[Bernstein2; 4]) -> Vec<[f64; 3]> {
    let [x, y, z, w] = h;
    x.coefficients()
        .iter()
        .zip(y.coefficients())
        .zip(z.coefficients())
        .zip(w.coefficients())
        .map(|(((&a, &b), &c), &wi)| [a / wi, b / wi, c / wi])
        .collect()
}

/// How far a computed quotient `v / w` of coefficients within `err` may be from the exact one, the
/// least weight `w_min` and the largest quotient `size`; `None` for weights not proved positive.
pub fn quotient_error(err: f64, w_min: f64, size: f64) -> Option<f64> {
    // |(v + dv) / (w + dw) - v / w| <= err (1 + |v / w|) / (w - err), and the quotient's
    // own rounding. The formula's own seven operations round as well, each by a share of a
    // term no larger than the whole: it is taken up by gamma_8.
    above(w_min - err, 0.0)
        .then(|| (err * (1.0 + size) / (w_min - err) + gamma(2) * size) * (1.0 + gamma(8)))
}

/// The box of the Euclidean control points of `h`, and how far each coordinate is to be
/// widened for coefficients within `err` (and the quotients' own rounding): `(lo, hi,
/// widen)`.
fn euclid_box(h: &[Bernstein2; 4], err: f64) -> Result<([f64; 3], [f64; 3], f64)> {
    let [x, y, z, w] = h;
    let (xs, ys, zs, ws) = (
        x.coefficients(),
        y.coefficients(),
        z.coefficients(),
        w.coefficients(),
    );
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut size = 0.0_f64;
    for (((&a, &b), &c), &wi) in xs.iter().zip(ys).zip(zs).zip(ws) {
        let e = [a / wi, b / wi, c / wi];
        for (k, v) in e.into_iter().enumerate() {
            size = size.max(v.abs());
            if let (Some(l), Some(u)) = (lo.get_mut(k), hi.get_mut(k)) {
                *l = l.min(v);
                *u = u.max(v);
            }
        }
    }
    let w_min = ws.iter().copied().fold(f64::INFINITY, f64::min);
    let widen = quotient_error(err, w_min, size).ok_or(SolidError::Unsupported {
        operation: OP,
        reason: "a patch's weights are not proved positive",
    })?;
    if !(widen.is_finite() && lo.iter().chain(&hi).all(|v| v.is_finite())) {
        return Err(SolidError::Unsupported {
            operation: OP,
            reason: "a patch's box is not finite",
        });
    }
    Ok((lo, hi, widen))
}

pub fn validate_distance_request(p: Point3, want: f64) -> Result<()> {
    if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
        return Err(SolidError::invalid_input(OP, "point not finite"));
    }
    if !(want.is_finite() && want >= 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "the bound asked for is finite and not negative",
        ));
    }
    Ok(())
}

/// A certified lower bound of the distance from `p` to the whole sphere of `radius` about
/// `centre`, so to any face on it: the exact distance is `||p - c| - r|`. The difference's
/// coordinates round once each, the sum of their squares three more times and the square root
/// once: the computed length is within `gamma_4` of exact, relative (Higham §3.1, as the plane's
/// bound counts its products), and the difference with the radius rounds once more; all of it
/// is taken off within `gamma_8 (|p - c| + r)`, and the result rounded down. `None` for a
/// radius not finite and positive, or a bound not finite. (solidcraft#27213: the bound of a
/// sphere's NURBS patches closes in on it only to about a thousandth of its radius at
/// [`MAX_PATCHES`], so a ball of radius 1000 could not prove the centre 999.0001 from it.)
#[must_use]
pub fn sphere_distance_lower_bound(centre: Point3, radius: f64, p: Point3) -> Option<f64> {
    if !(radius.is_finite() && radius > 0.0) {
        return None;
    }
    let len = (p - centre).length();
    let err = gamma(8) * (len + radius);
    let lo = round_down(round_down((len - radius).abs() - err) * (1.0 - gamma(1)));
    lo.is_finite().then_some(lo.max(0.0))
}

/// The whole of a patch's `[0, 1]^2`, as `[a0, a1, b0, b1]`.
pub const WHOLE: [f64; 4] = [0.0, 1.0, 0.0, 1.0];

/// `patch`'s knot range, `[u0, u1, v0, v1]`.
pub fn knots_of(patch: &crate::nurbs::srf_basic::Surface) -> Result<[f64; 4]> {
    let (uk, vk) = (patch.u_knots(), patch.v_knots());
    let (Some(&u0), Some(&u1), Some(&v0), Some(&v1)) =
        (uk.first(), uk.last(), vk.first(), vk.last())
    else {
        return Err(SolidError::query(OP, QueryFailure::Defect { why: "a patch of the surface's Bézier decomposition has no knots, though the decomposition gives each patch the knots of its span" }));
    };
    Ok([u0, u1, v0, v1])
}

/// The rectangle in the surface's parameters of `part` (`[a0, a1, b0, b1]` of `[0, 1]^2`) of the
/// patch over `knots` (`[u0, u1, v0, v1]`).
pub fn rectangle([u0, u1, v0, v1]: [f64; 4], [a0, a1, b0, b1]: [f64; 4]) -> [f64; 4] {
    [
        u0 + a0 * (u1 - u0),
        u0 + a1 * (u1 - u0),
        v0 + b0 * (v1 - v0),
        v0 + b1 * (v1 - v0),
    ]
}
