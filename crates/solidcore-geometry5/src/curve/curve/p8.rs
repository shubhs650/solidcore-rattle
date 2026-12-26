// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p8` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p8::*;

use crate::curve::curve::p2::at;
use crate::error::curve::CurveFailure;
use crate::error::{native_failure, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolveRequest;
use crate::geom::global_solver::SolverOperation;
use crate::geom::global_solver::MAX_SOLVER_TREES;
use crate::geom::solution_array::{
    OperandObject, Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_parallel, are_same, scaled_zero2, ScaledZero};
use crate::geom::tree::Tree;
use crate::geom::vector3d::Vec3;
use crate::math::{max2, min2, min4, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, ProjectionType};
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{gamma, NOZ};
use crate::nurbs::nurbs_crv::{crv_accel_bound, crv_point_error, crv_speed_bound};
use crate::profile::profile_scope;

/// A curve over a stretch written as a B-spline (WR-647 certificates): knots, degree and
/// homogeneous control points `(x w, w)` (`w = 1` without weights), each with a bound on
/// the distance of its computed `x w` from the exact one. With exact arithmetic the curve
/// over the stretch IS this B-spline: a B-spline kind is its own NURB (the spans meeting
/// the stretch, by local support), a line or a Hermite cubic is a polynomial written in
/// Bernstein form, a parallel projection an affine map of the control points.
pub struct StretchSpline {
    pub knots: Vec<f64>,
    pub degree: usize,
    /// `(x w, w, error of x w)`.
    pub points: Vec<(Vec3, f64, f64)>,
    pub rational: bool,
}

impl StretchSpline {

    /// The spans of a NURB meeting `[lo, hi]`, with the control points and knots they use.
    pub fn of_nurb(nurb: &NurbCurve, lo: f64, hi: f64, most: usize) -> Option<Self> {
        let p = nurb.degree();
        let (cpts, knots) = (nurb.cpts(), nurb.knots());
        let n = cpts.len().checked_sub(1)?;
        if p == 0 || knots.len() != n + p + 2 {
            return None;
        }
        if !knots
            .windows(2)
            .all(|w| matches!(w, [a, b] if a.is_finite() && a <= b))
        {
            return None;
        }
        if !(*knots.get(p)? <= lo && hi <= *knots.get(n + 1)?) {
            return None;
        }
        let meets = |j: usize| -> bool {
            matches!(
                (knots.get(j), knots.get(j + 1)),
                (Some(&a), Some(&b)) if a < b && a <= hi && lo <= b
            )
        };
        let first = (p..=n).find(|&j| meets(j))?;
        let last = (p..=n).rev().find(|&j| meets(j))?;
        if last + 1 - first + p > most {
            return None;
        }
        let rational = nurb.is_rational();
        let mut points = Vec::new();
        for cp in cpts.get(first - p..=last)? {
            if cp.z == NOZ {
                return None;
            }
            let w = if rational { cp.w } else { 1.0 };
            points.push((Vec3::new(cp.x, cp.y, cp.z), w, 0.0));
        }
        Some(Self {
            knots: knots.get(first - p..=last + p + 1)?.to_vec(),
            degree: p,
            points,
            rational,
        })
    }

    /// The spans `j` (`knots[j] < knots[j + 1]`) meeting `[lo, hi]`.
    pub fn spans(&self, lo: f64, hi: f64) -> Vec<usize> {
        let p = self.degree;
        (p..self.points.len())
            .filter(|&j| {
                matches!(
                    (self.knots.get(j), self.knots.get(j + 1)),
                    (Some(&a), Some(&b)) if a < b && a <= hi && lo <= b
                )
            })
            .collect()
    }

    /// The point `i` (`x w / w`) and a bound on its error.
    pub fn point(&self, i: usize) -> Option<(Vec3, f64)> {
        let &(x, w, err) = self.points.get(i)?;
        if self.rational {
            let p = x * (1.0 / w);
            Some((
                p,
                (err / w) * (1.0 + gamma(2)) + 2.0 * gamma(2) * p.length(),
            ))
        } else {
            Some((x, err))
        }
    }

    /// Generators of a convex cone holding every first derivative over `[lo, hi]`: the
    /// differences of consecutive control points of the spans meeting it (the derivative
    /// over span `j` is a combination with non-negative coefficients of `P[i + 1] - P[i]`,
    /// `j - p <= i < j`, those whose basis has a positive support). With weights, only
    /// for degrees up to 2: a rational quadratic span with positive weights is a conic arc
    /// whose derivative is a non-negative combination of its two legs (`2 w0 w1 (1 - t)²
    /// (Q1 - Q0) + 2 w0 w2 t (1 - t) (Q2 - Q0) + 2 w1 w2 t² (Q2 - Q1)` over `w²`, and the
    /// legs of its Bezier form lie along these differences). `None` past that.
    pub fn derivative_cone(&self, lo: f64, hi: f64) -> Option<Vec<ConeGenerator>> {
        let p = self.degree;
        if self.rational && p > 2 {
            return None;
        }
        let mut used: Vec<usize> = Vec::new();
        for j in self.spans(lo, hi) {
            for i in j - p..j {
                let support = match (self.knots.get(i + 1), self.knots.get(i + p + 1)) {
                    (Some(&a), Some(&b)) => a < b,
                    _ => false,
                };
                if support && !used.contains(&i) {
                    used.push(i);
                }
            }
        }
        let mut gens = Vec::new();
        for i in used {
            let ((a, ea), (b, eb)) = (self.point(i)?, self.point(i + 1)?);
            let v = b - a;
            let err = ea + eb + 2.0 * gamma(1) * v.length();
            if v == Vec3::ZERO && err == 0.0 {
                continue;
            }
            gens.push(ConeGenerator { v, err });
        }
        (!gens.is_empty()).then_some(gens)
    }
}

impl StretchSpline {
    /// The blossom `f(args)` of span `span` (`args` in `[knots[span], knots[span + 1]]`):
    /// de Boor's recursion with the argument of each level, convex combinations, in
    /// homogeneous form; `(x w, w, error of x w, error of w)`.
    fn blossom(&self, span: usize, args: &[f64]) -> Option<(Vec3, f64, f64, f64)> {
        let p = self.degree;
        let first = span.checked_sub(p)?;
        let used = self.points.get(first..=span)?;
        let mut x: Vec<Vec3> = used.iter().map(|c| c.0).collect();
        let mut w: Vec<f64> = used.iter().map(|c| c.1).collect();
        let size = used.iter().map(|c| c.0.length() + c.2).fold(0.0, max2);
        let w_size = used.iter().map(|c| c.1).fold(0.0, max2);
        let input = used.iter().map(|c| c.2).fold(0.0, max2);
        for r in 1..=p {
            let arg = *args.get(r - 1)?;
            for j in (r..=p).rev() {
                let i = first + j;
                let (lo, hi) = (*self.knots.get(i)?, *self.knots.get(i + p + 1 - r)?);
                let alpha = (arg - lo) / (hi - lo);
                if !(0.0..=1.0).contains(&alpha) {
                    return None;
                }
                let xv = *x.get(j - 1)? * (1.0 - alpha) + *x.get(j)? * alpha;
                *x.get_mut(j)? = xv;
                if self.rational {
                    let wv = (1.0 - alpha) * *w.get(j - 1)? + alpha * *w.get(j)?;
                    *w.get_mut(j)? = wv;
                }
            }
        }
        #[allow(clippy::cast_precision_loss)]
        let levels = p as f64;
        let grow = 1.0 + gamma(4 * p + 4);
        // each coordinate as in [`de_boor`], the vector's error within twice the largest
        let err_x = 2.0 * (input + 4.0 * levels * gamma(4) * size) * grow;
        let err_w = if self.rational {
            4.0 * levels * gamma(4) * w_size * grow
        } else {
            0.0
        };
        Some((*x.get(p)?, *w.get(p)?, err_x, err_w))
    }

    /// The Bezier points of the curve over `[t0, t1]` inside span `span` (blossom values
    /// `f(t0^(p - r), t1^r)`), Euclidean, each with an error bound; `None` for a weight
    /// not above its error.
    pub fn piece(&self, span: usize, t0: f64, t1: f64) -> Option<BezierPiece> {
        let mut points = Vec::new();
        for (x, w, ex, ew) in self.homogeneous_piece(span, t0, t1)? {
            if self.rational {
                if !above(w, ew) {
                    return None;
                }
                let point = x * (1.0 / w);
                let err = (ex + point.length() * ew) / (w - ew) * (1.0 + gamma(4))
                    + 2.0 * gamma(2) * point.length();
                points.push((point, err));
            } else {
                points.push((x, ex));
            }
        }
        Some(BezierPiece { points })
    }

    /// The homogeneous Bezier points `(x w, w, error of x w, error of w)` of the curve over
    /// `[t0, t1]` inside span `span` (blossom values `f(t0^(p - r), t1^r)`).
    fn homogeneous_piece(&self, span: usize, t0: f64, t1: f64) -> Option<HomogeneousPiece> {
        let p = self.degree;
        (0..=p)
            .map(|r| {
                let args: Vec<f64> = (0..p).map(|i| if i < p - r { t0 } else { t1 }).collect();
                self.blossom(span, &args)
            })
            .collect()
    }

    /// The stretch `[lo, hi]` cut at the knots and each span's part into `m` equal pieces.
    fn pieces(&self, lo: f64, hi: f64, m: usize) -> Option<Vec<BezierPiece>> {
        self.cut(lo, hi, m, Self::piece)
    }

    /// [`StretchSpline::pieces`] in homogeneous form.
    pub fn homogeneous_pieces(&self, lo: f64, hi: f64, m: usize) -> Option<Vec<HomogeneousPiece>> {
        self.cut(lo, hi, m, Self::homogeneous_piece)
    }

    /// `make` over the stretch `[lo, hi]` cut at the knots and each span's part into `m`
    /// equal pieces.
    fn cut<T>(
        &self,
        lo: f64,
        hi: f64,
        m: usize,
        make: impl Fn(&Self, usize, f64, f64) -> Option<T>,
    ) -> Option<Vec<T>> {
        let mut out = Vec::new();
        #[allow(clippy::cast_precision_loss)]
        let mf = m as f64;
        for j in self.spans(lo, hi) {
            let (a, b) = (
                max2(lo, *self.knots.get(j)?),
                min2(hi, *self.knots.get(j + 1)?),
            );
            if a > b {
                continue;
            }
            let at = |i: usize| -> f64 {
                #[allow(clippy::cast_precision_loss)]
                let f = i as f64 / mf;
                if i == m {
                    b
                } else {
                    min2(b, a + (b - a) * f)
                }
            };
            for i in 0..m {
                out.push(make(self, j, at(i), at(i + 1))?);
            }
        }
        (!out.is_empty()).then_some(out)
    }
}

/// The generators of the cone of first derivatives of a stretch from the legs of its
/// Bezier pieces (each span's part of `[lo, hi]`), as [`StretchSpline::derivative_cone`]
/// but of the stretch alone.
fn stretch_cone(s: &StretchSpline, lo: f64, hi: f64) -> Option<Vec<ConeGenerator>> {
    if s.rational && s.degree > 2 {
        return None;
    }
    let mut gens = Vec::new();
    for piece in s.pieces(lo, hi, 1)? {
        for pair in piece.points.windows(2) {
            let [(a, ea), (b, eb)] = pair else {
                return None;
            };
            let v = *b - *a;
            let err = ea + eb + 2.0 * gamma(1) * v.length();
            if v == Vec3::ZERO && err == 0.0 {
                continue;
            }
            gens.push(ConeGenerator { v, err });
        }
    }
    (!gens.is_empty()).then_some(gens)
}

/// Whether the cones of derivative directions of `a` over `[a.0, a.1]` and `b` over `[b.0,
/// b.1]` part (as in [`curves_meet_at_most_once`]).
pub fn cones_part(sa: &StretchSpline, a: (f64, f64), sb: &StretchSpline, b: (f64, f64)) -> bool {
    let (Some(ka), Some(kb)) = (stretch_cone(sa, a.0, a.1), stretch_cone(sb, b.0, b.1)) else {
        return false;
    };
    let with = |sign: f64| -> Vec<ConeGenerator> {
        ka.iter()
            .copied()
            .chain(kb.iter().map(|g| ConeGenerator {
                v: g.v * sign,
                err: g.err,
            }))
            .collect()
    };
    in_open_half_space(&with(-1.0)) && in_open_half_space(&with(1.0))
}

/// For [`touch_is_alone`]: a bound on the speed `|c'(u)|` of `spline` over its knots, a
/// bound on `|c(u)|` (each coordinate) and the largest weight, or `None` (a weight not
/// positive, or not finite). With `X = x w` the homogeneous points, `c = X / w` and
/// `c' = (X' - c w') / w`: `X'` and `w'` are B-splines with the coefficients
/// `p (a[i + 1] - a[i]) / (U[i + p + 1] - U[i + 1])`, so each is at most its largest
/// coefficient; `c` lies in the
/// convex hull of the points `X_i / w_i` (positive weights), and `w` is at least the least
/// weight. A curve without weights has `w = 1`, `w' = 0`.
pub fn curve_speed_bound(spline: &StretchSpline) -> Option<(f64, f64, f64)> {
    let p = spline.degree;
    let pf = int_to_f64(p);
    let knots = &spline.knots;
    let weight = |w: f64| if spline.rational { w } else { 1.0 };
    let (mut x_speed, mut w_speed, mut size, mut length): (f64, f64, f64, f64) =
        (0.0, 0.0, 0.0, 0.0);
    let (mut w_min, mut w_max) = (f64::INFINITY, 0.0_f64);
    for i in 0..spline.points.len() {
        let &(x, w, err) = spline.points.get(i)?;
        let w = weight(w);
        let (point, err_point) = spline.point(i)?;
        size = max2(size, point.max_dimension() + err_point);
        length = max2(length, point.length() + err_point);
        w_min = min2(w_min, w);
        w_max = max2(w_max, w);
        let (Some(&(y, wy, err_y)), Some(&u1), Some(&u2)) = (
            spline.points.get(i + 1),
            knots.get(i + 1),
            knots.get(i + p + 1),
        ) else {
            continue;
        };
        if u2 > u1 {
            x_speed = max2(x_speed, ((y - x).length() + err + err_y) * pf / (u2 - u1));
            w_speed = max2(w_speed, (weight(wy) - w).abs() * pf / (u2 - u1));
        }
    }
    if !(w_min > 0.0 && w_min.is_finite() && w_max.is_finite()) {
        return None;
    }
    // each coefficient bound takes about 9 roundings (the length, two error adds, the
    // product, the knot difference and the quotient) and the sum, product and quotient
    // here 4 more
    let speed = (x_speed + length * w_speed) / w_min * (1.0 + gamma(16));
    (speed.is_finite() && size.is_finite()).then_some((speed, size, w_max))
}

/// For [`touch_is_alone`]: the signed offset `g(u) = n . (x(u) - w(u) q)` of `spline` across
/// the line `q + s v` (computed `q` exact, `v` within `err_v`) along the unit normal `n`, as
/// the scalar B-spline coefficients of `g` and of its derivative (each `(value, error)`),
/// and `eps`, the most `|g|` can be where the curve meets the line: there `c(u) = q + s v`,
/// so `|f| <= |s| |n . v|` (`n` a rounded normal to `v`; `|s v|` bounded by the control
/// points' distances from `q`) and `|g| <= eps`.
pub fn line_offsets(
    spline: &StretchSpline,
    q: &Vec3,
    err_q: f64,
    v: Vec3,
    err_v: f64,
    n: Vec3,
) -> Option<(Coefficients, Coefficients, f64)> {
    let p = spline.degree;
    let knots = &spline.knots;
    let n_length = n.length();
    // g's coefficients n . (x w - w q), and the distance of the control points from q
    let mut coef = Vec::new();
    let mut reach: f64 = 0.0;
    let mut w_max: f64 = 0.0;
    for i in 0..spline.points.len() {
        let &(x, w, err) = spline.points.get(i)?;
        // componentwise: each coordinate of x - q w within gamma_2 of its size, the dot
        // product within gamma_3 of the sum of its terms' sizes
        let d = x - *q * w;
        let comp = |nc: f64, xc: f64, qc: f64, dc: f64| {
            nc.abs() * (gamma(2) * (xc.abs() + qc.abs() * w) + gamma(3) * dc.abs())
        };
        let rounding =
            comp(n.x, x.x, q.x, d.x) + comp(n.y, x.y, q.y, d.y) + comp(n.z, x.z, q.z, d.z);
        let value = n.dot(d);
        let e = (n_length * err + rounding) * (1.0 + gamma(8));
        coef.push((value, e));
        let (point, err_point) = spline.point(i)?;
        reach = max2(reach, (point - *q).length() + err_point);
        w_max = max2(w_max, w);
    }
    // the derivative's coefficients p (a[i + 1] - a[i]) / (U[i + p + 1] - U[i + 1]) (degree
    // p - 1 on the knots without their first and last)
    let pf = int_to_f64(p);
    let mut slope = Vec::new();
    for i in 0..coef.len().saturating_sub(1) {
        let (&u1, &u2) = (knots.get(i + 1)?, knots.get(i + p + 1)?);
        slope.push(coefficient_difference(&coef, i, pf, u2 - u1)?);
    }
    // eps: |n . v| for the exact v and unit n, at most what the computed one gives plus
    // its rounding, over |v| (less its error)
    let terms = (n.x * v.x).abs() + (n.y * v.y).abs() + (n.z * v.z).abs();
    let n_dot_v = (n.dot(v).abs() + gamma(3) * terms + n_length * err_v) / (v.length() - err_v)
        * (1.0 + gamma(4));
    let eps = (n_length * err_q + (reach + err_q) * n_dot_v) * w_max * (1.0 + gamma(8));
    Some((coef, slope, eps))
}
