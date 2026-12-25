// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p8` has in this crate, besides all that the crates below have under this name.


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

pub const OP_GCI: &str = "curve::curve::p8::Curve::global_curve_intersect";

/// `SM_BIG_ULONG`: no solution index yet.
pub const NO_INDEX: usize = usize::MAX;

/// The optional inputs of [`Curve::global_curve_intersect`].
#[derive(Debug, Clone, Copy)]
pub struct CurveIntersectOptions<O> {
    /// `bSkipGlobalCoincidenceCheck` (upstream default `FALSE`).
    pub skip_global_coincidence_check: bool,
    /// The handles of this curve and the other curve, named by the solutions. With
    /// these and [`CurveIntersectOptions::analytic_handles`] all `None` the solutions
    /// name no objects, but are merged and refined as upstream's (which always name
    /// the curves).
    pub handles: [Option<O>; 2],
    /// The handles of the analytic replacements the curve caches make of
    /// non-analytic curves (an `SmLine` of a straight B-spline), named by the
    /// solutions of their analytic intersection.
    pub analytic_handles: [Option<O>; 2],
}

impl<O> Default for CurveIntersectOptions<O> {
    fn default() -> Self {
        Self {
            skip_global_coincidence_check: false,
            handles: [None, None],
            analytic_handles: [None, None],
        }
    }
}

/// `SM_IS_BETWEEN(c, a, b)`: `c` strictly inside the open interval between `a` and
/// `b` shrunk by their scaled zero.
pub fn is_between(c: f64, a: f64, b: f64) -> bool {
    let z = scaled_zero2(&a, &b);
    ((a + z) < c && c < (b - z)) || ((b + z) < c && c < (a - z))
}

/// Solution `i` (a copy), `InvalidInput` past the size.
pub fn sol_at<O: SolutionObject>(sols: &SolutionArray<O>, i: usize) -> Result<Solution<O>> {
    sols.get_at(i)
}

/// Replaces solution `i`.
pub fn put_at<O: SolutionObject>(sols: &mut SolutionArray<O>, i: usize, s: &Solution<O>) -> Result<()> {
    sols.set_at(i, s)
}

/// Whether a range solution other than `ii` (and those in `gone`) overlaps the stretch of a
/// move of solution `ii`: its parameter interval on the end curve (parameter index `which`)
/// meets the open stretch `end_stretch`, or its interval on the drop curve (the other index)
/// meets `drop_stretch`. The open stretch is shrunk at both ends by their scaled zero, as
/// upstream's `SM_IS_BETWEEN`, so a range only touching the stretch's start or end (the same
/// parameter to the kernel's zero) does not overlap it. A NaN parameter overlaps (the move is
/// refused).
pub fn crosses_a_range<O: SolutionObject>(
    sols: &SolutionArray<O>,
    ii: usize,
    gone: &[usize],
    which: usize,
    end_stretch: [f64; 2],
    drop_stretch: [f64; 2],
) -> bool {
    let end_idx = which.min(1);
    let drop_idx = 1 - end_idx;
    // `[a, b]` meets the open stretch shrunk by its ends' scaled zero; a NaN meets
    // (`f64::min` and `max` would drop it)
    let meets = |[s, e]: [f64; 2], a: f64, b: f64| {
        if [s, e, a, b].iter().any(|v| v.is_nan()) {
            return true;
        }
        let z = scaled_zero2(&s, &e);
        let (lo, hi) = (s.min(e) + z, s.max(e) - z);
        let (a, b) = (a.min(b), a.max(b));
        !(b <= lo || a >= hi)
    };
    sols.as_slice().iter().enumerate().any(|(jj, o)| {
        if jj == ii || gone.contains(&jj) || o.solution_type != SolutionType::RangeOfValues {
            return false;
        }
        [(end_idx, end_stretch), (drop_idx, drop_stretch)]
            .into_iter()
            .any(|(i, stretch)| {
                let (Some(&a), Some(&b)) = (o.start.parameters.get(i), o.end.parameters.get(i))
                else {
                    return true;
                };
                meets(stretch, a, b)
            })
    })
}

/// `all` without the entries at `gone`, sorted on `key` (stable: entries with equal keys
/// keep their order; `f64::total_cmp`, so the order is total).
pub fn sorted_without<T: Copy>(all: &[T], gone: &[usize], key: impl Fn(&T) -> f64) -> Vec<T> {
    let mut order: Vec<T> = all
        .iter()
        .enumerate()
        .filter(|(i, _)| !gone.contains(i))
        .map(|(_, s)| *s)
        .collect();
    order.sort_by(|a, b| key(a).total_cmp(&key(b)));
    order
}

/// Most path pieces [`curves_stay_within`] bounds before it gives up (no certificate).
pub const PATH_PIECES: usize = 4096;

/// A point of the parameter path of [`curves_stay_within`]: the path fraction, the two
/// parameters, and bounds above and below on the exact distance of the curves there.
#[derive(Clone, Copy)]
pub struct PathNode {
    pub l: f64,
    pub t: [f64; 2],
    pub above: f64,
    pub below: f64,
}

/// The B-spline speed bound of [`Curve::speed_bound`]: `None` when evaluation past the
/// natural interval is enabled and `interval` leaves it (the curve is not clamped there).
pub fn b_spline_speed_bound(c: &BSplineCurve, interval: &Extent1d) -> Option<f64> {
    let cur = c.nurb_ref().ok()?;
    if c.is_out_of_bounds_enabled() {
        let (lo, hi) = cur.param_bounds();
        if !(lo <= interval.min() && interval.max() <= hi) {
            return None;
        }
    }
    crv_speed_bound(cur, interval)
}

/// Why a cache in this module's slots has a tree with a top node: the slots are crate
/// private and filled only by [`build_cache`], whose build sets the tree, with its top
/// node, whenever it succeeds.
const BUILT_CACHE_HAS_TREE: &str = "the curve's cache, filled only by build_cache, has a \
     tree with its top node: the build sets both whenever it succeeds";

/// The kernel's defect for a built cache without its tree or top node, with the `NER`
/// status upstream reports.
pub fn built_cache_defect() -> SolidError {
    Failure::new(
        OP_GCI,
        CurveFailure::Defect {
            why: BUILT_CACHE_HAS_TREE,
        },
    )
    .with_status(SM_ERR_NULL_POINTER)
    .into_error()
}

// ---- WR-647 contact certificates ---------------------------------------------------------

/// The most control points of one curve's stretch the WR-647 contact certificates take
/// (bounded work: the cone test runs over every pair and triple of their differences); a
/// stretch over more gets no certificate, and its ranges are kept.
pub const MAX_STRETCH_POINTS: usize = 16;

/// `a > b`, false for a NaN.
pub fn above(a: f64, b: f64) -> bool {
    a.partial_cmp(&b) == Some(core::cmp::Ordering::Greater)
}

/// One generator of a cone of derivative directions: a vector and a bound on the
/// distance of the computed vector from an exact generator.
#[derive(Clone, Copy)]
pub struct ConeGenerator {
    pub v: Vec3,
    pub err: f64,
}

/// Whether the vectors lie in an open half-space through the origin: some `n` with
/// `n . v > 0` for each, the rounding of each vector and of the dot product counted
/// (`γ_3 |n| |v|`, Cauchy-Schwarz). The candidate normals are those of the least cap of
/// directions holding them all (its centre lies on the bisector of two of them or is
/// equally far from three), which is a separating `n` whenever one exists.
pub fn in_open_half_space(gens: &[ConeGenerator]) -> bool {
    let mut units = Vec::new();
    for g in gens {
        let length = g.v.length();
        if !above(length, g.err) {
            return false;
        }
        units.push(g.v * (1.0 / length));
    }
    let holds = |n: Vec3| {
        let size = n.length();
        gens.iter()
            .all(|g| n.dot(g.v) > size * (g.err + gamma(3) * g.v.length()) * (1.0 + gamma(16)))
    };
    for (i, &a) in units.iter().enumerate() {
        for &b in units.iter().skip(i) {
            if holds(a + b) {
                return true;
            }
        }
    }
    for (i, &a) in units.iter().enumerate() {
        for (j, &b) in units.iter().enumerate().skip(i + 1) {
            for &c in units.iter().skip(j + 1) {
                let n = (a - b).cross(a - c);
                if holds(n) || holds(-n) {
                    return true;
                }
            }
        }
    }
    false
}

/// The Bezier coefficients of `w² G` over a piece (degree `2 p`, from the homogeneous
/// Bezier points of degree `p` by the product of Bernstein polynomials), each with an
/// error bound.
pub fn conic_coefficients(
    forms: (Vec3, Vec3, Vec3),
    piece: &[(Vec3, f64, f64, f64)],
) -> Option<Vec<(f64, f64)>> {
    let (c, x, y) = forms;
    let (sx, sy, sc) = (x.length(), y.length(), c.length());
    // l1, l2, l3 of each point, and their errors
    let mut forms_at = Vec::new();
    for &(xw, w, ex, ew) in piece {
        let d = xw - c * w;
        let size = xw.length() + sc * w;
        let err_d = ex + sc * ew + 2.0 * gamma(2) * size;
        let grow = 1.0 + gamma(4);
        let l1 = (d.dot(x), (sx * err_d + gamma(3) * sx * d.length()) * grow);
        let l2 = (d.dot(y), (sy * err_d + gamma(3) * sy * d.length()) * grow);
        forms_at.push([l1, l2, (w, ew)]);
    }
    let p = piece.len().checked_sub(1)?;
    let binomial = |n: usize, r: usize| -> f64 {
        let mut b = 1.0;
        for i in 0..r {
            #[allow(clippy::cast_precision_loss)]
            let step = (n - i) as f64 / (i + 1) as f64;
            b *= step;
        }
        b
    };
    let mut out = Vec::new();
    for kk in 0..=2 * p {
        let (mut value, mut err) = (0.0, 0.0);
        let whole = binomial(2 * p, kk);
        for i in kk.saturating_sub(p)..=kk.min(p) {
            let j = kk - i;
            let (Some(a), Some(b)) = (forms_at.get(i), forms_at.get(j)) else {
                return None;
            };
            let weight = binomial(p, i) * binomial(p, j) / whole;
            let mut term = 0.0;
            let mut term_err = 0.0;
            let mut size = 0.0;
            for (f, sign) in [(0, 1.0), (1, 1.0), (2, -1.0)] {
                let (Some(&(u, eu)), Some(&(v, ev))) = (a.get(f), b.get(f)) else {
                    return None;
                };
                term += sign * u * v;
                term_err += u.abs() * ev + v.abs() * eu + eu * ev;
                size += u.abs() * v.abs();
            }
            value += weight * term;
            err += weight * (term_err + gamma(4) * size);
        }
        // the weights (exact up to a few roundings each) and the sum
        let size: f64 = value.abs() + err;
        out.push((
            value,
            (err + gamma(4 * p + 8) * size * 4.0) * (1.0 + gamma(4)),
        ));
    }
    Some(out)
}

/// The homogeneous Bezier points `(x w, w, error of x w, error of w)` of a piece.
pub type HomogeneousPiece = Vec<(Vec3, f64, f64, f64)>;

/// A piece of a curve over a parameter interval inside one span: its Bezier points
/// (Euclidean, each with an error bound), from the blossom of the span.
pub struct BezierPiece {
    pub points: Vec<(Vec3, f64)>,
}

/// The interval of `dir . x` over a piece (its hull: the curve lies in the convex hull of
/// its Bezier points), every rounding counted.
pub fn piece_extent(piece: &BezierPiece, dir: Vec3) -> (f64, f64) {
    let size = dir.length();
    let mut range = (f64::INFINITY, f64::NEG_INFINITY);
    for &(q, err) in &piece.points {
        let value = dir.dot(q);
        let slack = (size * err + gamma(3) * size * q.length()) * (1.0 + gamma(4));
        range = (min2(range.0, value - slack), max2(range.1, value + slack));
    }
    range
}

/// The most pieces each curve's stretch is cut into by [`conic_parts`] (bounded work).
pub const MAX_SLOPE_PIECES: usize = 64;

/// The most piece pairs [`subdivision_parts`] keeps at one level, and the most levels.
pub const MAX_SURVIVING_PAIRS: usize = 4096;
/// See [`MAX_SURVIVING_PAIRS`].
pub const MAX_SUBDIVISION_LEVELS: usize = 24;

/// A piece of a stretch in [`subdivision_parts`]: its span and its interval in that span.
pub type PieceSpan = (usize, f64, f64);

/// The value at `x` of the scalar B-spline of degree `p` on `knots` with coefficients
/// `coef` (each `(value, error)`), by de Boor's recursion in span `span`
/// (`knots[span] <= x <= knots[span + 1]`), and a bound on its error: each level is a
/// convex combination (`alpha` in `[0, 1]`), which adds at most `4 γ_3` of the largest
/// magnitude `M` (the rounded `alpha` and the two products and the sum) and keeps the
/// input errors' bound (`|1 - alpha| + |alpha| = 1`, up to the same rounding).
pub fn de_boor(
    knots: &[f64],
    p: usize,
    coef: &[(f64, f64)],
    span: usize,
    x: f64,
) -> Option<(f64, f64)> {
    let first = span.checked_sub(p)?;
    let used = coef.get(first..=span)?;
    let mut d: Vec<f64> = used.iter().map(|c| c.0).collect();
    let size = used.iter().map(|c| c.0.abs() + c.1).fold(0.0, max2);
    let input = used.iter().map(|c| c.1).fold(0.0, max2);
    for r in 1..=p {
        for j in (r..=p).rev() {
            let i = first + j;
            let (lo, hi) = (*knots.get(i)?, *knots.get(i + p + 1 - r)?);
            let alpha = (x - lo) / (hi - lo);
            let value = (1.0 - alpha) * *d.get(j - 1)? + alpha * *d.get(j)?;
            *d.get_mut(j)? = value;
        }
    }
    #[allow(clippy::cast_precision_loss)]
    let levels = p as f64;
    let err = (input + 4.0 * levels * gamma(4) * size) * (1.0 + gamma(4 * p + 4));
    Some((*d.get(p)?, err))
}

/// Scalar B-spline or Bezier coefficients, each `(value, error)`.
pub type Coefficients = Vec<(f64, f64)>;

/// The `f64` of a small count (a degree).
#[allow(clippy::cast_precision_loss)]
pub fn int_to_f64(n: usize) -> f64 {
    n as f64
}

/// The coefficient `scale (a[i + 1] - a[i]) / gap` of a B-spline's derivative and its
/// error (0 where the basis has no support, `gap <= 0`).
pub fn coefficient_difference(a: &[(f64, f64)], i: usize, scale: f64, gap: f64) -> Option<(f64, f64)> {
    let (&(a0, e0), &(a1, e1)) = (a.get(i)?, a.get(i + 1)?);
    if gap <= 0.0 {
        return Some((0.0, 0.0));
    }
    let value = scale * (a1 - a0) / gap;
    let e = (scale * (e0 + e1) / gap + 2.0 * gamma(4) * scale * (a0.abs() + a1.abs()) / gap)
        * (1.0 + gamma(4));
    Some((value, e))
}
