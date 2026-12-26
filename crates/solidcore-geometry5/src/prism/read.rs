// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A curve read exactly in a plane: an edge's curve, over its interval and in the direction it
//! runs, as the lines, circular arcs and free-form segments it is in a frame's coordinates. The
//! S→B contract for exact classes (owner rule 13564): a line or arc is returned only when the
//! curve's net B is proved on it span by span, to the rounding of checking it.
//!
//! - **A line kind** is its label: its points at the interval's ends, at one level.
//! - **A curve with a net** (a spline, a conic): its Bézier spans (knot insertion of its net,
//!   exact up to rounding) mapped into the frame, each control point at the curve's level within
//!   the tolerance. A line is proposed by the ends and proved by every span: control points
//!   within the tolerance of the chord, and `W T' - T W'` positive (an oriented traversal, not a
//!   retracing); a rational piece whose control points leave the chord by more than the zone
//!   tolerance is the arc it is proved on, and the line only when it is no arc. A circle is
//!   proposed by the curve's label (a circle kind's centre and radius) or by three of its
//!   points, and proved by every span: the Bernstein coefficients of
//!   `x^2 + y^2 - r^2 w^2` within the rounding of computing them and the tolerance, the angular
//!   determinant of one sign, the span in one open half plane about the centre (split in halves
//!   up to twelve times where needed). Else the one span is the free-form segment it is (a
//!   conic, a Bézier), its ends the edge's; with `each_span`, a curve of several spans is read
//!   span by span.
//!
//! Not upstream: SolidCraft's planar prism boundary reading (`prism_curve.rs`), moved into the
//! kernel and read off the kernel's curves (docs/layers.md §1).
//!
//! References: Farin, *Curves and Surfaces for CAGD* (5th ed.), §5.2 (Bernstein products and
//! derivatives), §12 (rational curves); Piegl & Tiller, *The NURBS Book* (2nd ed.), A5.1 (knot
//! insertion), A5.6 (Bézier decomposition).
//!
//! Deviations: none (no upstream counterpart). No recursion.

#![allow(clippy::neg_cmp_op_on_partial_ord)]pub(crate) use ::solidcore_geometry4::prism::read::*;
 // NaN-refusing tests, kept as written

use crate::math::det;
use std::f64::consts::{PI, TAU};

use super::profile::{cross2, derivative, halves, point_of, product, Seg2, H2};
use super::profile::{height, to_local, MAX_BEZIER_DEGREE};
use crate::eval::Frame;
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{Point2, Vec2};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::{NOW, NOZ};
use crate::topology::edge;
use crate::topology::EdgeId;

pub const MAX_DEGREE: usize = 32;
/// Most control points one spline direction may carry.
pub const MAX_CONTROLS: usize = 131_072;
/// Nets with more controls than this were the largest the reader took before the control cap
/// rose. Their cost is charged per edge, as it always was; a bigger net is charged to the
/// body's net budget ([`NET_WORK`]) instead.
pub const SMALL_NET: usize = 4_096;
/// Units one visit of a control charges, when a big spline is merged after it is read, for each
/// distinct interior knot of the spline.
///
/// `merge_planar_joints` (run on the spline a whole edge or stretch is read as, in
/// `classify_pieces`) offers every distinct interior knot to `remove_joint_copies`, and each offer
/// works through the whole spline: it scans the knots, scans the controls for the tolerance
/// (interval arithmetic), runs the removal on a copy of the net, builds the stored candidate from
/// it, re-inserts the knot in interval arithmetic (a lower and an upper net of four coordinates)
/// and compares the nets control by control. A spline of `n` controls with `k` distinct interior
/// knots therefore costs `k n` control visits. A visit measured 60 to 87 ns for `n` of 5000 and
/// degrees 3 and 9 (19 ns for `n` of 2000 or degree 2; a degree 1 spline is not merged). A unit
/// of the reads below measured 8 to 17 ns for the read alone, and 47 ns with the classifying of
/// the spline that a sketch's outline does after each (1.8 s for 38 million units, nets of 9500
/// controls), so a visit is one unit, at the dear end: the budget bounds either spent alone at
/// about two seconds.
pub const JOINT_MERGE_UNITS: usize = 1;
/// Most `k n` control visits (see [`JOINT_MERGE_UNITS`]) the merges of one body's big splines may
/// make together: one spline of 5000 controls with 4996 distinct interior knots is 24,980,000.
///
/// The merge of a whole edge of 5000 controls and degree 3 took 1.5 s (60 ns a visit, in release
/// on a loaded host; 2.2 s at degree 9, 5000 controls), where 9500 controls took 6.3 s. A body's
/// merges are bounded at about that (25,000,000 visits), so an edge the merge read in a second or
/// two is still merged, and a larger one, or the next after the budget is spent, is kept as it
/// was read: the same curve on more controls, never a refusal.
pub const JOINT_MERGE_VISITS: usize = 5_000 * 5_000;
/// Work, in the units [`segment`] charges, that all the big nets (more than 4096 controls) read
/// for one body may cost together.
///
/// A net of `n` controls and degree `p` costs `n (p + 1) 2` units to cut: knot insertion runs
/// `p` times at each end of the interval, each pass copying the net. That is measured within
/// 25% of linear in the units (about 5 to 7 ns each, degree 2 and 16, `n` = 131072 on a
/// sub-interval: 4 ms for 786432 units, 29 ms for 4456448), so the reading of a net is a time
/// bound on a body, however many edges share one curve.
///
/// The least that part may be is what keeps a legal edge readable: the largest net the reader
/// takes is `MAX_CONTROLS` controls of `MAX_DEGREE`, 8650752 units. The drawing path reads an
/// edge twice (is it parallel to the view, then project it) from the one budget, so it is twice
/// that: 17301504 units.
///
/// A big spline is also merged once read (a whole edge, or a stretch of one), which costs `k n`
/// visits of [`JOINT_MERGE_UNITS`] each (`n` controls of the part, `k` its distinct interior
/// knots), charged from the same budget before the merge runs (whichever path reads it). That
/// part is [`JOINT_MERGE_VISITS`] visits at most, 25000000 units. The whole is 42301504 units:
/// two seconds or so of work for a body, at the rates above, however its edges and stretches
/// spend it.
pub const NET_WORK: usize =
    2 * MAX_CONTROLS * (MAX_DEGREE + 1) * 2 + JOINT_MERGE_UNITS * JOINT_MERGE_VISITS;
/// Most controls a whole edge's net may carry for a sketch workflow to read it: more cost
/// memory and time to scan before the budget can refuse them.
pub const WHOLE_EDGE_CONTROLS: usize = 9_500;
/// How far an arc read off a curve may end from the curve's end (mm): half the gap a profile
/// loop may have between its segments and still close.
const ARC_END_TOL: f64 = 5e-7;

/// One piece of an edge read exactly in a plane: a line, arc or single free-form segment, or a
/// free-form curve of several spans as the one B-spline it is ([`PlanarSpline`]).
#[derive(Clone, Debug, PartialEq)]
pub enum PlanarPiece {
    /// A segment.
    Seg(Seg2),
    /// A B-spline.
    Spline(PlanarSpline),
}

pub fn charge(work: &mut usize, n: usize) -> Option<()> {
    *work = work.checked_sub(n)?;
    Some(())
}

pub fn hp(c: crate::nurbs::math::CPoint) -> [f64; 4] {
    let w = if c.w == NOW { 1.0 } else { c.w };
    let z = if c.z == NOZ { 0.0 } else { c.z };
    // a non-rational point is stored unweighted
    if c.w == NOW {
        [c.x, c.y, z, 1.0]
    } else {
        [c.x, c.y, z, w]
    }
}

/// The spans in `frame`: `[x w, y w, w]` per control point (weights scaled to at most 1), and
/// the rounding error of reading them; with `h`, every control must lie at that level.
pub fn controls(
    spans: Vec<Vec<[f64; 4]>>,
    frame: &Frame,
    h: Option<f64>,
    tol: f64,
) -> Option<(Vec<Vec<H2>>, f64)> {
    if spans.is_empty() || spans.len() > 256 || spans.iter().map(Vec::len).sum::<usize>() > 8192 {
        return None;
    }
    let o = Vec3::new(frame.origin[0], frame.origin[1], frame.origin[2]);
    let mut error: f64 = 0.0;
    let mut out = Vec::new();
    for s in spans {
        if !(2..=MAX_DEGREE + 1).contains(&s.len()) {
            return None;
        }
        let max_w = s.iter().map(|p| p[3]).fold(0.0, f64::max);
        if !max_w.is_finite() || max_w <= 0.0 {
            return None;
        }
        let mut span = Vec::new();
        for p in s {
            if p[3] / max_w < 1e-12 {
                return None;
            }
            let v = Point3::new(p[0] / p[3], p[1] / p[3], p[2] / p[3]);
            let local = to_local(frame, v);
            let e = (v.x.abs() + v.y.abs() + v.z.abs() + o.length()) * f64::EPSILON * 256.0;
            if !(local.x.is_finite() && local.y.is_finite())
                || h.is_some_and(|h| (height(frame, v) - h).abs() + e > tol)
            {
                return None;
            }
            error = error.max(e);
            let w = p[3] / max_w;
            span.push([local.x * w, local.y * w, w]);
        }
        out.push(span);
    }
    (error < tol * 0.1).then_some((out, error))
}

/// `a b' - b a'` in Bernstein form, and a bound on its rounding.
fn determinant(a: &[f64], b: &[f64]) -> Option<(Vec<f64>, f64)> {
    let (ab, e1) = product(a, &derivative(b))?;
    let (ba, e2) = product(b, &derivative(a))?;
    let max = |v: &[f64]| v.iter().map(|x| x.abs()).fold(0.0, f64::max);
    let scale = max(a) * max(&derivative(b)) + max(b) * max(&derivative(a));
    #[allow(clippy::cast_precision_loss)]
    let error = scale * f64::EPSILON * 128.0 * (a.len() * a.len()) as f64 + e1 + e2;
    Some((ab.iter().zip(&ba).map(|(x, y)| x - y).collect(), error))
}

/// Whether the span `c` runs along the line from `a` to `b` within `tol`, forward all the way.
pub fn line_span(c: &[H2], a: Point2, b: Point2, tol: f64, error: f64) -> Option<()> {
    let d = b - a;
    let length = d.length();
    if length <= tol {
        return None;
    }
    let d = Vec2::new(d.x / length, d.y / length);
    let mut projected = Vec::new();
    let weights: Vec<f64> = c.iter().map(|p| p[2]).collect();
    for p in c {
        let v = point_of(*p) - a;
        let t = v.dot(d);
        if cross2(v, d).abs() + error > tol || t < -tol + error || t > length + tol - error {
            return None;
        }
        projected.push(t * p[2]);
    }
    // W T' - T W' > 0 proves the traversal oriented, not merely collinear
    let (der, mut err) = determinant(&weights, &projected)?;
    #[allow(clippy::cast_precision_loss)]
    let n2 = (c.len() * c.len()) as f64;
    err += error * n2 * 32.0;
    der.iter().all(|x| *x > err).then_some(())
}

/// The signed sweep of the span `c` about `center` on the circle of `radius`, proved: every
/// Bernstein coefficient of `x^2 + y^2 - r^2 w^2` within its rounding and the tolerance, the
/// angular determinant of one sign, the span in one open half plane about the centre; split in
/// halves (to depth twelve) where a radial or angular bound is not proved whole.
fn circle_span(
    c: &[H2],
    center: Point2,
    radius: f64,
    tol: f64,
    source_error: f64,
    refine: bool,
    work: &mut usize,
) -> Option<f64> {
    let mut total = 0.0_f64;
    let mut todo = vec![(c.to_vec(), 0u32)];
    while let Some((c, depth)) = todo.pop() {
        charge(work, c.len())?;
        let x: Vec<f64> = c.iter().map(|p| p[0] - center.x * p[2]).collect();
        let y: Vec<f64> = c.iter().map(|p| p[1] - center.y * p[2]).collect();
        let w: Vec<f64> = c.iter().map(|p| p[2]).collect();
        let min_w = w.iter().copied().fold(f64::INFINITY, f64::min);
        if min_w < 1e-12 {
            return None;
        }
        let (xx, ex) = product(&x, &x)?;
        let (yy, ey) = product(&y, &y)?;
        let (ww, ew) = product(&w, &w)?;
        let max = |v: &[f64]| v.iter().map(|x| x.abs()).fold(0.0, f64::max);
        let scale =
            det::powi(max(&x), 2) + det::powi(max(&y), 2) + radius * radius * det::powi(max(&w), 2);
        #[allow(clippy::cast_precision_loss)]
        let (n, n2) = (c.len() as f64, (c.len() * c.len()) as f64);
        let coordinate_error = source_error
            + (center.length() + radius) * f64::EPSILON * (f64::from(depth) + 1.0) * 128.0 * n;
        let roundoff = scale * f64::EPSILON * 256.0 * n2 + ex + ey + radius * radius * ew;
        let residual = xx
            .iter()
            .zip(&yy)
            .zip(&ww)
            .map(|((a, b), w)| (a + b - radius * radius * w).abs())
            .fold(0.0, f64::max);
        let radial_tol = tol - coordinate_error;
        if !(radial_tol > 0.0) {
            return None;
        }
        let radial =
            (residual + roundoff) / (min_w * min_w) <= radial_tol * (2.0 * radius - radial_tol);
        // A Bernstein hull can overestimate a marched rim's radial error. A boundary of a known
        // cylinder (`refine`) subdivides that bound like the angular one, never raising the
        // tolerance; every other reading keeps refusing as before.
        if !radial && !refine {
            return None;
        }
        let (angular, mut error) = determinant(&x, &y)?;
        let extent = x.iter().chain(&y).map(|v| v.abs()).fold(0.0, f64::max);
        error += coordinate_error * extent * n2 * 32.0;
        let positive = angular.iter().all(|v| *v > error);
        let negative = angular.iter().all(|v| *v < -error);
        let a = point_of(*c.first()?) - center;
        let b = point_of(*c.last()?) - center;
        let mid = a + b;
        // one open half plane and a derivative of one sign: no hidden turn
        let half_plane = mid.length() > radius * 1e-8
            && c.iter()
                .all(|p| (point_of(*p) - center).dot(mid) > coordinate_error * mid.length());
        if radial && (positive || negative) && half_plane {
            let sweep = det::atan2(cross2(a, b), a.dot(b));
            if !((positive && sweep > 0.0) || (negative && sweep < 0.0))
                || (total != 0.0 && total.signum() != sweep.signum())
            {
                return None;
            }
            total += sweep;
            continue;
        }
        if depth >= 12 {
            return None;
        }
        // the right half first off the stack after the left: sweeps add in order either way
        let (left, right) = halves(&c);
        todo.push((right, depth + 1));
        todo.push((left, depth + 1));
    }
    Some(total)
}

/// The spans (from `a` to `b`) as one circular arc about `center` of `radius`, when every span
/// is proved on it ([`circle_span`]) and turning one way; a whole turn as its two halves.
#[allow(clippy::too_many_arguments)]
pub fn arc(
    spans: &[Vec<H2>],
    center: Point2,
    radius: f64,
    a: Point2,
    b: Point2,
    tol: f64,
    error: f64,
    work: &mut usize,
    whole: bool,
    refine: bool,
) -> Option<Vec<Seg2>> {
    let mut sweep: f64 = 0.0;
    for span in spans {
        let ds = circle_span(span, center, radius, tol, error, refine, work)?;
        if sweep != 0.0 && sweep.signum() != ds.signum() {
            return None;
        }
        sweep += ds;
    }
    let ac = a - center;
    let start = det::atan2(ac.y, ac.x);
    let end = center + Vec2::new(det::cos(start + sweep), det::sin(start + sweep)) * radius;
    // the arc ends where the curve does, as closely as a profile loop must close
    if end.distance(b) + error > tol.min(ARC_END_TOL) {
        return None;
    }
    let angular_tol = tol / radius;
    if sweep.abs() > TAU + angular_tol || sweep.abs() < angular_tol {
        return None;
    }
    if a.distance(b) < tol {
        if (sweep.abs() - TAU).abs() > angular_tol {
            return None;
        }
        if whole {
            return Some(vec![Seg2::Arc {
                center,
                radius,
                start: principal(start),
                sweep: sweep.signum() * TAU,
            }]);
        }
        let h = sweep.signum() * PI;
        return Some(vec![
            Seg2::Arc {
                center,
                radius,
                start: principal(start),
                sweep: h,
            },
            Seg2::Arc {
                center,
                radius,
                start: principal(start + h),
                sweep: h,
            },
        ]);
    }
    Some(vec![Seg2::Arc {
        center,
        radius,
        start: principal(start),
        sweep,
    }])
}

/// The angle `a` in (-π, π]: unchanged when it is already (so an angle in range keeps its bits),
/// else turned by whole turns (`atan2` answers -π for a point on the negative x axis at y = -0,
/// and a whole turn's second half starts past π).
pub fn principal(a: f64) -> f64 {
    if a > -PI && a <= PI {
        return a;
    }
    let r = a.rem_euclid(TAU);
    if r > PI {
        r - TAU
    } else {
        r
    }
}

/// Several spans end to end from `a` to `b`, each the segment it is: a polynomial span along its
/// chord (within `bend_tol`) a line, the others as [`free_form`] reads them. Spans whose ends
/// meet are left out; each segment starts where the one before ended.
pub fn span_by_span(
    spans: &[Vec<H2>],
    a: Point2,
    b: Point2,
    tol: f64,
    bend_tol: f64,
) -> Option<Vec<Seg2>> {
    let spans: Vec<&Vec<H2>> = spans
        .iter()
        .filter(|s| {
            s.first()
                .zip(s.last())
                .is_some_and(|(p, q)| point_of(*p).distance(point_of(*q)) > tol)
        })
        .collect();
    if spans.len() < 2 {
        return None;
    }
    let mut out = Vec::new();
    let mut start = a;
    let count = spans.len();
    for (i, span) in spans.into_iter().enumerate() {
        let end = if i + 1 == count {
            b
        } else {
            point_of(*span.last()?)
        };
        let pts: Vec<Point2> = span.iter().map(|p| point_of(*p)).collect();
        let seg = match free_form(std::slice::from_ref(span), start, end, tol, bend_tol) {
            Some(mut s) => s.pop()?,
            None if span.iter().all(|p| (p[2] - 1.0).abs() <= 1e-12)
                && off_chord(&pts) <= bend_tol =>
            {
                Seg2::Line { a: start, b: end }
            }
            None => return None,
        };
        out.push(seg);
        start = end;
    }
    Some(out)
}

/// Whether any Bézier span of `spans` has weights differing by more than their rounding.
pub fn is_rational(spans: &[Vec<H2>]) -> bool {
    spans.iter().any(|s| {
        let (lo, hi) = s
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                (lo.min(p[2]), hi.max(p[2]))
            });
        hi - lo > lo.abs().max(hi.abs()) * f64::EPSILON * 64.0
    })
}

/// Whether a piece within the reading tolerance of the chord between its ends is read as the
/// arc it is proved on before that line: its Bézier `spans` (homogeneous, in the frame) are
/// rational (a circle's or a conic's: the weights of a span differ by more than their rounding)
/// and their control points leave the chord by more than `zone`, the zone tolerance an edge keeps
/// to its face. The piece lies in the hull of its control points, so only then can the line lie
/// farther than `zone` off it. Read as the line, a few hundredths of a millimetre of a circle made
/// a flat prism side 1e-5 off its cylinder.
#[must_use]
pub fn arc_before_line(spans: &[Vec<H2>], zone: f64) -> bool {
    let pts: Vec<Point2> = spans.iter().flatten().map(|p| point_of(*p)).collect();
    is_rational(spans) && off_chord(&pts) > zone
}

/// How far the points lie off the chord between the first and the last.
fn off_chord(pts: &[Point2]) -> f64 {
    let (Some(first), Some(last)) = (pts.first().copied(), pts.last().copied()) else {
        return f64::INFINITY;
    };
    let chord = last - first;
    let len = chord.length();
    if !(len > 0.0) {
        return f64::INFINITY;
    }
    pts.iter()
        .map(|p| cross2(chord, *p - first).abs())
        .fold(0.0, f64::max)
        / len
}

/// One Bézier span that is neither a line nor an arc, as the exact free-form segment it is (a
/// polynomial Bézier, a polynomial quadratic as the conic of weight 1, a conic), its ends `a` and
/// `b`. `None` for several spans, degrees past [`MAX_BEZIER_DEGREE`], rational spans other than
/// conics, and control polygons within `bend_tol` of their chord.
pub fn free_form(
    spans: &[Vec<H2>],
    a: Point2,
    b: Point2,
    tol: f64,
    bend_tol: f64,
) -> Option<Vec<Seg2>> {
    let [span] = spans else { return None };
    let pts: Vec<Point2> = span.iter().map(|p| point_of(*p)).collect();
    let (first, last) = (*pts.first()?, *pts.last()?);
    if first.distance(a) > tol
        || last.distance(b) > tol
        || first.distance(last) <= tol
        || !(off_chord(&pts) > bend_tol)
    {
        return None;
    }
    let rational = span.iter().any(|p| (p[2] - 1.0).abs() > 1e-12);
    let seg = match (pts.len(), rational) {
        (4, false) => Seg2::Cubic {
            p0: a,
            p1: *pts.get(1)?,
            p2: *pts.get(2)?,
            p3: b,
        },
        // a polynomial quadratic is the conic of weight 1, as a profile writes one (a font's
        // quadratic curves)
        (3, false) => Seg2::Conic {
            a,
            apex: *pts.get(1)?,
            b,
            w: 1.0,
        },
        (n, false) if (2..=MAX_BEZIER_DEGREE + 1).contains(&n) => {
            let mut p = [Vec2::ZERO; super::profile::MAX_BEZIER_CTRL];
            for (slot, q) in p.iter_mut().zip(&pts) {
                *slot = *q;
            }
            *p.first_mut()? = a;
            *p.get_mut(n - 1)? = b;
            Seg2::Bezier {
                n: u8::try_from(n - 1).ok()?,
                p,
            }
        }
        (3, true) => {
            // weights normalised to 1 at the ends: the middle one is the conic's
            let (w0, w1, w2) = (span.first()?[2], span.get(1)?[2], span.get(2)?[2]);
            let w = w1 / (w0 * w2).sqrt();
            if !(w.is_finite() && w > 1e-9) {
                return None;
            }
            Seg2::Conic {
                a,
                apex: *pts.get(1)?,
                b,
                w,
            }
        }
        _ => return None,
    };
    Some(vec![seg])
}
