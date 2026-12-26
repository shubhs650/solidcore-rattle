// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::read` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_geometry4::prism::read::*;
pub(crate) use ::solidcore_geometry5::prism::read::*;
pub(crate) use ::solidcore_geometry6::prism::read::*;
use crate::methods::*;
 // NaN-refusing tests, kept as written

use crate::math::det;
use std::f64::consts::{PI, TAU};

use super::profile::{cross2, derivative, halves, point_of, product, Seg2, H2};
use super::profile::{height, to_local, MAX_BEZIER_DEGREE};
use crate::curve::curve::{Curve, CurveKind};
use crate::eval::Frame;
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec2};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::{NOW, NOZ};
use crate::topology::{edge, Brep, EdgeId};

/// The net's clamped segment over the run's interval (knot insertion), in the curve's own
/// direction: its degree, knots and homogeneous control points.
///
/// A net of at most [`SMALL_NET`] controls is charged to `work`; a bigger one is charged its cost
/// to `nets`, which a body shares among its edges, and not to `work`.
fn segment(
    run: &Run,
    work: &mut usize,
    nets: &mut usize,
) -> Option<(usize, Vec<f64>, Vec<[f64; 4]>)> {
    let nurb = net(run.curve)?.nurb.as_ref()?;
    let (degree, n) = (nurb.degree(), nurb.cpts().len());
    if !(1..=MAX_DEGREE).contains(&degree)
        || n > MAX_CONTROLS
        || nurb.knots().len() > crate::eval::MAX_EVAL_KNOTS
    {
        return None;
    }
    let sized = n.checked_mul(degree.checked_add(1)?)?.checked_mul(2)?;
    charge(if n <= SMALL_NET { work } else { nets }, sized)?;
    let (u0, u1) = nurb.param_bounds();
    let (t0, t1) = (run.interval.min(), run.interval.max());
    if !(t0 < t1 && t0 >= u0 && t1 <= u1) {
        return None;
    }
    let controls: Vec<_> = nurb.cpts().iter().map(|c| hp(*c)).collect();
    let (knots, pts) =
        crate::curve::spline_projection::segment(degree, nurb.knots(), &controls, t0, t1).ok()?;
    if pts.len() > MAX_CONTROLS {
        return None;
    }
    Some((degree, knots, pts))
}

/// The run's Bézier spans, homogeneous, in the direction it runs.
fn spans_of(run: &Run, work: &mut usize) -> Option<Vec<Vec<[f64; 4]>>> {
    let nurb = net(run.curve)?.nurb.as_ref()?;
    charge(
        work,
        nurb.cpts()
            .len()
            .checked_mul(nurb.knots().len())?
            .checked_mul(nurb.degree() + 1)?,
    )?;
    // The charge above is far past any budget a net of more than `SMALL_NET` controls could
    // pay, so such a net is refused here as it always was; it has no net budget to draw on.
    let (degree, knots, ctrl) = segment(run, work, &mut 0)?;
    let spans = crate::curve::spline_projection::bezier_spans(degree, &knots, &ctrl).ok()?;
    Some(if run.forward {
        spans
    } else {
        spans
            .into_iter()
            .rev()
            .map(|s| s.into_iter().rev().collect())
            .collect()
    })
}

/// The run read in `frame` exactly, as lines, circular arcs and free-form segments (each
/// free-form curve one segment); with `each_span`, a curve of several Bézier spans that is no
/// line or arc as one segment per span. `None` when it does not lie in a plane parallel to the
/// frame within `tol`, is not read exactly, is not finite, or goes over the `work` budget.
#[must_use]
pub fn planar_pieces(
    k: &Kernel,
    run: &Run,
    frame: &Frame,
    tol: f64,
    work: &mut usize,
    each_span: bool,
) -> Option<Vec<Seg2>> {
    read_pieces(k, run, frame, tol, work, each_span, false)
}

/// A line kind no longer than `tol`, which [`planar_pieces`] refuses, read as the line between
/// its ends: a sheet whose strip is no wider than the tolerance has one across the strip's end
/// (SolidCraft #24489). `None` for any other run, one whose ends are not its vertices within
/// `tol` or not at one level within it, or one whose ends are one point to rounding.
#[must_use]
pub fn short_line(k: &Kernel, run: &Run, frame: &Frame, tol: f64) -> Option<Seg2> {
    let line = matches!(run.curve.kind(), CurveKind::Line(_));
    if !(line && tol.is_finite() && tol > 0.0) {
        return None;
    }
    let (ts, te) = run.ends_along();
    if !(ts.is_finite() && te.is_finite() && run.interval.min() < run.interval.max()) {
        return None;
    }
    let (a3, b3) = (
        run.curve.evaluate_point(k, ts).ok()?,
        run.curve.evaluate_point(k, te).ok()?,
    );
    let finite = |p: Point3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    if !finite(a3)
        || !finite(b3)
        || a3.distance(run.ends[0]) > tol
        || b3.distance(run.ends[1]) > tol
    {
        return None;
    }
    let (a, b) = (to_local(frame, a3), to_local(frame, b3));
    let o = Vec3::new(frame.origin[0], frame.origin[1], frame.origin[2]);
    let error = (a3.length() + b3.length() + o.length()) * f64::EPSILON * 256.0;
    (error < tol * 0.1
        && a.distance(b) > error
        && a.distance(b) <= tol
        && (height(frame, a3) - height(frame, b3)).abs() + error <= tol)
        .then_some(Seg2::Line { a, b })
}

fn read_pieces(
    k: &Kernel,
    run: &Run,
    frame: &Frame,
    tol: f64,
    work: &mut usize,
    each_span: bool,
    whole: bool,
) -> Option<Vec<Seg2>> {
    if !(tol.is_finite() && tol > 0.0) {
        return None;
    }
    charge(work, 1)?;
    let (ts, te) = run.ends_along();
    if !(ts.is_finite() && te.is_finite() && run.interval.min() < run.interval.max()) {
        return None;
    }
    let (a3, b3) = (
        run.curve.evaluate_point(k, ts).ok()?,
        run.curve.evaluate_point(k, te).ok()?,
    );
    let (a, b) = (to_local(frame, a3), to_local(frame, b3));
    let finite = |p: Point3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    if !finite(a3)
        || !finite(b3)
        || a3.distance(run.ends[0]) > tol
        || b3.distance(run.ends[1]) > tol
    {
        return None;
    }
    let level = height(frame, a3);
    let o = Vec3::new(frame.origin[0], frame.origin[1], frame.origin[2]);
    if let CurveKind::Line(_) = run.curve.kind() {
        let error = (a3.length() + b3.length() + o.length()) * f64::EPSILON * 256.0;
        return (error < tol * 0.1
            && a.distance(b) > tol
            && (level - height(frame, b3)).abs() + error <= tol)
            .then_some(vec![Seg2::Line { a, b }]);
    }
    let (spans, error) = controls(spans_of(run, work)?, frame, Some(level), tol)?;
    let first = point_of(*spans.first()?.first()?);
    let last = point_of(*spans.last()?.last()?);
    let joins = spans.iter().zip(spans.iter().skip(1)).all(|(p, q)| {
        p.last()
            .zip(q.first())
            .is_some_and(|(x, y)| point_of(*x).distance(point_of(*y)) + 2.0 * error <= tol)
    });
    if !joins || first.distance(a) + error > tol || last.distance(b) + error > tol {
        return None;
    }
    let label = circle_label(run.curve).and_then(|(c, n, r)| {
        let nl = n.dot(Vec3::new(0.0, 0.0, 0.0) + super::profile::axes(frame).3);
        // the label's plane parallel to the frame's, within the tolerance over the radius
        let tilt = r * n.cross(super::profile::axes(frame).3).length();
        (nl.is_finite() && tilt <= tol).then(|| (to_local(frame, c), r))
    });
    let zone = if k.tolerances.zone_tol_3d.is_finite() && k.tolerances.zone_tol_3d > 0.0 {
        k.tolerances.zone_tol_3d
    } else {
        tol
    };
    // A curve bending more than the kernel's zone tolerance off its chord is no straight line,
    // however large the reading tolerance `tol` (which scales with the body's size): flattening
    // a short piece of a large spline to its chord puts it off its wall and leaves a zero-area
    // crescent when planar booleans compare the two (#22818).
    let bend_tol = tol.min(zone.max(error * 10.0));
    let rational = is_rational(&spans);
    let proved = |work: &mut usize| {
        // Only a labelled circle or a rational NURBS can be an exact circular arc; a short
        // trimmed span of a polynomial spline lies within `tol` of its osculating circle yet
        // must stay the free-form curve it is.
        if label.is_none() && !rational {
            return None;
        }
        label
            .or_else(|| through_three(k, run, (ts, te), frame, a, tol))
            .and_then(|(center, radius)| {
                arc(&spans, center, radius, a, b, tol, error, work, whole, false)
            })
    };
    if a.distance(b) > tol
        && spans
            .iter()
            .all(|s| line_span(s, a, b, bend_tol, error).is_some())
    {
        // Within `bend_tol` of its chord the piece is that line, unless `arc_before_line` says it
        // is the arc it is proved on within `tol`; one that is no arc stays the line.
        let found = if arc_before_line(&spans, k.tolerances.zone_tol_3d) {
            proved(work)
        } else {
            None
        };
        return Some(found.unwrap_or_else(|| vec![Seg2::Line { a, b }]));
    }
    let free_bend = (bend_tol - 2.0 * error).max(0.0);
    proved(work)
        .or_else(|| free_form(&spans, a, b, tol, free_bend))
        .or_else(|| {
            if each_span {
                span_by_span(&spans, a, b, tol, free_bend)
            } else {
                None
            }
        })
}

/// The circle through `a` and the run's points 5/16 and 11/16 along: a proposal only.
fn through_three(
    k: &Kernel,
    run: &Run,
    (ts, te): (f64, f64),
    frame: &Frame,
    a: Point2,
    tol: f64,
) -> Option<(Point2, f64)> {
    let at = |f: f64| {
        run.curve
            .evaluate_point(k, ts + (te - ts) * f)
            .ok()
            .map(|p| to_local(frame, p) - a)
    };
    let (q, r) = (at(5.0 / 16.0)?, at(11.0 / 16.0)?);
    let det = 2.0 * cross2(q, r);
    if !det.is_finite() || det.abs() < 1e-300 {
        return None;
    }
    let offset = Vec2::new(
        (q.dot(q) * r.y - r.dot(r) * q.y) / det,
        (q.x * r.dot(r) - r.x * q.dot(q)) / det,
    );
    let (center, radius) = (a + offset, offset.length());
    (radius.is_finite() && radius > tol && center.x.is_finite() && center.y.is_finite())
        .then_some((center, radius))
}

/// Read a boundary as an arc of a known circle about `center` of `radius` in `frame`: a
/// cylinder's seen along its axis, or the one a curve's ends and end directions give. The circle
/// is given, never a fit. The native net must certify the radial bound, one-way traversal and
/// selected extent, including its vertices, within `tol`.
pub fn circular_boundary(
    k: &Kernel,
    run: &Run,
    frame: &Frame,
    center: Point2,
    radius: f64,
    tol: f64,
    work: &mut usize,
) -> Option<Vec<PlanarPiece>> {
    if !(tol.is_finite()
        && tol > 0.0
        && radius.is_finite()
        && radius > tol
        && center.x.is_finite()
        && center.y.is_finite())
        || matches!(run.curve.kind(), CurveKind::Line(_))
    {
        return None;
    }
    let (ts, te) = run.ends_along();
    let a = run.curve.evaluate_point(k, ts).ok()?;
    let b = run.curve.evaluate_point(k, te).ok()?;
    if !(a.distance(run.ends[0]) <= tol && b.distance(run.ends[1]) <= tol) {
        return None;
    }
    let (spans, error) = controls(spans_of(run, work)?, frame, None, tol)?;
    let (a, b) = (to_local(frame, a), to_local(frame, b));
    if !(point_of(*spans.first()?.first()?).distance(a) + error <= tol
        && point_of(*spans.last()?.last()?).distance(b) + error <= tol
        && spans.iter().zip(spans.iter().skip(1)).all(|(p, q)| {
            p.last()
                .zip(q.first())
                .is_some_and(|(x, y)| point_of(*x).distance(point_of(*y)) + 2.0 * error <= tol)
        }))
    {
        return None;
    }
    // Retain the native endpoint angles on the given exact circle. A
    // marched end can be radially off it within the certified reading bound.
    let on_circle = |p: Point2| {
        let d = p - center;
        let length = d.length();
        (length.is_finite() && length > tol).then(|| center + d * (radius / length))
    };
    // Each returned end must itself be within the tolerance of its vertex: the marched end and
    // its move onto the circle are each bounded by it, but their sum is not.
    let (start, end) = (on_circle(a)?, on_circle(b)?);
    let (vertex_a, vertex_b) = (to_local(frame, run.ends[0]), to_local(frame, run.ends[1]));
    if !(start.distance(vertex_a) <= tol && end.distance(vertex_b) <= tol) {
        return None;
    }
    let pieces = arc(
        &spans, center, radius, start, end, tol, error, work, true, true,
    )?;
    // The arc is computed from its sweep, so its own end points can differ from `start` and `end`
    // (by the end tolerance `arc` allows): they too must lie within the tolerance of the vertices,
    // up to the rounding of computing them.
    let rounding = |p: Point2, q: Point2| {
        (p.x.abs() + p.y.abs() + q.x.abs() + q.y.abs() + radius) * f64::EPSILON * 8.0
    };
    let (first, last) = (pieces.first()?, pieces.last()?);
    let (arc_start, arc_end) = (first.start(), last.end());
    if !(arc_start.distance(vertex_a) <= tol + rounding(arc_start, vertex_a)
        && arc_end.distance(vertex_b) <= tol + rounding(arc_end, vertex_b))
    {
        return None;
    }
    Some(pieces.into_iter().map(PlanarPiece::Seg).collect())
}

/// The run in `frame` exactly, for a sketch to project it: as [`planar_pieces`], and else a
/// curve of several Bézier spans as the one B-spline it is (its clamped segment over the run's
/// interval, its knots and weights its own). Spline and ellipse control points project between
/// nonparallel planes too. `None` when the curve is not read exactly.
///
/// A net of more than 4096 controls is not read here (no budget of its own, so a caller's loop
/// cannot multiply the cost); [`planar_curves_within`] reads it from the body's budget.
#[must_use]
pub fn planar_curves(
    k: &Kernel,
    run: &Run,
    frame: &Frame,
    tol: f64,
    work: &mut usize,
) -> Option<Vec<PlanarPiece>> {
    planar_curves_within(k, run, frame, tol, work, &mut 0)
}

/// [`planar_curves`] with the body's net budget `nets` (see [`NET_WORK`]) shared with the other
/// runs of the body, so that edges sharing one big curve cost no more than the one budget.
#[must_use]
pub fn planar_curves_within(
    k: &Kernel,
    run: &Run,
    frame: &Frame,
    tol: f64,
    work: &mut usize,
    nets: &mut usize,
) -> Option<Vec<PlanarPiece>> {
    read_curves(k, run, frame, tol, work, nets, false)
}

/// Read only curves in a plane parallel to `frame`, including their trimmed spline nets.
/// This keeps the parallel reader's eligibility separate from general projection. As
/// [`planar_curves`], a net of more than 4096 controls needs [`parallel_curves_within`].
#[must_use]
pub fn parallel_curves(
    k: &Kernel,
    run: &Run,
    frame: &Frame,
    tol: f64,
    work: &mut usize,
) -> Option<Vec<PlanarPiece>> {
    parallel_curves_within(k, run, frame, tol, work, &mut 0)
}

/// [`parallel_curves`] with the body's net budget `nets` (see [`NET_WORK`]).
#[must_use]
pub fn parallel_curves_within(
    k: &Kernel,
    run: &Run,
    frame: &Frame,
    tol: f64,
    work: &mut usize,
    nets: &mut usize,
) -> Option<Vec<PlanarPiece>> {
    read_curves(k, run, frame, tol, work, nets, true)
}

fn read_curves(
    k: &Kernel,
    run: &Run,
    frame: &Frame,
    tol: f64,
    work: &mut usize,
    nets: &mut usize,
    parallel_only: bool,
) -> Option<Vec<PlanarPiece>> {
    // A failed analytic certificate must leave work for the exact spline form.
    let allowance = *work / 2;
    let mut analytic_work = allowance;
    let analytic = read_pieces(k, run, frame, tol, &mut analytic_work, false, true);
    *work -= allowance - analytic_work;
    if let Some(segs) = analytic {
        let native_spline = matches!(run.curve.kind(), CurveKind::BSpline(_));
        if !native_spline
            || segs
                .iter()
                .all(|s| matches!(s, Seg2::Line { .. } | Seg2::Arc { .. }))
        {
            return Some(segs.into_iter().map(PlanarPiece::Seg).collect());
        }
    }
    one_spline(k, run, frame, tol, work, nets, parallel_only).map(|s| vec![PlanarPiece::Spline(s)])
}

/// The run's net over its interval, the way it runs, as one clamped B-spline in `frame`.
fn one_spline(
    k: &Kernel,
    run: &Run,
    frame: &Frame,
    tol: f64,
    work: &mut usize,
    nets: &mut usize,
    parallel_only: bool,
) -> Option<PlanarSpline> {
    if !(tol.is_finite() && tol > 0.0) {
        return None;
    }
    let (degree, knots, ctrl) = if matches!(run.curve.kind(), CurveKind::Line(_)) {
        charge(work, 1)?;
        let (lo, hi) = (run.interval.min(), run.interval.max());
        let a = run.curve.evaluate_point(k, lo).ok()?;
        let b = run.curve.evaluate_point(k, hi).ok()?;
        (
            1,
            vec![lo, lo, hi, hi],
            vec![[a.x, a.y, a.z, 1.0], [b.x, b.y, b.z, 1.0]],
        )
    } else {
        segment(run, work, nets)?
    };
    let (knots, ctrl) = if run.forward {
        (knots, ctrl)
    } else {
        (
            knots.iter().rev().map(|t| -t).collect(),
            ctrl.into_iter().rev().collect(),
        )
    };
    let max_w = ctrl.iter().map(|p| p[3]).fold(0.0, f64::max);
    if !(max_w.is_finite() && max_w > 0.0) {
        return None;
    }
    let ctrl: Vec<_> = ctrl.into_iter().map(|p| p.map(|v| v / max_w)).collect();
    let max_w = 1.0;
    let project = |p: &[f64; 4]| Point3::new(p[0] / p[3], p[1] / p[3], p[2] / p[3]);
    let (first, last) = (project(ctrl.first()?), project(ctrl.last()?));
    if first.distance(run.ends[0]) > tol || last.distance(run.ends[1]) > tol {
        return None;
    }
    let o = Vec3::new(frame.origin[0], frame.origin[1], frame.origin[2]);
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for p in &ctrl {
        if p[3] / max_w < 1e-12 {
            return None;
        }
        let v = project(p);
        let error = (v.x.abs() + v.y.abs() + v.z.abs() + o.length()) * f64::EPSILON * 256.0;
        if error > tol * 0.1 {
            return None;
        }
        if parallel_only && (height(frame, v) - height(frame, first)).abs() + error > tol {
            return None;
        }
        let local = to_local(frame, v);
        if !(local.x.is_finite() && local.y.is_finite()) {
            return None;
        }
        points.push(local);
        weights.push(p[3] / max_w);
    }
    if weights.iter().all(|w| *w == 1.0) {
        weights.clear();
    }
    Some(PlanarSpline {
        degree,
        knots,
        points,
        weights,
    })
}
