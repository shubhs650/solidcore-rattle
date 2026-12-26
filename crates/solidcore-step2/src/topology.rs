// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_step1::topology::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use crate::vec::Vec3Geom as _;
use std::cell::OnceCell;
use std::collections::{HashMap, HashSet};
use std::f64::consts::TAU;

pub(crate) use crate::assembly::Solid;
use crate::assembly::{
    Assembly, Bound, EdgeB, Kind, MAX_SPLINE_DEGREE, MAX_SPLINE_POINTS, MAX_TOLERANCE, VERTEX_GAP_MARGIN, index, reverse, spline_curve,
    spline_surface, transposed, unsupported, v3,
};
use crate::kernel::{CurveEval, SurfaceEval};
use solidcore_ops::pcurve::{KernelTrims, TrimFace, Trims};
use solidcore_record::Vec3;
use solidcore_record::brep::{self, Brep, Curve as BCurve, Curve2, Frame, Natural, Surface as BSurface, Vertex};

use crate::geom::{BSplineCurve, BSplineSurface, Curve, P3, Placement, Transform, cross, dot, norm, scale, sub};
use crate::p21::{Entity, Exchange, Param};
use crate::read::{R, Reader};
use crate::units;
use solidcore::math::det;

pub mod swept;

/// Tolerance (mm) when the file states no uncertainty.
pub const DEFAULT_TOLERANCE: f64 = 1e-3;
/// The least tolerance (mm) a record gets, whatever the file states.
pub const MIN_TOLERANCE: f64 = 1e-7;
/// Samples along a curve when projecting a vertex onto it.
const MAX_SAMPLES: usize = 4096;

/// Knots repeated by their multiplicities, for a spline of `count` points and `degree`.
pub fn full_knots(knots: &[f64], mults: &[usize], count: usize, degree: usize) -> R<Vec<f64>> {
    if !(1..=MAX_SPLINE_DEGREE).contains(&degree) {
        return Err(unsupported(format!("a B-spline of degree {degree}")));
    }
    if !(2..=MAX_SPLINE_POINTS).contains(&count) {
        return Err(unsupported(format!("a B-spline with {count} control points")));
    }
    if knots.len() != mults.len() {
        return Err("B-spline knots and multiplicities differ in number".into());
    }
    let total = mults.iter().try_fold(0usize, |a, m| a.checked_add(*m)).ok_or("B-spline knot count")?;
    if total != count + degree + 1 {
        return Err(format!("B-spline with {total} knots for {count} points of degree {degree}"));
    }
    let mut v = Vec::with_capacity(total);
    for (k, m) in knots.iter().zip(mults) {
        v.extend(std::iter::repeat_n(*k, *m));
    }
    Ok(v)
}

/// A B-spline curve as the record holds it: clamped ([`spline_curve`]), its parameter rescaled
/// where the file's cannot resolve its edges ([`resolvable`]).
pub fn map_bspline_curve(b: &BSplineCurve) -> R<BCurve> {
    let knots = full_knots(&b.knots, &b.multiplicities, b.points.len(), b.degree)?;
    resolvable(spline_curve(b.degree, knots, &b.points, b.weights.as_deref())?)
}

/// The kernel's knot resolution, `SM_EFF_ZERO` (absolute): two knots no farther apart than it
/// are one knot (`nurbs::nurbs_crv::get_knots`, the B-spline check's knot count).
const KNOT_RESOLUTION: f64 = 1e-12;

/// The shortest edge the kernel keeps: it takes an edge shorter than half its tolerance for no
/// edge, and no record's tolerance is below [`MIN_TOLERANCE`].
const SHORTEST_EDGE: f64 = 0.5 * MIN_TOLERANCE;

/// The resolution of [`project`]'s parameters at `t`: its search stops once its bracket is no
/// wider than `1e-15 (1 + |t|)`, and gives the bracket's middle.
fn projection_resolution(t: f64) -> f64 {
    0.5e-15 * (1.0 + t.abs())
}

/// Spline `curve` on a parameter that resolves every edge the kernel keeps on it, the same curve
/// point for point.
///
/// An edge on the curve at least [`SHORTEST_EDGE`] long spans at least that length over the
/// curve's greatest speed, `S`, in parameter; the reader finds its ends to
/// [`projection_resolution`] each. The file's parameter is kept when that interval, so found,
/// is longer than the kernel's [`KNOT_RESOLUTION`] for every such edge:
/// `SHORTEST_EDGE / S - 2 projection_resolution(max |knot|) > KNOT_RESOLUTION`. Otherwise (Siemens
/// NX writes cubic Béziers on knots spanning 1.02e-7 for edges 20 mm long, `S` about 2e8, so an
/// edge of 1.3e-6 mm spans 6.5e-15) the trims of a short edge on it have their end knots taken
/// for one, the kernel's check fails the solid, and its mass properties have no trim to
/// integrate. Its knots are then mapped `t ↦ (t − c) 2^k`, with `2^k` the least power of two at or
/// above `S`, so that the curve runs no faster than one unit of length per unit of parameter
/// (as a line's edge runs over `[0, length]`): `c` is the first knot when every `t − c` is exact
/// (always when the first knot is 0, the usual case), else 0. Both steps are exact, so the knots
/// keep their order and multiplicities and the curve is the file's point for point. The new
/// domain is shorter than `2 S (b − a)`, `[a, b]` the file's domain: twice the length the curve
/// would have at its bound speed throughout. That is about twice the curve's length where the
/// bound is tight (a cubic whose control points are evenly spaced along a line, as NX's are,
/// runs at exactly `S`) and within the bound's own factor otherwise. With `c = 0` the knots also
/// reach no further from 0 than twice that (a `t − c` is inexact only where the first knot is
/// smaller than the domain's length).
///
/// `S` is bounded from the derivative's control points (Piegl and Tiller, The NURBS Book,
/// eqs. 3.4 and 4.8): a spline's derivative is `Σ N_{i,p-1} p (P_{i+1} − P_i) / Δ_i` with
/// `Δ_i = t_{i+p+1} − t_{i+1}` (terms with `Δ_i = 0` vanish), so `|C'| ≤ max p |P_{i+1} − P_i| / Δ_i`;
/// a rational one's is `Σ N_{i,p-1} p (w_{i+1} (P_{i+1} − C) − w_i (P_i − C)) / (Δ_i W)`. Term `i`
/// is nonzero only on the knot spans `j = i + 1 ..= i + p`, where `C` lies in the hull of
/// `P_{j-p} ..= P_j` and `W ≥ min w_{j-p ..= j}` (positive weights); both index ranges lie in
/// `i + 1 − p ..= i + p`, so `|C'| ≤ max p (w_i + w_{i+1}) D_i / (Δ_i m_i)`, with `D_i` the
/// diagonal of the box of `P_{i+1-p} ..= P_{i+p}` and `m_i` their least weight (local, so a long
/// rational curve's bound is not its whole extent over each span). The bound is raised by 16 ε,
/// past the rounding of the at most 16 operations behind each term (γ_16 is below 8.1 ε). A curve whose bound is not finite is refused (only a file whose spans are far
/// below any rounding of its points gets one).
pub fn resolvable(curve: BCurve) -> R<BCurve> {
    let (knots, points, weights): (&[f64], Vec<Vec3>, Option<Vec<f64>>) = match &curve {
        BCurve::Spline { knots, points } => (knots, points.iter().map(|p| v3(*p)).collect(), None),
        BCurve::RationalSpline { knots, homogeneous } => (
            knots,
            homogeneous.iter().map(|h| Vec3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3])).collect(),
            Some(homogeneous.iter().map(|h| h[3]).collect()),
        ),
        _ => return Ok(curve),
    };
    let n = points.len();
    let Some(degree) = knots.len().checked_sub(n + 1) else { return Ok(curve) };
    let p = degree as f64;
    // The rational bound's factor `D_i / min w` over the points `i + 1 − p ..= i + p` (weights
    // are positive, `check_values`).
    let spread = |w: &[f64], i: usize| -> Option<f64> {
        let (from, to) = ((i + 1).saturating_sub(degree), (i + degree).min(n.saturating_sub(1)));
        let (near, weights) = (points.get(from..=to)?, w.get(from..=to)?);
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for q in near {
            for (k, x) in [q.x, q.y, q.z].into_iter().enumerate() {
                if let (Some(l), Some(h)) = (lo.get_mut(k), hi.get_mut(k)) {
                    (*l, *h) = (l.min(x), h.max(x));
                }
            }
        }
        let least = weights.iter().copied().fold(f64::INFINITY, f64::min);
        Some(v3(hi).dist(v3(lo)) / least)
    };
    let mut speed: f64 = 0.0;
    for (i, pair) in points.windows(2).enumerate() {
        let (Some(t0), Some(t1)) = (knots.get(i + 1), knots.get(i + degree + 1)) else { continue };
        let span = t1 - t0;
        if !(span > 0.0) {
            continue;
        }
        let (Some(a), Some(b)) = (pair.first(), pair.last()) else { continue };
        let term = match &weights {
            None => p * b.dist(*a) / span,
            Some(w) => {
                let (Some(wa), Some(wb), Some(d)) = (w.get(i), w.get(i + 1), spread(w, i)) else { continue };
                p * (wa + wb) * d / span
            }
        };
        speed = speed.max(term);
    }
    let speed = speed * (1.0 + 16.0 * f64::EPSILON);
    if !speed.is_finite() {
        return Err("a B-spline curve too fast in its own parameter to rescale".into());
    }
    let (Some(&first), Some(&last)) = (knots.first(), knots.last()) else { return Ok(curve) };
    let largest = first.abs().max(last.abs());
    if SHORTEST_EDGE / speed - 2.0 * projection_resolution(largest) > KNOT_RESOLUTION {
        return Ok(curve);
    }
    // The least power of two at or above the speed (at least 2^16 here, as the test above failed).
    let mut scale = 1.0_f64;
    while scale < speed {
        scale *= 2.0;
    }
    // `t − c` exact for every knot (Knuth's two-sum: its rounding error is exactly zero).
    let exact = |t: f64| {
        let d = t - first;
        let back = d - t;
        (t - (d - back)) + (-first - back) == 0.0
    };
    let c = if knots.iter().all(|t| exact(*t)) { first } else { 0.0 };
    let knots: Vec<f64> = knots.iter().map(|t| (t - c) * scale).collect();
    if knots.iter().any(|t| !t.is_finite()) {
        return Err("a B-spline curve too fast in its own parameter to rescale".into());
    }
    Ok(match curve {
        BCurve::Spline { points, .. } => BCurve::Spline { knots, points },
        BCurve::RationalSpline { homogeneous, .. } => BCurve::RationalSpline { knots, homogeneous },
        other => other,
    })
}

pub fn map_bspline_surface(b: &BSplineSurface) -> R<BSurface> {
    let nu = b.points.len();
    let nv = b.points.first().map_or(0, Vec::len);
    let u_knots = full_knots(&b.u_knots, &b.u_multiplicities, nu, b.u_degree)?;
    let v_knots = full_knots(&b.v_knots, &b.v_multiplicities, nv, b.v_degree)?;
    spline_surface([b.u_degree, b.v_degree], [u_knots, v_knots], &b.points, b.weights.as_deref())
}

/// A spline surface whose first and last control lines along one parameter are the same to
/// within `tol` (mm) but not exactly (a file that closes a surface on itself to its own
/// uncertainty, not to the last digit), with those two lines made one, their mean: the surface
/// moves by at most half the gap, and it closes on itself, so a face on it reads as on any
/// closed surface (a seam where its loops wind round it, its pcurves on one side of where the
/// surface starts). Only where the knots are clamped at both ends of that parameter (elsewhere
/// the end lines are not the surface's ends), and only where the surface moves by at most `tol`,
/// weights included. A surface no wider than a few `tol` across that parameter, one meeting
/// itself both ways, or one the kernel already takes as closed is left as it is (`None`).
pub fn closed_within(s: &BSurface, tol: f64) -> Option<BSurface> {
    let (u_knots, v_knots, rows, rational): (&Vec<f64>, &Vec<f64>, Vec<Vec<[f64; 4]>>, bool) = match s {
        BSurface::Spline { u_knots, v_knots, points } => {
            (u_knots, v_knots, points.iter().map(|r| r.iter().map(|p| [p[0], p[1], p[2], 1.0]).collect()).collect(), false)
        }
        BSurface::RationalSpline { u_knots, v_knots, homogeneous } => (u_knots, v_knots, homogeneous.clone(), true),
        _ => return None,
    };
    let point = |h: &[f64; 4]| (h[3] > 0.0).then(|| Vec3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3]));
    // The end control lines are the surface's ends only where its knots are clamped there
    // (each end knot repeated degree + 1 times).
    let clamped = |knots: &[f64], count: usize| -> bool {
        let Some(p) = knots.len().checked_sub(count + 1) else { return false };
        let (Some(head), Some(tail)) = (knots.get(..=p), knots.get(knots.len() - 1 - p..)) else { return false };
        head.windows(2).all(|w| w.first() == w.last()) && tail.windows(2).all(|w| w.first() == w.last())
    };
    let counts = [rows.len(), rows.first().map_or(0, Vec::len)];
    let ends_clamped = [clamped(u_knots, counts[0]), clamped(v_knots, counts[1])];
    // The control net's size: no point of the surface lies farther than it from a control point.
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for p in rows.iter().flatten().filter_map(point) {
        for (k, x) in [p.x, p.y, p.z].into_iter().enumerate() {
            if let (Some(l), Some(h)) = (lo.get_mut(k), hi.get_mut(k)) {
                (*l, *h) = (l.min(x), h.max(x));
            }
        }
    }
    let size = v3(hi).dist(v3(lo));
    let least_weight = rows.iter().flatten().map(|h| h[3]).fold(f64::INFINITY, f64::min);
    // Each direction's two end lines and a line across the middle, as lists of control points.
    let columns = transposed(&rows);
    let lines = |d: usize| -> Option<(&Vec<[f64; 4]>, &Vec<[f64; 4]>, &Vec<[f64; 4]>)> {
        let set = if d == 0 { &rows } else { &columns };
        Some((set.first()?, set.get(set.len() / 2)?, set.last()?))
    };
    let meets = |d: usize| -> Option<bool> {
        let (a, mid, b) = lines(d)?;
        if a.len() != b.len() || a.is_empty() || !ends_clamped.get(d).copied().unwrap_or(false) {
            return Some(false);
        }
        let (mut gap, mut width, mut weights) = (0.0_f64, 0.0_f64, 0.0_f64);
        for ((x, y), m) in a.iter().zip(b).zip(mid) {
            let (p, q, r) = (point(x)?, point(y)?, point(m)?);
            gap = gap.max(p.dist(q));
            width = width.max(p.dist(r));
            weights = weights.max((x[3] - y[3]).abs());
        }
        // The mean moves each control point by half the gap, so the surface by no more (its
        // points are convex combinations of them); halving a weight difference δ moves it by at
        // most δ / 2 × the net's size / its least weight. Together within the tolerance.
        let by_weights = 0.5 * weights * size / least_weight;
        Some(gap > 0.0 && gap <= tol && width > 10.0 * tol && 0.5 * gap + by_weights <= tol)
    };
    let d = match (meets(0)?, meets(1)?) {
        (true, false) => 0,
        (false, true) => 1,
        _ => return None,
    };
    // Already closed as the kernel takes it (its ends the same to rounding).
    if SurfaceEval::new(s).ok()?.domain().period.get(d).copied().flatten().is_some() {
        return None;
    }
    let mean = |x: &[f64; 4], y: &[f64; 4]| [0.5 * (x[0] + y[0]), 0.5 * (x[1] + y[1]), 0.5 * (x[2] + y[2]), 0.5 * (x[3] + y[3])];
    let mut rows = rows;
    if d == 0 {
        let (Some(a), Some(b)) = (rows.first().cloned(), rows.last().cloned()) else { return None };
        let m: Vec<[f64; 4]> = a.iter().zip(&b).map(|(x, y)| mean(x, y)).collect();
        if let Some(r) = rows.first_mut() {
            r.clone_from(&m);
        }
        if let Some(r) = rows.last_mut() {
            *r = m;
        }
    } else {
        for r in &mut rows {
            let (Some(x), Some(y)) = (r.first().copied(), r.last().copied()) else { return None };
            let m = mean(&x, &y);
            if let Some(p) = r.first_mut() {
                *p = m;
            }
            if let Some(p) = r.last_mut() {
                *p = m;
            }
        }
    }
    let (u_knots, v_knots) = (u_knots.clone(), v_knots.clone());
    Some(if rational {
        BSurface::RationalSpline { u_knots, v_knots, homogeneous: rows }
    } else {
        BSurface::Spline { u_knots, v_knots, points: rows.iter().map(|r| r.iter().map(|h| [h[0], h[1], h[2]]).collect()).collect() }
    })
}

/// The angle (degrees) past which the kernel's check takes a control polygon's step as turning
/// back on the one before it (its B-spline surface test 5, "NonMonotonic CPts").
const TURNS_BACK_DEGREES: f64 = 170.0;

/// A step no longer than this times its two points' magnitudes is within their rounding, as the
/// kernel's check bounds it: `2u + gamma_3`, `u` half the machine epsilon, `gamma_3 = 3u / (1 - 3u)`.
const ROUNDING: f64 = f64::EPSILON + 3.0 * (0.5 * f64::EPSILON) / (1.0 - 3.0 * (0.5 * f64::EPSILON));

/// Whether `step` (with cached length `step_len`) turns back more than `cos_back` against the
/// preceding non-rounding step `prev`.
fn turns_back(prev: Vec3, step: Vec3, step_len: f64, cos_back: f64) -> bool {
    let origin = Vec3::new(0.0, 0.0, 0.0);
    (prev.x * step.x + prev.y * step.y + prev.z * step.z) < cos_back * prev.dist(origin) * step_len
}

/// Index pair `(from, k)` of the first step `k..=k + 1` with `k >= min_k` that turns back
/// against the preceding non-rounding step ending at `from`, plus `(prev_len, step_len,
/// has_prior_step)` describing whether a non-rounding step preceded that segment.
fn step_turns_back_from(line: &[[f64; 4]], min_k: usize) -> Option<(usize, usize, f64, f64, bool)> {
    let point = |h: &[f64; 4]| Vec3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3]);
    let cos_back = det::cos(TURNS_BACK_DEGREES.to_radians());
    let origin = Vec3::new(0.0, 0.0, 0.0);
    let last = line.len().saturating_sub(1);
    let mut before: Option<(Vec3, usize)> = None;
    let mut prior_steps = 0usize;
    for k in 0..last {
        let (Some(a), Some(b)) = (line.get(k).map(point), line.get(k + 1).map(point)) else {
            break;
        };
        let step = Vec3::new(b.x - a.x, b.y - a.y, b.z - a.z);
        let length = step.dist(origin);
        if length <= ROUNDING * (a.dist(origin) + b.dist(origin)) {
            continue;
        }
        if k >= min_k
            && let Some((d, from)) = before.filter(|(d, _)| turns_back(*d, step, length, cos_back))
        {
            return Some((from, k, d.dist(origin), length, prior_steps > 1));
        }
        before = Some((step, k + 1));
        prior_steps += 1;
    }
    None
}

/// A line of homogeneous control points with its steps that turn back on themselves by no more
/// than `tol` (mm) taken out, `original` being the line as the file wrote it. A step turns back
/// when it points more than [`TURNS_BACK_DEGREES`] away from the last step before it that has a
/// length (more than the rounding of its points). Such a step no longer than `tol`, and shorter
/// than the step it turns back on, is a wiggle of the file's, not a shape:
///
/// - inside the line, its inner end is moved onto its start;
/// - where it reaches the line's last point (which the curve or surface passes through, as it
///   does its first), the end is kept and the run back to it is the wiggle: every point from the
///   end of the last forward step to the one before the last is moved onto the last.
///
/// At the line's first point the wiggle is the step before: a run out of the first point, no
/// longer than `tol`, that the step after it turns back on and carries past the first point by
/// more than the run. The first point is kept and the run is turned the way the line goes, each
/// of its points moved to its mirror image through the first point. The steps keep their lengths,
/// so the curve or surface keeps its speed at its start and leaves it the way it goes on, without
/// turning. Moved onto the first point, the run would stop it there: a zero-speed end, which the
/// kernel's check takes as a vanishing radius of curvature (its tests 13 and 14) wherever the
/// faces at that end are not tangent. A point of the run moves by twice its distance from the
/// first point.
///
/// Each point keeps its weight, and a move is made only when it leaves the point within `tol` of
/// where `original` has it. With positive weights every point of the curve or surface is a convex
/// combination of its control points, so it moves by at most `tol`, however many passes moved
/// its points. A line with a weight that is not positive, or not the length of `original`, is left
/// as it is.
fn unfold_line(line: &mut [[f64; 4]], original: &[[f64; 4]], tol: f64) {
    if line.len() != original.len() || !line.iter().chain(original).all(|h| h[3] > 0.0 && h.iter().all(|x| x.is_finite())) {
        return;
    }
    let point = |h: &[f64; 4]| Vec3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3]);
    let within = |i: usize, p: Vec3| original.get(i).map(point).is_some_and(|o| o.dist(p) <= tol);
    let cos_back = det::cos(TURNS_BACK_DEGREES.to_radians());
    let origin = Vec3::new(0.0, 0.0, 0.0);
    let last = line.len().saturating_sub(1);
    // The last step that had a direction, and the point it ended at.
    let mut before: Option<(Vec3, usize)> = None;
    // No step with a direction has turned back yet: the line is on its run out of its first point.
    let mut running_out = true;
    for k in 0..last {
        let (Some(a), Some(b)) = (line.get(k).map(point), line.get(k + 1).map(point)) else { break };
        let step = Vec3::new(b.x - a.x, b.y - a.y, b.z - a.z);
        let length = step.dist(origin);
        // A step within the rounding of its two points carries no direction, as the check takes
        // it (`step_within_rounding`: 2u and gamma_3 of their magnitudes): a pole row one ulp
        // apart, or a rational form's points divided by their weights, is no step.
        if length <= ROUNDING * (a.dist(origin) + b.dist(origin)) {
            continue;
        }
        let back = before.filter(|(d, _)| turns_back(*d, step, length, cos_back));
        // Back on the step before it, and shorter than that step: a wiggle on the way, not the
        // polygon running back (a curve that turns round, or one written back and forth).
        let turn = back.filter(|(d, _)| length <= tol && length < d.dist(origin));
        if let Some((_, from)) = turn {
            // The points that move, and where to.
            let (run, onto) = if k + 1 < last { (k + 1..=k + 1, a) } else { (from..=k, b) };
            if run.clone().all(|i| within(i, onto)) {
                for i in run {
                    if let Some(h) = line.get_mut(i) {
                        let w = h[3];
                        *h = [onto.x * w, onto.y * w, onto.z * w, w];
                    }
                }
                continue;
            }
        }
        // Back past the first point, farther than the run out of it went: the run is the
        // wiggle, and is turned the way the line goes.
        if let (true, Some(_), Some(first)) = (running_out, back, line.first().map(point)) {
            let run = first.dist(a);
            let mirror = |p: Vec3| Vec3::new(2.0 * first.x - p.x, 2.0 * first.y - p.y, 2.0 * first.z - p.z);
            let run_points: Vec<Vec3> = (1..=k).filter_map(|i| line.get(i).map(point)).collect();
            if run <= tol && first.dist(b) > run && run_points.len() == k && run_points.iter().zip(1..).all(|(&p, i)| within(i, mirror(p))) {
                for (p, i) in run_points.into_iter().zip(1..) {
                    if let Some(h) = line.get_mut(i) {
                        let (m, w) = (mirror(p), h[3]);
                        *h = [m.x * w, m.y * w, m.z * w, w];
                    }
                }
                let tip = mirror(a);
                before = Some((Vec3::new(b.x - tip.x, b.y - tip.y, b.z - tip.z), k + 1));
                running_out = false;
                continue;
            }
        }
        running_out &= back.is_none();
        before = Some((step, k + 1));
    }

    // Any remaining local spike or zigzag within `tol` (such as an equal-length out-and-back or
    // multi-point oscillation whose returning step exceeds the prior step) is straightened along
    // the shortest bracket `[lo, hi]` whose chord keeps every moved point within `tol` of
    // `original` while keeping both endpoints of the bracket fixed.
    const MAX_BRACKET_WIDTH: usize = 32;
    const MAX_BRACKET_CHECKS: usize = 512;
    let mut patch: Vec<[f64; 4]> = Vec::new();
    let mut checks = 0usize;
    let mut min_k = 0;
    while checks < MAX_BRACKET_CHECKS
        && let Some((from, k, prev_len, step_len, has_prior)) = step_turns_back_from(line, min_k)
    {
        // Preserve the first-step run-out policy when the very first non-zero step runs out of
        // the start point and the next step turns back past it by no more than that run.
        if !has_prior && step_len > prev_len {
            min_k = k + 1;
            continue;
        }
        let mut solved = false;
        let lo_init = from.saturating_sub(1);
        let hi_init = k + 1;
        let min_w = hi_init - lo_init;
        let max_w = last.min(MAX_BRACKET_WIDTH);
        for w in min_w..=max_w {
            let lo_min = (k + 1).saturating_sub(w);
            let lo_max = lo_init.min(last.saturating_sub(w));
            for lo in (lo_min..=lo_max).rev() {
                if checks >= MAX_BRACKET_CHECKS {
                    break;
                }
                checks += 1;
                let hi = lo + w;
                let (Some(p_lo), Some(p_hi)) = (line.get(lo).map(point), line.get(hi).map(point)) else {
                    continue;
                };
                let span_round = w as f64 * 4.0 * ROUNDING * (p_lo.dist(origin) + p_hi.dist(origin));
                let collapsed = p_lo.dist(p_hi) <= span_round;
                patch.clear();
                let mut ok = true;
                for i in (lo + 1)..hi {
                    let q = if collapsed {
                        p_lo
                    } else {
                        let t = (i - lo) as f64 / w as f64;
                        Vec3::new(p_lo.x + t * (p_hi.x - p_lo.x), p_lo.y + t * (p_hi.y - p_lo.y), p_lo.z + t * (p_hi.z - p_lo.z))
                    };
                    if !within(i, q) {
                        ok = false;
                        break;
                    }
                    let Some(w_h) = line.get(i).map(|h| h[3]) else {
                        ok = false;
                        break;
                    };
                    let hx = q.x * w_h;
                    let hy = q.y * w_h;
                    let hz = q.z * w_h;
                    if !(hx.is_finite() && hy.is_finite() && hz.is_finite()) {
                        ok = false;
                        break;
                    }
                    patch.push([hx, hy, hz, w_h]);
                }
                if !ok {
                    continue;
                }
                let pt_at =
                    |idx: usize| -> Option<Vec3> { if idx > lo && idx < hi { patch.get(idx - lo - 1).map(point) } else { line.get(idx).map(point) } };
                // Find the last non-rounding step ending at or before `lo` without rescanning the full line.
                let mut prev_dir: Option<Vec3> = None;
                for idx in (0..lo).rev() {
                    let (Some(a), Some(b)) = (line.get(idx).map(point), line.get(idx + 1).map(point)) else {
                        break;
                    };
                    let step = Vec3::new(b.x - a.x, b.y - a.y, b.z - a.z);
                    let length = step.dist(origin);
                    if length > ROUNDING * (a.dist(origin) + b.dist(origin)) {
                        prev_dir = Some(step);
                        break;
                    }
                }
                let mut clears_bracket = true;
                let end_k = hi.min(last.saturating_sub(1));
                for idx in lo..=end_k {
                    let (Some(a), Some(b)) = (pt_at(idx), pt_at(idx + 1)) else {
                        clears_bracket = false;
                        break;
                    };
                    let step = Vec3::new(b.x - a.x, b.y - a.y, b.z - a.z);
                    let length = step.dist(origin);
                    if length <= ROUNDING * (a.dist(origin) + b.dist(origin)) {
                        continue;
                    }
                    if idx >= min_k
                        && let Some(d) = prev_dir
                        && turns_back(d, step, length, cos_back)
                    {
                        clears_bracket = false;
                        break;
                    }
                    prev_dir = Some(step);
                }
                if clears_bracket {
                    if let Some(dst) = line.get_mut((lo + 1)..hi) {
                        for (d, s) in dst.iter_mut().zip(&patch) {
                            *d = *s;
                        }
                    }
                    solved = true;
                    break;
                }
            }
            if solved || checks >= MAX_BRACKET_CHECKS {
                break;
            }
        }
        if !solved {
            min_k = k + 1;
        }
    }
}

/// How many of `line`'s points differ from `original`'s.
fn moved_points(line: &[[f64; 4]], original: &[[f64; 4]]) -> usize {
    line.iter().zip(original).filter(|(a, b)| a != b).count()
}

/// A spline surface whose control lines (each row and each column) turn back on themselves by
/// no more than `tol`, with those steps taken out ([`unfold_line`]), and how many control points
/// were moved; `None` when none was. Every move is bounded against the net as the file wrote it,
/// so a point a row and its column both move stays within `tol` of where it was.
pub fn unfolded_surface(s: &BSurface, tol: f64) -> Option<(BSurface, usize)> {
    let (u_knots, v_knots, original, rational): (&Vec<f64>, &Vec<f64>, Vec<Vec<[f64; 4]>>, bool) = match s {
        BSurface::Spline { u_knots, v_knots, points } => {
            (u_knots, v_knots, points.iter().map(|r| r.iter().map(|p| [p[0], p[1], p[2], 1.0]).collect()).collect(), false)
        }
        BSurface::RationalSpline { u_knots, v_knots, homogeneous } => (u_knots, v_knots, homogeneous.clone(), true),
        _ => return None,
    };
    let nv = original.first().map_or(0, Vec::len);
    if original.iter().any(|r| r.len() != nv) {
        return None;
    }
    let mut rows = original.clone();
    for (row, was) in rows.iter_mut().zip(&original) {
        unfold_line(row, was, tol);
    }
    for j in 0..nv {
        let mut column: Vec<[f64; 4]> = rows.iter().filter_map(|r| r.get(j).copied()).collect();
        let was: Vec<[f64; 4]> = original.iter().filter_map(|r| r.get(j).copied()).collect();
        unfold_line(&mut column, &was, tol);
        for (r, h) in rows.iter_mut().zip(column) {
            if let Some(slot) = r.get_mut(j) {
                *slot = h;
            }
        }
    }
    let moved: usize = rows.iter().zip(&original).map(|(r, o)| moved_points(r, o)).sum();
    if moved == 0 {
        return None;
    }
    let (u_knots, v_knots) = (u_knots.clone(), v_knots.clone());
    Some((
        if rational {
            BSurface::RationalSpline { u_knots, v_knots, homogeneous: rows }
        } else {
            BSurface::Spline { u_knots, v_knots, points: rows.iter().map(|r| r.iter().map(|h| [h[0], h[1], h[2]]).collect()).collect() }
        },
        moved,
    ))
}

/// A spline curve whose control polygon turns back on itself by no more than `tol`, with those
/// steps taken out ([`unfold_line`]), and how many control points were moved; `None` when none
/// was. Its ends stay where they are.
pub fn unfolded_curve(c: &BCurve, tol: f64) -> Option<(BCurve, usize)> {
    let (knots, original): (&Vec<f64>, Vec<[f64; 4]>) = match c {
        BCurve::Spline { knots, points } => (knots, points.iter().map(|p| [p[0], p[1], p[2], 1.0]).collect()),
        BCurve::RationalSpline { knots, homogeneous } => (knots, homogeneous.clone()),
        _ => return None,
    };
    let mut line = original.clone();
    unfold_line(&mut line, &original, tol);
    let moved = moved_points(&line, &original);
    (moved > 0).then(|| {
        let knots = knots.clone();
        let curve = match c {
            BCurve::RationalSpline { .. } => BCurve::RationalSpline { knots, homogeneous: line },
            _ => BCurve::Spline { knots, points: line.iter().map(|h| [h[0], h[1], h[2]]).collect() },
        };
        (curve, moved)
    })
}

/// A spline surface with sides that collapse to a point to within `tol` (mm) but not exactly,
/// each such side made an exact pole, and how many sides were. A side is the control line at a
/// clamped end of the knots (elsewhere the end line is not the surface's boundary). It collapses
/// within `tol` of a point when every one of its control points does. That point, the pole,
/// is the vertex among `vertices` (the face's own) that lies nearest the farthest of them, when
/// it is within `tol` of all of them: the face's loop then reaches its pole at its vertex
/// exactly. Otherwise it is their centroid. The pole becomes every point of that line, each
/// keeping its weight. With positive weights every point of the surface is a convex combination
/// of its control points, so it moves by at most the farthest any of them moved: `tol` at most.
/// The side is then one point exactly, a pole the kernel takes as one, not a boundary only close
/// to singular.
///
/// A side is made a pole only where the surface narrows to it: some control line parallel to
/// the side has a point more than `10 tol` from that line's centroid. A surface no wider than
/// that anywhere (a sliver) is thin, not collapsed, and stays as it is. So does a side the
/// kernel already takes as a pole (its points one to their rounding), and a surface with a
/// weight that is not positive. `None` when
/// no side is made a pole.
pub fn poles_within(s: &BSurface, tol: f64, vertices: &[Vec3]) -> Option<(BSurface, usize)> {
    let (u_knots, v_knots, mut rows, rational): (&Vec<f64>, &Vec<f64>, Vec<Vec<[f64; 4]>>, bool) = match s {
        BSurface::Spline { u_knots, v_knots, points } => {
            (u_knots, v_knots, points.iter().map(|r| r.iter().map(|p| [p[0], p[1], p[2], 1.0]).collect()).collect(), false)
        }
        BSurface::RationalSpline { u_knots, v_knots, homogeneous } => (u_knots, v_knots, homogeneous.clone(), true),
        _ => return None,
    };
    if !(tol > 0.0 && tol.is_finite()) || !rows.iter().flatten().all(|h| h[3] > 0.0 && h.iter().all(|x| x.is_finite())) {
        return None;
    }
    let nu = rows.len();
    let nv = rows.first().map_or(0, Vec::len);
    if nu < 2 || nv < 2 || rows.iter().any(|r| r.len() != nv) {
        return None;
    }
    // Whether each end of `knots` (for `count` control points) is clamped: its knot repeated
    // degree + 1 times.
    let clamped = |knots: &[f64], count: usize| -> [bool; 2] {
        let Some(p) = knots.len().checked_sub(count + 1) else { return [false; 2] };
        let (Some(head), Some(tail)) = (knots.get(..=p), knots.len().checked_sub(p + 1).and_then(|at| knots.get(at..))) else {
            return [false; 2];
        };
        [head.windows(2).all(|w| w.first() == w.last()), tail.windows(2).all(|w| w.first() == w.last())]
    };
    let ends = [clamped(u_knots, nu), clamped(v_knots, nv)];
    let point = |h: &[f64; 4]| Vec3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3]);
    // The (row, column) of the `k`-th control point of a line: along v at row `i` (d = 0, a
    // side at an end of u), or along u at column `i` (d = 1).
    let at = |d: usize, i: usize, k: usize| if d == 0 { (i, k) } else { (k, i) };
    let line = |rows: &Vec<Vec<[f64; 4]>>, d: usize, i: usize| -> Vec<[f64; 4]> {
        let n = if d == 0 { nv } else { nu };
        (0..n)
            .filter_map(|k| {
                let (r, c) = at(d, i, k);
                rows.get(r).and_then(|row| row.get(c)).copied()
            })
            .collect()
    };
    // A line's centroid and the farthest of its points from it.
    let spread = |l: &[[f64; 4]]| -> (Vec3, f64) {
        let n = l.len().max(1) as f64;
        let sum = l.iter().map(point).fold(Vec3::new(0.0, 0.0, 0.0), |a, p| Vec3::new(a.x + p.x, a.y + p.y, a.z + p.z));
        let c = Vec3::new(sum.x / n, sum.y / n, sum.z / n);
        (c, l.iter().map(|h| point(h).dist(c)).fold(0.0, f64::max))
    };
    // The kernel's pole classifier, at no reach: whether a side is a pole already, its points
    // one to their rounding (as a sphere's rational pole rows are, read back from a file).
    let eval = SurfaceEval::new(s).ok()?;
    let range = eval.domain().range;
    let is_pole = |d: usize, end: usize| -> bool {
        let (Some(Some(across)), Some(Some(along))) = (range.get(d), range.get(1 - d)) else { return false };
        let at = if end == 0 { across.0 } else { across.1 };
        let mid = 0.5 * (along.0 + along.1);
        let uv = if d == 0 { [at, mid] } else { [mid, at] };
        eval.pole_within(uv, 0.0).is_ok_and(|flags| flags.get(1 - d).copied().unwrap_or(false))
    };
    let mut made = 0;
    for d in 0..2 {
        let n = if d == 0 { nu } else { nv };
        let width = (0..n).map(|i| spread(&line(&rows, d, i)).1).fold(0.0, f64::max);
        if width <= 10.0 * tol {
            continue;
        }
        for (end, i) in [(0, 0), (1, n - 1)] {
            if !ends.get(d).and_then(|e| e.get(end)).copied().unwrap_or(false) {
                continue;
            }
            if is_pole(d, end) {
                continue;
            }
            let side = line(&rows, d, i);
            // The farthest of the side's control points from `p`.
            let farthest = |p: Vec3| side.iter().map(|h| point(h).dist(p)).fold(0.0, f64::max);
            let (centroid, _) = spread(&side);
            let at_vertex = vertices.iter().map(|&v| (v, farthest(v))).min_by(|a, b| a.1.total_cmp(&b.1));
            let (c, far) = match at_vertex {
                Some((v, far)) if far <= tol => (v, far),
                _ => (centroid, farthest(centroid)),
            };
            if far > tol {
                continue;
            }
            for k in 0..side.len() {
                let (r, col) = at(d, i, k);
                if let Some(h) = rows.get_mut(r).and_then(|row| row.get_mut(col)) {
                    let w = h[3];
                    *h = if rational { [c.x * w, c.y * w, c.z * w, w] } else { [c.x, c.y, c.z, 1.0] };
                }
            }
            made += 1;
        }
    }
    if made == 0 {
        return None;
    }
    let (u_knots, v_knots) = (u_knots.clone(), v_knots.clone());
    let surface = if rational {
        BSurface::RationalSpline { u_knots, v_knots, homogeneous: rows }
    } else {
        BSurface::Spline { u_knots, v_knots, points: rows.iter().map(|r| r.iter().map(|h| [h[0], h[1], h[2]]).collect()).collect() }
    };
    Some((surface, made))
}

/// A parabola as the record holds an edge on it: the exact spline over `[t0, t1]`, its
/// parameter the parabola's (`origin + f t² x + 2 f t y`, STEP `PARABOLA`).
pub(crate) fn parabola_curve(position: &Placement, focal: f64, [t0, t1]: [f64; 2]) -> BCurve {
    swept::parabola_spline(position, focal, t0, t1)
}

/// The parameter in [a, b] of the curve's point nearest `p`: samples along each knot span, every
/// sampled local minimum refined by golden-section search between its neighbours, and the nearest
/// kept. On a curve that closes there (`closed`: its points at `a` and `b` are one, its seam) the
/// seam is the first sample and the last, and its neighbours are those beside both: a point a hair
/// before the seam is as near the first sample as the last, and refined beside the first alone it
/// came out at the curve's start, as far from `p` as the seam is.
pub fn project(c: &CurveEval, a: f64, b: f64, knots: &[f64], p: Vec3, closed: bool) -> Option<f64> {
    let mut breaks: Vec<f64> = knots.iter().copied().filter(|k| *k > a && *k < b).collect();
    breaks.dedup();
    let spans = breaks.len() + 1;
    let per = (MAX_SAMPLES / spans).clamp(1, 8);
    let mut ts = Vec::with_capacity(spans * per + 1);
    let mut lo = a;
    for hi in breaks.into_iter().chain(std::iter::once(b)) {
        for k in 0..per {
            ts.push(lo + (hi - lo) * k as f64 / per as f64);
        }
        lo = hi;
    }
    ts.push(b);
    if ts.len() > MAX_SAMPLES {
        let stride = ts.len().div_ceil(MAX_SAMPLES);
        let last = *ts.last()?;
        ts = ts.into_iter().step_by(stride).collect();
        ts.push(last);
    }
    let dist = |t: f64| c.point(t).map_or(f64::INFINITY, |q| q.dist(p));
    let d: Vec<f64> = ts.iter().map(|t| dist(*t)).collect();
    let (best, _) = d.iter().enumerate().min_by(|x, y| x.1.total_cmp(y.1))?;
    let last = ts.len() - 1;
    let g = 0.5 * (5f64.sqrt() - 1.0);
    // The nearest parameter between the neighbours of sample `i`.
    let refined = |i: usize| -> Option<f64> {
        let mut x0 = *ts.get(i.saturating_sub(1))?;
        let mut x1 = *ts.get((i + 1).min(last))?;
        let (mut c1, mut c2) = (x1 - g * (x1 - x0), x0 + g * (x1 - x0));
        let (mut f1, mut f2) = (dist(c1), dist(c2));
        for _ in 0..200 {
            if x1 - x0 <= 1e-15 * (1.0 + x0.abs().max(x1.abs())) {
                break;
            }
            if f1 < f2 {
                x1 = c2;
                c2 = c1;
                f2 = f1;
                c1 = x1 - g * (x1 - x0);
                f1 = dist(c1);
            } else {
                x0 = c1;
                c1 = c2;
                f1 = f2;
                c2 = x0 + g * (x1 - x0);
                f2 = dist(c2);
            }
        }
        Some(0.5 * (x0 + x1))
    };
    let mut t = refined(best)?;
    // The seam of a closed curve: beside its other end too, and the nearer of the two.
    if closed && (best == 0 || best == last) {
        let other = refined(if best == 0 { last } else { 0 })?;
        if dist(other) < dist(t) {
            t = other;
        }
    }
    // A thread's helix winds tighter than its samples: the nearest sample can be on the next turn.
    let dip = |i: usize| {
        let at = |j: Option<usize>| j.and_then(|j| d.get(j)).copied().unwrap_or(f64::INFINITY);
        let here = at(Some(i));
        here < at(i.checked_sub(1)) && here <= at(Some(i + 1))
    };
    let dips = (0..ts.len()).filter(|&i| i != best && dip(i)).filter_map(refined);
    // Keep the best sampled parameter: an exact point on an interior knot must
    // not be replaced by a less accurate refinement beside that knot.
    let (t, _) = [a, b, *ts.get(best)?, t].into_iter().chain(dips).map(|t| (t, dist(t))).min_by(|x, y| x.1.total_cmp(&y.1))?;
    // Prefer the domain's ends when they are just as near (a vertex at the seam).
    let near_end = |e: f64| (dist(e) - dist(t)).abs() <= 1e-12 * (1.0 + p.len());
    Some(
        if near_end(a) {
            a
        } else if near_end(b) {
            b
        } else {
            t
        }
        .clamp(a, b),
    )
}
