// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::step_window` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::step_window::*;
pub(crate) use ::solidcore_geometry7::surface::step_window::*;
pub(crate) use ::solidcore_geometry8::surface::step_window::*;
pub(crate) use ::solidcore_geometry9::surface::step_window::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface::p1::LocationType;
use crate::nurbs::b_spline_surface_n_lib::EvaluateFlags;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW};
use crate::nurbs::nurbs_crv::create_bez_segments;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled;

/// The STEP (u, v) window of a face on `surface`: the box its boundary spans, plus
/// `margin`, as [`Surface::adjust_step_uv_domain`] takes it.
///
/// `loops` are the face's edge loops ([`BoundaryEdge`]), the outer loop first;
/// `vertices` the points of its vertex loops (an apex or a pole); `tol` the distance
/// within which the boundary lies on the surface.
///
/// **Exact.** Between its stationary points an edge's u and v are monotone, so an
/// edge's extremes are at its ends or where `du/dt` or `dv/dt` vanishes. Those are
/// found in closed form for lines and conics (`ELLIPSE`, `CIRCLE`) on a plane (the
/// extremes of `(P - O) . X` and `(P - O) . Y`), on a cone or cylinder (the height)
/// and on a sphere (the latitude), and for the angle about the axis of every surface
/// of revolution (`((P - O) x P') . Z = 0`, a sine equation on a conic); a circle
/// about the axis is an iso line, a line keeps its angle, and a curve in a plane
/// through the axis keeps its angle and its profile parameter is monotone. The rest
/// (other curve kinds; a torus's tube angle, a revolution's profile parameter and an
/// extrusion's parameters off those cases) are certified: on each exact Bezier piece
/// of the edge (its NURB's segments, or its line and conic arcs) a polynomial whose
/// roots include every stationary point (the rate's numerator through the chain rule:
/// `X . P'` on a plane, `((P - O) x P') . Z` for the angle, `Z . P'` for a height or a
/// latitude; for a tube angle the square that clears its root; for a profile or an
/// extrusion parameter, where the point's meridian or cross-section coordinates are
/// stationary) has its roots isolated by Descartes' rule of signs on its Bernstein
/// coefficients, halving each bracket until it has no sign change or exactly one,
/// which [`LocalSolve1d::solve_by_bisection`] solves. Extra roots are harmless (they
/// only split a monotone piece); none is lost. Surfaces with no such polynomial
/// (B-spline surfaces and the other kinds) are refused.
///
/// **Units and parameterisations** are the kernel's STEP ones
/// ([`Surface::evaluate_step_point`], read with [`Surface::step_inversion_unbounded`],
/// whatever the surface's current domain): a plane's `O + u sx X + v sy Y`, a cone's or
/// cylinder's angle in degrees and height along the axis, a sphere's longitude and
/// latitude in degrees, a torus's angle about the axis and round the tube in degrees,
/// a surface of revolution's angle in degrees and its profile's STEP parameter, and
/// the natural parameters of the other kinds.
///
/// **Periodic directions** (the angle of every surface of revolution, a torus's tube
/// angle and the profile angle of a revolved conic) are unwound along each loop, and
/// each later loop is moved by whole periods to where the box over it and the loops
/// before it is smallest (into the period of the first). A direction that a loop goes
/// round, or that the boundary spans by a full turn, is exactly one period. A face
/// whose loops go round the angle once more one way than the other contains what lies
/// on their left: its box reaches it (a sphere's pole, a cone's apex, the end of a
/// revolution's profile on the axis; a torus's whole tube). At a point on the axis
/// the angle is undefined: the loop passes round it on the face's side, from the angle
/// it arrives along to the one it leaves along. A face without edge loops on a sphere
/// or a torus is the whole surface.
///
/// **The result's angles** are moved by whole periods to start in `[0, 360)`, and
/// then one period down if they end above 360, within the kernel's angular limits
/// `-360 <= min <= max <= 360` (as [`crate::curve::step_edge::edge_interval`] keeps an
/// arc): a band from 300 degrees over the seam to 60 is `-60..60`, a full turn from 90
/// degrees `-270..90`.
///
/// **The margin** is added on each side of every direction that is not a full turn,
/// never beyond a sphere's poles, a cone's apex or, for the other kinds, the
/// surface's maximum analytic domain ([`Surface::max_analytic_domain`]) in its
/// directions that are not periodic; an angle widened to a full turn or more is one
/// period.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a `tol` or a margin that is negative or not
/// finite, an empty loop, an edge interval that is not finite or ends below its start,
/// an edge or vertex farther than `tol` from a plane, cone, cylinder, sphere, torus or
/// surface of revolution,
/// no edge loop on a surface that is not closed, a face whose loops wind round the
/// angle more than once more one way than the other, or that reaches a side its
/// surface does not close (a cylinder bounded by one circle).
/// [`SolidError::Unsupported`] for a loop through a point on the axis along the axis,
/// an edge without a closed form on a surface without a polynomial for its stationary
/// points (a B-spline surface, an extrusion of a profile not across its direction), an
/// edge curve without an exact NURB, and a root isolation past
/// [`MAX_ISOLATION_BRACKETS`]. Those of [`Surface::step_inversion_unbounded`],
/// [`Surface::evaluate_step`], [`Surface::max_analytic_domain`], the surface's copy
/// for evaluation and the curves' evaluations.
pub fn face_window(
    k: &Kernel,
    surface: &Surface,
    loops: &[Vec<BoundaryEdge<'_>>],
    vertices: &[Point3],
    margin: WindowMargin,
    tol: f64,
) -> Result<Extent2d> {
    if !(tol.is_finite() && tol >= 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "tolerance negative or not finite",
        ));
    }
    if !(margin.u.is_finite() && margin.u >= 0.0 && margin.v.is_finite() && margin.v >= 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "margin negative or not finite",
        ));
    }
    let map = Map::of(surface, tol)?;
    if loops.is_empty() {
        return map.whole();
    }

    let mut boxes: Vec<LoopBox> = Vec::new();
    for edges in loops {
        boxes.push(loop_box(k, &map, edges)?);
    }

    let mut window = [Range::empty(), Range::empty()];
    for (d, range) in window.iter_mut().enumerate() {
        for b in &boxes {
            let Some(r) = b.ranges.get(d).copied().flatten() else {
                continue;
            };
            *range = if map.periodic(d) && range.is_set() {
                range.union(&r.shifted_beside(range))
            } else {
                range.union(&r)
            };
        }
    }
    for &p in vertices {
        let q = map.params(k, p)?;
        for (d, range) in window.iter_mut().enumerate() {
            if let (false, Some(x)) = (map.periodic(d), q.get(d)) {
                range.add(x);
            }
        }
    }

    // a full turn round a periodic direction is one period
    let mut full = [false, false];
    for (d, f) in full.iter_mut().enumerate() {
        let wound = boxes.iter().any(|b| b.winding(d) != 0);
        let span = window.get(d).map_or(0.0, Range::length);
        *f = map.periodic(d) && (wound || span >= PERIOD);
    }

    // loops round the axis more one way than the other: the face reaches what closes
    // the surface on their left
    for d in 0..2 {
        let net: i64 = boxes.iter().map(|b| b.winding(d)).sum();
        if net == 0 {
            continue;
        }
        if net.abs() > 1 {
            return Err(SolidError::invalid_input(
                OP,
                "loops winding round the surface more than once",
            ));
        }
        // the left of a loop running up u is above it; of one running up v, below u
        let other = 1 - d;
        if map.periodic(other) {
            if let Some(f) = full.get_mut(other) {
                *f = true;
            }
            continue;
        }
        let up = d == 0 && net > 0;
        let bound = map.closing_bound(k, other, up)?;
        if let Some(r) = window.get_mut(other) {
            r.add(bound);
        }
    }

    let mut out = [Range::empty(), Range::empty()];
    for (d, o) in out.iter_mut().enumerate() {
        let r = window.get(d).copied().unwrap_or_default();
        if !r.is_set() {
            return Err(SolidError::invalid_input(OP, "a boundary without points"));
        }
        let m = if d == 0 { margin.u } else { margin.v };
        let (mut lo, mut hi) = (r.lo, r.hi);
        if full.get(d).copied().unwrap_or(false) {
            hi = lo + PERIOD;
        } else if map.periodic(d) {
            lo -= m;
            hi += m;
            if hi - lo >= PERIOD {
                hi = lo + PERIOD;
            }
        } else {
            let (min, max) = map.limits(k, d)?;
            lo = lo.min((lo - m).max(min));
            hi = hi.max((hi + m).min(max));
        }
        if map.periodic(d) {
            let turns = (lo / PERIOD).floor();
            lo -= turns * PERIOD;
            hi -= turns * PERIOD;
            if hi > PERIOD {
                lo -= PERIOD;
                hi -= PERIOD;
            }
        }
        *o = Range { lo, hi };
    }
    let [u, v] = out;
    Ok(Extent2d::from_bounds(u.lo, v.lo, u.hi, v.hi))
}

/// The ranges and windings of one loop.
fn loop_box(k: &Kernel, map: &Map<'_>, edges: &[BoundaryEdge<'_>]) -> Result<LoopBox> {
    if edges.is_empty() {
        return Err(SolidError::invalid_input(OP, "an empty loop"));
    }
    let mut curves = Vec::new();
    let mut nodes: Vec<Node> = Vec::new();
    for (i, e) in edges.iter().enumerate() {
        let c = EdgeCurve::new(k, e)?;
        let mut ts = vec![c.from];
        ts.extend(c.stationary(map)?);
        ts.push(c.to);
        for t in ts {
            let (p, _) = c.at(k, t, false)?;
            nodes.push(Node {
                edge: i,
                t,
                params: map.params(k, p)?,
            });
        }
        curves.push(c);
    }

    let mut ranges = [None, None];
    let mut windings = [0, 0];
    for (d, (range, winding)) in ranges.iter_mut().zip(windings.iter_mut()).enumerate() {
        let (r, turns) = if map.periodic(d) {
            unwind(k, map, &curves, &nodes, d)?
        } else {
            let mut r = Range::empty();
            for x in nodes.iter().filter_map(|n| n.params.get(d)) {
                r.add(x);
            }
            (r, 0)
        };
        *range = r.is_set().then_some(r);
        *winding = turns;
    }
    Ok(LoopBox { ranges, windings })
}

/// The values of periodic direction `d` along a loop, unwound, and how many periods
/// the loop goes round.
fn unwind(
    k: &Kernel,
    map: &Map<'_>,
    curves: &[EdgeCurve<'_>],
    nodes: &[Node],
    d: usize,
) -> Result<(Range, i64)> {
    let n = nodes.len();
    let Some(start) = nodes.iter().position(|x| x.params.get(d).is_some()) else {
        return Ok((Range::empty(), 0));
    };
    let mut c = nodes
        .get(start)
        .and_then(|x| x.params.get(d))
        .unwrap_or(0.0);
    let origin = c;
    let mut range = Range::empty();
    range.add(c);
    // the value the loop arrived at an axis point with, and whether the point is at
    // the top of v
    let mut pole: Option<(f64, bool)> = None;
    for step in 0..n {
        let (ia, ib) = ((start + step) % n, (start + step + 1) % n);
        let (Some(a), Some(b)) = (nodes.get(ia), nodes.get(ib)) else {
            continue;
        };
        // a piece along one edge (the next node on it), or the join of two edges (also
        // the end of a loop's only edge back to its start)
        let edge = curves
            .get(a.edge)
            .filter(|_| ib == ia + 1 && a.edge == b.edge && a.t != b.t);
        match (a.params.get(d), b.params.get(d), edge) {
            (Some(x), Some(y), Some(e)) => {
                c += turn(k, map, e, (a.t, x), (b.t, y), d, 0)?;
                range.add(c);
            }
            (Some(x), Some(y), None) => {
                c += nearest(y - x);
                range.add(c);
            }
            (Some(x), None, e) => {
                // onto the axis, along the angle it arrives from
                if let Some(e) = e {
                    let arrival = limit(map, e.toward(k, b.t, a.t)?)?;
                    c += turn(k, map, e, (a.t, x), (b.t, arrival), d, 0)?;
                    range.add(c);
                }
                pole = Some((c, b.params.v > a.params.v));
            }
            (None, _, None) => {}
            (None, y, Some(e)) => {
                let departure = limit(map, e.toward(k, a.t, b.t)?)?;
                if let Some((arrived, top)) = pole.take() {
                    // round the axis point on the face's side, the loop's left: down the
                    // angle at the top of v, up it at the bottom
                    c = arrived
                        + if top {
                            -(arrived - departure).rem_euclid(PERIOD)
                        } else {
                            (departure - arrived).rem_euclid(PERIOD)
                        };
                    range.add(c);
                }
                if let Some(y) = y {
                    c += turn(k, map, e, (a.t, departure), (b.t, y), d, 0)?;
                    range.add(c);
                } else {
                    // from the axis back to it
                    let arrival = limit(map, e.toward(k, b.t, a.t)?)?;
                    c += turn(k, map, e, (a.t, departure), (b.t, arrival), d, 0)?;
                    range.add(c);
                    pole = Some((c, b.params.v > a.params.v));
                }
            }
        }
    }
    let turns = ((c - origin) / PERIOD).round() as i64;
    Ok((range, turns))
}

/// How far periodic direction `d` turns along `e` from `(ta, xa)` to `(tb, xb)`, a piece
/// on which it is monotone: the difference of the values taken round the period the
/// way the rate at the middle runs, over the piece's quarters ([`MIN_SPLIT_DEPTH`]
/// halvings), each halved further until it turns by at most half a period (past
/// [`MAX_SPLIT_DEPTH`] halvings, the nearest way).
fn turn(
    k: &Kernel,
    map: &Map<'_>,
    e: &EdgeCurve<'_>,
    (ta, xa): (f64, f64),
    (tb, xb): (f64, f64),
    d: usize,
    depth: usize,
) -> Result<f64> {
    let tm = 0.5 * (ta + tb);
    let (p, dp) = e.at(k, tm, false)?;
    let q = map.params(k, p)?;
    let rate = map.rates(k, p, dp, &q)?.get(d).copied().unwrap_or(0.0) * (tb - ta).signum();
    if rate == 0.0 || !rate.is_finite() {
        return Ok(nearest(xb - xa));
    }
    let s = rate.signum();
    let along = (s * (xb - xa)).rem_euclid(PERIOD);
    // a piece of a whole turn has equal ends: it is never taken whole
    if along <= PERIOD / 2.0 && depth >= MIN_SPLIT_DEPTH {
        return Ok(s * along);
    }
    let (Some(xm), true) = (q.get(d), depth < MAX_SPLIT_DEPTH) else {
        return Ok(nearest(xb - xa));
    };
    Ok(turn(k, map, e, (ta, xa), (tm, xm), d, depth + 1)?
        + turn(k, map, e, (tm, xm), (tb, xb), d, depth + 1)?)
}
