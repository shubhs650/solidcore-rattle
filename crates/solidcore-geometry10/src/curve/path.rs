// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::path` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::curve::path::*;
pub(crate) use ::solidcore_geometry7::curve::path::*;
pub(crate) use ::solidcore_geometry9::curve::path::*;
use crate::methods::*;

use std::f64::consts::TAU;

use crate::curve::arc::{arcs_on_one_circle, at_angle, ArcDefinition};
use crate::curve::curve::p3::compute_crvs_normal;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::Ellipse;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{
    distance, dot, gamma, one_minus_dot, unit, unit_error, unit_error_of, Bounded, Verdict,
};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;

/// Whether `path` is lines end to end along one line: the gaps within `tol.gap`, each
/// line longer than `tol.length` and going forward along the chord from the path's
/// start to its end, and every line's ends within `tol.gap` of that chord's line. Then
/// the chord's direction and length, so a sweep along them ends where the path does.
///
/// # Errors
///
/// Those of [`Curve::ends`].
pub fn path_as_line(
    k: &Kernel,
    path: &[&Curve],
    tol: &PathTolerances,
) -> Result<PathShape<LinePath>> {
    let mut reading = Reading::NEW;
    let mut ends = Vec::new();
    for (i, c) in path.iter().enumerate() {
        if !matches!(c.kind(), CurveKind::Line(_)) {
            return Ok(PathShape::Not);
        }
        let e = c.ends(k)?;
        if let Some(&(_, p)) = ends.last() {
            if !reading.need(distance(e.start, p).at_most(tol.gap), i, PathCheck::Gap) {
                return Ok(PathShape::Not);
            }
        }
        if !reading.need(
            distance(e.end, e.start).above(tol.length),
            i,
            PathCheck::Length,
        ) {
            return Ok(PathShape::Not);
        }
        ends.push((e.start, e.end));
    }
    let (Some(&(a0, _)), Some(&(_, b1))) = (ends.first(), ends.last()) else {
        return Ok(PathShape::Not);
    };
    let chord = distance(b1, a0);
    let last = ends.len().saturating_sub(1);
    if !reading.need(chord.above(tol.length), last, PathCheck::Length) {
        return Ok(PathShape::Not);
    }
    let Some((u, eu)) = direction(a0, b1, chord.value) else {
        return Ok(PathShape::Not);
    };
    for (i, &(a, b)) in ends.iter().enumerate() {
        let Some((d, ed)) = direction(a, b, (b - a).length()) else {
            return Ok(PathShape::Not);
        };
        let ok = reading.need(dot(d, u, ed, eu).above(0.0), i, PathCheck::Forward)
            && reading.need(
                off_line(a, a0, u, eu).at_most(tol.gap),
                i,
                PathCheck::OffLine,
            )
            && reading.need(
                off_line(b, a0, u, eu).at_most(tol.gap),
                i,
                PathCheck::OffLine,
            );
        if !ok {
            return Ok(PathShape::Not);
        }
    }
    Ok(reading.give(LinePath {
        direction: u,
        length: chord.value,
    }))
}

/// Whether `path` is arcs end to end about one axis: every piece an arc on the first's
/// circle to `tol.gap` ([`arcs_on_one_circle`]: centre, radius, and axis at the rim),
/// consecutive ends within `tol.gap`, every arc's end within `tol.gap` of the first's
/// circle where the run has turned to ([`at_angle`]), and the total turn at most a full
/// turn (to a relative `1e-12`).
///
/// # Errors
///
/// Those of [`Curve::ends`] and [`ArcDefinition::placement`].
pub fn path_as_arc(
    k: &Kernel,
    path: &[PathPiece],
    tol: &PathTolerances,
) -> Result<PathShape<ArcPath>> {
    let mut reading = Reading::NEW;
    let mut arcs = Vec::new();
    for piece in path {
        let Some(arc) = piece.arc() else {
            return Ok(PathShape::Not);
        };
        arcs.push(arc);
    }
    let Some(&first) = arcs.first() else {
        return Ok(PathShape::Not);
    };
    let Some(axis) = unit(first.axis) else {
        return Ok(PathShape::Not);
    };
    let (mut t, mut size, mut prev) = (first.start, first.start.abs(), None::<Point3>);
    for (i, (piece, arc)) in path.iter().zip(&arcs).enumerate() {
        let e = piece.curve().ends(k)?;
        t += arc.sweep();
        size += arc.sweep().abs();
        let n = i.saturating_add(2);
        let meets = prev.map_or(Verdict::Yes, |p| distance(e.start, p).at_most(tol.gap));
        let reached = at_angle(first, t, gamma(n) * size, e.end, tol.gap)?;
        let ok = reading.need(
            arcs_on_one_circle(first, arc, tol.gap)?.circle,
            i,
            PathCheck::Circle,
        ) && reading.need(meets, i, PathCheck::Gap)
            && reading.need(reached, i, PathCheck::Reached);
        if !ok {
            return Ok(PathShape::Not);
        }
        prev = Some(e.end);
    }
    let angle = t - first.start;
    Ok(if angle <= TAU * (1.0 + 1e-12) {
        reading.give(ArcPath {
            centre: first.centre,
            axis,
            angle,
        })
    } else {
        PathShape::Not
    })
}

/// The segments of `path`, each piece a line or an arc, from the pieces' start points;
/// `None` for fewer than two pieces or a piece of another kind.
fn segments_of(k: &Kernel, path: &[PathPiece]) -> Result<Option<Vec<Segment>>> {
    if path.len() < 2 {
        return Ok(None);
    }
    let mut out = Vec::new();
    for piece in path {
        let e = piece.curve().ends(k)?;
        out.push(match piece.arc() {
            None if matches!(piece.curve().kind(), CurveKind::Line(_)) => Segment::Line {
                start: e.start,
                end: e.end,
            },
            Some(arc) => Segment::Arc {
                start: e.start,
                centre: arc.centre,
                axis: arc.axis,
                angle: arc.sweep(),
            },
            None => return Ok(None),
        });
    }
    Ok(Some(out))
}

/// Whether `path` is two or more lines and arcs end to end, each leaving in the
/// direction the one before arrives in ([`segments_join`]), and open (its ends more
/// than `tol.closed` apart): then its segments, from the pieces' start points.
///
/// # Errors
///
/// Those of [`Curve::ends`].
pub fn path_as_segments(
    k: &Kernel,
    path: &[PathPiece],
    tol: &PathTolerances,
) -> Result<PathShape<Vec<Segment>>> {
    let Some(out) = segments_of(k, path)? else {
        return Ok(PathShape::Not);
    };
    let mut reading = Reading::NEW;
    match segments_join(&out, tol) {
        PathShape::Is(()) => {}
        PathShape::Not => return Ok(PathShape::Not),
        PathShape::Undecided(d) => reading.doubt = Some(d),
    }
    let (Some(first), Some(last)) = (out.first(), out.last()) else {
        return Ok(PathShape::Not);
    };
    let (end, end_bound) = last.end();
    let gap = distance(first.start(), end);
    let open = Bounded {
        value: gap.value,
        bound: gap.bound + end_bound,
    };
    let last = out.len().saturating_sub(1);
    if !reading.need(open.above(tol.closed), last, PathCheck::Open) {
        return Ok(PathShape::Not);
    }
    Ok(reading.give(out))
}

/// Whether `path` is two or more lines and arcs end to end round one closed loop, each
/// leaving in the direction the one before arrives in and the first in the direction
/// the last arrives in ([`segments_close`]): then its segments, from the pieces' start
/// points. The closed counterpart of [`path_as_segments`].
///
/// # Errors
///
/// Those of [`Curve::ends`].
pub fn path_as_closed_segments(
    k: &Kernel,
    path: &[PathPiece],
    tol: &PathTolerances,
) -> Result<PathShape<Vec<Segment>>> {
    let Some(out) = segments_of(k, path)? else {
        return Ok(PathShape::Not);
    };
    Ok(match segments_close(&out, tol) {
        PathShape::Is(()) => PathShape::Is(out),
        PathShape::Not => PathShape::Not,
        PathShape::Undecided(d) => PathShape::Undecided(d),
    })
}

/// Whether `curves`, in order, run end to end round one closed loop: each curve's end
/// within `gap` of the next one's start, and the last's of the first's (certified).
/// No curves is no loop.
///
/// # Errors
///
/// Those of [`Curve::ends`].
pub fn closed_loop(k: &Kernel, curves: &[Curve], gap: f64) -> Result<Verdict> {
    let mut ends = Vec::new();
    for c in curves {
        ends.push(c.ends(k)?);
    }
    if ends.is_empty() {
        return Ok(Verdict::No);
    }
    let mut v = Verdict::Yes;
    for (i, e) in ends.iter().enumerate() {
        // The next curve round the loop (the first after the last).
        let after = if i + 1 == ends.len() { 0 } else { i + 1 };
        let Some(next) = ends.get(after) else {
            return Ok(Verdict::No);
        };
        v = v.and(distance(next.start, e.end).at_most(gap));
    }
    Ok(v)
}

/// Whether `curves`, end to end in order, come back to where they start: the last one's end
/// within `tol` of the first one's start, by the plain distance between the two points (not
/// certified; [`closed_loop`] proves every join). No curves do not.
///
/// # Errors
///
/// Those of [`Curve::ends`].
pub fn ends_meet(k: &Kernel, curves: &[Curve], tol: f64) -> Result<bool> {
    let (Some(head), Some(tail)) = (curves.first(), curves.last()) else {
        return Ok(false);
    };
    Ok((head.ends(k)?.start - tail.ends(k)?.end).length() <= tol)
}

/// The runs of `curves`, in order, that each close a loop: a run's curves taken as end to end,
/// its last ending within `tol` of where its first starts (the plain distance, not
/// certified). One run of them all when they do not split into closed loops that way (no
/// curves, or curves left over after the last loop closes).
///
/// # Errors
///
/// Those of [`Curve::ends`].
pub fn loop_runs(k: &Kernel, curves: &[Curve], tol: f64) -> Result<Vec<std::ops::Range<usize>>> {
    let mut out = Vec::new();
    let mut from = 0;
    let mut first = None;
    for (i, c) in curves.iter().enumerate() {
        let e = c.ends(k)?;
        let start = *first.get_or_insert(e.start);
        if (e.end - start).length() <= tol {
            out.push(from..i + 1);
            from = i + 1;
            first = None;
        }
    }
    if from != curves.len() || out.is_empty() {
        return Ok(std::iter::once(0..curves.len()).collect());
    }
    Ok(out)
}

/// Whether `point` lies off the slab the planar profile `curves` lies in by more than `ratio`
/// times the profile's size (at least 1). The slab is about the plane through the profile's
/// first control point square to `n`, the profile's normal as [`compute_crvs_normal`]
/// computes it, made unit and used as a given vector (so its own error does not enter); its
/// half-width `delta` is the largest distance of a control point from that plane (so, by the
/// convex hulls, of any point of the profile), certified. The point must lie farther than
/// `delta + ratio * max(1, size)` from the plane, certified. That is what is proved: the
/// point is off the slab, not off the profile's own plane extended (a thin profile's own
/// plane may tilt within the slab by up to `2 delta` over its width). A profile of another
/// kind of curve, with a weight not positive, or of no size is `No`.
///
/// # Errors
///
/// `InvalidInput` for no curves; those of [`compute_crvs_normal`] and the curves' nets.
pub fn point_off_plane_of(
    k: &Kernel,
    curves: &[Curve],
    point: Point3,
    ratio: f64,
) -> Result<Verdict> {
    if curves.is_empty() {
        return Err(SolidError::invalid_input(
            "curve::path::point_off_plane_of",
            "no curves",
        ));
    }
    let Some(n) = unit(compute_crvs_normal(k, curves)?) else {
        return Ok(Verdict::No);
    };
    let Some(points) = hull(curves)? else {
        return Ok(Verdict::No);
    };
    let Some(&c0) = points.first() else {
        return Ok(Verdict::No);
    };
    let (mut size, mut delta) = (0.0_f64, 0.0_f64);
    for &q in &points {
        size = size.max(distance(q, c0).value * (1.0 - gamma(6)));
        let off = off_plane(q, c0, n, unit_error());
        delta = delta.max((off.value + off.bound) * (1.0 + gamma(2)));
    }
    if size.is_nan() || size <= 0.0 {
        return Ok(Verdict::No);
    }
    // The size rounded up where it scales the ratio.
    let up = size * (1.0 + 2.0 * gamma(6));
    let floor = (ratio * up.max(1.0) + delta) * (1.0 + gamma(4));
    let h = off_plane(point, c0, n, unit_error());
    let value = h.value - floor;
    Ok(Bounded {
        value,
        bound: h.bound + gamma(1) * (h.value + floor),
    }
    .above(0.0))
}
