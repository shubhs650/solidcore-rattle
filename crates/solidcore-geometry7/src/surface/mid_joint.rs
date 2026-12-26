// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::mid_joint` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::mid_joint::*;

use crate::error::{Result, SolidError};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::Point2;
use crate::nurbs::math::gamma;
use crate::prism::profile::{Area, Loop2, Region2, Seg2};
use crate::surface::face_pair::OutwardPlane;
use crate::surface::mid_sheet::{in_frame, Frame};
use std::f64::consts::TAU;

/// The line two planes meet in, or `None` when they are parallel within the angular tolerance
/// (whether they face the same way or opposite ways), or so near parallel that no point of the
/// line can be placed within the zone tolerance of both at this precision.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a point or normal that is not finite, or a normal of zero
/// length.
pub fn planes_meeting(
    kernel: &Kernel,
    a: &OutwardPlane,
    b: &OutwardPlane,
) -> Result<Option<Line3>> {
    if !(finite(a.point) && finite(b.point) && finite(a.outward) && finite(b.outward)) {
        return Err(SolidError::InvalidInput {
            operation: MEET,
            reason: "a plane's point and normal must be finite",
        });
    }
    let (ua, ub) = (a.outward.unitize()?, b.outward.unitize()?);
    let along = ua.cross(ub);
    let sine_squared = along.length_squared();
    let tol = det::sin(kernel.tolerances.ang_tol_rad());
    // Parallel within the angular tolerance, or to working precision (no direction to unitize).
    if sine_squared <= tol * tol || sine_squared < crate::math::EFF_ZERO_SQ {
        return Ok(None);
    }
    // The point of both planes nearest the origin: with n = ua × ub and d the planes' offsets,
    // p = (da (ub × n) + db (n × ua)) / |n|^2, for p . ua = da (ua . (ub × n) = n . n), p . ub = db
    // and p . n = 0. It is built from n alone, not from 1 - (ua . ub)^2, which loses its digits
    // to cancellation as the planes near parallel.
    let (da, db) = (a.point.dot(ua), b.point.dot(ub));
    let point = ((ub.cross(along) * da) + (along.cross(ua) * db)) * (1.0 / sine_squared);
    // Planes so near parallel (under a tiny angular tolerance) that rounding moves the point off
    // either plane by more than the zone tolerance meet in no line this precision can place; nor
    // do planes whose point overflows (a NaN residual fails the test).
    let zone = kernel.tolerances.zone_tol_3d;
    if !(point.distance_along(a.point, ua).abs() <= zone
        && point.distance_along(b.point, ub).abs() <= zone)
    {
        return Ok(None);
    }
    Ok(Some(Line3 {
        point,
        direction: along.unitize()?,
    }))
}

/// Where two lines in one plane cross, or `None` when they are parallel within the angular
/// tolerance.
fn crossing(
    kernel: &Kernel,
    (p, d): (Point3, Vec3),
    (q, e): (Point3, Vec3),
) -> Result<Option<Point3>> {
    let n = d.cross(e);
    let n2 = n.length_squared();
    let sine = det::sin(kernel.tolerances.ang_tol_rad());
    if n2 <= sine * sine {
        return Ok(None);
    }
    let r = q - p;
    let (t, s) = (r.cross(e).dot(n) / n2, r.cross(d).dot(n) / n2);
    let (on_first, on_second) = (p + (d * t), q + (e * s));
    // Lines meant to cross in a plane do; skew ones are not this polygon's plane.
    if (on_first - on_second).length() > kernel.tolerances.zone_tol_3d {
        return Err(SolidError::InvalidInput {
            operation: MOVE,
            reason: "the line is not in the polygon's plane",
        });
    }
    Ok(Some(on_first))
}

/// The sides of `polygon` (each by its first corner's index, in order) that lie along `along`:
/// both its ends within `slack` of the line, the side parallel to it within the angular
/// tolerance, and for a [`Along::Segment`] both ends within the segment's ends, `slack` past
/// them allowed. A side or segment no longer than `slack` has no direction to compare and lies
/// along nothing (a wall's edge square to the halfway plane is seen there as a point).
///
/// # Errors
/// [`SolidError::InvalidInput`] for fewer than three or more than [`MAX_CORNERS`] corners, a
/// corner, point or direction that is not finite, a line's direction of zero length, or a
/// `slack` that is negative or not finite.
pub fn sides_along(
    kernel: &Kernel,
    polygon: &[Point3],
    along: &Along,
    slack: f64,
) -> Result<Vec<usize>> {
    let bad = |reason| SolidError::InvalidInput {
        operation: SIDES,
        reason,
    };
    let n = polygon.len();
    corner_count(SIDES, n)?;
    if !polygon.iter().all(|p| finite(*p)) {
        return Err(bad("corners must be finite"));
    }
    if !(slack.is_finite() && slack >= 0.0) {
        return Err(bad("the slack is a finite length, zero or more"));
    }
    // The line, its unit direction, and the stretch of it a side must lie within (unbounded for
    // a whole line).
    let (origin, unit, extent) = match along {
        Along::Segment([s0, s1]) => {
            if !(finite(*s0) && finite(*s1)) {
                return Err(bad("the segment's ends must be finite"));
            }
            // Ends so far apart that their difference overflows: the segment's extent cannot be
            // read, which is no answer either way.
            let d = *s1 - *s0;
            if !finite(d) {
                return Err(bad("the segment's ends are too far apart to measure"));
            }
            // A segment longer than the slack: one no longer is an edge seen (nearly) end on, and
            // a side within the slack of it could as well be a side across the wall from it.
            match d.length_and_unit() {
                Some((length, unit)) if length > slack => (*s0, unit, Some(length)),
                _ => return Ok(Vec::new()),
            }
        }
        Along::Line(line) => {
            if !(finite(line.point) && finite(line.direction)) {
                return Err(bad("the line must be finite"));
            }
            let unit = line
                .direction
                .length_and_unit()
                .map(|(_, unit)| unit)
                .ok_or_else(|| bad("the line's direction has zero length"))?;
            (line.point, unit, None)
        }
    };
    let sine = det::sin(kernel.tolerances.ang_tol_rad());
    // A point on the line within `slack` (and, on a segment, within its ends with `slack`).
    let on = |p: Point3| {
        let r = p - origin;
        let t = r.dot(unit);
        (r - (unit * t)).length() <= slack
            && extent.is_none_or(|length| t >= -slack && t <= length + slack)
    };
    let mut out = Vec::new();
    for k in 0..n {
        let (Some(a), Some(b)) = (polygon.get(k).copied(), polygon.get(next(k, n)).copied()) else {
            continue;
        };
        let Some((length, side)) = (b - a).length_and_unit() else {
            continue;
        };
        if length > slack && side.cross(unit).length() <= sine && on(a) && on(b) {
            out.push(k);
        }
    }
    Ok(out)
}

/// The sides of `polygon` (each by its first corner's index, in order) that already lie on
/// `line`: [`sides_along`] the whole line within the zone tolerance, the kernel's own
/// "coincident". A side moved onto a line lies on it to rounding; one within the zone of it needs
/// no move, and keeps its corners as they are, to the last bit (a move would only round them
/// again).
///
/// # Errors
/// As [`sides_along`]: fewer than three or more than [`MAX_CORNERS`] corners, a corner or line
/// that is not finite, or a line's direction of zero length.
pub fn sides_on_line(kernel: &Kernel, polygon: &[Point3], line: &Line3) -> Result<Vec<usize>> {
    sides_along(
        kernel,
        polygon,
        &Along::Line(*line),
        kernel.tolerances.zone_tol_3d,
    )
}

/// Moves edge `edge` of `polygon` (from corner `edge` to the corner after it) onto `line`, and
/// meets the edges beside it again there: the two corners of the edge slide along their
/// neighbouring edges to the line. The sheet grows where the line lies outside the polygon and
/// shrinks where it lies inside; a side already on the line is moved too, its corners met again
/// there ([`sides_on_line`] says whether it needs to be). One that cannot be moved there says why
/// ([`EdgeMove`]). A side beside it that shrinks to nothing (a wall no taller than the plate it
/// stands in) is no fold.
///
/// # Errors
/// [`SolidError::InvalidInput`] for fewer than three or more than [`MAX_CORNERS`] corners, a
/// corner or line that is not finite, an edge index past the corners, a line's direction of zero
/// length, or a line that is not in the polygon's plane (it does not meet a neighbouring edge
/// within the zone tolerance).
pub fn move_edge_onto_line(
    kernel: &Kernel,
    polygon: &[Point3],
    edge: usize,
    line: &Line3,
) -> Result<EdgeMove> {
    let bad = |reason| SolidError::InvalidInput {
        operation: MOVE,
        reason,
    };
    let n = polygon.len();
    corner_count(MOVE, n)?;
    if !polygon.iter().all(|p| finite(*p)) || !finite(line.point) || !finite(line.direction) {
        return Err(bad("corners and the line must be finite"));
    }
    // Before `next(edge, n)`, whose `edge + 1` would overflow at `usize::MAX`.
    if edge >= n {
        return Err(bad("an edge past the corners"));
    }
    let corner = |i: usize| {
        polygon
            .get(i)
            .copied()
            .ok_or_else(|| bad("an edge past the corners"))
    };
    let (k, k1) = (edge, next(edge, n));
    let (a, b) = (corner(k)?, corner(k1)?);
    let along = line.direction.unitize()?;
    let zone = kernel.tolerances.zone_tol_3d;
    // A side with no length (within the zone), or one beside it (an earlier move closed it up):
    // no direction to compare, or for a corner to slide along.
    if (b - a).length() <= zone {
        return Ok(EdgeMove::Collapsed { side: k });
    }
    // The unit direction of a vector known not to be zero (a side longer than the zone, a cross
    // of lines that crossed), at any length. [`Vec3::unitize`] first, as before #24285: its
    // bits are the ones every move made before, so square-capped walls keep their sheets to the
    // last bit. It refuses a vector shorter than 1e-12, which a zone tolerance or an angular one
    // of zero lets through; only those are scaled first ([`Vec3::length_and_unit`]), which
    // rounds differently.
    let unit = |v: Vec3| {
        v.unitize()
            .ok()
            .or_else(|| v.length_and_unit().map(|(_, u)| u))
            .ok_or_else(|| bad("a side or a crossing with no direction"))
    };
    let sine = det::sin(kernel.tolerances.ang_tol_rad());
    if unit(b - a)?.cross(along).length() > sine {
        return Ok(EdgeMove::NotParallel);
    }
    let (kp, kq) = (before(k, n), next(k1, n));
    let (p, q) = (corner(kp)?, corner(kq)?);
    for (from, to, side) in [(p, a, kp), (b, q, k1)] {
        if (to - from).length() <= zone {
            return Ok(EdgeMove::Collapsed { side });
        }
    }
    let line_of =
        |from: Point3, to: Point3| -> Result<(Point3, Vec3)> { Ok((from, unit(to - from)?)) };
    let target = (line.point, along);
    let (first, second) = (line_of(p, a)?, line_of(b, q)?);
    let Some(new_a) = crossing(kernel, first, target)? else {
        return Ok(EdgeMove::NotParallel);
    };
    let Some(new_b) = crossing(kernel, second, target)? else {
        return Ok(EdgeMove::NotParallel);
    };
    // A corner slid back past the far corner of its side turns that side round: the polygon
    // folds. One slid onto it (the side shrinks to nothing) does not.
    if (new_a - p).dot(first.1) < -zone {
        return Ok(EdgeMove::Folds { side: kp });
    }
    if (q - new_b).dot(second.1) < -zone {
        return Ok(EdgeMove::Folds { side: k1 });
    }
    // The sides beside it converging outward, the line past where they cross: both corners slide
    // forward, past each other, and the side itself turns round.
    if (new_b - new_a).dot(unit(b - a)?) < -zone {
        return Ok(EdgeMove::Folds { side: k });
    }
    let moved: Vec<Point3> = polygon
        .iter()
        .enumerate()
        .map(|(i, c)| {
            if i == k {
                new_a
            } else if i == k1 {
                new_b
            } else {
                *c
            }
        })
        .collect();
    // The sides the move changed (the one moved and the two beside it) must not cross a side
    // not beside them. The polygon's plane holds the target and the side before the moved one,
    // which are not parallel (they crossed): their cross is not zero, however short.
    let normal = unit(first.1.cross(along))?;
    if let Some(side) = crossed(
        &moved,
        [kp, k, k1],
        (new_a, along, normal.cross(along)),
        zone,
    ) {
        return Ok(EdgeMove::Crosses { side });
    }
    Ok(EdgeMove::Moved(moved))
}

/// Where `plane` meets the cylinder of `radius` about the axis through `axis_point` along
/// `axis`. `None` when the plane runs along the axis farther from it than the radius (and the
/// zone tolerance).
///
/// Along the axis (the normal `n` and the unit axis `a` at right angles to working precision),
/// the plane lies `d` from the axis and cuts the cylinder in the lines along `a` through its foot
/// on the plane moved `±r·√((1 − d/r)(1 + d/r))` along `a × n` (`√(r² − d²)`, without squaring
/// `r`). Across it, the axis meets the plane at the centre; the minor semi-axis `r` runs along
/// `a × n` (any direction in the plane when the two are parallel to working precision) and the
/// major one `r / |a · n|` along `n × (a × n)`: a point `x·m + y·M` from the centre lies
/// `√(x² + (a · n)² y²)` from the axis, `r` on the ellipse. A plane tilted within the angular
/// tolerance still gets its exact ellipse: the tolerance does not turn a section into another.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a plane, axis or radius that is not finite, a radius that is
/// not positive, a normal or axis of zero length, lines or an ellipse that cannot be placed in
/// finite numbers (a crossing so shallow that the ellipse overflows), an ellipse whose centre, as
/// placed, lies farther from the plane than the zone tolerance (an axis point so far from the
/// plane that the travel to it rounds the plane's offset away).
pub fn plane_meets_cylinder(
    kernel: &Kernel,
    plane: &OutwardPlane,
    axis_point: Point3,
    axis: Vec3,
    radius: f64,
) -> Result<Option<PlaneCylinder>> {
    let bad = |reason| SolidError::InvalidInput {
        operation: CYLINDER,
        reason,
    };
    if !(finite(plane.point)
        && finite(plane.outward)
        && finite(axis_point)
        && finite(axis)
        && radius.is_finite())
    {
        return Err(bad("the plane, the axis and the radius must be finite"));
    }
    if radius <= 0.0 {
        return Err(bad("the radius must be positive"));
    }
    let (n, a) = (plane.outward.unitize()?, axis.unitize()?);
    let cosine = a.dot(n);
    let zone = kernel.tolerances.zone_tol_3d;
    if cosine.abs() <= crate::math::EFF_ZERO {
        // Along the axis: the axis's direction in the plane, and the way across it there.
        let along = (a - (n * cosine)).unitize()?;
        let across = along.cross(n).unitize()?;
        let d = axis_point.distance_along(plane.point, n);
        if d.abs() > radius + zone {
            return Ok(None);
        }
        let foot = axis_point - (n * d);
        let lines: Vec<Line3> = if d.abs() >= radius - zone {
            vec![Line3 {
                point: foot,
                direction: along,
            }]
        } else {
            // √(r² − d²) as r·√((1 − q)(1 + q)), q = d / r in (−1, 1): no square of r to
            // overflow.
            let q = d / radius;
            let half = radius * ((1.0 - q) * (1.0 + q)).sqrt();
            [half, -half]
                .into_iter()
                .map(|s| Line3 {
                    point: foot + (across * s),
                    direction: along,
                })
                .collect()
        };
        if !lines.iter().all(|l| finite(l.point)) {
            return Err(bad(
                "the lines the plane cuts the cylinder in cannot be placed in finite numbers",
            ));
        }
        return Ok(Some(PlaneCylinder::Lines(lines)));
    }
    // The axis meets the plane at the centre.
    let t = plane.point.distance_along(axis_point, n) / cosine;
    let centre = axis_point + (a * t);
    // The exact ellipse whatever the tilt: the minor semi-axis along a × n, the major across it.
    // Only when a × n has no direction to working precision (the plane square to the axis), any
    // direction in the plane will do, and the ellipse is the circle.
    let across = a.cross(n);
    let (minor, major, tilted) = if let Ok(m) = across.unitize() {
        (m * radius, n.cross(m) * (radius / cosine.abs()), true)
    } else {
        let other = if n.x.abs() < 0.9 {
            Vec3::new(1.0, 0.0, 0.0)
        } else {
            Vec3::new(0.0, 1.0, 0.0)
        };
        let m = n.cross(other).unitize()?;
        (m * radius, n.cross(m) * radius, false)
    };
    if !(finite(centre) && finite(major)) {
        return Err(bad(
            "the plane crosses the cylinder too shallowly to place the ellipse",
        ));
    }
    // The centre as placed must lie on the plane: an axis given far from where it meets the plane
    // (the plane z = 1, the axis's point at z = −1e16) carries a travel that rounds away the
    // plane's own offset, and its centre would miss the plane (z = 0) while every number stays
    // finite.
    if centre.distance_along(plane.point, n).abs() > zone {
        return Err(bad(
            "the axis's point lies too far from the plane to place the centre on it in floating point",
        ));
    }
    // r·tan θ = r·(sin θ / cos θ), sin θ = |a × n| of the unit vectors: no square of the radius
    // to overflow (a square cut of any finite radius gives 0). Not tilted: 0 exactly.
    let spread = if tilted {
        radius * (across.length() / cosine.abs())
    } else {
        0.0
    };
    let square = spread <= zone;
    Ok(Some(PlaneCylinder::Ellipse {
        ellipse: Ellipse3 {
            centre,
            major,
            minor,
        },
        square,
        tilted,
    }))
}

/// How far `point` lies from `plane` measured along `axis` (in the axis's units of length, signed:
/// positive where the plane lies ahead along the axis). `None` when the axis runs along the plane
/// within the angular tolerance.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a point, plane or axis that is not finite, a normal or
/// axis of zero length, or a distance too large to represent.
pub fn along_axis_to_plane(
    kernel: &Kernel,
    plane: &OutwardPlane,
    point: Point3,
    axis: Vec3,
) -> Result<Option<f64>> {
    if !(finite(plane.point) && finite(plane.outward) && finite(point) && finite(axis)) {
        return Err(SolidError::InvalidInput {
            operation: ALONG,
            reason: "the plane, the point and the axis must be finite",
        });
    }
    let (n, a) = (plane.outward.unitize()?, axis.unitize()?);
    let cosine = a.dot(n);
    if cosine.abs() <= det::sin(kernel.tolerances.ang_tol_rad()) {
        return Ok(None);
    }
    let distance = plane.point.distance_along(point, n) / cosine;
    if !distance.is_finite() {
        return Err(SolidError::InvalidInput {
            operation: ALONG,
            reason: "the distance along the axis to the plane is too large to represent",
        });
    }
    Ok(Some(distance))
}

/// The angle between planes `a` and `b`, from 0 (parallel) to a right angle, and whether they
/// are square to each other within the angular tolerance ([`Tolerances::ang_tol_rad`]). A normal
/// of any finite length other than zero gives its direction.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a normal that is not finite or of zero length.
///
/// [`Tolerances::ang_tol_rad`]: crate::kernel::Tolerances::ang_tol_rad
pub fn planes_angle(kernel: &Kernel, a: &OutwardPlane, b: &OutwardPlane) -> Result<PlanesAngle> {
    if !(finite(a.outward) && finite(b.outward)) {
        return Err(SolidError::InvalidInput {
            operation: ANGLE,
            reason: "a plane's normal must be finite",
        });
    }
    let zero = "a plane's normal has zero length";
    let (ua, ub) = (
        direction(a.outward, ANGLE, zero)?,
        direction(b.outward, ANGLE, zero)?,
    );
    let between = ua.angle_between(ub)?;
    let angle = if between > crate::math::PI * 0.5 {
        crate::math::PI - between
    } else {
        between
    };
    let square = ua.dot(ub).abs() <= det::sin(kernel.tolerances.ang_tol_rad());
    let parallel = angle <= crate::math::EFF_ZERO_RAD;
    Ok(PlanesAngle {
        angle,
        square,
        parallel,
    })
}

/// The joint lines `meetings` make among `sheets`: meetings on one line (within the angular
/// tolerance, and within the zone tolerance all along the stretch their sheets reach) are read
/// together. The line is cut wherever a sheet's edge on it, or a
/// stretch of it inside a sheet, starts or ends (cuts within the zone tolerance after one kept
/// are that one, and each edge and stretch inside a sheet is read from the cuts its ends were
/// merged into), and each stretch between two cuts is read on its own. A sheet is on a stretch when one of its edges lies all along it (the sheet ends
/// there, on the side its interior lies), or when the line crosses its interior all along it
/// (the sheet runs on past it on both sides: a floor a rib's edge was moved onto). Sheets in one
/// plane are one wall; how the walls meet is read from the sides of the line they lie on
/// ([`WallsMeet`]). A stretch where no sheet has an edge (no joint was made there), or with
/// fewer than two walls on it (a sheet moved onto a line the other wall's sheet does not reach,
/// or past the end of the other wall), is no joint and is left out. Neighbouring stretches with
/// the same walls, meeting the same way, are one joint line (a floor split where a rib crosses
/// it, along the other rib).
///
/// # Errors
/// [`SolidError::InvalidInput`] for more than [`MAX_SHEETS`] sheets or meetings, a meeting
/// naming more sheets than are given or a sheet past them, a sheet with fewer than three or more
/// than [`MAX_CORNERS`] corners, a corner, plane or line that is not finite, or a normal or
/// direction of zero length (every sheet's normal, whether a meeting names it or not).
/// [`SolidError::Cancelled`] when the kernel's cancel token is set before it starts or while it
/// checks or reads.
pub fn joint_lines(
    kernel: &Kernel,
    sheets: &[SheetOnPlane],
    meetings: &[Meeting],
) -> Result<Vec<JointLine>> {
    let bad = |reason| SolidError::InvalidInput {
        operation: LINES,
        reason,
    };
    // Polled before anything is read, and once for each sheet and meeting checked: checking
    // every corner of many large sheets is long work of its own.
    kernel.check_cancelled(LINES)?;
    joint_lines_counts(
        sheets.iter().map(|s| s.corners.len()),
        meetings.iter().map(|m| m.sheets.len()),
    )?;
    for s in sheets {
        kernel.check_cancelled(LINES)?;
        if !(s.corners.iter().all(|p| finite(*p))
            && finite(s.plane.point)
            && finite(s.plane.outward))
        {
            return Err(bad("corners and planes must be finite"));
        }
        direction(
            s.plane.outward,
            LINES,
            "a sheet's plane has a normal of zero length",
        )?;
    }
    for m in meetings {
        kernel.check_cancelled(LINES)?;
        if !(finite(m.line.point) && finite(m.line.direction)) {
            return Err(bad("a line must be finite"));
        }
        if m.sheets.iter().any(|i| *i >= sheets.len()) {
            return Err(bad(
                "a meeting names more sheets than are given, or a sheet past them",
            ));
        }
    }
    let zone = kernel.tolerances.zone_tol_3d;
    let sine = det::sin(kernel.tolerances.ang_tol_rad());
    // The meetings on one line, read together: the line (a point and its unit direction) and the
    // sheets of every meeting on it. A meeting joins a line found before when the two run within
    // the angular tolerance and the meeting's line stays within the zone tolerance of it all along
    // the stretch the meeting's sheets reach (the distance from a line of a point moving along
    // another is largest at the ends of the stretch): two lines through one point a fraction of a
    // degree apart drift apart along it, and each is read on its own.
    let mut lines: Vec<(Point3, Vec3, Vec<usize>)> = Vec::new();
    for m in meetings {
        kernel.check_cancelled(LINES)?;
        let along = direction(
            m.line.direction,
            LINES,
            "a line's direction has zero length",
        )?;
        let (lo, hi) = m
            .sheets
            .iter()
            .filter_map(|i| sheets.get(*i))
            .flat_map(|s| s.corners.iter())
            .map(|c| c.distance_along(m.line.point, along))
            .fold((0.0_f64, 0.0_f64), |(lo, hi), t| (lo.min(t), hi.max(t)));
        let reach = [m.line.point + (along * lo), m.line.point + (along * hi)];
        let same = lines.iter_mut().find(|(p, d, _)| {
            along.cross(*d).length() <= sine
                && reach.iter().all(|q| (*q - *p).cross(*d).length() <= zone)
        });
        match same {
            Some((_, _, on)) => on.extend_from_slice(&m.sheets),
            None => lines.push((m.line.point, along, m.sheets.clone())),
        }
    }
    let mut out = Vec::new();
    for (point, along, mut candidates) in lines {
        kernel.check_cancelled(LINES)?;
        candidates.sort_unstable();
        candidates.dedup();
        let mut read: Vec<(usize, Reading)> = Vec::new();
        for i in candidates {
            let Some(s) = sheets.get(i) else { continue };
            if let Some(r) = read_sheet(s, point, along, zone, sine)? {
                read.push((i, r));
            }
        }
        // Every place along the line where a sheet's edge on it, or a stretch of the line inside
        // a sheet, starts or ends (within the zone tolerance, one place): between two of them
        // the same sheets lie on the line all along.
        let mut cuts: Vec<f64> = read
            .iter()
            .flat_map(|(_, r)| {
                r.edges
                    .iter()
                    .flat_map(|e| [e.from, e.to])
                    .chain(r.inside.iter().flat_map(|(a, b)| [*a, *b]))
            })
            .collect();
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|later, kept| *later - *kept <= zone);
        // Every edge and stretch inside a sheet then starts and ends at the place it was merged
        // into: the last cut kept at or before it, no more than the zone tolerance back. Read
        // with their own ends, a stretch could lie strictly inside no stretch between the cuts
        // kept and be lost, longer than the tolerance though it is (cuts at 0, 1, 2, 2.5 and 10
        // with a tolerance of 1 keep 0, 2 and 10, and an edge from 1 to 2.5 covers the middle of
        // neither [0, 2] nor [2, 10]). Moved, it covers [0, 2]. An edge or stretch longer than the
        // tolerance never shrinks to nothing: its two ends are more than the tolerance apart, so
        // they cannot both be within it of one kept cut at or before them.
        let snap = |t: f64| {
            cuts.partition_point(|c| *c <= t)
                .checked_sub(1)
                .and_then(|i| cuts.get(i))
                .copied()
                .unwrap_or(t)
        };
        for (_, r) in &mut read {
            for e in &mut r.edges {
                (e.from, e.to) = (snap(e.from), snap(e.to));
            }
            for (a, b) in &mut r.inside {
                (*a, *b) = (snap(*a), snap(*b));
            }
        }
        // Each stretch read on its own; neighbours with the same walls, meeting the same way, are
        // one joint line.
        let mut pieces: Vec<Piece> = Vec::new();
        for w in cuts.windows(2) {
            kernel.check_cancelled(LINES)?;
            let [lo, hi] = w else { continue };
            let Some(p) = piece(sheets, &read, point, along, (*lo, *hi), zone, sine) else {
                continue;
            };
            match pieces.last_mut() {
                Some(last)
                    if p.lo <= last.hi + zone
                        && last.meet == p.meet
                        && same_walls(&last.walls, &p.walls, zone, sine) =>
                {
                    last.hi = p.hi;
                    last.sheets.extend(p.sheets);
                }
                _ => pieces.push(p),
            }
        }
        for mut p in pieces {
            p.sheets.sort_unstable();
            p.sheets.dedup();
            out.push(JointLine {
                sheets: p.sheets,
                ends: [point + (along * p.lo), point + (along * p.hi)],
                meet: p.meet,
            });
        }
    }
    Ok(out)
}
