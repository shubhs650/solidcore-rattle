// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Where two mid-planes meet, and moving a mid-sheet's boundary edge onto that line: the
//! geometry of a joint between two mid-surfaces. A mid-sheet is the part of a wall's halfway
//! plane that its two faces share; where it meets another wall's sheet, its boundary edge there
//! stands where the wall's faces end, not on the line the two halfway planes meet in. Moving
//! the edge onto that line, and meeting the edges beside it again, extends the sheet at an inside
//! corner (an L bracket) and trims it where it runs past the other wall (a T junction). The same
//! move ends a sheet on the plane of a face that closes its wall at a slant (a bevelled top, a
//! cut end): a side's target is a line, whatever the angle the walls meet at. Which sides lie
//! along a wall's edge seen on the halfway plane is [`sides_along`]; which already lie on a
//! line is [`sides_on_line`]; what a move did, or why it was not made, is [`EdgeMove`].
//!
//! Where a flat wall meets a round one the joint is curved: the halfway plane meets the halfway
//! cylinder in a circle (the plane square to the axis: a tube standing on a plate, a ring round a
//! tube), an ellipse (across it at a slant), or lines (along it: a rib on a tube)
//! ([`plane_meets_cylinder`]). A bore through a flat wall crosses its halfway plane in the same
//! curve, the exact edge of the hole the sheet carries. An ellipse is read in a sheet's frame as
//! four exact rational quadratic quarters ([`ellipse_in_frame`]); a round sheet's end is carried
//! along the axis to the joint ([`along_axis_to_plane`], [`onto_cylinder`]). A flat sheet ends
//! on such a circle through exact regions about it ([`circle_joint_bands`]), and reaches all the
//! way round the wall only when it covers the whole band beside it ([`band_coverage`]).
//!
//! A sheet is a polygon of straight edges in one plane, as a list of 3D corners in order.
//! Planes and lines meet within the kernel's angular tolerance ([`Tolerances::ang_tol_rad`]) and
//! lines that are meant to cross in a plane must come within its zone tolerance of one another
//! ([`Tolerances::zone_tol_3d`]).
//!
//! Not upstream: no counterpart in SMLib. Deviations: none. No recursion.
//!
//! [`Tolerances::ang_tol_rad`]: crate::kernel::Tolerances::ang_tol_rad
//! [`Tolerances::zone_tol_3d`]: crate::kernel::Tolerances::zone_tol_3d

use crate::error::{Result, SolidError};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::Point2;
use crate::nurbs::math::gamma;
use crate::prism::profile::{Area, Loop2, Region2, Seg2};
use crate::surface::face_pair::OutwardPlane;
use crate::surface::mid_sheet::{in_frame, Frame};
use std::f64::consts::TAU;

pub const MEET: &str = "surface::mid_joint::planes_meeting";
/// [`move_edge_onto_line`]'s name in its refusals.
pub const MOVE: &str = "surface::mid_joint::move_edge_onto_line";
/// [`sides_along`]'s (and [`sides_on_line`]'s) name in its refusals.
pub const SIDES: &str = "surface::mid_joint::sides_along";

/// The most corners a polygon may have.
pub const MAX_CORNERS: usize = 100_000;

/// A line: a point on it and its unit direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Line3 {
    /// A point on the line.
    pub point: Point3,
    /// The line's unit direction.
    pub direction: Vec3,
}

pub fn finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// Refuses, for `operation`, a polygon of fewer than three or more than [`MAX_CORNERS`]
/// corners: the count alone, so that a caller can check it before copying the corners.
///
/// # Errors
/// [`SolidError::InvalidInput`] for such a count.
pub fn corner_count(operation: &'static str, n: usize) -> Result<()> {
    if (3..=MAX_CORNERS).contains(&n) {
        Ok(())
    } else {
        Err(SolidError::InvalidInput {
            operation,
            reason: "a polygon has three or more corners, and not too many",
        })
    }
}

/// The index after `i` among `n`, going round.
pub fn next(i: usize, n: usize) -> usize {
    if i + 1 >= n {
        0
    } else {
        i + 1
    }
}

/// The index before `i` among `n`, going round.
pub fn before(i: usize, n: usize) -> usize {
    if i == 0 {
        n.saturating_sub(1)
    } else {
        i - 1
    }
}

/// What a polygon's side is looked for along ([`sides_along`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Along {
    /// A segment between two points: a side lies along it when it lies on its line and within
    /// its ends.
    Segment([Point3; 2]),
    /// A whole line: a side lies along it when it lies on it, anywhere.
    Line(Line3),
}

/// What [`move_edge_onto_line`] did with a side.
#[derive(Debug, Clone, PartialEq)]
pub enum EdgeMove {
    /// The side moved onto the line: the polygon's corners after it, as many as before.
    Moved(Vec<Point3>),
    /// The side is not parallel to the line within the angular tolerance, or a side beside it
    /// is (it does not cross the line): it cannot be moved there.
    NotParallel,
    /// Moving the side onto the line would turn a side round, folding the polygon over itself:
    /// the side beside it (its corner slid past that side's far corner), or the side itself (the
    /// sides beside it cross before the line). Not moved. `side` is the side that would turn (its
    /// first corner's index).
    Folds {
        /// The side that would turn round.
        side: usize,
    },
    /// A side beside it has no length (an earlier move closed it up), so where the side's
    /// corner would slide along it is not known: not moved. `side` is that side.
    Collapsed {
        /// The side with no length.
        side: usize,
    },
    /// Moved, the side or one beside it would cross side `side`, one not beside it (the line
    /// runs through a notch in the outline): the outline would cross itself. Not moved.
    Crosses {
        /// The side that would be crossed.
        side: usize,
    },
}

/// The first side of `polygon` (a planar outline, its plane spanned by the unit vectors `u` and
/// `w` through `origin`) that one of the sides `changed` (each by its first corner's index)
/// crosses, other than the sides beside it. Only a proper crossing counts: each side's ends lie
/// more than `zone` either side of the other's line, so a side touching another, or one with no
/// length (closed up by a move), crosses nothing.
pub fn crossed(
    polygon: &[Point3],
    changed: [usize; 3],
    (origin, u, w): (Point3, Vec3, Vec3),
    zone: f64,
) -> Option<usize> {
    let n = polygon.len();
    let flat = |i: usize| {
        polygon.get(i).map(|p| {
            let r = *p - origin;
            (r.dot(u), r.dot(w))
        })
    };
    let side = |i: usize| Some((flat(i)?, flat(next(i, n))?));
    // Where `c` lies from the line through `a` and `b` (signed, a length): none for a side with
    // no length.
    let from = |(a, b): ((f64, f64), (f64, f64)), c: (f64, f64)| {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let length = det::hypot(dx, dy);
        (length > zone).then(|| (dx * (c.1 - a.1) - dy * (c.0 - a.0)) / length)
    };
    let apart = |s: ((f64, f64), (f64, f64)), t: ((f64, f64), (f64, f64))| {
        let (Some(p), Some(q)) = (from(s, t.0), from(s, t.1)) else {
            return false;
        };
        (p > zone && q < -zone) || (p < -zone && q > zone)
    };
    for c in changed {
        let Some(mine) = side(c) else { continue };
        for j in 0..n {
            if j == c || j == before(c, n) || j == next(c, n) {
                continue;
            }
            let Some(other) = side(j) else { continue };
            if apart(mine, other) && apart(other, mine) {
                return Some(j);
            }
        }
    }
    None
}

pub const CYLINDER: &str = "surface::mid_joint::plane_meets_cylinder";
const CONICS: &str = "surface::mid_joint::ellipse_in_frame";
pub const ALONG: &str = "surface::mid_joint::along_axis_to_plane";
const ONTO: &str = "surface::mid_joint::onto_cylinder";
const RIM: &str = "surface::mid_joint::circle_off_plane";
const BANDS: &str = "surface::mid_joint::circle_joint_bands";
const COVER: &str = "surface::mid_joint::band_coverage";

/// An ellipse in space: its centre and two semi-axes at right angles (a circle when they are
/// equally long).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ellipse3 {
    /// The centre.
    pub centre: Point3,
    /// The first semi-axis: from the centre to the ellipse, the longer one.
    pub major: Vec3,
    /// The second semi-axis, at right angles to the first.
    pub minor: Vec3,
}

/// Where a plane meets a cylinder: what the halfway plane of a flat wall and the halfway
/// cylinder of a round wall have in common (the curve their joint lies on), or where a bore
/// crosses a flat wall's halfway plane (the edge of the hole the sheet carries).
#[derive(Debug, Clone, PartialEq)]
pub enum PlaneCylinder {
    /// The plane runs along the axis (the normal at right angles to it to working precision,
    /// [`EFF_ZERO`](crate::math::EFF_ZERO): a line tilted by any more leaves the cylinder): the
    /// lines it cuts the cylinder in, two, or one where it touches the cylinder (within the zone
    /// tolerance).
    Lines(Vec<Line3>),
    /// The plane crosses the axis: the exact ellipse, whose minor semi-axis is the radius and
    /// whose major one is the radius over the cosine of the angle `θ` between the plane's normal
    /// and the axis. `square`: `r·tan θ` is no more than the zone tolerance, so the circle of the
    /// radius about the centre square to the axis (a round sheet's end carried to the centre)
    /// lies within the zone tolerance of the plane along the axis everywhere (it leaves the plane
    /// by `r·tan θ·cos φ` at the angle `φ` from the major axis), and of the ellipse (the semi-axes
    /// differ by `r·(1 − cos θ) / cos θ`, no more than `r·tan θ`); a circle-only joint may be made
    /// on it. `tilted`: the plane's normal and the axis are not parallel to working precision
    /// (`sin θ` of [`EFF_ZERO`](crate::math::EFF_ZERO) or more), however small the tilt: a bore
    /// so tilted opens the two faces of a wall in two ellipses side by side, a bore not tilted in
    /// one circle.
    Ellipse {
        /// The curve.
        ellipse: Ellipse3,
        /// Whether a circle-only joint may be made on the curve: `r·tan θ` within the zone
        /// tolerance.
        square: bool,
        /// Whether the plane is tilted from square to the axis at all (to working precision).
        tilted: bool,
    },
}

/// A rational quadratic arc in a plane frame's coordinates: from `a` to `b` with the control
/// point `apex` weighted `w` (the ends weighted 1). A quarter of an ellipse is one exactly.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Conic2 {
    /// Its start.
    pub a: [f64; 2],
    /// Its control point.
    pub apex: [f64; 2],
    /// Its end.
    pub b: [f64; 2],
    /// The control point's weight.
    pub w: f64,
}

/// `ellipse` read in `frame` (dropped onto the frame's plane along its normal, when it lies in
/// another, which keeps an ellipse an ellipse) as its four quarters, exact rational quadratic
/// arcs, running counter-clockwise in the frame's coordinates: from the end of one semi-axis to
/// the next, the control point at the corner of the box the two span, weighted `cos 45°`. Two
/// semi-axes `U` and `V` that are conjugate (a circle's two radii at right angles, mapped by any
/// affine map) give the ellipse `c + U cos t + V sin t`, which those quarters are.
///
/// # Errors
/// [`SolidError::InvalidInput`] for an ellipse or frame that is not finite, an ellipse that is a
/// segment or a point in the frame (its plane at right angles to the frame's), or one so small
/// for its distance from the frame's origin that its quarters' points, placed in the frame's
/// coordinates, no longer span it (the area they span off its own by more than a millionth).
pub fn ellipse_in_frame(frame: &Frame, ellipse: &Ellipse3) -> Result<[Conic2; 4]> {
    if !(finite(ellipse.centre) && finite(ellipse.major) && finite(ellipse.minor)) {
        return Err(SolidError::InvalidInput {
            operation: CONICS,
            reason: "the ellipse must be finite",
        });
    }
    // Checks the frame, too.
    let c = in_frame(frame, ellipse.centre)?;
    // A vector's coordinates: its components along the frame's axes, read directly (adding it to
    // a distant origin first would round a short vector away).
    let read = |v: Vec3| [v.dot(frame.x), v.dot(frame.y)];
    let (u, mut v) = (read(ellipse.major), read(ellipse.minor));
    let turn = u[0] * v[1] - u[1] * v[0];
    let size = (u[0].abs() + u[1].abs()).max(v[0].abs() + v[1].abs());
    if !turn.is_finite() || turn.abs() <= size * size * 1e-12 {
        return Err(SolidError::InvalidInput {
            operation: CONICS,
            reason: "the ellipse is edge-on to the frame's plane",
        });
    }
    // Counter-clockwise: the second semi-axis a quarter turn on from the first.
    if turn < 0.0 {
        v = [-v[0], -v[1]];
    }
    let at = |s: f64, t: f64, d: [f64; 2], e: [f64; 2]| {
        [c[0] + s * d[0] + t * e[0], c[1] + s * d[1] + t * e[1]]
    };
    let (e0, e1, e2, e3) = (
        at(1.0, 0.0, u, v),
        at(0.0, 1.0, u, v),
        at(-1.0, 0.0, u, v),
        at(0.0, -1.0, u, v),
    );
    // The points as placed: the semi-axes they span (half the way between opposite ends) must
    // still be the ellipse's. Far from the frame's origin, adding a short semi-axis to the centre
    // rounds it away (a unit circle about (2^54, 0): every end at x = 2^54), and the quarters
    // would be a point or a segment.
    let half = |p: [f64; 2], q: [f64; 2]| [0.5 * (p[0] - q[0]), 0.5 * (p[1] - q[1])];
    let (pu, pv) = (half(e0, e2), half(e1, e3));
    let placed = pu[0] * pv[1] - pu[1] * pv[0];
    if !(placed.is_finite() && (placed - turn.abs()).abs() <= turn.abs() * 1e-6) {
        return Err(SolidError::InvalidInput {
            operation: CONICS,
            reason: "the ellipse is too small for its distance from the frame's origin",
        });
    }
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let quarter = |a: [f64; 2], apex: [f64; 2], b: [f64; 2]| Conic2 { a, apex, b, w };
    Ok([
        quarter(e0, at(1.0, 1.0, u, v), e1),
        quarter(e1, at(-1.0, 1.0, u, v), e2),
        quarter(e2, at(-1.0, -1.0, u, v), e3),
        quarter(e3, at(1.0, -1.0, u, v), e0),
    ])
}

/// The farthest the whole circle `centre + radius·(cos t·x + sin t·y)` (`x` and `y` its frame's
/// unit axes, at right angles) lies from `plane`, exactly and with no sampling: with `n` the plane's
/// unit normal and `m` the circle's (`x × y`, unitized), a point of the circle lies
/// `n · (centre − p) + radius·(cos t (n · x̂) + sin t (n · ŷ))` from it, whose largest size over `t`
/// is `|n · (centre − p)| + radius·√(1 − (n · m)²)`. The root is taken as `|n × m|` (the sine of
/// the angle between the two planes), which is the same number without the cancellation of
/// `1 − (n · m)²` at a small tilt.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a plane, centre, axis or radius that is not finite, a
/// negative radius, a normal of zero length, axes with no normal (parallel or of zero length), or
/// a distance too large to represent.
pub fn circle_off_plane(
    plane: &OutwardPlane,
    centre: Point3,
    x: Vec3,
    y: Vec3,
    radius: f64,
) -> Result<f64> {
    let bad = |reason| SolidError::InvalidInput {
        operation: RIM,
        reason,
    };
    if !(finite(plane.point)
        && finite(plane.outward)
        && finite(centre)
        && finite(x)
        && finite(y)
        && radius.is_finite())
    {
        return Err(bad("the plane, the circle and its radius must be finite"));
    }
    if radius < 0.0 {
        return Err(bad("the radius must not be negative"));
    }
    let n = plane.outward.unitize()?;
    let m = x
        .cross(y)
        .unitize()
        .map_err(|_| bad("the circle's axes must span a plane"))?;
    let off = centre.distance_along(plane.point, n).abs() + radius * n.cross(m).length();
    if !off.is_finite() {
        return Err(bad(
            "the circle's distance from the plane is too large to represent",
        ));
    }
    Ok(off)
}

/// Whether the whole circle of [`circle_off_plane`] lies within `tol` of `plane`.
///
/// # Errors
/// Those of [`circle_off_plane`], and a tolerance that is not finite or is negative.
pub fn circle_on_plane(
    plane: &OutwardPlane,
    centre: Point3,
    x: Vec3,
    y: Vec3,
    radius: f64,
    tol: f64,
) -> Result<bool> {
    if !(tol.is_finite() && tol >= 0.0) {
        return Err(SolidError::InvalidInput {
            operation: RIM,
            reason: "the tolerance must be finite and not negative",
        });
    }
    Ok(circle_off_plane(plane, centre, x, y, radius)? <= tol)
}

/// `point` moved straight out from (or in toward) the axis through `axis_point` along `axis`
/// onto the cylinder of `radius` about it: the same place along the axis and the same angle
/// round it. The point moves only across the axis, by its radial offset `p − a ((p − o) · a)`
/// read from the point itself: no foot on the axis is rebuilt, so a reference point far along the
/// axis does not round the point's own place along it away.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a point, axis or radius that is not finite, a radius that is
/// not positive, an axis of zero length, a point on the axis (no way out from it), or a result
/// that cannot be placed in finite numbers.
pub fn onto_cylinder(axis_point: Point3, axis: Vec3, radius: f64, point: Point3) -> Result<Point3> {
    let bad = |reason| SolidError::InvalidInput {
        operation: ONTO,
        reason,
    };
    if !(finite(axis_point) && finite(axis) && finite(point) && radius.is_finite()) {
        return Err(bad("the point, the axis and the radius must be finite"));
    }
    if radius <= 0.0 {
        return Err(bad("the radius must be positive"));
    }
    let a = axis.unitize()?;
    let rel = point - axis_point;
    let radial = rel - (a * rel.dot(a));
    let out = radial
        .unitize()
        .map_err(|_| bad("the point lies on the axis"))?;
    let moved = point + (out * (radius - radial.length()));
    if !finite(moved) {
        return Err(bad("the point moved onto the cylinder is not finite"));
    }
    Ok(moved)
}

/// A circle a flat sheet is joined to a round wall on, read in the flat sheet's frame: its
/// centre (on the wall's axis), the joint's radius (the wall's halfway radius), and the round
/// wall's inner and outer radii.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointCircle {
    /// The centre, on the round wall's axis.
    pub centre: Point2,
    /// The joint's radius: the round wall's halfway radius.
    pub radius: f64,
    /// The round wall's inner radius.
    pub inner: f64,
    /// The round wall's outer radius.
    pub outer: f64,
}

/// The regions a circle joint is made with ([`circle_joint_bands`]), each about the circle's
/// centre, in the flat sheet's frame.
#[derive(Debug, Clone, PartialEq)]
pub struct JointBands {
    /// The disc of the round wall's outer radius: a plate the wall stands on closes its sheet
    /// over it (the wall's foot is the joint's).
    pub outer_disc: Region2,
    /// The disc of the joint's radius: what that plate's sheet leaves open.
    pub joint_disc: Region2,
    /// The disc of the wall's inner radius: what the floor of a bore keeps of its sheet.
    pub inner_disc: Region2,
    /// The ring from the inner radius out to the joint's: what the floor's sheet gains (its own
    /// holes stay open).
    pub rim: Region2,
    /// The ring from the inner radius to the outer (the wall's foot): what the floor of a bore
    /// takes away from its sheet before it gains the rim, so the sheet's other parts are kept.
    pub foot: Region2,
    /// The ring just outside the wall, as wide as the wall is thick: a plate reaches all the way
    /// round the wall when its sheet covers all of it.
    pub outside: Region2,
    /// The band just inside the bore, as wide as the wall is thick (the whole disc of the inner
    /// radius when the bore is narrower): a floor reaches all the way round when its sheet covers
    /// all of it.
    pub inside: Region2,
}

/// How much of a band a sheet covers ([`band_coverage`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Coverage {
    /// None of it.
    Clear,
    /// Some of it, not all.
    Part,
    /// All of it.
    Whole,
}

/// The full circle of `r` about `c`, one counter-clockwise arc from angle 0.
pub fn circle_loop(c: Point2, r: f64) -> Loop2 {
    Loop2 {
        segs: vec![Seg2::Arc {
            center: c,
            radius: r,
            start: 0.0,
            sweep: TAU,
        }],
    }
}

/// The regions circle joint `c` is made with: the discs of the wall's outer radius, of the
/// joint's and of the wall's inner radius, the rings from the inner radius to the joint's and to
/// the outer radius, the ring a wall thickness wide just outside the wall and the band a wall thickness wide just inside
/// the bore. Circles are exact full arcs; holes run clockwise.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a circle that is not finite, radii not ordered `0 < inner ≤
/// radius ≤ outer` with `inner < outer`, or a band too wide to represent.
pub fn circle_joint_bands(c: &JointCircle) -> Result<JointBands> {
    let bad = |reason| SolidError::InvalidInput {
        operation: BANDS,
        reason,
    };
    if !(c.centre.x.is_finite()
        && c.centre.y.is_finite()
        && c.radius.is_finite()
        && c.inner.is_finite()
        && c.outer.is_finite())
    {
        return Err(bad("the circle must be finite"));
    }
    if c.inner <= 0.0 || c.radius < c.inner || c.outer < c.radius || c.outer <= c.inner {
        return Err(bad(
            "the radii must run 0 < inner <= radius <= outer, inner < outer",
        ));
    }
    let width = c.outer - c.inner;
    let beyond = c.outer + width;
    if !beyond.is_finite() {
        return Err(bad("the band outside the wall is too wide to represent"));
    }
    let disc = |r: f64| Region2 {
        outer: circle_loop(c.centre, r),
        holes: Vec::new(),
    };
    let ring = |from: f64, to: f64| Region2 {
        outer: circle_loop(c.centre, to),
        holes: vec![circle_loop(c.centre, from).reversed()],
    };
    Ok(JointBands {
        outer_disc: disc(c.outer),
        joint_disc: disc(c.radius),
        inner_disc: disc(c.inner),
        rim: ring(c.inner, c.radius),
        foot: ring(c.inner, c.outer),
        outside: ring(c.outer, beyond),
        inside: if c.inner > width {
            ring(c.inner - width, c.inner)
        } else {
            disc(c.inner)
        },
    })
}

/// The area `regions` cover: each region's outer loop's area less its holes', summed (loops
/// read whichever way they run).
///
/// # Errors
/// [`SolidError::InvalidInput`] for a malformed segment.
pub fn regions_area(regions: &[Region2]) -> Result<f64> {
    Ok(regions_area_bounded(regions)?.value)
}

/// [`regions_area`] with a proved bound on its rounding: each loop's own bound, and the sum's,
/// `gamma(k + 1)` times the sum of the loops' sizes for `k` loops (Higham §3.1).
fn regions_area_bounded(regions: &[Region2]) -> Result<Area> {
    let mut value = 0.0;
    let mut bound = 0.0;
    let mut size = 0.0;
    let mut terms = 0;
    for r in regions {
        for (i, lp) in r.loops().enumerate() {
            let a = lp.signed_area()?;
            let v = a.value.abs();
            value += if i == 0 { v } else { -v };
            bound += a.bound;
            size += v;
            terms += 1;
        }
    }
    Ok(Area {
        value,
        bound: bound + gamma(terms + 1) * size,
    })
}

/// A length a segment does not exceed: a line's and an arc's own (`|r · sweep|`), a Bézier's or
/// a conic's control polygon (the curve lies in the polygon's convex hull, so is no longer).
fn length_at_most(s: &Seg2) -> f64 {
    match s {
        Seg2::Line { a, b } => a.distance(*b),
        Seg2::Arc { radius, sweep, .. } => (radius * sweep).abs(),
        Seg2::Cubic { p0, p1, p2, p3 } => p0.distance(*p1) + p1.distance(*p2) + p2.distance(*p3),
        Seg2::Conic { a, apex, b, .. } => a.distance(*apex) + apex.distance(*b),
        Seg2::Bezier { n, p } => {
            let used = usize::from(*n) + 1;
            p.iter()
                .take(used)
                .zip(p.iter().skip(1).take(used.saturating_sub(1)))
                .map(|(x, y)| x.distance(*y))
                .sum()
        }
    }
}

/// How much of `band` a sheet covers, from `touched`, what of the sheet lies in the band (the
/// two intersected): [`Coverage::Clear`] for an area of at most `tol²` (`tol` a length),
/// [`Coverage::Whole`] when it falls short of the band's area by at most `tol` times the band's
/// perimeter (outer loop and holes) plus the two areas' proved rounding bounds, else
/// [`Coverage::Part`]. The allowance is the most a sheet whose edges lie within `tol` of the
/// band's edges can leave uncovered: a strip `tol` wide along every edge of the band.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a `tol` that is not finite or is negative, a malformed
/// segment, or a band whose allowance is not finite.
pub fn band_coverage(touched: &[Region2], band: &Region2, tol: f64) -> Result<Coverage> {
    let bad = |reason| SolidError::InvalidInput {
        operation: COVER,
        reason,
    };
    if !tol.is_finite() || tol < 0.0 {
        return Err(bad("the tolerance must be finite and not negative"));
    }
    let touched = regions_area_bounded(touched)?;
    if touched.value <= tol * tol {
        return Ok(Coverage::Clear);
    }
    let whole = regions_area_bounded(std::slice::from_ref(band))?;
    let perimeter: f64 = band.loops().flat_map(|l| &l.segs).map(length_at_most).sum();
    let allowance = tol * perimeter + whole.bound + touched.bound;
    if !allowance.is_finite() {
        return Err(bad("the band's edge is too long to represent"));
    }
    Ok(if whole.value - touched.value <= allowance {
        Coverage::Whole
    } else {
        Coverage::Part
    })
}

/// The area `regions` cover when more than `tol²` (`tol` a length), else 0: what of a sheet is
/// still filled over openings once its joints are made.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a `tol` that is not finite or is negative, or a malformed
/// segment.
pub fn area_left(regions: &[Region2], tol: f64) -> Result<f64> {
    if !tol.is_finite() || tol < 0.0 {
        return Err(SolidError::InvalidInput {
            operation: COVER,
            reason: "the tolerance must be finite and not negative",
        });
    }
    let left = regions_area(regions)?;
    Ok(if left > tol * tol { left } else { 0.0 })
}

pub const LINES: &str = "surface::mid_joint::joint_lines";
pub const ANGLE: &str = "surface::mid_joint::planes_angle";

/// The most sheets or meetings [`joint_lines`] reads (each meeting is matched against the lines
/// found so far, so the work grows with the square of the meetings).
pub const MAX_SHEETS: usize = 10_000;

/// A flat sheet as [`joint_lines`] reads it: its corners in order (a polygon in one plane, as
/// [`move_edge_onto_line`] leaves it) and the halfway plane it lies in.
#[derive(Debug, Clone, Copy)]
pub struct SheetOnPlane<'a> {
    /// The polygon's corners, in order.
    pub corners: &'a [Point3],
    /// The halfway plane the sheet lies in.
    pub plane: OutwardPlane,
}

/// Where two walls' sheets were joined, or tried: the line their halfway planes meet in
/// ([`planes_meeting`]) and the sheets of both walls there (indices into the sheets given).
#[derive(Debug, Clone, PartialEq)]
pub struct Meeting {
    /// The line the two halfway planes meet in.
    pub line: Line3,
    /// The sheets of both walls, as indices into the sheets given.
    pub sheets: Vec<usize>,
}

/// How the walls on a joint line meet, read from the sides of the line their sheets lie on (a
/// wall is the sheets in one plane).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WallsMeet {
    /// Two walls, each ending on the line: a corner (an L).
    Corner,
    /// Two walls, one ending on the line and one running on past it on both sides: a T (a rib
    /// standing on a floor).
    Tee,
    /// Two walls, each running on past the line on both sides: an X (two ribs crossing).
    Cross,
    /// Three walls or more on the line.
    Star,
}

/// Sheets that meet on one joint line ([`joint_lines`]).
#[derive(Debug, Clone, PartialEq)]
pub struct JointLine {
    /// The sheets on the line, as indices into the sheets given, in increasing order.
    pub sheets: Vec<usize>,
    /// The line's two ends: where the stretch on which the same walls meet the same way, at
    /// least two of them and one sheet's edge on it all along, starts and ends; the first at
    /// the start of the line's direction.
    pub ends: [Point3; 2],
    /// How the walls meet on it.
    pub meet: WallsMeet,
}

/// The angle between two planes ([`planes_angle`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlanesAngle {
    /// The angle between the planes, radians, from 0 to a right angle.
    pub angle: f64,
    /// Whether they are square to each other: at a right angle within the angular tolerance.
    pub square: bool,
    /// Whether they are parallel to the kernel's precision: the angle effectively zero
    /// ([`crate::math::EFF_ZERO_RAD`]), not a slight kink.
    pub parallel: bool,
}

/// The unit direction of `v`, however long it is: scaled by its largest coordinate before it is
/// squared ([`Vec3::length_and_unit`]), so a finite vector too long to square (a normal of
/// `1e200`) keeps its direction instead of rounding to zero. `reason` refuses the zero vector.
pub fn direction(v: Vec3, operation: &'static str, reason: &'static str) -> Result<Vec3> {
    v.length_and_unit()
        .map(|(_, unit)| unit)
        .ok_or(SolidError::InvalidInput { operation, reason })
}

/// An edge of a sheet lying on a joint line: how far along the line its two ends lie, and the
/// direction into the sheet from it (in the sheet's plane, square to the edge).
#[derive(Debug, Clone, Copy)]
pub struct OnLine {
    pub from: f64,
    pub to: f64,
    pub inward: Vec3,
}

/// A sheet read against one joint line: its unit normal, its edges on the line, and the stretches
/// of the line inside it (where the line crosses its interior), each as distances along the line.
pub struct Reading {
    pub normal: Vec3,
    pub edges: Vec<OnLine>,
    pub inside: Vec<(f64, f64)>,
}

/// Sheet `s` read against the line through `point` along the unit `along`; `None` when the line
/// does not lie in the sheet's plane, or the sheet has no area (its corners all on one line).
pub fn read_sheet(
    s: &SheetOnPlane,
    point: Point3,
    along: Vec3,
    zone: f64,
    sine: f64,
) -> Result<Option<Reading>> {
    let normal = direction(
        s.plane.outward,
        LINES,
        "a sheet's plane has a normal of zero length",
    )?;
    if normal.dot(along).abs() > sine || point.distance_along(s.plane.point, normal).abs() > zone {
        return Ok(None);
    }
    let count = s.corners.len();
    let corner = |i: usize| {
        i.checked_rem(count)
            .and_then(|j| s.corners.get(j))
            .copied()
            .ok_or(SolidError::InvalidInput {
                operation: LINES,
                reason: "a sheet has three corners or more",
            })
    };
    // The polygon's own turn (Newell's normal): its interior lies to the left of each edge seen
    // from the side this points to. Summed about the first corner, not the origin: far from the
    // origin each corner's cross product is huge and their sum, twice the area, rounds away (a
    // unit square at (2^30, 2^30) sums to 0).
    let first = corner(0)?;
    let mut turn = Vec3::new(0.0, 0.0, 0.0);
    for i in 0..count {
        turn += (corner(i)? - first).cross(corner(i + 1)? - first);
    }
    let sense = turn.dot(normal);
    if sense.abs() <= zone * zone {
        return Ok(None);
    }
    let sense = if sense > 0.0 { 1.0 } else { -1.0 };
    let across = normal.cross(along);
    let off_line = |p: Point3| ((p - point).cross(along)).length();
    let mut edges = Vec::new();
    let mut crossings = Vec::new();
    for i in 0..count {
        let (a, b) = (corner(i)?, corner(i + 1)?);
        if off_line(a) <= zone && off_line(b) <= zone {
            if (b - a).length() > zone {
                edges.push(OnLine {
                    from: a.distance_along(point, along),
                    to: b.distance_along(point, along),
                    inward: normal.cross(b - a) * sense,
                });
            }
            continue;
        }
        // Where the edge crosses the line, read on the side each end lies: an end within the
        // zone tolerance of the line is on it, and counts with the side below it, so a corner the
        // line touches is crossed twice or not, and the ends of an edge on the line (skipped
        // above) lie on one side. Every corner then has one side, and a closed outline changes
        // side an even number of times.
        let on_line = |h: f64| if h.abs() <= zone { 0.0 } else { h };
        let (ha, hb) = (
            on_line(a.distance_along(point, across)),
            on_line(b.distance_along(point, across)),
        );
        if (ha > 0.0) != (hb > 0.0) {
            let t = ha / (ha - hb);
            let at = a + ((b - a) * t);
            crossings.push(at.distance_along(point, along));
        }
    }
    if crossings.len() % 2 != 0 {
        return Err(SolidError::InvalidInput {
            operation: LINES,
            reason: "a sheet's outline crosses the line an odd number of times",
        });
    }
    crossings.sort_by(f64::total_cmp);
    let inside = crossings
        .chunks_exact(2)
        .filter_map(|c| match c {
            [x, y] => Some((*x, *y)),
            _ => None,
        })
        .collect();
    Ok(Some(Reading {
        normal,
        edges,
        inside,
    }))
}

/// A wall on a stretch of a joint line: a unit normal of its plane, a point of it, and whether
/// its sheets there lie on the line's plus and minus sides (square to the line, in the wall's
/// plane, the sides read from `normal`).
#[derive(Debug, Clone, Copy)]
pub struct WallOn {
    normal: Vec3,
    point: Point3,
    plus: bool,
    minus: bool,
}

impl WallOn {
    /// Whether the plane through `point` with the unit normal `normal` is this wall's, within
    /// the angular (`sine`) and zone tolerances.
    fn holds(&self, normal: Vec3, point: Point3, zone: f64, sine: f64) -> bool {
        self.normal.cross(normal).length() <= sine
            && point.distance_along(self.point, self.normal).abs() <= zone
    }

    /// Whether the wall runs on past the line on both sides.
    fn through(&self) -> bool {
        self.plus && self.minus
    }
}

/// A stretch `[lo, hi]` of a joint line (distances along it) with the same walls on it all
/// along: the sheets on it and how the walls meet.
pub struct Piece {
    pub lo: f64,
    pub hi: f64,
    pub walls: Vec<WallOn>,
    pub sheets: Vec<usize>,
    pub meet: WallsMeet,
}

/// Whether `a` and `b` are the same walls, each ending on the line or running on past it alike:
/// the walls of `a` matched one to one with those of `b` (a matching that pairs them all, found
/// by augmenting paths). Matching each wall of `a` to any wall of `b` is not enough: within the
/// angular tolerance one wall (0.4 degrees about the line) can hold two that do not hold each
/// other (0 and 0.8 degrees), and the other wall of `b` then matches nothing.
pub fn same_walls(a: &[WallOn], b: &[WallOn], zone: f64, sine: f64) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let fits = |i: usize, j: usize| match (a.get(i), b.get(j)) {
        (Some(w), Some(v)) => v.holds(w.normal, w.point, zone, sine) && v.through() == w.through(),
        _ => false,
    };
    // The wall of `a` each wall of `b` is matched to, and the other way round.
    let mut of_b: Vec<Option<usize>> = vec![None; b.len()];
    let mut of_a: Vec<Option<usize>> = vec![None; a.len()];
    for start in 0..a.len() {
        // Search breadth first from `start` along walls of `b` it fits and the walls of `a` they
        // are matched to, for a wall of `b` not matched yet; `came` is the wall of `a` each wall
        // of `b` was reached from.
        let mut came: Vec<Option<usize>> = vec![None; b.len()];
        let mut queue = std::collections::VecDeque::from([start]);
        let mut free = None;
        'search: while let Some(i) = queue.pop_front() {
            for (j, from) in came.iter_mut().enumerate() {
                if from.is_some() || !fits(i, j) {
                    continue;
                }
                *from = Some(i);
                if let Some(k) = of_b.get(j).copied().flatten() {
                    queue.push_back(k);
                } else {
                    free = Some(j);
                    break 'search;
                }
            }
        }
        // No wall of `b` is left for `start`: no matching pairs them all.
        let Some(mut j) = free else { return false };
        // The path back to `start`, each wall of `b` on it matched to the wall of `a` it was
        // reached from, which gives up the one it had.
        loop {
            let Some(i) = came.get(j).copied().flatten() else {
                return false;
            };
            let before = of_a.get(i).copied().flatten();
            if let (Some(x), Some(y)) = (of_b.get_mut(j), of_a.get_mut(i)) {
                *x = Some(i);
                *y = Some(j);
            }
            match before {
                Some(k) if i != start => j = k,
                _ => break,
            }
        }
    }
    true
}

/// The stretch `[lo, hi]` of the line through `point` along the unit `along`, read from the
/// sheets `read`, no edge on the line or stretch inside a sheet starting or ending within it:
/// the sheets with an edge all along it, or whose interior the line crosses all along it,
/// grouped into walls. `None` when no sheet has an edge there (no joint was made on it) or fewer
/// than two walls are on it.
pub fn piece(
    sheets: &[SheetOnPlane],
    read: &[(usize, Reading)],
    point: Point3,
    along: Vec3,
    (lo, hi): (f64, f64),
    zone: f64,
    sine: f64,
) -> Option<Piece> {
    let mid = (lo + hi) * 0.5;
    let covers = |a: f64, b: f64| a.min(b) < mid && mid < a.max(b);
    let mut walls: Vec<WallOn> = Vec::new();
    let mut on: Vec<usize> = Vec::new();
    let mut edged = false;
    for (i, r) in read {
        let edges: Vec<&OnLine> = r.edges.iter().filter(|e| covers(e.from, e.to)).collect();
        let through = edges.is_empty() && r.inside.iter().any(|(a, b)| covers(*a, *b));
        if edges.is_empty() && !through {
            continue;
        }
        edged |= !edges.is_empty();
        let plane_point = sheets.get(*i).map_or(point, |s| s.plane.point);
        let at = if let Some(w) = walls
            .iter()
            .position(|w| w.holds(r.normal, plane_point, zone, sine))
        {
            w
        } else {
            walls.push(WallOn {
                normal: r.normal,
                point: plane_point,
                plus: false,
                minus: false,
            });
            walls.len() - 1
        };
        let Some(wall) = walls.get_mut(at) else {
            continue;
        };
        let across = wall.normal.cross(along);
        if through {
            wall.plus = true;
            wall.minus = true;
        }
        for e in edges {
            if e.inward.dot(across) > 0.0 {
                wall.plus = true;
            } else {
                wall.minus = true;
            }
        }
        on.push(*i);
    }
    if !edged {
        return None;
    }
    let meet = match walls.as_slice() {
        [a, b] => match (a.through(), b.through()) {
            (false, false) => WallsMeet::Corner,
            (true, true) => WallsMeet::Cross,
            _ => WallsMeet::Tee,
        },
        [] | [_] => return None,
        _ => WallsMeet::Star,
    };
    Some(Piece {
        lo,
        hi,
        walls,
        sheets: on,
        meet,
    })
}

/// Whether [`joint_lines`] takes this many: sheets with `corners` corners each, and meetings
/// naming `named` sheets each. A caller that copies its sheets and meetings into the kernel's
/// types checks this first, before it copies anything.
///
/// # Errors
/// [`SolidError::InvalidInput`] for more than [`MAX_SHEETS`] sheets or meetings, a sheet with
/// fewer than three or more than [`MAX_CORNERS`] corners, or a meeting naming more sheets than
/// are given.
pub fn joint_lines_counts(
    corners: impl ExactSizeIterator<Item = usize>,
    named: impl ExactSizeIterator<Item = usize>,
) -> Result<()> {
    let bad = |reason| SolidError::InvalidInput {
        operation: LINES,
        reason,
    };
    let sheets = corners.len();
    if sheets > MAX_SHEETS || named.len() > MAX_SHEETS {
        return Err(bad("too many sheets or meetings"));
    }
    for count in corners {
        if !(3..=MAX_CORNERS).contains(&count) {
            return Err(bad("a sheet has three corners or more, and not too many"));
        }
    }
    for count in named {
        if count > sheets {
            return Err(bad(
                "a meeting names more sheets than are given, or a sheet past them",
            ));
        }
    }
    Ok(())
}
