// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::datum::curve` has in this crate, besides all that the crates below have under this name.


use super::{unit_or_no_direction, Circle, DatumFailure, Line, Tolerances};
use crate::error::{Result, SolidError};
use crate::eval::Frame;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::nurbs::math::gamma;

pub const OP: &str = "geom::datum::curve";

/// The rounding operations of the closed forms: a line's point is one multiply-add per
/// coordinate, a circle's a sum of products and the angle's sine and cosine. Each is
/// bounded by [`gamma`] of its count of rounded operations.
pub const LINE_ROUNDED_OPS: usize = 6;
pub const CIRCLE_ROUNDED_OPS: usize = 10;

/// The share of the linear tolerance the whole curve's length bracket may be wide: its middle
/// is the target, so a fraction of its half-width, at most `tol / (2 LENGTH_SHARES)`, is
/// added to the bound.
pub const LENGTH_SHARES: f64 = 4.0;

/// The share of the linear tolerance the enclosure of the parameter may use; the rest is the
/// target's slack ([`LENGTH_SHARES`]) and the evaluation's rounding.
pub const SOLVE_SHARE: f64 = 2.0;

/// The point a fraction of the way along a curve, with its unit tangent in the direction of
/// travel, and how far along the curve the point may lie from the exact one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Along {
    /// The point.
    pub point: Point3,
    /// The unit tangent there, in the direction of travel.
    pub tangent: Vec3,
    /// Bounds how far along the curve the point may be from the exact one. A line or a circle
    /// is exact to its rounding; any other curve's is enclosed, within the linear tolerance,
    /// from the length brackets of [`Curve::length_bound`] (see [`point_at_fraction`]).
    pub bound: f64,
}

/// A refusal of this module.
pub fn refuse(failure: DatumFailure) -> SolidError {
    SolidError::datum(OP, failure)
}

/// A point with finite coordinates, else `InvalidInput`.
pub fn finite(p: [f64; 3]) -> Result<Vec3> {
    if p.iter().all(|c| c.is_finite()) {
        Ok(Point3::from_array(p))
    } else {
        Err(SolidError::invalid_input(OP, "a coordinate is not finite"))
    }
}

/// The Euclidean point of a homogeneous `[x w, y w, z w, w]` coefficient, else `InvalidInput`
/// for a weight that is not finite or not positive.
pub fn euclidean(h: [f64; 4]) -> Result<Vec3> {
    let [x, y, z, w] = h;
    if !(w.is_finite() && w > 0.0) {
        return Err(SolidError::invalid_input(OP, "a weight is not positive"));
    }
    finite([x / w, y / w, z / w])
}

/// The line of points that are all within `tol.linear` of the chord from the first point to the
/// last ([`line_of`] on a spline). The convex hull property of a B-spline (Piegl and Tiller,
/// *The NURBS Book*, §2.2 and §4.2) puts the whole curve inside the hull of its control points,
/// so when every control point is within the tolerance of the chord, the curve is within it.
/// A curve whose control points do not all lie on its chord is refused, even where a
/// sub-interval of it would be straight: that is the conservative side.
///
/// # Errors
///
/// `NotStraight` when the chord is no longer than `tol.linear` (a closed or collapsed curve has
/// no line) or a control point lies farther than `tol.linear` from the chord.
pub fn straight(points: &[Vec3], tol: &Tolerances) -> Result<Line> {
    let (Some(first), Some(last)) = (points.first(), points.last()) else {
        return Err(refuse(DatumFailure::NotStraight));
    };
    let chord = *last - *first;
    if chord.length() <= tol.linear {
        return Err(refuse(DatumFailure::NotStraight));
    }
    let off_chord = points
        .iter()
        .any(|q| line_point_distance(*first, chord, *q).0 > tol.linear);
    if off_chord {
        return Err(refuse(DatumFailure::NotStraight));
    }
    Ok(Line {
        origin: *first,
        direction: unit_or_no_direction(chord, OP)?,
    })
}

/// The circle of a frame and a radius: centre the origin, normal the unit `x × y`.
///
/// # Errors
///
/// `InvalidInput` for a coordinate not finite, or a radius not finite or not positive.
pub fn circle_on(frame: &Frame, radius: f64) -> Result<Circle> {
    let centre = finite(frame.origin)?;
    let x = finite(frame.x_axis)?;
    let y = finite(frame.y_axis)?;
    if !(radius.is_finite() && radius > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "the radius is not a positive number",
        ));
    }
    Ok(Circle {
        centre,
        axis: unit_or_no_direction(x.cross(y), OP)?,
        radius,
    })
}
