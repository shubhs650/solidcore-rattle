// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::datum::curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::datum::curve::*;

use super::{unit_or_no_direction, Circle, DatumFailure, Line, Tolerances};
use crate::error::{Result, SolidError};
use crate::eval::{Curve as Record, Frame};
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::nurbs::math::gamma;

/// The line of a curve, certified within the linear tolerance.
///
/// - A line label is its line, from its start: `NoDirection` when its ends coincide within
///   `tol.linear`.
/// - A spline or a rational spline is its line when every control point (a rational one's
///   Euclidean point, `[x/w, y/w, z/w]`) lies within `tol.linear` of the chord from its first
///   point to its last, by the convex hull property (Piegl and Tiller, *The NURBS Book*, §2.2
///   and §4.2). A curve whose control points do not all lie on the chord is refused, even where
///   a sub-interval would be straight.
/// - Every other kind (a circle, an ellipse, a polyline, a traced or an on-surface curve) is
///   refused as not straight: a polyline is not a line here.
///
/// # Errors
///
/// `NoDirection` for a line label with coincident ends; `NotStraight` as above; `InvalidInput`
/// for a number not finite, or a rational weight not positive.
pub fn line_of(c: &Record, tol: &Tolerances) -> Result<Line> {
    match c {
        Record::Line { start, end } => {
            let (a, b) = (finite(*start)?, finite(*end)?);
            let chord = b - a;
            if chord.length() <= tol.linear {
                return Err(refuse(DatumFailure::NoDirection));
            }
            Ok(Line {
                origin: a,
                direction: unit_or_no_direction(chord, OP)?,
            })
        }
        Record::Spline { points, .. } => {
            let points = points
                .iter()
                .map(|p| finite(*p))
                .collect::<Result<Vec<_>>>()?;
            straight(&points, tol)
        }
        Record::RationalSpline { homogeneous, .. } => {
            let points = homogeneous
                .iter()
                .map(|h| euclidean(*h))
                .collect::<Result<Vec<_>>>()?;
            straight(&points, tol)
        }
        _ => Err(refuse(DatumFailure::NotStraight)),
    }
}

/// The circle of a curve.
///
/// - A circle label is its circle, exact: the frame's origin, the normal `x × y` and the radius.
/// - Every other kind is refused as not circular: no certificate that a free-form or ellipse
///   curve is a circle is built, so none is claimed ("not certified").
///
/// # Errors
///
/// `NotCircular` as above; `InvalidInput` for a number not finite, or a radius not positive.
pub fn circle_of(c: &Record) -> Result<Circle> {
    match c {
        Record::Circle { frame, radius } => circle_on(frame, *radius),
        _ => Err(refuse(DatumFailure::NotCircular)),
    }
}
