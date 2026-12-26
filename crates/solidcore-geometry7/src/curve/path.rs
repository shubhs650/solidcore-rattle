// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::path` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::curve::path::*;

use std::f64::consts::TAU;

use crate::curve::arc::{arcs_on_one_circle, at_angle, ArcDefinition};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::Ellipse;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{
    distance, dot, gamma, one_minus_dot, unit, unit_error, unit_error_of, Bounded, Verdict,
};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;

/// The Euclidean control points of the profile's curves (lines, circles and B-splines),
/// every weight positive, so each curve lies in the convex hull of its own; `None` for a
/// curve of another kind or a weight not finite and positive.
pub fn hull(curves: &[Curve]) -> Result<Option<Vec<Point3>>> {
    let mut out = Vec::new();
    for c in curves {
        let can = match c.kind() {
            CurveKind::Line(l) => l.base_with_nurb()?.canonical()?,
            CurveKind::Ellipse(e) => e.base().canonical()?,
            CurveKind::BSpline(b) => b.canonical()?,
            _ => return Ok(None),
        };
        if !can.weights.iter().all(|w| w.is_finite() && *w > 0.0) {
            return Ok(None);
        }
        out.extend(can.control_points.iter().copied());
    }
    Ok(Some(out))
}

/// Whether the profile `curves` lies in the plane square to the unit `direction` (each
/// component within [`unit_error`]): every control point (so, by their convex hulls,
/// every point of the profile) within `ratio` times the profile's size (at least 1) of
/// the plane through the first control point. Certified; a profile of another kind of
/// curve, or with a weight not positive, is `No`.
///
/// # Errors
///
/// Those of the curves' nets.
pub fn profile_square_to(curves: &[Curve], direction: Vec3, ratio: f64) -> Result<Verdict> {
    let Some(points) = hull(curves)? else {
        return Ok(Verdict::No);
    };
    let Some(&c0) = points.first() else {
        return Ok(Verdict::No);
    };
    let size = points
        .iter()
        .map(|q| distance(*q, c0).value)
        .fold(0.0, f64::max);
    // The size from distances within gamma_5, the product's own rounding: rounded down.
    let floor = ratio * size.max(1.0) * (1.0 - gamma(8));
    let mut v = Verdict::Yes;
    for &q in &points {
        v = v.and(off_plane(q, c0, direction, unit_error()).at_most(floor));
    }
    Ok(v)
}
