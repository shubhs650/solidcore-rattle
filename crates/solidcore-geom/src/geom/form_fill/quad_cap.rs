// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::form_fill::quad_cap` has in this crate, besides all that the crates below have under this name.

use super::rechart::Tensor;
use crate::error::nurbs::NurbsFailure;
use crate::geom::spline_space::{embed, Space};
use crate::{Result, SolidError, Vec3};
pub const OP: &str = "geom::form_fill::quad_cap";

/// Maximum number of source curve pieces across the four directed sides.
pub const MAX_PIECES: usize = 64;
/// Maximum control count along each cap axis.
pub const MAX_AXIS_CONTROLS: usize = 256;
const JOIN_MM: f64 = super::CORNER_JOIN_MM;
pub const MAX_DEGREE: usize = solidcore_nurbs::plan::MAX_SPLINE_DEGREE;

/// One exact source curve on its share of a directed unit rim side.
#[derive(Clone, Copy)]
pub struct Piece<'a> {
    /// Its increasing share of this side, preserving caller ownership.
    pub range: [f64; 2],
    /// Polynomial degree of this piece.
    pub degree: usize,
    /// Its own clamped knots, on [0,1].
    pub knots: &'a [f64],
    /// Positive homogeneous controls.
    pub controls: &'a [[f64; 4]],
}
/// A certified cap support. The planar variant carries only a reference for
/// its four exact boundary curves and must be realised as a trimmed plane.
pub enum CapSupport<T> {
    /// A regular tensor chart, including certified boundary poles.
    Tensor(T),
    /// A simple planar rim whose interior uses the native plane chart.
    PlanarRim(T),
}

pub struct Curve {
    pub space: Space,
    pub points: Vec<[f64; 4]>,
}
pub fn bad(reason: &'static str) -> SolidError {
    SolidError::InvalidInput {
        operation: OP,
        reason,
    }
}
pub fn invalid<T>(reason: &'static str) -> Result<T> {
    Err(bad(reason))
}
fn project([x, y, z, w]: [f64; 4]) -> Option<Vec3> {
    let point = Vec3::new(x / w, y / w, z / w);
    ([x, y, z, w].into_iter().all(f64::is_finite)
        && w > f64::MIN_POSITIVE
        && point.to_array().into_iter().all(f64::is_finite))
    .then_some(point)
}
pub fn join(a: [f64; 4], b: [f64; 4], weights: bool) -> bool {
    if weights {
        return super::compatible_corner(a, b);
    }
    project(a)
        .zip(project(b))
        .is_some_and(|(a, b)| a.distance(b) <= JOIN_MM)
}
pub fn valid(row: &[[f64; 4]]) -> bool {
    row.iter().all(|&p| project(p).is_some())
}
fn interior(space: &Space) -> Vec<(f64, usize)> {
    let [a, b] = space.domain();
    let mut output: Vec<(f64, usize)> = Vec::new();
    for &k in space.knots().iter().filter(|k| **k > a && **k < b) {
        match output.last_mut() {
            Some((old, count)) if *old == k => *count += 1,
            _ => output.push((k, 1)),
        }
    }
    output
}
pub fn compatible(a: &Curve, b: &Curve) -> Result<(Space, [Vec<[f64; 4]>; 2])> {
    let degree = a.space.degree().max(b.space.degree());
    let mut breaks: Vec<(f64, usize)> = Vec::new();
    for row in [a, b] {
        // Keep the previous refusal: general spline degree elevation is not
        // part of this migration; only polynomial lower-degree rows elevate.
        if row.space.degree() != degree && row.space.count() != row.space.degree() + 1 {
            return invalid("quad cap opposite sides have incompatible spline degrees");
        }
        for (knot, multiplicity) in interior(&row.space) {
            if let Some((_, count)) = breaks.iter_mut().find(|(k, _)| *k == knot) {
                *count = (*count).max(multiplicity);
            } else {
                breaks.push((knot, multiplicity));
            }
        }
    }
    if breaks
        .iter()
        .try_fold(degree + 1, |n, (_, count)| n.checked_add(*count))
        .is_none_or(|n| n > MAX_AXIS_CONTROLS)
    {
        return Err(SolidError::nurbs(OP, NurbsFailure::Storage));
    }
    breaks.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut knots = Vec::new();
    knots.extend(std::iter::repeat_n(0.0, degree + 1));
    for (knot, count) in breaks {
        knots.extend(std::iter::repeat_n(knot, count));
    }
    knots.extend(std::iter::repeat_n(1.0, degree + 1));
    let target = Space::new(degree, knots)?;
    let a = embed(&a.space, &a.points, &target)?;
    let b = embed(&b.space, &b.points, &target)?;
    Ok((target, [a, b]))
}
