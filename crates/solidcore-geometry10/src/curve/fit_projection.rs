// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::fit_projection` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::curve::fit_projection::*;
pub(crate) use ::solidcore_geometry4::curve::fit_projection::*;

use crate::math::det;
use crate::math::Vec2;
use crate::prism::read::PlanarSpline;
use crate::{Result, SolidError};

/// A point or the complete line interval when every positive-weight control lies on one line
/// within the affine-map roundoff budget. `None` retains a genuinely planar curve.
pub fn linear_image(
    p: &[Vec2],
    degree: usize,
    knots: &[f64],
    weights: &[f64],
    roundoff: f64,
) -> Result<Option<[Vec2; 2]>> {
    check_control(p.len(), degree, knots, weights, MAX_CONTROLS)?;
    if !roundoff.is_finite() || roundoff < 0.0 || p.iter().any(|p| !finite(p)) {
        return bad("invalid projected controls or roundoff budget");
    }
    let origin = at(p, 0)?;
    let far = p
        .iter()
        .copied()
        .max_by(|a, b| distance(*a, origin).total_cmp(&distance(*b, origin)))
        .unwrap_or(origin);
    if distance(far, origin) <= roundoff {
        return Ok(Some([origin; 2]));
    }
    let length = distance(far, origin);
    if !length.is_finite() || length <= 0.0 {
        return bad("invalid projected direction");
    }
    let axis = divided(far - origin, length);
    if p.iter().any(|p| {
        let d = *p - origin;
        (axis.x * d.y - axis.y * d.x).abs() > roundoff
    }) {
        return Ok(None);
    }
    let scalar: Vec<_> = p
        .iter()
        .map(|p| Vec2::new((*p - origin).dot(axis), 0.0))
        .collect();
    let scale = scalar.iter().fold(1.0_f64, |s, p| s.max(p.x.abs()));
    let accuracy = (scale * f64::EPSILON * 8192.0).max(1e-10);
    let controls = homogeneous_controls(&scalar, weights)?;
    let spans = crate::curve::spline_projection::bezier_spans(degree, knots, &controls)?;
    let mut work = (64 * spans.len() + 4096) * (degree + 1).pow(2);
    let mut range = [f64::INFINITY, f64::NEG_INFINITY];
    for span in spans {
        let r = bezier_scalar_range(&span, accuracy, &mut work)?;
        let [lo, hi] = r;
        let [oldlo, oldhi] = range;
        range = [oldlo.min(lo), oldhi.max(hi)];
    }
    let [lo, hi] = range;
    // One additional accuracy allowance covers scalar mapping and positive-weight extraction.
    Ok(Some([
        origin + axis * (lo - accuracy),
        origin + axis * (hi + accuracy),
    ]))
}

/// Reverse explicit spline metadata by reflecting the knot domain about zero (the neutral
/// `solidcore-nurbs`', moved there unchanged).
pub(crate) use solidcore_nurbs::reversed_metadata;
