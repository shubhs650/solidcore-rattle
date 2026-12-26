// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::form_guide_curves` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::eval::form_guide_curves::*;
pub(crate) use ::solidcore_geometry2::eval::form_guide_curves::*;

use super::{form, geometry::Curve, pcurve::insert_guide_knot};

/// Extract the exact Bezier pieces of a native curve on its intrinsic interval.
pub fn source_curve(
    source: &Curve,
    range: [f64; 2],
    remaining: &mut usize,
) -> Result<Vec<Vec<[f64; 4]>>> {
    match source {
        source @ (Curve::Line { .. } | Curve::Circle { .. } | Curve::Ellipse { .. }) => {
            spend(remaining, 128).map_err(|error| error.to_string())?;
            let (form, form_interval) = form::curve(source, range).ok_or("native Form conic has no bounded exact rational form")?;
            // form_interval is essential: angle != form parameter on conics.
            spline_record(&form, form_interval, remaining)
        }
        source @ (Curve::Spline { .. } | Curve::RationalSpline { .. }) => spline_record(source, range, remaining),
        Curve::Polyline { points } => {
            if points.len() < 2 || points.len() > MAX_CONTROLS {
                return Err("native Form polyline exceeds its exact source budget".into());
            }
            spend(remaining, points.len() * 4).map_err(|error| error.to_string())?;
            let mut knots = vec![0.0, 0.0];
            knots.extend((1..points.len() - 1).map(|index| index as f64));
            knots.extend([points.len() as f64 - 1.0; 2]);
            let controls = points.iter().map(|&[x, y, z]| [x, y, z, 1.0]).collect();
            restrict_spline(knots, controls, range, remaining)
        }
        Curve::SurfaceIntersection { .. } => {
            Err("procedural native Form intersection guides need a certified curve restriction; their leader is not an exact replacement".into())
        }
    }
}
