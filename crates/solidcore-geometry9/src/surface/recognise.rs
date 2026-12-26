// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::recognise` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::recognise::*;
pub(crate) use ::solidcore_geometry7::surface::recognise::*;

use crate::error::{Result, SolidError};
use crate::geom::matrix::Matrix;
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::knots::Side;
use crate::surface::implicit::{lies_on, plane_of_net, AnalyticSupport, Implicit, SupportKind};
use crate::surface::surface::Surface;

/// Methods of [`Samples`] that need more than its own crate has.
pub trait SamplesInGeometry9: Sized {
    fn of(k: &Kernel, form: &BSplineSurface) -> Result<Option<Self>>;
}

impl SamplesInGeometry9 for Samples {
    /// The samples of `form` on a `(GRID + 1)^2` grid; `None` for a form that spans no area
    /// (its box a point, or fewer than six normals).
    fn of(k: &Kernel, form: &BSplineSurface) -> Result<Option<Self>> {
        let d = form.natural_uv_domain();
        let mut points = Vec::new();
        let mut normals = Vec::new();
        for i in 0..=GRID {
            for j in 0..=GRID {
                let uv: Point2 = d.evaluate(ratio(i, GRID), ratio(j, GRID));
                let (p, su, sv) = crate::surface::surface::p1::evaluate_1st_derivatives(
                    k,
                    form,
                    uv,
                    Side::Left,
                    Side::Left,
                )?;
                points.push(p);
                // a normal only where the tangents span an area well above their rounding
                let c = su.cross(sv);
                let spans = c.length() > f64::EPSILON.sqrt() * su.length() * sv.length();
                if let (true, Ok(n)) = (spans, c.unitize()) {
                    normals.push((p, n));
                }
            }
        }
        let lo = points
            .iter()
            .fold(Vec3::new(f64::MAX, f64::MAX, f64::MAX), |m, p| {
                Vec3::new(m.x.min(p.x), m.y.min(p.y), m.z.min(p.z))
            });
        let hi = points
            .iter()
            .fold(Vec3::new(f64::MIN, f64::MIN, f64::MIN), |m, p| {
                Vec3::new(m.x.max(p.x), m.y.max(p.y), m.z.max(p.z))
            });
        let size = (hi - lo).length();
        if !(size.is_finite() && size > 0.0) || normals.len() < 6 {
            return Ok(None);
        }
        Ok(Some(Self {
            points,
            normals,
            centroid: (lo + hi) * 0.5,
            size,
        }))
    }
}
